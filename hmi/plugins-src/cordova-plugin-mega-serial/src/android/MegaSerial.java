package com.gear.megaserial;

import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbManager;
import android.os.Build;

import com.hoho.android.usbserial.driver.CdcAcmSerialDriver;
import com.hoho.android.usbserial.driver.Ch34xSerialDriver;
import com.hoho.android.usbserial.driver.Cp21xxSerialDriver;
import com.hoho.android.usbserial.driver.FtdiSerialDriver;
import com.hoho.android.usbserial.driver.ProbeTable;
import com.hoho.android.usbserial.driver.UsbSerialDriver;
import com.hoho.android.usbserial.driver.UsbSerialPort;
import com.hoho.android.usbserial.driver.UsbSerialProber;
import com.hoho.android.usbserial.util.SerialInputOutputManager;

import org.apache.cordova.CallbackContext;
import org.apache.cordova.CordovaPlugin;
import org.apache.cordova.PluginResult;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/**
 * USB OTG serial link to an Arduino Mega.
 * Every chunk the board sends is pushed straight to JavaScript as {type:'data'}.
 * Drivers: CH340/CH341 (clones), CDC-ACM (original Mega with ATmega16U2), CP210x, FTDI.
 */
public class MegaSerial extends CordovaPlugin implements SerialInputOutputManager.Listener {

    private static final String ACTION_PERMISSION = ".MEGA_USB_PERMISSION";

    private UsbManager usbManager;
    private CallbackContext eventCallback;
    private UsbSerialPort port;
    private SerialInputOutputManager ioManager;
    private String driverName = "";
    private int baudRate = 9600;
    private boolean permissionPending = false;
    private boolean receiverRegistered = false;

    private final BroadcastReceiver usbReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context context, Intent intent) {
            String action = intent.getAction();
            if (action == null) return;
            if (action.equals(permissionAction())) {
                permissionPending = false;
                boolean granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false);
                if (granted) {
                    cordova.getThreadPool().execute(MegaSerial.this::openFirstDevice);
                } else {
                    sendError("USB permission denied");
                }
            } else if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(action)) {
                if (port != null) {
                    closePort();
                    sendEvent(closedEvent("USB cable unplugged"));
                }
            }
        }
    };

    private String permissionAction() {
        return cordova.getContext().getPackageName() + ACTION_PERMISSION;
    }

    @Override
    protected void pluginInitialize() {
        usbManager = (UsbManager) cordova.getContext().getSystemService(Context.USB_SERVICE);
        IntentFilter filter = new IntentFilter();
        filter.addAction(permissionAction());
        filter.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        Context ctx = cordova.getContext();
        if (Build.VERSION.SDK_INT >= 33) {
            ctx.registerReceiver(usbReceiver, filter, Context.RECEIVER_NOT_EXPORTED);
        } else {
            ctx.registerReceiver(usbReceiver, filter);
        }
        receiverRegistered = true;
    }

    @Override
    public boolean execute(String action, JSONArray args, CallbackContext cb) throws JSONException {
        switch (action) {
            case "connect":
                baudRate = args.optInt(0, 9600);
                eventCallback = cb;
                cordova.getThreadPool().execute(this::connect);
                return true;
            case "write":
                final String text = args.optString(0, "");
                cordova.getThreadPool().execute(() -> write(text, cb));
                return true;
            case "close":
                closePort();
                cb.success();
                return true;
            case "list":
                cb.success(listDevices());
                return true;
            default:
                return false;
        }
    }

    // ---------------- driver lookup ----------------

    private static UsbSerialProber megaProber() {
        ProbeTable t = UsbSerialProber.getDefaultProbeTable();
        // Original Arduino Mega 2560 boards (ATmega16U2 / 8U2), some not in the default table
        t.addProduct(0x2341, 0x0010, CdcAcmSerialDriver.class);
        t.addProduct(0x2341, 0x0042, CdcAcmSerialDriver.class);
        t.addProduct(0x2341, 0x0242, CdcAcmSerialDriver.class);
        t.addProduct(0x2A03, 0x0010, CdcAcmSerialDriver.class);
        t.addProduct(0x2A03, 0x0042, CdcAcmSerialDriver.class);
        // CH340 / CH341 clones
        t.addProduct(0x1A86, 0x7523, Ch34xSerialDriver.class);
        t.addProduct(0x1A86, 0x5523, Ch34xSerialDriver.class);
        return new UsbSerialProber(t);
    }

    private List<UsbSerialDriver> findDrivers() {
        List<UsbSerialDriver> list = new ArrayList<>(megaProber().findAllDrivers(usbManager));
        if (list.isEmpty()) {
            // Unknown IDs: pick a driver from the vendor, else try CDC-ACM.
            for (UsbDevice d : usbManager.getDeviceList().values()) {
                int vid = d.getVendorId();
                if (vid == 0x1A86) list.add(new Ch34xSerialDriver(d));
                else if (vid == 0x10C4) list.add(new Cp21xxSerialDriver(d));
                else if (vid == 0x0403) list.add(new FtdiSerialDriver(d));
                else list.add(new CdcAcmSerialDriver(d));
            }
        }
        return list;
    }

    private JSONArray listDevices() {
        JSONArray out = new JSONArray();
        for (UsbDevice d : usbManager.getDeviceList().values()) {
            try {
                JSONObject o = new JSONObject();
                o.put("vid", String.format("%04X", d.getVendorId()));
                o.put("pid", String.format("%04X", d.getProductId()));
                o.put("name", d.getProductName() != null ? d.getProductName() : d.getDeviceName());
                o.put("permission", usbManager.hasPermission(d));
                UsbSerialDriver drv = megaProber().probeDevice(d);
                o.put("driver", drv != null ? drv.getClass().getSimpleName() : "-");
                out.put(o);
            } catch (Exception ignored) {
            }
        }
        return out;
    }

    // ---------------- connect / open ----------------

    private void connect() {
        if (port != null) {
            sendEvent(openEvent());
            return;
        }
        List<UsbSerialDriver> drivers = findDrivers();
        if (drivers.isEmpty()) {
            sendError("No USB device found - check the OTG cable");
            return;
        }
        UsbDevice device = drivers.get(0).getDevice();
        if (usbManager.hasPermission(device)) {
            openFirstDevice();
            return;
        }
        if (permissionPending) return;
        permissionPending = true;
        Intent intent = new Intent(permissionAction());
        intent.setPackage(cordova.getContext().getPackageName());   // explicit: required on Android 14
        int flags = Build.VERSION.SDK_INT >= 31 ? PendingIntent.FLAG_MUTABLE : 0;
        PendingIntent pi = PendingIntent.getBroadcast(cordova.getContext(), 0, intent, flags);
        usbManager.requestPermission(device, pi);
    }

    private synchronized void openFirstDevice() {
        if (port != null) {
            sendEvent(openEvent());
            return;
        }
        List<UsbSerialDriver> drivers = findDrivers();
        if (drivers.isEmpty()) {
            sendError("USB device disappeared");
            return;
        }
        UsbSerialDriver driver = drivers.get(0);
        UsbDeviceConnection conn = usbManager.openDevice(driver.getDevice());
        if (conn == null) {
            sendError("Cannot open USB device (no permission?)");
            return;
        }
        UsbSerialPort p = driver.getPorts().get(0);
        try {
            p.open(conn);
            p.setParameters(baudRate, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE);
            try { p.setDTR(true); } catch (Exception ignored) { }
            try { p.setRTS(true); } catch (Exception ignored) { }
        } catch (Exception e) {
            try { p.close(); } catch (Exception ignored) { }
            sendError("Open failed (" + driver.getClass().getSimpleName() + "): " + e.getMessage());
            return;
        }
        port = p;
        driverName = driver.getClass().getSimpleName();
        ioManager = new SerialInputOutputManager(port, this);
        ioManager.start();
        sendEvent(openEvent());
    }

    private JSONObject openEvent() {
        JSONObject o = event("open");
        try {
            UsbDevice d = port.getDriver().getDevice();
            o.put("driver", driverName);
            o.put("vid", String.format("%04X", d.getVendorId()));
            o.put("pid", String.format("%04X", d.getProductId()));
            o.put("name", d.getProductName() != null ? d.getProductName() : d.getDeviceName());
        } catch (Exception ignored) {
        }
        return o;
    }

    private synchronized void closePort() {
        if (ioManager != null) {
            ioManager.setListener(null);
            ioManager.stop();
            ioManager = null;
        }
        if (port != null) {
            try { port.close(); } catch (Exception ignored) { }
            port = null;
        }
    }

    private void write(String text, CallbackContext cb) {
        UsbSerialPort p = port;
        if (p == null) {
            cb.error("Port not open");
            return;
        }
        try {
            p.write(text.getBytes(StandardCharsets.ISO_8859_1), 500);
            cb.success();
        } catch (Exception e) {
            cb.error("Write failed: " + e.getMessage());
        }
    }

    // ---------------- reading (background thread of SerialInputOutputManager) ----------------

    @Override
    public void onNewData(byte[] data) {
        JSONObject o = event("data");
        try {
            o.put("data", new String(data, StandardCharsets.ISO_8859_1));
        } catch (JSONException ignored) {
        }
        sendEvent(o);
    }

    @Override
    public void onRunError(Exception e) {
        closePort();
        sendEvent(closedEvent("Read stopped: " + e.getMessage()));
    }

    // ---------------- callbacks to JavaScript ----------------

    private static JSONObject event(String type) {
        JSONObject o = new JSONObject();
        try { o.put("type", type); } catch (JSONException ignored) { }
        return o;
    }

    private static JSONObject closedEvent(String reason) {
        JSONObject o = event("closed");
        try { o.put("reason", reason); } catch (JSONException ignored) { }
        return o;
    }

    private void sendEvent(JSONObject o) {
        CallbackContext cb = eventCallback;
        if (cb == null) return;
        PluginResult r = new PluginResult(PluginResult.Status.OK, o);
        r.setKeepCallback(true);
        cb.sendPluginResult(r);
    }

    private void sendError(String message) {
        CallbackContext cb = eventCallback;
        if (cb == null) return;
        PluginResult r = new PluginResult(PluginResult.Status.ERROR, message);
        r.setKeepCallback(true);
        cb.sendPluginResult(r);
    }

    @Override
    public void onDestroy() {
        closePort();
        if (receiverRegistered) {
            try { cordova.getContext().unregisterReceiver(usbReceiver); } catch (Exception ignored) { }
            receiverRegistered = false;
        }
    }
}
