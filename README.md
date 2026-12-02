# Thermoforming machine: Arduino Mega firmware + Android HMI (v13)

```
firmware/thermoforming/thermoforming.ino   Arduino Mega 2560 controller
hmi/www/index.html                         HMI app (Cordova)
hmi/plugins-src/cordova-plugin-mega-serial USB OTG serial plugin (new in v13)
.github/workflows/build.yml                GitHub Actions: builds the .hex and the APK
build.sh                                   Same build on this PC -> dist/
dist/                                      Ready-made APK and firmware .hex
```

## What was wrong (v9-v12) and what v13 changes

The HMI opened the USB port but never received a byte, so the dot stayed yellow,
the banner said "waiting for data" and START stayed disabled.
The app relied on a third-party plugin (`cordova-plugin-usbserialport`) whose read API
it had to guess (readListener / read() polling / hex strings ...).

v13 replaces it with its own small plugin built on **usb-serial-for-android 3.8.0**:

- drivers for CH340/CH341 (clones), CDC-ACM (original Mega, ATmega16U2), CP210x and FTDI;
- every chunk the Mega sends is pushed to the page immediately (no polling);
- Android 12-14 permission rules handled (mutable, explicit PendingIntent; NOT_EXPORTED receiver);
- plugging in the Mega opens the app; tick "Always open" and the permission question stops;
- the USB button shows the driver, VID:PID, packet count, first raw bytes and a log.

The firmware protocol is unchanged (9600 baud, `S,...` every 200 ms).

## Use

1. Upload `firmware/thermoforming/thermoforming.ino` to the Mega (board: Arduino Mega or Mega 2560).
2. Install `dist/thermoforming-hmi-v13.apk` on the phone (uninstall the old HMI first).
3. Connect the Mega with the OTG cable and allow USB access ("Always open" box).
4. The dot turns green within ~3 s ("Live controller data active") and START unlocks.

If it still says "USB open but the Mega sends nothing", the phone side is now fine. Check
that the firmware is uploaded and give the relay board its own 5 V supply. Phone OTG
cannot power the Mega and relay coils.

## Safety: before connecting heater, motors or solenoids

`ESTOP_MONITOR_ENABLED = false` in the firmware is for bench testing only.
Wire a real E-STOP to pin 24 (and one that cuts power in hardware), then set it to `true`.

## Rebuild

`./build.sh` (uses JDK 17, Android SDK 34, Gradle 8.7, arduino-cli installed in your home folder),
or push to GitHub and download the artifacts from the Actions run.
