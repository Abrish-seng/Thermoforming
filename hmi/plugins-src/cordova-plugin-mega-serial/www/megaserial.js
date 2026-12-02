var exec = require('cordova/exec');

/**
 * MegaSerial.connect(baud, onEvent, onError)
 *   onEvent receives objects:
 *     {type:'open',  driver, vid, pid, name}
 *     {type:'data',  data:<string>}          every chunk the board sends
 *     {type:'closed', reason}
 *   onError receives a message string (no device, permission denied, open failed, ...)
 * MegaSerial.write(text, ok, err)
 * MegaSerial.close(ok, err)
 * MegaSerial.list(ok, err)   -> [{vid, pid, name, driver, permission}]
 */
module.exports = {
  connect: function (baud, onEvent, onError) {
    exec(onEvent, onError, 'MegaSerial', 'connect', [baud || 9600]);
  },
  write: function (text, ok, err) {
    exec(ok || function () {}, err || function () {}, 'MegaSerial', 'write', [String(text)]);
  },
  close: function (ok, err) {
    exec(ok || function () {}, err || function () {}, 'MegaSerial', 'close', []);
  },
  list: function (ok, err) {
    exec(ok, err || function () {}, 'MegaSerial', 'list', []);
  }
};
