#!/usr/bin/env bash
# Builds the firmware (.hex) and the HMI APK into ./dist using the tools installed in your home folder.
set -e
cd "$(dirname "$0")"
export JAVA_HOME=$(ls -d "$HOME"/.local/opt/jdk-17* | head -1)
export ANDROID_HOME="$HOME/Android/Sdk" ANDROID_SDK_ROOT="$HOME/Android/Sdk"
export PATH="$JAVA_HOME/bin:$HOME/.local/opt/gradle-8.7/bin:$HOME/.local/bin:$ANDROID_HOME/platform-tools:$PATH"
mkdir -p dist

arduino-cli compile --fqbn arduino:avr:mega --output-dir dist/firmware firmware/thermoforming

cd hmi
[ -d node_modules ] || npm install --no-audit --no-fund
[ -d platforms/android ] || npx cordova platform add android@13.0.0
npx cordova plugin add ./plugins-src/cordova-plugin-mega-serial >/dev/null 2>&1 || true
npx cordova build android --debug
cp platforms/android/app/build/outputs/apk/debug/app-debug.apk ../dist/thermoforming-hmi-v13.apk
echo "Done: dist/thermoforming-hmi-v13.apk and dist/firmware/thermoforming.ino.hex"
