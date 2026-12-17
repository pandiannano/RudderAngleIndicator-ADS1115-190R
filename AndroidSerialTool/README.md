# Rudder Serial Tool (Android)

An Android app for configuring/calibrating the ESP32-C3 rudder angle +
float-level firmware over USB, from a phone or tablet, without needing a
computer. Mirrors the same configuration lists as the Windows tool and the
browser-based HTML tool in this repo.

Requires a device with **USB host mode** ("USB OTG") and a USB-OTG
cable/adapter to connect the ESP32's USB port to the phone/tablet.

## Features

- Connect to the USB-serial device (CDC-ACM/CP210x/CH340/FTDI, via
  [usb-serial-for-android](https://github.com/mik3y/usb-serial-for-android))
  and pick a baud rate (default 115200).
- Three configuration lists, each with its own "OK - Apply Selected"
  button:
  - **List 1 - Angle Calibration**: MIN / CENTER / MAX / Save / Reset.
  - **List 2 - Float Level Calibration**: capture slots 0-12, Save, Reset.
  - **List 3 - Diagnostics**: full STATUS dump, force ADCCHK.
- Per-list "Selected" and "Result" status, the latter updated
  automatically by matching the firmware's own confirmation lines
  (`ResponseMatcher` in `MainActivity.kt`, mirrors `matchResponse()` in
  the Go and HTML versions of this tool).
- Live, timestamped serial log with a Clear button.
- Manual command entry with a line-ending choice (LF/CRLF/CR/None).

## Building

This repo builds it automatically via GitHub Actions
(`.github/workflows/android-apk.yml`) — see the workflow run's artifacts
for a ready `app-debug.apk`.

To build locally with Android Studio: open the `AndroidSerialTool/`
folder as a project, then Build > Build Bundle(s)/APK(s) > Build APK(s).
Or from a command line with the Android SDK installed:

```
cd AndroidSerialTool
./gradlew assembleDebug
```

(There's no committed Gradle wrapper jar in this repo; if you don't have
one, run `gradle wrapper` once with any locally installed Gradle to
generate `gradlew`/`gradlew.bat`, or just run `gradle assembleDebug`
directly if you have Gradle installed.)

The resulting APK is signed with Android's auto-generated debug key,
which is fine for installing on your own device(s) but not for
distributing through an app store.
