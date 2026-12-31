# Niko Companion V1 (source package)

This is the first independent Chronos-free baseline. V1 scope: Android BLE connection + Android notification listener + ESP32 BLE command receiver. Existing Niko animation/IMU/display code is retained.

## Important hardware/build notes
- The uploaded firmware source currently contains hardware comments/pin definitions naming an **ESP32-H2 SuperMini**, while the project discussion says ESP32-C3. Confirm the actual board and pin mapping before flashing.
- Firmware uses the Arduino-ESP32 BLE API (`BLEDevice.h`, `BLEServer.h`, `BLEUtils.h`). Install a current ESP32 Arduino core and the existing U8g2/other libraries required by the original sketch.
- The original code's existing alert parser has small fixed sender/message buffers (24/64 chars); V1 intentionally limits notification fields to those lengths.
- V1 does not yet include navigation, Spotify/media, OTA, app update checking, or a background foreground-service reconnect strategy. Those are planned follow-on features, not silently claimed as implemented.
- This source package has not been compiled against your exact board/core or tested on hardware. The container used to prepare it does not have Android SDK/Gradle installed, so no APK is included.

## Firmware
Open `firmware/Niko_Vibes_V1.ino` in Arduino IDE. Select the confirmed board and compile. The custom BLE service UUID is `7b7e0001-7a5d-4f3b-9d1a-6c8e2f4a1000`; write characteristic UUID is `7b7e0002-7a5d-4f3b-9d1a-6c8e2f4a1000`.

## Android
Open the `android/` folder in Android Studio. Build/install the debug app. On first run, grant Nearby devices/Bluetooth permissions, tap **CONNECT TO NIKO**, then tap **ENABLE NOTIFICATION ACCESS** and enable Niko Companion in Android settings. Keep the app process alive while testing V1.

## V1 protocol
Newline-terminated UTF-8/ASCII commands, matching the existing Niko alert parser:
- `CALL:sender|message`
- `WA:sender|message`
- `SMS:sender|message`
- `APP:sender|message`

Existing text commands such as `clock YYYY-MM-DD HH:MM`, `vibe chill`, `info`, and tuning commands remain handled by the original `nikoProcessCommand()` implementation.

## Next milestones
V1.1: foreground connection service + reliable write queue/acknowledgements.
V1.2: phone time sync + richer app identification.
V2: navigation/media bridge.
V3: OTA firmware update and app update manifest.


## Build the Android APK online (no local Android Studio)

1. Create a free GitHub account and a **new empty repository** (for example, `niko-companion`).
2. Extract this ZIP on your computer.
3. Upload the **contents inside** the `Niko_Companion_V1` folder to the repository root. Make sure the `.github/workflows/android-build.yml` file is included. If GitHub's web upload does not show `.github`, enable hidden files in your file picker or use GitHub's web editor to create that workflow file with the contents from this package.
4. Open the repository's **Actions** tab. The workflow named **Build Niko Companion APK** should run after the first push. You can also choose it and press **Run workflow**.
5. When the run finishes successfully, open the run and download the artifact named **Niko-Companion-debug-apk**. It contains `app-debug.apk`.
6. Transfer the APK to your Android phone and install it. Android may ask you to allow installation from that browser/file manager.

The workflow uses GitHub-hosted Linux runners, Java 17, Android SDK and Gradle 8.9. It builds a **debug APK** for testing; it is not a Play Store release build. The source has not been compiled or hardware-tested here, so fix any build errors shown in the Actions log before treating it as ready.
