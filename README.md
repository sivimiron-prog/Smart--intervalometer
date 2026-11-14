# Smart Intervalometer

A DIY smart intervalometer for timelapse, built on a Seeed XIAO ESP32-C3.

**App:** https://sivimiron-prog.github.io/Smart--intervalometer/
Open it in Chrome on Android, tap **Connect**, and pick *Smart-Intervalometer*. Install it from the **Install** button (or Chrome's menu › Add to Home screen); it then opens like an app and works offline. Tap **Demo** to try it without the device.

- Bulb ramping by stops for sunset-to-night timelapses, with hold-at-start and hold-at-end
- Camera link by cable (2.5 mm jack through two PC817 optocouplers) or Bluetooth (Canon BR-E1 compatible remote)
- The phone app talks to the XIAO over Bluetooth (Nordic UART service)
- Backup for any phone: join the `Smart-Intervalometer` Wi-Fi (password `timelapse`) and open `192.168.4.1`

## Firmware

`firmware/xiao_intervalometer/xiao_intervalometer.ino`

- Board: XIAO_ESP32C3 (Espressif ESP32 Arduino core 3.x)
- Library: NimBLE-Arduino 2.x (Library Manager)
- Wiring and camera Bluetooth pairing steps are in the comments at the top of the sketch.

### App protocol (Bluetooth, Nordic UART)
App → device: `GET`, `SET key=value&...`, `START`, `STOP`, `TEST`, `PAIR`
Device → app (lines ending in `\n`): `C {config}`, `S {status}` every 500 ms, `E message`
