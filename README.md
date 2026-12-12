# Smart Intervalometer

A DIY smart intervalometer for timelapse, built on a Seeed XIAO ESP32-C3.

**App:** https://sivimiron-prog.github.io/Smart--intervalometer/
Open it in Chrome on Android, tap **Connect**, and pick *Smart-Intervalometer*. Install it from the **Install** button (or Chrome's menu › Add to Home screen); it then opens like an app and works offline. Tap **Demo** to try it without the device.

- Three modes: **Interval** (timelapse), **Lightning** (phototransistor fires on a flash), **Genie sync** (a Syrp Genie Mini II triggers each photo)
- Bulb ramping: manual (start → longest exposure, by stops) or **auto** from a TSL2591 light sensor (holy grail)
- Camera link by cable (2.5 mm jack through an LTV-827S optocoupler) or Bluetooth (Canon BR-E1 compatible remote)
- Button: press = start/stop, hold 2 s = off (deep sleep), press again = on, 3 quick presses = Wi-Fi back on
- Battery level, auto power-off after 30 min idle, Wi-Fi can be turned off to save battery
- The phone app talks to the XIAO over Bluetooth (Nordic UART service)
- Backup for any phone: join the `Smart-Intervalometer` Wi-Fi and open `192.168.4.1`. Each device makes its own random Wi-Fi password the first time it starts; see it or change it in the app's settings

## Firmware

`firmware/xiao_intervalometer/xiao_intervalometer.ino`

- Board: XIAO_ESP32C3 (Espressif ESP32 Arduino core 3.x)
- Partition scheme: Huge APP (3MB No OTA/1MB SPIFFS)
- Library: NimBLE-Arduino 2.x (Library Manager)
- Pins (board v4b): D1 battery, D2 phototransistor, D3 button, D4 focus, D5 shutter, D7 Genie input, D9 SCL, D10 SDA
- Wiring and camera Bluetooth pairing steps are in the comments at the top of the sketch.

### App protocol (Bluetooth, Nordic UART)
App → device: `GET`, `SET key=value&...`, `START`, `STOP`, `TEST`, `PAIR`
Device → app (lines ending in `\n`): `C {config}`, `S {status}` every 500 ms, `E message`
