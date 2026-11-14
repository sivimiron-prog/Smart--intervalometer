# Smart Intervalometer

A DIY smart intervalometer for timelapse, built on a Seeed XIAO ESP32-C3.

- Controlled from your phone's browser over its own Wi-Fi (`Smart-Intervalometer`, open `192.168.4.1`)
- Bulb ramping by stops for sunset-to-night timelapses, with hold-at-start and hold-at-end
- Camera link by cable (2.5 mm jack through two PC817 optocouplers) or Bluetooth (Canon BR-E1 compatible remote)

**Live preview of the control page:** https://sivimiron-prog.github.io/Smart--intervalometer/
(runs a simulated device at 10x speed)

## Firmware

`firmware/xiao_intervalometer/xiao_intervalometer.ino`

- Board: XIAO_ESP32C3 (Espressif ESP32 Arduino core 3.x)
- Library: NimBLE-Arduino 2.x (Library Manager)
- Wiring and Bluetooth pairing steps are in the comments at the top of the sketch.
