# Pool Thermometer

Battery-powered pool thermometer based on ESP-01 (ESP8266), two DS18B20 waterproof probes (upper and bottom water temperature) and a Bosch BME280 (air temperature, humidity and pressure). It also switches a pool light.
The device is powered by two 18650 Li-ion cells in parallel, charged by a small solar panel.
The device wakes up from deep sleep, sends the data to Home Assistant over WiFi and MQTT and goes back to sleep. The sleep interval adapts to the battery charge.<br>
The project was created in PlatformIO 16.11.2021

[![ESP8266](https://img.shields.io/badge/ESP-8266-000000.svg?longCache=true&style=flat&colorA=AA101F)](https://www.espressif.com/en/products/socs/esp8266)<br>
[![Build with PlatformIO](https://img.shields.io/badge/Build%20with-PlatformIO-orange)](https://platformio.org/)<br>
[![License: MIT](https://img.shields.io/badge/License-MIT-brightgreen.svg)](https://opensource.org/licenses/MIT)

<br>

## Build and settings
1. Install (if you haven't already) [PlatformIO](https://platformio.org/) extension for VS Code.
2. Create a copy of `platformio_override.ini.example` and rename it to `platformio_override.ini`.
3. Set your own values in `platformio_override.ini`.
4. Update hardware and other settings in `lib/defs/def.h` file if needed (the DS18B20 ROM addresses are there).
5. Build and upload the project to your ESP device using PlatformIO (`esp01_1m_USB` or `esp01_1m_OTA` environment).

> `platformio_override.ini` contains your credentials and is ignored by git - never commit it.

### OTA update
The device accepts OTA updates only while it is awake. Turn the **Sleep Mode** switch off in Home Assistant, wait for the next wake-up (the device then stays awake), upload with the `esp01_1m_OTA` environment (`--upload-port <device IP>` if the hostname does not resolve) and turn **Sleep Mode** back on. While awake, the device announces itself over mDNS; to disable that, add `-DOTA_USE_MDNS=false` to `build_flags` in `platformio_override.ini`.

### Tests
The hardware-independent logic (`lib/pool_logic`) and the discovery payload are covered by unit tests that run on the PC:
```
pio test -e native
```
A host GCC compiler is needed (e.g. [WinLibs](https://winlibs.com/) on Windows).

### Notes
- Serial output is not available: the TX and RX pins are used for OneWire and the light.
- The light keeps the device awake, because a GPIO output can't be held through deep sleep.
- On a low battery (`LIGHT_CUTOFF_MV`) the light is switched off and sleep mode is forced on.
- A sensor value that failed to read (disconnected DS18B20, -127 / 85 °C, NaN) is not published at all, instead of sending a placeholder.
- If the startup takes longer than 30 s (`SETUP_TIMEOUT_MS`), the device is forced to sleep, so a stuck sensor can't drain the battery.

## Wiring (ESP-01)
| Signal                      | GPIO | Pin |
|-----------------------------|------|-----|
| BME280 SDA                  | 0    | IO0 |
| BME280 SCL                  | 2    | IO2 |
| DS18B20 data (OneWire)      | 1    | TX  |
| Light output                | 3    | RX  |

The BME280 uses the alternate I2C address `0x76`. Supply voltage is measured by the internal ADC (`ADC_MODE(ADC_VCC)`), so no voltage divider is needed; calibrate `VCC_CORR_COEFFICIENT` and `VCC_CORR_OFFSET_MV` in `def.h` for your board.

## Battery and sleep interval
The battery (two 18650 Li-ion cells in parallel, charged by a small solar panel) voltage is measured right after the wake-up, before WiFi starts, so the WiFi and light load don't distort it. The voltage drop under the boot current is compensated using the internal resistance of the cell, which grows in the cold (temperature from the BME280). The result is smoothed and converted to the state of charge with an 18650 OCV table.

The deep sleep interval depends on the battery voltage:

| Battery (open-circuit) | State of charge | Sleep interval |
|---|---|---|
| ≥ 3850 mV | ≥ 55 % | 60 s |
| 3750 – 3850 mV | 25 – 55 % | 120 s |
| 3690 – 3750 mV | 10 – 25 % | 300 s |
| < 3690 mV | < 10 % | 600 s |

A longer interval is used at once, a shorter one only with a 30 mV margin, so the interval doesn't flap at a boundary.

While the solar panel is charging, the measured voltage is above the open-circuit voltage, so the state of charge reads higher in sunlight and settles after dark.

## Fast WiFi connect
To save battery, the device keeps the access point (BSSID and channel) and its DHCP lease in RTC memory during deep sleep. A normal wake-up connects without a scan and without DHCP, and is online about 1.5 s after boot instead of 4.2 s. The median awake time is 4.6 s per wake-up (measured on one device).

- The leased address is reused only until its renewal time, and for 4 hours at most. Then the device scans and runs DHCP again.
- If the fast connect fails, the same wake-up falls back to a normal connect with a scan and DHCP.

## Home Assistant
The device announces itself via [MQTT discovery](https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery), no YAML is needed.
A single retained device-based discovery message is published to `homeassistant/device/pool_monitor/config`
on a cold boot, when its content changes and periodically, in case the broker lost it. Being retained, it reaches Home Assistant after any restart, so the sleeping device doesn't need to listen to `homeassistant/status`.
The payload is defined in `lib/ha_discovery/ha_discovery.h`.

| Entity | State topic | Unit |
|---|---|---|
| Upper Water Temperature | `pool-thermometer/ds18b20/upper-water-temp` | °C |
| Bottom Water Temperature | `pool-thermometer/ds18b20/bottom-water-temp` | °C |
| Air Temperature | `pool-thermometer/bme280/temp` | °C |
| Air Humidity | `pool-thermometer/bme280/hum` | % |
| Air Pressure | `pool-thermometer/bme280/press` | hPa |
| Battery SoC | `pool-thermometer/soc` | % |
| Battery Voltage (under load) | `pool-thermometer/vcc` | mV |
| Battery Rest Voltage | `pool-thermometer/vcc_rest` | mV |
| Wi-Fi Signal | `pool-thermometer/rssi` | dBm |
| Sleep Interval | `pool-thermometer/sleep_time` | s |
| Light (switch) | `pool-thermometer/state/light`, command `pool-thermometer/set/light` | `1` / `0` |
| Sleep Mode (switch) | `pool-thermometer/state/sleep`, command `pool-thermometer/set/sleep` | `1` / `0` |

The bottom probe is published raw, its calibration offset is applied by a value template in the discovery config.

Commands are published by Home Assistant **retained**, because the device is asleep most of the time: it reads them right after every wake-up and confirms them in the retained `state/*` topics.

Availability: `pool-thermometer/availability` (`online` / `offline`, retained, `offline` is the MQTT Last Will).
The device disconnects cleanly before deep sleep, so it stays `online` while sleeping and `offline` appears only on a real fault.
A device that stopped reporting (e.g. a dead battery) is detected by `expire_after` on every sensor: they become unavailable after 3 of the longest sleep intervals (~30 min) without data. The two switches keep showing their last state.

## Dependencies
All dependencies will be automatically installed by PlatformIO. The firmware versions are pinned in `platformio.ini`:
- Platform espressif8266@4.2.1
- PubSubClient@2.8
- OneWire@2.3.7
- DallasTemperature@3.11.0
- Adafruit BME280 Library@2.2.2
- ArduinoJson@^7 (unit tests only)

## Copyright
Copyright (c) 2021 Sen Morgan. Licensed under the MIT license, see LICENSE.md
