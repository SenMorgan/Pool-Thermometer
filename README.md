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
1. Install [PlatformIO](https://platformio.org/).
2. Copy `platformio_override.ini.example` to `platformio_override.ini` and replace every `***`.
3. Build and upload: `pio run -e esp01_1m_USB -t upload`.

| Setting | Meaning |
|---|---|
| `ota_password`, `ota_host` | OTA password (firmware and upload), address of the device |
| `WIFI_SSID`, `WIFI_PASSWORD` | WiFi |
| `MQTT_HOST`, `MQTT_PORT`, `MQTT_PASSWORD` | broker; the login is the slug, `pool-thermometer` |
| `DS18B20_UPPER_ROM`, `DS18B20_BOTTOM_ROM` | addresses of the two water probes |
| `VCC_CORR_COEFFICIENT`, `VCC_CORR_OFFSET_MV` | optional: calibration of the voltage measurement |
| `BOTTOM_WATER_OFFSET_C` | optional: added to the readings of the bottom probe |

An empty mandatory setting stops the build. `platformio_override.ini` contains your credentials and is ignored by git: never commit it.

### OTA update
The device listens for updates only while it is awake. Update only with a battery rest voltage of at least 3750 mV, and do not interrupt the power until the first values of the new firmware have arrived.
1. Switch **Sleep mode** off in Home Assistant and wait for the next wake-up. The device then stays awake and publishes every 10 s.
2. `pio run -e esp01_1m_OTA -t upload`
3. Switch **Sleep mode** back on.

If the device doesn't obey the switch, power-cycle it: it then listens for 60 s after the start, whatever the broker says (not on a nearly empty battery). [CLAUDE.md](CLAUDE.md) has the exact commands for this window and for going back to 1.3.0.

An image must stay below ~380 kB, or the next one doesn't fit next to it.

### Tests
```
pio test -e native
```
runs the logic, whole simulated wake cycles and the discovery document on the PC. A host GCC compiler is needed (e.g. [WinLibs](https://winlibs.com/) on Windows). The contract tests in `contract/` run the discovery document through a real Home Assistant in Docker, see `HA-Device-Kit`.

### Notes
- Serial output is not available: the TX and RX pins are used for OneWire and the light.
- The light keeps the device awake, because a GPIO output can't be held through deep sleep.
- On a low battery (`LIGHT_CUTOFF_MV`) the light is switched off and sleep mode is forced on.
- Known limitation: there is no deep-discharge protection. The device wakes up every 10 minutes at any voltage.

### What happens when something fails
| Failure | Reaction |
|---|---|
| A sensor doesn't answer | its value is `null` (unknown), `sensor_status` names it |
| The BME280 hangs | forced sleep after 5 s, then 10 wakes without it |
| WiFi or the broker is not reachable | sleep; from the second time in a row the sleep doubles, up to 10 minutes |
| WiFi works, the broker doesn't | additionally a 60 s OTA window at the 8th failed wake and then every 36th |
| Broker lost while held awake | reconnect after 5, 10, 20, 40 s; sleep after 120 s |
| Anything hangs | forced sleep 30 s after the start |
| Three boots in a row crash or hang | a 60 s OTA window, then 10 minutes of sleep and one normal attempt; the window opens at every 6th such round |

## Wiring (ESP-01)
| Signal                      | GPIO | Pin |
|-----------------------------|------|-----|
| BME280 SDA                  | 0    | IO0 |
| BME280 SCL                  | 2    | IO2 |
| DS18B20 data (OneWire)      | 1    | TX  |
| Light output                | 3    | RX  |

The BME280 uses the alternate I2C address `0x76`. Supply voltage is measured by the internal ADC (`ADC_MODE(ADC_VCC)`), so no voltage divider is needed; calibrate `VCC_CORR_COEFFICIENT` and `VCC_CORR_OFFSET_MV` for your board.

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
To save battery, the device keeps the access point (BSSID and channel) and its DHCP lease in RTC memory during deep sleep. A normal wake-up connects without a scan and without DHCP, and is online about 1.5 s after boot instead of 4.2 s. The median awake time of 1.3.0 was 4.6 s per wake-up (measured on one device); 2.0.0 drops a fixed wait of 2 s and is not measured yet.

- The leased address is reused only until its renewal time, and for 4 hours at most. Then the device scans and runs DHCP again.
- If the fast connect fails, the same wake-up falls back to a normal connect with a scan and DHCP.

## Home Assistant
The device announces itself via [MQTT discovery](https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery), no YAML is needed. Home Assistant 2026.12.2 or later.

| Entity | Entity id | Key | Unit |
|---|---|---|---|
| Upper water temperature | `sensor.pool_monitor_upper_water_temperature` | `upper_water_temperature` | °C |
| Bottom water temperature | `sensor.pool_monitor_bottom_water_temperature` | `bottom_water_temperature` | °C |
| Air temperature | `sensor.pool_monitor_air_temperature` | `air_temperature` | °C |
| Air humidity | `sensor.pool_monitor_air_humidity` | `air_humidity` | % |
| Air pressure | `sensor.pool_monitor_air_pressure` | `air_pressure` | hPa |
| Battery | `sensor.pool_monitor_battery_soc` | `battery` | % |
| Battery voltage (under load) | `sensor.pool_monitor_battery_voltage` | `battery_voltage` | mV |
| Battery rest voltage | `sensor.pool_monitor_battery_voltage_rest` | `battery_voltage_rest` | mV |
| Sleep interval (the coming one) | `sensor.pool_monitor_sleep_interval` | `sleep_interval` | s |
| Signal strength (disabled by default) | `sensor.pool_monitor_wi_fi_signal` | `rssi` | dBm |
| Awake time (of the previous wake) | `sensor.pool_thermometer_awake_ms` | `awake_ms` | ms |
| Restart reason | `sensor.pool_thermometer_restart_reason` | `restart_reason` |  |
| Sensor status | `sensor.pool_thermometer_sensor_status` | `sensor_status` |  |
| Light | `switch.pool_monitor_light` | `light`, not in the document |  |
| Sleep mode | `switch.pool_monitor_sleep_mode` | `sleep_mode`, not in the document |  |

| Topic | Retained | Payload |
|---|---|---|
| `homeassistant/device/pool_thermometer/config` | yes | discovery: after a power-on, a change, and once a day |
| `pool-thermometer/state` | no | one JSON document per wake-up |
| `pool-thermometer/light/set`, `pool-thermometer/sleep_mode/set` | yes | commands, `ON` / `OFF` |
| `pool-thermometer/light/state`, `pool-thermometer/sleep_mode/state` | yes | states, `ON` / `OFF`, sent when they change |
| `pool-thermometer/sync/set` | no | the device to itself: when it comes back, all retained commands have arrived |

```json
{"rssi":-75,"restart_reason":"deep_sleep","awake_ms":2710,"upper_water_temperature":12.34,"bottom_water_temperature":12.01,"air_temperature":10.50,"air_humidity":88.12,"air_pressure":1013.25,"battery":55,"battery_voltage":3820,"battery_voltage_rest":3850,"sleep_interval":600,"sensor_status":"ok"}
```

- Commands are retained, because the device is asleep most of the time: it reads them right after every wake-up.
- There is no availability topic. The sensors become unavailable 31 minutes (three of the longest sleeps) after the last message. The two switches keep showing their last state.
- After a restart of Home Assistant the sensors are unavailable until the next wake-up.

## Hardware checklist before a release
1. `restart_reason`: `software` after OTA, `deep_sleep` on normal wake-ups, `power_on` after a power cycle.
2. Retained under `pool-thermometer/`: only the two commands and the two states. One document per wake-up.
3. Both switches work; `1`, `on` and an empty payload are refused; a retained command that changes nothing causes no message.
4. Power cycle: OTA is reachable for 60 s, the first sleep is 60 s.
5. OTA with the same version and with the next one; a wrong password is refused; no answer during the normal cycle.
6. Awake time and success rate over at least 50 wake-ups are not worse than those of the previous release (debug build, see CLAUDE.md).
7. A power cycle with the broker switched off: the window opens as well.
8. One probe unplugged: its value is unknown, `sensor_status` names it, the others stay.
9. 24 hours without unexplained `unavailable`.

## Dependencies
Installed by PlatformIO, pinned in `platformio.ini`: espressif8266 4.2.1, HA-Device-Kit 1.0.0, PubSubClient3 3.3.2, OneWire 2.3.7, DallasTemperature 3.11.0, Adafruit BME280 Library 2.2.2, Adafruit BusIO 1.17.4, Adafruit Unified Sensor 1.2.0.

## Copyright
Copyright (c) 2021 Sen Morgan. Licensed under the MIT license, see LICENSE.md
