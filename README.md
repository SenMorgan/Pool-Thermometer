# Pool Thermometer
[![ESP8266](https://img.shields.io/badge/ESP-8266-000000.svg?longCache=true&style=flat&colorA=AA101F)](https://www.espressif.com/en/products/socs/esp8266) [![Build with PlatformIO](https://img.shields.io/badge/Build%20with-PlatformIO-orange)](https://platformio.org/) [![License: MIT](https://img.shields.io/badge/License-MIT-brightgreen.svg)](https://opensource.org/licenses/MIT)

Battery-powered pool thermometer based on ESP-01 (ESP8266), two DS18B20 waterproof probes (upper and bottom water temperature) and a Bosch BME280 (air temperature, humidity and pressure). It also switches a pool light: an ordinary flashlight that runs on the same batteries. The device is powered by two 18650 Li-ion cells in parallel, charged by a small solar panel through an ordinary charging board that protects them from overcharge and deep discharge.

It wakes up from deep sleep, sends the data to Home Assistant over WiFi and MQTT and goes back to sleep. The project was created in PlatformIO on 16.11.2021.

## Features
- **Water temperature** at the top and at the bottom, **air** temperature, humidity and pressure.
- **Sleep interval that adapts to the battery charge**, from 1 to 10 minutes.
- **Fast WiFi connect**: online about 1.5 s after the boot, without a scan and without DHCP.
- **Pool light** switched from Home Assistant: an ordinary flashlight connected to the batteries of the thermometer through a MOSFET.
- **Recovery without a cable**: after a failure of a sensor, the network or the firmware the device goes on sleeping and waking, and opens update windows.

## Quick start
1. Install [PlatformIO](https://platformio.org/).
2. Copy `platformio_override.ini.example` to `platformio_override.ini` and replace every `***`. The file is git-ignored because it holds passwords: never commit it.
3. Create the broker login `pool-thermometer` with the password you set. Home Assistant must be 2026.12.2 or newer.
4. Build and flash over USB: `pio run -e esp01_1m_USB -t upload`.
5. The entities appear in Home Assistant after the first wake-up.

**Later updates go over the air, but only while the device is held awake:** follow [OTA update](docs/settings.md#ota-update). All settings: [docs/settings.md](docs/settings.md).

## Home Assistant
The device announces itself through MQTT discovery; no YAML is needed.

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

There is no availability topic: the sensors become unavailable 31 minutes after the last message, and the two switches keep showing their last state.

Topics, messages and commands: [docs/home-assistant.md](docs/home-assistant.md).

## Documentation
| Page | What is in it |
|---|---|
| [Hardware](docs/hardware.md) | Wiring, light, voltage measurement |
| [Settings](docs/settings.md) | Build-time settings, OTA update |
| [Home Assistant](docs/home-assistant.md) | Topics, messages, commands |
| [Battery and WiFi](docs/battery.md) | Sleep interval, state of charge, fast connect |
| [Troubleshooting](docs/troubleshooting.md) | What happens when something fails |
| [Development](docs/development.md) | Tests, hardware checklist |
| [Changelog](CHANGELOG.md) | What changed in each version |

## Dependencies
Installed by PlatformIO, pinned in `platformio.ini`: espressif8266 4.2.1, HA-Device-Kit 1.0.0, PubSubClient3 3.3.2, OneWire 2.3.7, DallasTemperature 3.11.0, Adafruit BME280 Library 2.2.2, Adafruit BusIO 1.17.4, Adafruit Unified Sensor 1.2.0.

## Copyright
Copyright (c) 2021 Sen Morgan. Licensed under the MIT license, see [LICENSE.md](LICENSE.md).
