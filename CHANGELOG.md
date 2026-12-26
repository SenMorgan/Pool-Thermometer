# Changelog

Format: [Keep a Changelog](https://keepachangelog.com/). Versions: semantic; a change of the Home
Assistant contract is a new major version.

## [2.0.0] - 2026-12-26

### Added
- Entities: awake time of the previous wake, restart reason, sensor status.
- OTA window of 60 s after a power-on, a reset or an update (not on a nearly empty battery), and a rare one when WiFi works but the
  broker doesn't: a way back into a board that doesn't obey commands.
- Crash guard: after three boots in a row that crash or hang, the board only opens an OTA window or
  sleeps 10 minutes, and tries the normal way again after every sleep.
- Repeated failures lengthen the sleep, up to 10 minutes.
- Host tests of whole wake cycles, Home Assistant contract tests, CI.

### Changed
- Built on `HA-Device-Kit` 1.0.0 and PubSubClient3 3.3.2.
- All values are in one JSON document: two messages per wake instead of thirteen.
- The board sleeps as soon as the retained commands have arrived instead of always waiting 2 s.
- Discovery is published once a day instead of every 50 wakes.
- Broker timeouts: 2 s for the connection (was 5 s), 3 s for the answer (was 15 s).
- OTA listens only while the board is held awake, without mDNS.
- The offset of the bottom probe is applied in the firmware, not in Home Assistant.
- A failed reading is `unknown` at once; 1.3.0 kept the last value until it expired.
- The two switches show the new state at once, before the sleeping device has confirmed it.
- Entity names use sentence case, "Battery SoC" is "Battery"; the sleep interval is not retained.

### Removed
- The availability topic and the last will. Sensors expire 1860 s after the last message.

### Fixed
- A BME280 that hangs costs 5 s of one wake instead of 30 s of every wake.
- An OTA upload whose sender disappears no longer keeps the board awake.

### Contract / migration
- Topics: the values are in `pool-thermometer/state`. Commands `set/light` and `set/sleep` with
  `1`/`0` become `light/set` and `sleep_mode/set` with `ON`/`OFF`; states `state/light` and
  `state/sleep` become `light/state` and `sleep_mode/state`. Old retained topics to delete afterwards,
  all under `pool-thermometer/`: `availability`, `sleep_time`, `set/light`, `set/sleep`, `state/light`,
  `state/sleep`.
- The discovery topic, the device id and every `unique_id` change; all twelve entity ids are kept.
  Hold the board awake, remove the old device (empty retained message on
  `homeassistant/device/pool_monitor/config`) and upload at once: 1.3.0 announces itself again on later
  wakes, and the new entities then get the suffix `_2`.
- The area has to be assigned again. The signal strength entity is disabled by default.
- The broker login is the slug, `pool-thermometer`; it must exist before the update.
- Settings: the override file has an `[override]` section with `ota_password` and `ota_host`, and
  also holds the probe addresses, the voltage calibration and the bottom probe offset
  (`platformio_override.ini.example`).
- Renamed settings: `WIFI_PASSWD` is `WIFI_PASSWORD`, `MQTT_SERVER` is `MQTT_HOST`, `MQTT_SERVER_PORT`
  is `MQTT_PORT`. `MQTT_LOGIN`, `HOSTNAME`, `OTA_HOSTNAME` and `OTA_USE_MDNS` are gone. A probe address
  is one number, `0x28...ULL`.
- **No build error warns about these two:** the voltage calibration and the bottom probe offset now
  default to none. For the readings of 1.3.0 set `VCC_CORR_COEFFICIENT=0.958`, `VCC_CORR_OFFSET_MV=32.4`
  and `BOTTOM_WATER_OFFSET_C=-0.33`.

## [1.3.0] - 2026-12-24
Fast WiFi connect with the access point and the address of the previous wake.
