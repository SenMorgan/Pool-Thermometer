# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

Battery-powered pool thermometer for Home Assistant: ESP8266 (ESP-01, 1 MB flash, Arduino framework) that reads two DS18B20 water probes and a BME280 (air temp/humidity/pressure), measures its own supply voltage, and publishes everything over MQTT. It also drives a light output that can be toggled from Home Assistant. Deep sleep between readings keeps battery use low.

## Commands (PlatformIO)

There are two environments in [platformio.ini](platformio.ini) that build the same firmware and differ only in how it is uploaded:

- `pio run -e esp01_1m_USB` — build
- `pio run -e esp01_1m_USB -t upload` — flash over USB serial (COM8, 512000 baud, `dout` flash mode)
- `pio run -e esp01_1m_OTA -t upload` — flash over the network via ArduinoOTA to host `Pool-Thermometer`. The board is only reachable while it is awake, so OTA works when sleep mode is disabled (see below).
- `pio device monitor -e esp01_1m_USB` — serial monitor at 115200. The firmware has no Serial output, because GPIO1/GPIO3 (TX/RX) are used for OneWire and the light.

- `pio test -e native` — host unit tests (Unity) for the hardware-independent code in `lib/pool_logic/` (and the discovery JSON). Always pass `-e native`: a bare `pio test` would also try the ESP environments on a device. Needs host gcc on `PATH` (WinLibs is installed under `%LOCALAPPDATA%\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.*\mingw64\bin`).
- Single test: `pio test -e native -f test_pool_logic`.
- Debug build that publishes timings to `/pool-thermometer/debug/#` (`awake_ms` of the previous cycle, `wifi_joined_ms`, `wifi_ready_ms`, `wifi_fast` = connected from the cache, `lease_left_s`, `wifi_fails` = `count:reason` of the failed connects without a scan / of the failed wakes, reasons in `rtc_data.h`): set `PLATFORMIO_BUILD_FLAGS=-DDEBUG_AWAKE_TIME` before `pio run`.
- mDNS for OTA is on by default (`OTA_USE_MDNS` in `def.h`); the owner's `platformio_override.ini` disables it with `-DOTA_USE_MDNS=false`, because the board is in another subnet.
- OTA in practice: the board only listens while awake, so publish retained `set/sleep`=0, wait for a wake (the next `vcc` message), upload with `--upload-port <IP>` (the hostname does not resolve; the IP is in the Mosquitto add-on log), then publish retained `set/sleep`=1. The PC needs a route to the IoT subnet (a VPN with a default route breaks OTA).

There is no linter config.

## Layout

- [src/main.cpp](src/main.cpp) — hardware and MQTT I/O.
- [lib/pool_logic/](lib/pool_logic/) — pure decision logic (reading validation, VCC averaging, ...). No Arduino headers allowed, so it compiles in the native test environment; put new testable logic here.
- [lib/defs/rtc_data.h](lib/defs/rtc_data.h) — struct kept in RTC user memory across deep sleep (offset 32 blocks; blocks 0-31 belong to eboot/OTA). Trusted only after a deep-sleep wake with a matching magic.
- [lib/defs/def.h](lib/defs/def.h) — MQTT topics, timing constants, VCC calibration, pin assignments, and the hard-coded DS18B20 ROM addresses (as initializer macros; the arrays live in `main.cpp`). Keep it macros-only with no includes: the native tests include it.
- `platformio_override.ini` — personal settings, ignored by git: WiFi, MQTT broker, hostname and OTA password, passed as `-D` build flags, plus the OTA `--auth` upload flag. To set it up, copy [platformio_override.ini.example](platformio_override.ini.example) and fill it in. The `[env] build_flags` in [platformio.ini](platformio.ini) hold empty placeholders so the project still compiles without the file. Never put secrets into tracked files.

## Runtime behavior

The whole program runs again from `setup()` on every wake: `ESP.deepSleep()` resets the chip, and RAM state is not kept between wakes.

1. `setup()`: read the RTC data and the battery rest voltage (before WiFi), start the WiFi connection, init I2C and sensors (BME280 in forced/low-power mode at `BME280_ADDRESS_ALTERNATE`) and start the DS18B20 conversion, so it runs while WiFi connects, wait for WiFi (see WiFi below; with no connection, go to sleep), connect to MQTT with a retained LWT `offline` on `availability`, publish retained `online` there, subscribe to `/pool-thermometer/set/#` (commands only), publish the default states (`state/sleep`=1, `state/light`=0), publish discovery if needed (see below), then read and publish the sensors once (with the battery state `vcc_rest`, `soc` and the retained `sleep_time`).
   A `Ticker` forces deep sleep if `setup()` takes longer than `SETUP_TIMEOUT_MS` (30 s): the BME280 library has a wait without a timeout. It is detached at the end of `setup()`, so it never interrupts an OTA upload or a board kept awake.
2. `loop()`: while `sleep_enabled` (the default), the board waits `SLEEP_AFTER_MS` so the broker can deliver **retained** command messages, then deep-sleeps for the current adaptive tier (see Battery below). Sleep and light control therefore depend on Home Assistant publishing `set/sleep` and `set/light` with the retain flag set.
3. A `set/light`=1 command switches the light on, **forces sleep off** (GPIO output can't be held through deep sleep) and puts the BME280 in normal mode. A `set/sleep`=0 command keeps the board awake and publishing every `PUBLISH_INTERVAL_S`. A `set/sleep`=1 command is refused while the light is on, but it is remembered: when the light goes off, sleep comes back on if it was turned off by the light (or by a later refused `set/sleep`=1), and stays off if the user turned it off. The logic is `pool::apply_command()` in `lib/pool_logic/`; it is idempotent, because the broker redelivers the retained commands on every subscription and in any order. Only payloads exactly `1`/`0` are accepted, anything else (including an empty payload that clears a retained message) is ignored.
4. While awake (sleep off), a lost broker connection is retried by `mqtt_connect()` every `MQTT_RECONNECT_INTERVAL_MS`; it republishes `online` and the *current* `state/*`. Each attempt can block for a few seconds if the broker host is unreachable. After `SLEEP_AFTER_DISCONNECT_MS` without the broker the board still goes to sleep, and the next wake does a fresh connect.
5. `go_sleep()` always shuts down cleanly: optional retained `state/sleep`=1, then MQTT `disconnect()` (sends DISCONNECT and flushes pending data), a short settle delay, the RTC memory write, deep sleep. Because of the clean disconnect the broker fires the LWT only on a real fault (power loss, crash, WiFi drop while awake), and `availability` stays `online` while the board sleeps. Noticing a dead device is therefore the job of `expire_after` on the HA sensors, not of the LWT.
6. Low-battery cutoff (`LIGHT_CUTOFF_MV`): if the light is on, it switches it off and overwrites the retained `set/light`=0; if sleep is off (because of the light or the user), it overwrites the retained `set/sleep`=1 and sleeps. So stale retained commands can't keep waking the board fully on a low battery. The state change is `pool::apply_low_battery()`.

Sensor values are published as plain strings, **not retained**, under `/pool-thermometer/` (`vcc`, `rssi`, `ds18b20/upper-water-temp`, `ds18b20/bottom-water-temp`, `bme280/temp|hum|press`, `vcc_rest`, `soc`; `sleep_time` is retained). `vcc_rest` and `soc` are measured once per wake and republished unchanged with every publish while awake. The bottom probe is published raw: its -0.33 °C calibration is a `val_tpl` in the discovery config, i.e. it lives in HA. A value is skipped if the sensor is disconnected or the reading is invalid (DS18B20 -127 / 85.0 power-on value, NaN, out of range): never publish a placeholder. The BME280 library ignores I2C errors, so `read_bme280()` checks that the sensor answers before every reading.

## Home Assistant discovery

- [lib/ha_discovery/ha_discovery.h](lib/ha_discovery/ha_discovery.h) holds one device-based discovery payload (`homeassistant/device/pool_monitor/config`) as a PROGMEM string literal built from macros, and is streamed by `publish_discovery()`. Topics are written in full: a root `~` is not inherited by components in device-based discovery.
- The `unique_id` values, device `ids` (`pool_monitor`) and `default_entity_id` values must not change: they match the entities HA created earlier from YAML and keep their history. [test/test_discovery](test/test_discovery/test_main.cpp) pins every one of them; update the test together with any intentional change. The spec is [docs/superpowers/specs/2026-12-10-ha-discovery.md](docs/superpowers/specs/2026-12-10-ha-discovery.md).
- Discovery is sent on a cold boot (power-on, reset, flash), when the payload CRC differs from the one stored in RTC memory, and every `DISCOVERY_REFRESH_WAKES` wakes (~50 min at the 60 s tier, ~8 h at 600 s; in case the broker lost its retained messages). They go out before the sensor values, so HA knows the entities first. The CRC is stored only after the publish succeeds, so a failure is retried on the next wake; an aborted stream closes the socket (the broker fires the LWT), so the board reconnects right away to restore `online`.
- `exp_aft` on the measurements is fixed: `AVAILABILITY_TIMEOUT_S` = 3 × (`MAX_SLEEP_TIME_S` + `AWAKE_TIME_S`), so tier changes never require a new discovery payload. It is a literal (stringified into the JSON) checked by `static_assert`s; changing it changes the CRC, which republishes discovery automatically. Every sensor has `exp_aft` (verified in a local HA: they all go `unavailable` without data); only the two switches keep their last state, which is accepted. Bump `FIRMWARE_VERSION` (in `def.h`) on every release: it is shown in HA and changes the CRC, so discovery is republished.

## WiFi

- The access point (BSSID, channel) and the DHCP lease of the last scan are kept in `RtcData`, so a normal wake connects without a scan and without DHCP (`WIFI_FAST_TIMEOUT_MS`). If that fails, the same wake falls back to a scan with DHCP (`WIFI_TIMEOUT_MS`), then sleeps.
- The leased address is reused only until its renewal time (T1), at most `WIFI_CACHE_MAX_S`; then a wake scans and runs DHCP again, so the address is never used without a valid lease. If the board stays awake that long, `loop()` turns DHCP back on. The cache is dropped when WiFi or the broker can't be reached.
- Skipping only the scan isn't enough: right after a fast join the DHCP packets often get lost (measured: joined at 1.5 s, but no address after 4 s).
- A third of the fast joins need a second attempt, 1 s later. Leaving the access point (`WiFi.disconnect()`) before deep sleep doesn't help: 69 % vs 63 % joined at the first attempt (29 vs 32 cycles), not significant.

## Battery

- `vcc` (published while awake) is read under the WiFi load and jumps by ~30 mV; it drives only the low-battery light cutoff (`LIGHT_CUTOFF_MV`), which must see the voltage under load (the light sags it a lot).
- `read_battery_at_rest()` reads VCC at the very start of `setup()`, before WiFi starts, as the OCV estimate: it adds back `BOOT_CURRENT_MA × R(T)`, where R grows in the cold, using the BME280 temperature from the previous wake (stored in `RtcData`). The true OCV hardly depends on temperature; the cold effect is the higher internal resistance. The coefficients in `def.h` are estimates. A check against 286 h of HA history (Dec 2026, 0-11 °C) found no measurable temperature dependence of `vcc_rest`, so they were left as they are; it needs warmer data to say more.
- The estimate is smoothed by an EMA in `RtcData` and gives `soc` (18650 OCV table in `pool_logic.cpp`, taken from the former HA `compensation` sensor) and the adaptive sleep tier: `SLEEP_TIERS_S` / `SLEEP_TIER_MIN_MV` with `SLEEP_TIER_HYST_MV` hysteresis (longer interval at once, shorter only with the margin). A cold boot starts without hysteresis.
- Measured awake time per cycle (debug build, Dec 2026, 69 cycles on 1.3.0): median 4.6 s, mean 5.1 s (6.7 / 7.1 s on 1.2.2), mostly the WiFi connect and the `SLEEP_AFTER_MS` wait for retained commands.

## Hardware notes

- Pins: SDA=GPIO0, SCL=GPIO2, OneWire=GPIO1 (TX), light=GPIO3 (RX). Because GPIO2 is used for I2C, the onboard status LED isn't available.
- Supply voltage is read with `ADC_MODE(ADC_VCC)` and corrected by `VCC_CORR_COEFFICIENT` and `VCC_CORR_OFFSET_MV` in `def.h`. Recalibrate these if the hardware changes.
- Replacing a DS18B20 probe means updating its ROM address in `def.h`.
