# Pool Thermometer: notes for agents

## Device
ESP-01 (ESP8266, 1 MB, `eagle.flash.1m256.ld`, DOUT), two DS18B20 water probes, BME280 at `0x76`, a
light output. Class B of the rules in HA-Device-Kit (`docs/RULES.md`): battery, deep sleep, MQTT, Home Assistant
discovery. Firmware 2.0.0 on `HA-Device-Kit` v1.0.0.

Pins: SDA GPIO0, SCL GPIO2, OneWire GPIO1 (TX), light GPIO3 (RX). So no `Serial` and no LED.

## Layout
`lib/` holds all decisions (header-only or plain C++, no Arduino, host-tested):
`wake_cycle/wake_cycle.h` (one wake from `setup()` to deep sleep), `boot_guard.h` (crash loops),
`hal.h` (what it needs from the board), `testing/fake_hal.h` (simulated board and `World`);
`pool_logic/` (battery, tiers, commands, backoff), `pool_state/` (JSON document), `ha_discovery/`,
`defs/` (constants, RTC layout, kept entity ids). `src/esp_hal.h` is the real board, `src/main.cpp`
glue.

## Commands
    pio test -e native
    pio run -e esp01_1m_USB                              # with the local settings
    HAKIT_UPDATE_GOLDEN=1 pio test -e native -f test_discovery
    docker run --rm -v "${PWD}:/work" -w /work hakit-contract:1.0.0 python -m hakit_contract.lint contract
    docker run --rm -v "${PWD}:/work" -w /work hakit-contract:1.0.0 pytest contract -q
    python ../HA-Device-Kit/tools/check_secrets.py .
If `pio` is not on PATH: `~/.platformio/penv/Scripts/pio.exe`. The tests need gcc. The contract image
is built with `docker build -t hakit-contract:1.0.0 ../HA-Device-Kit/contract`.

To try an unpublished kit, put `[kit] lib = symlink://../HA-Device-Kit` at the end of the git-ignored
override file, and remove it afterwards.

## Forbidden
- Never open, print or quote `platformio_override.ini`, `.rollback/` or `.vscode/`. Never use
  `pio run -v`, `-t envdump` or espota debug output: they print credentials.
- No personal values (room, address, network name, probe calibration) in tracked files.
- `HA-Device-Kit` is not patched from here.

## The wake cycle
1. Light pin low, boot guard, 30 s watchdog, battery voltage at rest (before WiFi).
2. WiFi with the cached access point and lease; meanwhile sensors start (5 s watchdog) and the
   discovery CRC is computed. 4.5 s without success: scan and DHCP, 8 s more.
3. Broker: connect, subscribe to `pool-thermometer/+/set`, publish a nonce on `sync/set`. The broker
   delivers the retained commands before the echo of the nonce.
4. Discovery if the CRC changed, after a cold boot, or once a day. Then 1 s pause, on that wake only.
5. One state document. Only now the socket is read, one packet per `loop()`. Sleep when the echo is
   back, or after 2 s; while unread data is waiting, after 5 s.

**The awake time of an ordinary wake must not grow.** It sends exactly two messages
(`test_normal_wake_publishes_exactly_two_messages`, `test_awake_budget`).

## Invariants
- Every path ends in `deepSleep()` with 60..600 s; `deepSleep(0)` would be forever. The only
  unbounded state is "held awake by a command", ended by the low-battery cutoff or 120 s without the
  broker.
- State keys and their order, `unique_id`s and entity ids are frozen; `contract/` pins them.
  `migration_ids.h` stays for good.
- `onWatchdog()` runs in the SDK timer context: no waiting, no network. A watchdog can fire inside
  any `Hal` call, so check `asleep_` after it.
- After a failed publish the socket is stopped: half a packet may be on the wire.
- `Hal::restartReason()` is read on every boot, also in safe mode: reading removes the crash mark.
  `HAKIT_CRASH_MARK_CALLBACK()` must stay in `src/main.cpp`.
- ArduinoOTA reports a receive error every second and goes on waiting, so only `OTA_END_ERROR` ends
  an upload. Its watchdog is `OTA_TIMEOUT_MS`.
- `BME280::setSampling()` crashes if `begin()` was never called.
- RTC blocks: 0-31 eboot, 32-63 `RtcData`, 64-69 boot guard, 126-127 crash mark. Change
  `RTC_BLOB_VERSION` with the struct. No flash is written, except by OTA.
- An image must stay below 380 928 bytes: two have to fit below 765 952.
- `exp_aft` = 3 x the longest sleep + 60 s = 1860.

## Decisions that the code doesn't explain
- Tiers 60/120/300/600 s at 3850/3750/3690 mV with 30 mV hysteresis; `LIGHT_CUTOFF_MV` 3500;
  no critical-battery path; sleep (light off) after 120 s without the broker.
- The bottom probe offset is applied in the firmware; expiry 1860 s; sleep
  on the echo instead of a fixed 2 s; the OTA windows (after a start or update, and when the broker
  refuses for long); the crash guard; one 60 s sleep after a new discovery.
- `mdl` is the board and its sensors, `hw` the hardware revision, as in the other devices. The signal
  strength is only sent inside the state document.
- The light is a `switch` and the device name stays "Pool Monitor": the entity ids are kept.
- The sleep grows from the second failed wake in a row: 3-4 % of the wakes are lost normally.
- The sleep is 60 s once after a new discovery: Home Assistant may miss the first document.
- Control states are sent only when they changed; while held awake every command is answered.
- A third of the fast joins needs a second attempt, 1 s later. Fast joins reuse the address as well,
  because DHCP packets right after a fast join often get lost. The address is used until the renewal
  time of its lease, at most 4 h.
- The boot current is added back to the rest voltage with the air temperature of the previous wake.
  286 h of history showed no temperature dependence; the coefficients are estimates.

## Flash and rollback
The computer's OTA port is 41000. The device answers OTA only while awake.

**Battery first:** `sensor.pool_monitor_battery_voltage_rest` must be at least 3750 mV, otherwise
charge. After the upload the boot loader copies the new image over the old one: a power loss then
needs a serial adapter. Do not interrupt the power until the first document of the new firmware has
arrived. The same applies to a rollback.

**Hold it awake:** publish retained `OFF` to `pool-thermometer/sleep_mode/set` (1.3.0: `0` to
`pool-thermometer/set/sleep`), wait up to one sleep interval (10 minutes) for
`pool-thermometer/sleep_mode/state` = `OFF`, then documents every 10 s. After the work publish `ON`.

    pio run -e esp01_1m_OTA -t upload --upload-port <DEVICE_IP>

"The device came back": within 60 s a document with `"restart_reason":"software"` arrives.

**It doesn't obey:** start the loop first, then power-cycle the device. It listens from ~5 s to 60 s
after the start (rest voltage of at least 3500 mV); a started upload may take longer.

    do { python ../HA-Device-Kit/tools/flash_image.py -e esp01_1m_OTA --ip <DEVICE_IP> --sha256 <HEX> <image> } until ($LASTEXITCODE -eq 0)

One attempt waits 10 s for an answer. Without a power cycle the window opens by itself after three
crashed boots, or at the 8th wake in a row without the broker: leave the loop running.

**Rollback to 1.3.0**, held awake or in a window:
1. Retained `0` to `pool-thermometer/set/sleep`, so that 1.3.0 stays awake.
2. The loop above with `.rollback/firmware-1.3.0.bin` and its SHA-256.
3. Have this ready and send it **at once when the tool reports success**: an empty retained message
   to `homeassistant/device/pool_thermometer/config`. Not earlier: a power cycle makes 2.0.0 publish
   it again, and 1.3.0 then gets entities with the suffix `_2`. Not later: 1.3.0 announces itself a
   few seconds after the restart.
4. Check that the `pool_thermometer` device is gone and no `_2` entity exists. If one does, send
   empty retained messages to that topic and to `homeassistant/device/pool_monitor/config`, then
   power-cycle: 1.3.0 announces itself again.

`--dry-run` checks the image and the settings without contacting the device. A build after a change of build flags can stop with "opening output file
...common.ld": run it again. `pio run -t nobuild -t upload` doesn't work with this platform.

A serial adapter is needed if the firmware can't join WiFi, crashes before `setup()`, or lost power
while an update was copied.

## Measuring
Set `PLATFORMIO_BUILD_FLAGS=-DDEBUG_AWAKE_TIME` in the environment, build, unset it and rebuild
afterwards. Not retained, under `pool-thermometer/debug/`: `awake_ms` and `sentinel_ms` of the
previous wake (65535: no echo), `wifi_fast`, `lease_left_s`, `wifi_joined_ms`, `wifi_ready_ms`,
`fail_streak`, `wifi_fails` = `count:reason` of the failed fast joins / of the failed wakes (reasons
in `rtc_data.h`). The release build has `awake_ms` in every state document.

1.3.0, 69 wakes, December 2026: median 4.6 s, mean 5.1 s. 2.0.0: not measured yet.

## Release
`check_version.py --tag v2.0.0 --define HAKIT_FW_VERSION --file lib/defs/def.h`, green CI, annotated
tag, no binaries attached.
