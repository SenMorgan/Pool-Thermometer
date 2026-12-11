# Task: MQTT discovery and sleep-aware availability for the Pool Monitor firmware

> Written by the Home Assistant agent on 2026-12-10 and kept verbatim. The implementation plan is
> `docs/superpowers/plans/2026-12-09-audit-fixes.md`. Where the plan deviates from this text, it says why.

You are editing the firmware of my DIY "Pool Monitor" (pool thermometer): an Espressif board on a Li-ion
battery that wakes from deep sleep, reads two DS18B20 probes (upper and bottom water), a BME280 (air
temperature, humidity, pressure) and the battery voltage, publishes everything over MQTT to Mosquitto on
Home Assistant and goes back to deep sleep. It also has a "light" output and a "sleep mode" switch that
Home Assistant controls through retained command topics.

Today every entity is declared by hand in Home Assistant YAML. I want the firmware to announce itself via
**MQTT discovery**, and I want Home Assistant to notice when the device stops reporting: its values must
become `unavailable` after about **5 × the sleep interval** without a wake-up.
Home Assistant 2026.12 (device-based discovery and `default_entity_id` are supported). Discovery prefix:
`homeassistant`.

Read the existing code first and keep its structure and style. Do not change Wi-Fi/MQTT credentials,
broker address, client ID, sensor reading logic or any unrelated behaviour. Ask me before changing the
sleep interval itself.

## Current MQTT behaviour (observed on the broker on 2026-12-10, keep topics as they are)

All topics start with a leading slash. Keep that, do not rename topics.

| Topic | Direction | Example payload | Retained on broker | Notes |
|---|---|---|---|---|
| `/pool-thermometer/vcc` | device → HA | `3690` | no | battery, mV |
| `/pool-thermometer/ds18b20/upper-water-temp` | device → HA | `3.81` | no | °C |
| `/pool-thermometer/ds18b20/bottom-water-temp` | device → HA | `3.69` | no | °C, raw (HA subtracts 0.33; keep publishing raw) |
| `/pool-thermometer/bme280/temp` | device → HA | `4.01` | no | °C |
| `/pool-thermometer/bme280/hum` | device → HA | `100.00` | no | % |
| `/pool-thermometer/bme280/press` | device → HA | `988.42` | no | hPa |
| `/pool-thermometer/state/light` | device → HA | `0` / `1` | yes | |
| `/pool-thermometer/state/sleep` | device → HA | `0` / `1` | yes | |
| `/pool-thermometer/set/light` | HA → device | `0` / `1` | yes (HA publishes with retain) | read on every wake |
| `/pool-thermometer/set/sleep` | HA → device | `0` / `1` | yes (HA publishes with retain) | read on every wake |
| `/pool-thermometer/availability` | LWT | `/pool-thermometer/offline` | no | **bug**, see below |

Timing seen in Home Assistant: with sleep mode on, a wake-up about every 60-64 s. With sleep mode off the
device stays awake and publishes every 10 s.

**Bug to fix:** the device goes to deep sleep without disconnecting from the broker, so about 23 s after
every wake (keep-alive timeout) the broker fires the Last Will. Its payload is the string
`/pool-thermometer/offline` (looks like topic and payload were mixed up), it is not retained, and the
device never publishes `online`.

## What to implement

### 1. One sleep-interval constant
- Make sure there is a single constant for the deep sleep interval (e.g. `SLEEP_TIME_S`) and the awake
  publish interval (10 s). Tell me the actual current values.
- Define `AVAILABILITY_TIMEOUT_S = 5 * SLEEP_TIME_S` (rounded up to whole seconds, add the typical awake
  time if it is significant). Use it as `exp_aft` in discovery (section 4).
- Publish the sleep interval as a diagnostic sensor (retained, see the table), so I can see in HA what the
  firmware runs with.

### 2. Discovery message
- Use **device-based discovery**: one retained JSON message on `homeassistant/device/pool_monitor/config`
  with `dev`, `o` and `cmps` (one entry per entity). Abbreviated keys and a `~` base topic
  (`"~": "/pool-thermometer"`, `"stat_t": "~/vcc"`) are fine. Write `default_entity_id` in full, since I am not
  sure it has an abbreviation.
- The payload is a few KB: make sure the MQTT client buffer is large enough (e.g. PubSubClient
  `setBufferSize(...)`) or stream it. Check the publish return value and log a failure to Serial.
- **Battery:** do not send discovery on every wake. It is retained, so the broker gives it to HA after any
  HA restart. Send it on a cold boot (power-on / reset / flash, not a deep-sleep wake) and whenever its
  content changes (e.g. keep a hash or the firmware version in RTC memory and resend when it differs).
  No need to subscribe to `homeassistant/status`.
- Never publish an empty or partial discovery payload: an empty retained config deletes the device in HA.

### 3. Device block (`dev`)
- `ids`: `["pool_monitor"]` (must stay exactly this: HA already has this device)
- `name`: `Pool Monitor`
- `mf`: `SenMorgan (DIY)`, `mdl`: `Pool Monitor (2× DS18B20 + BME280)`
- `sw`: the firmware version. Add a `FIRMWARE_VERSION` define if there is none, use it here and in `o`.
- `sa` (suggested area): `Backyard`
- `cu` only if the firmware has a web UI. No `connections`/MAC.
- `o` (origin): `{"name": "pool-thermometer", "sw": FIRMWARE_VERSION}`

### 4. Entities: these exact `unique_id` values are mandatory
Home Assistant already has these entities, with history, dashboards, a voice assistant export and
automations, under these unique IDs. Reusing them exactly keeps the entity IDs and history after I
remove the YAML. They look generic, but do not "improve" them.

`name` is relative to the device (HA shows "Pool Monitor Upper Water Temperature").
`T` = `AVAILABILITY_TIMEOUT_S`.

| Component | unique_id | default_entity_id | name | State topic | Device class | Unit | State class | Precision | Extra |
|---|---|---|---|---|---|---|---|---|---|
| sensor | `upper_water_temperature` | `sensor.pool_monitor_upper_water_temperature` | Upper Water Temperature | `~/ds18b20/upper-water-temp` | `temperature` | `°C` | `measurement` | 1 | `exp_aft: T` |
| sensor | `bottom_water_temperature` | `sensor.pool_monitor_bottom_water_temperature` | Bottom Water Temperature | `~/ds18b20/bottom-water-temp` | `temperature` | `°C` | `measurement` | 1 | `exp_aft: T`, `val_tpl` (see notes) |
| sensor | `air_temperature` | `sensor.pool_monitor_air_temperature` | Air Temperature | `~/bme280/temp` | `temperature` | `°C` | `measurement` | 1 | `exp_aft: T` |
| sensor | `air_humidity` | `sensor.pool_monitor_air_humidity` | Air Humidity | `~/bme280/hum` | `humidity` | `%` | `measurement` | 0 | `exp_aft: T` |
| sensor | `air_pressure` | `sensor.pool_monitor_air_pressure` | Air Pressure | `~/bme280/press` | `atmospheric_pressure` | `hPa` | `measurement` | 0 | `exp_aft: T` |
| sensor | `battery_voltage` | `sensor.pool_monitor_battery_voltage` | Battery Voltage | `~/vcc` | `voltage` | `mV` | `measurement` | 0 | `exp_aft: T`, `ent_cat: diagnostic` |
| sensor | `pool_monitor_rssi` | `sensor.pool_monitor_wi_fi_signal` | Wi-Fi Signal | `~/rssi` (new) | `signal_strength` | `dBm` | `measurement` | 0 | `exp_aft: T`, `ent_cat: diagnostic` |
| sensor | `pool_monitor_sleep_time` | `sensor.pool_monitor_sleep_interval` | Sleep Interval | `~/sleep_time` (new, retained) | `duration` | `s` | none | 0 | `ent_cat: diagnostic` |
| switch | `light` | `switch.pool_monitor_light` | Light | `~/state/light` | | | | | `cmd_t: ~/set/light`, `pl_on: "1"`, `pl_off: "0"`, `ret: true`, `opt: false` |
| switch | `sleep_mode` | `switch.pool_monitor_sleep_mode` | Sleep Mode | `~/state/sleep` | | | | | `cmd_t: ~/set/sleep`, `pl_on: "1"`, `pl_off: "0"`, `ret: true`, `opt: false`, `ent_cat: config`, icon `mdi:sleep` |

Notes:
- **Bottom probe calibration stays in Home Assistant, not in the firmware.** Keep publishing the raw
  value. Put the existing HA template into the discovery entry as is:
  `"val_tpl": "{{ (value | float(0) - 0.33) | round(2, default=none) }}"`. This is the only value template.
- `rssi`: new topic `/pool-thermometer/rssi`, `WiFi.RSSI()` as an integer, published every wake.
- `sleep_time`: new topic `/pool-thermometer/sleep_time`, `SLEEP_TIME_S` as an integer, retained.
- Measurements stay **non-retained**: HA restores the last value itself after a restart, and a retained
  stale value would hide a dead device for another `exp_aft` period.
- `ret: true` on the switches makes HA publish commands retained, so the device picks them up on the next
  wake. Keep reading `set/*` on every wake and confirm via retained `state/*` as now.

### 5. Availability for a sleeping device
The goal: a sleeping device must look *available* between wake-ups, and its data must become
*unavailable* after `5 × SLEEP_TIME_S` without a wake-up.
- The main mechanism is `exp_aft` on every measurement (section 4). HA marks each sensor `unavailable`
  once no message arrived for `T` seconds. This also covers a dead battery, where no LWT can ever fire.
- Device-level availability: `avty_t: ~/availability`, `pl_avail: online`, `pl_not_avail: offline` for the
  whole device. Fix the LWT: topic `/pool-thermometer/availability`, payload `offline`, **retained**,
  QoS 1 if the library supports it. On every wake, right after connecting, publish `online` (retained).
- **Clean shutdown before deep sleep:** after the last publish, let the client flush (run `loop()` a few
  times, or wait for the QoS 1 ack if you use it), call `disconnect()` so the broker does not fire the
  LWT, give the TCP stack a moment, then go to deep sleep. The LWT must only appear on a real fault
  (crash, Wi-Fi drop while awake), never on a normal sleep.
- The firmware must still publish `online` on every wake: I will add an HA automation that publishes
  `offline` (retained) to the availability topic once the sensors expire, so the switches also go
  unavailable, and the next wake must bring the device back by itself.
- Keep the awake time short (battery). Measure and tell me the typical awake time per cycle before and
  after the change.

### 6. Data quality
- Never publish a placeholder (0, -127 from DS18B20, 85.0 power-on value of DS18B20, NaN) when a reading
  failed: skip that topic for this wake. A fake value would reset `exp_aft` and hide a broken probe, so a
  skipped topic is what lets HA show that one sensor as unavailable.
- Payloads stay plain numbers with a dot as the decimal separator. Apart from the bottom probe offset
  above, no value templates are needed.

## What I expect back
1. The code changes as a diff (or full changed files), short comments in English.
2. The current `SLEEP_TIME_S`, awake interval and resulting `AVAILABILITY_TIMEOUT_S` values.
3. The exact discovery JSON (pretty-printed) and its size in bytes.
4. Any library or `platformio.ini` changes (buffer size, ArduinoJson, ...).
5. A short test plan:
   - `mosquitto_sub -h <broker> -u <user> -P <pass> -t 'homeassistant/device/pool_monitor/config' -t '/pool-thermometer/#' -v`
     over several cycles: `online` retained on each wake, **no** `offline` after a normal sleep,
     discovery only on cold boot / change;
   - pull the power while awake → retained `offline` appears (LWT);
   - unplug a DS18B20 → its topic is skipped, no -127/85;
   - sleep mode off → 10 s publishing, on → back to deep sleep after the next wake.

I will handle the Home Assistant side myself: removing the old YAML entities (`packages/pool_monitor.yaml`
MQTT block and the two switches in `mqtt/mqtt-switches.yaml`), the `offline` automation and checking that entity IDs and history are kept.
