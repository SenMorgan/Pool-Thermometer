# Pool-Thermometer Audit Fixes and HA Discovery Implementation Plan

> **Status (2026-12-22): implemented**, including both follow-ups (adaptive sleep, battery SoC), in firmware 1.1.0 - 1.2.2. The checkboxes below were not ticked during the work. Some values changed later: the code and `CLAUDE.md` are authoritative.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Fix the code-audit findings and add Home Assistant MQTT device discovery with sleep-aware availability. When the device sleeps it shows as available. When it stops waking up, its values go `unavailable` after 5 sleep cycles.

**Architecture:** Pure decision logic moves into a new Arduino-free library `lib/pool_logic/`, which is unit-tested on the host (PlatformIO `native` + Unity). The discovery JSON is a compile-time constant in flash (`lib/ha_discovery/ha_discovery.h`), built the same way as in the sibling project Air-Quality-Station. It is streamed to the broker, and a host test validates it with ArduinoJson. `src/main.cpp` keeps all hardware and MQTT I/O. Behavior that needs the broker or the board is verified by building the firmware and checking on hardware.

**Tech Stack:** PlatformIO, ESP8266 Arduino core (esp01_1m), PubSubClient 2.8, DallasTemperature 3.9, Adafruit BME280 2.2, Unity, and ArduinoJson 7 (native tests only).

**Spec:** `docs/superpowers/specs/2026-12-10-ha-discovery.md` (HA agent task, verbatim) plus the "Audit findings" section below.

## Audit findings

| # | Finding | Task |
|---|---------|------|
| 1 | LWT payload is `/pool-thermometer/offline`, not retained, `online` never published, and the LWT fires after every sleep | 3 |
| 2 | DS18B20 85.0 °C power-on value is published | 1 |
| 3 | `set/light=1` turns sleep off and nothing turns it back on, so the battery drains | 2 |
| 4 | Subscription to `/pool-thermometer/#` echoes the device's own publications back to it | 3 |
| 5 | No disconnect or flush before deep sleep | 3 |
| 6 | Light state on the broker is stale after a disconnect-triggered sleep | 4 (mitigated by reconnect) |
| 7 | No MQTT reconnect while awake | 4 |
| 8 | `SLEEP_STEP_MS * 1000` overflows `int` | 1 |
| 9 | Forced-mode BME280 read relies on a side effect of `setSampling` | 5 |
| 10 | VCC samples are truncated before averaging | 1 |
| 13 | `def.h` defines variables, depends on include order, has a reserved guard name and a stray `c` | 5 |
| 14 | Unused availability macros | 3 |

**Dropped or out of scope:**
- #15 (retain sensor values): **dropped**. The spec requires measurements to stay non-retained.
- #11 (low-battery hysteresis): measure on hardware first.
- #12 (faster WiFi): optimization only.
- #16: done in `10e9af5`.
- #17: TLS on the LAN is not needed.

## Deviations from the spec (decided, tell the user)

- **No `~` in components.** In device-based discovery a root-level `~` is not inherited by the components (see the comment in Air-Quality-Station `lib/ha_discovery/ha_discovery.h`), so every topic is written in full.
- **No Serial logging.** GPIO1 and GPIO3 (TX/RX) are used for OneWire and the light, so Serial can't be used. A failed discovery publish is handled by not storing its CRC in RTC memory, which makes the next wake retry it.
- **`AVAILABILITY_TIMEOUT_S` includes the awake time:** `5 * (SLEEP_TIME_S + AWAKE_TIME_S)`, because the real cycle is the sleep time plus the time awake.

## Global Constraints

- Topics: keep all existing topic strings including the leading slash. New topics are only `/pool-thermometer/rssi` and `/pool-thermometer/sleep_time`.
- Do not change credentials, broker, client ID (`HOSTNAME`), or sensor reading logic.
- **Sleep interval: `SLEEP_TIME_S 30` while the new firmware is being tested (user decision, 2026-12-10).** This replaces the user's uncommitted `SLEEP_STEP_MS 120000` in the working copy. Adaptive intervals are a follow-up, see the end of this plan. Don't change the interval without the user's approval.
- `FIRMWARE_VERSION "1.1.0"` in `def.h`.
- Discovery topic `homeassistant/device/pool_monitor/config`, device `ids` exactly `["pool_monitor"]`, and `unique_id` values exactly as in the spec table.
- Measurements (`vcc`, `ds18b20/*`, `bme280/*`, `rssi`) are published non-retained. `state/*`, `availability` and `sleep_time` are published retained.
- Never publish a placeholder value (0 mV, -127, 85.0, NaN, invalid RSSI). Skip the topic instead.
- `lib/pool_logic/` and `lib/defs/def.h` must not include Arduino or board headers, so they compile on the host.
- Use `pio run -e esp01_1m_USB` for firmware and `pio test -e native` for tests. Never run bare `pio test`.
- Payloads stay `"1"` / `"0"`.
- Commit style: `feat: ...`, `fix: ...`, `refactor: ...`, `docs: ...`. End each commit with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`. Never commit `platformio_override.ini` or `.vscode/extensions.json`.
- Update `CLAUDE.md` in the same commit as any behavior change it describes.

## Retained-message model

The board sleeps most of the time, so its state lives in retained topics, and every wake (and every reconnect in Task 4) rebuilds the state from them:
- `set/light`, `set/sleep`: retained commands from HA. The board writes them only at the low-battery cutoff. The latest retained value is the user's current intent, so after the light goes off the board must end up in the state the retained `set/sleep` asks for.
- `state/light`, `state/sleep`: retained by the board and republished on every connect.
- `availability`: retained `online` on every connect, retained `offline` as the LWT, and retained `offline` from an HA automation once the sensors expire. The next wake must put `online` back.
- Discovery and `sleep_time`: retained, published only when needed (Task 6).
- An empty retained payload (a cleared message) must be ignored.
- The broker redelivers every retained `set/*` on each new subscription, so `apply_command` must be idempotent.

## Review Focus

1. **Retained commands on wake can arrive in any order.** The final state must not depend on the order. Pinned by `test_retained_order_*` in Task 2.
2. **The hand-written discovery JSON may be malformed,** or a `unique_id` or `default_entity_id` may be mistyped. HA would then silently drop the device or create duplicate entities. Pinned by `test_discovery_*` in Task 6.
3. **The discovery stream may fail midway,** or RTC memory may hold garbage after power-on. There must never be a partial retained config, and discovery must be retried next wake. Pinned by `test_discovery_needed_*` in Task 6, plus a manual check.
4. **HA may send payloads like `ON` or `true`, or an empty retained payload.** They must be ignored. Pinned by `test_parse_on_off_rejects_*` in Task 2.
5. **Broker unreachable while awake with the light on.** Reconnect must not block more than one attempt every 5 s, and the board must still sleep after `SLEEP_AFTER_DISCONNECT_MS`. Manual check in Task 4.

## Prerequisite

Host gcc (WinLibs) is installed in `C:\Users\Morgan\AppData\Local\Microsoft\WinGet\Packages\BrechtSanders.WinLibs.POSIX.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\mingw64\bin`. If `gcc --version` fails in the shell (a session started before the install), prepend that directory to `PATH` for the `pio test` command. WSL (Ubuntu) and Docker are also available as fallbacks if the Windows toolchain gives trouble.

---

### Task 0: Baseline awake-time measurement

The spec asks for the awake time before and after the changes. Serial is not available, so the board measures itself: it stores `millis()` in RTC memory just before deep sleep and publishes it on the next wake. This only happens in a debug build.

**Files:**
- Create: `lib/defs/rtc_data.h`
- Modify: `src/main.cpp` (`go_sleep`, `setup`)

**Interfaces:**
- Produces in `rtc_data.h`:

```cpp
#define RTC_DATA_MAGIC  0x504F4F4CUL  // "POOL"
#define RTC_DATA_OFFSET 32            // in 4-byte blocks; blocks 0-31 are used by eboot for OTA
struct RtcData {
    uint32_t magic;
    uint32_t awake_ms;       // millis() just before the previous deep sleep
    uint32_t discovery_crc;  // CRC32 of the last successfully published discovery payload (Task 6)
};
```

- Debug topic `/pool-thermometer/debug/awake_ms` (non-retained), compiled only with `-DDEBUG_AWAKE_TIME`.

- [ ] **Step 1: Store and publish the awake time in `src/main.cpp`**

`go_sleep`: read `RtcData` with `ESP.rtcUserMemoryRead(RTC_DATA_OFFSET, ...)`, set `magic = RTC_DATA_MAGIC` and `awake_ms = millis()`, write it back, then deep-sleep. In `setup()`, after a successful MQTT connect, inside `#ifdef DEBUG_AWAKE_TIME`: if the reset reason is `REASON_DEEP_SLEEP_AWAKE` and `magic` matches, publish `awake_ms`. `millis()` does not include the ROM boot of about 0.1–0.3 s, so the report must say so.

- [ ] **Step 2: Build normally and in the debug build**

Run: `pio run -e esp01_1m_USB`, then `PLATFORMIO_BUILD_FLAGS=-DDEBUG_AWAKE_TIME pio run -e esp01_1m_USB`
Expected: both `SUCCESS`.

- [ ] **Step 3: Measure on hardware (user)**

Flash the debug build. With sleep on, record `debug/awake_ms` over 10 wakes (MQTT Explorer or `mosquitto_sub -v -t '/pool-thermometer/debug/#'`). Write down the median as "before". Then flash the normal build.

- [ ] **Step 4: Commit**

```bash
git add lib/defs/rtc_data.h src/main.cpp
git commit -m "feat: Add debug awake time measurement via RTC memory"
```

---

### Task 1: Native test setup and pure helpers (#2, #8, #10, spec §6)

**Files:**
- Modify: `platformio.ini` (add `default_envs = esp01_1m_USB` under `[platformio]`, and add `[env:native]`)
- Create: `lib/pool_logic/pool_logic.h`, `lib/pool_logic/pool_logic.cpp`, `test/test_pool_logic/test_main.cpp`
- Modify: `src/main.cpp` (`go_sleep`, `read_filter_vcc`, `read_send_sensors_data`)
- Modify: `CLAUDE.md` (Commands: tests)

**Interfaces:**
- Produces, all in `namespace pool`:
  - `bool ds18b20_reading_valid(float temp_c);` returns false for `-127.0f`, exactly `85.0f`, NaN, and anything outside `[-55, 125]`.
  - `bool in_range(float v, float lo, float hi);` returns false for NaN. Used for the existing BME280 range checks.
  - `int vcc_average_mv(const uint16_t *raw_mv, uint8_t count, float coef, float offset_mv);` returns `lround(mean * coef + offset_mv)`, and `0` when `count == 0`.
  - `uint64_t sleep_duration_us(uint32_t seconds);` returns `(uint64_t)seconds * 1000000`.

`[env:native]`:

```ini
[env:native]
platform = native
test_framework = unity
lib_deps = bblanchon/ArduinoJson@^7
```

- [ ] **Step 1: Write the failing tests**

```cpp
TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(-127.0f));     // test_ds18b20_rejects_disconnected
TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(85.0f));       // test_ds18b20_rejects_power_on_value
TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(NAN));         // test_ds18b20_rejects_nan
TEST_ASSERT_TRUE (pool::ds18b20_reading_valid(84.9375f));    // test_ds18b20_accepts_near_85
TEST_ASSERT_TRUE (pool::ds18b20_reading_valid(3.81f));       // test_ds18b20_accepts_normal
TEST_ASSERT_TRUE (pool::ds18b20_reading_valid(-55.0f) && pool::ds18b20_reading_valid(125.0f));
TEST_ASSERT_FALSE(pool::ds18b20_reading_valid(125.5f) || pool::ds18b20_reading_valid(-60.0f));
TEST_ASSERT_FALSE(pool::in_range(NAN, 0.0f, 100.0f));        // test_in_range_rejects_nan
TEST_ASSERT_TRUE (pool::in_range(100.0f, 0.0f, 100.0f));     // test_in_range_inclusive
const uint16_t a[] = {3300, 3300}, b[] = {3000, 3001};
TEST_ASSERT_EQUAL_INT(3194, pool::vcc_average_mv(a, 2, 0.958f, 32.4f));  // test_vcc_rounds_not_truncates
TEST_ASSERT_EQUAL_INT(2907, pool::vcc_average_mv(b, 2, 0.958f, 32.4f));  // test_vcc_averages_before_correction
TEST_ASSERT_EQUAL_INT(0,    pool::vcc_average_mv(a, 0, 0.958f, 32.4f));  // test_vcc_empty_is_zero
TEST_ASSERT_EQUAL_UINT64(120000000ULL,  pool::sleep_duration_us(120));   // test_sleep_us
TEST_ASSERT_EQUAL_UINT64(4000000000ULL, pool::sleep_duration_us(4000));  // test_sleep_us_no_overflow
```

- [ ] **Step 2: Run the tests and confirm they fail**

Run: `pio test -e native`
Expected: compile error, `pool_logic.h` not found.

- [ ] **Step 3: Implement the functions** using only `<stdint.h>` and `<math.h>`, with `#pragma once`.

- [ ] **Step 4: Run the tests and confirm they pass**

Run: `pio test -e native`
Expected: all tests PASS.

- [ ] **Step 5: Wire the helpers into `src/main.cpp`**

- `go_sleep`: `ESP.deepSleep(pool::sleep_duration_us(SLEEP_STEP_MS / 1000))`. Task 6 renames the constant.
- `read_filter_vcc`: collect 20 raw `ESP.getVcc()` values into an array, then call `vcc_average_mv`.
- DS18B20 checks: use `ds18b20_reading_valid`.
- BME280 checks: use `in_range` with the existing limits.

- [ ] **Step 6: Build the firmware**

Run: `pio run -e esp01_1m_USB`
Expected: `SUCCESS`.

- [ ] **Step 7: Update `CLAUDE.md` (tests command) and commit**

```bash
git add platformio.ini lib/pool_logic test/test_pool_logic src/main.cpp CLAUDE.md
git commit -m "feat: Add host-tested pool_logic, skip invalid sensor readings"
```

---

### Task 2: Command state machine (#3)

**Files:**
- Modify: `lib/pool_logic/pool_logic.{h,cpp}`, `test/test_pool_logic/test_main.cpp`, `src/main.cpp` (`callback`, globals, `low_battery_control`, `loop`), `CLAUDE.md` (Runtime behavior 3)

**Interfaces:**
- Produces, in `namespace pool`:

```cpp
enum class Command : uint8_t { LightOn, LightOff, SleepOn, SleepOff };
struct ControlState { bool light_on = false; bool sleep_enabled = true; bool sleep_disabled_by_light = false; };
struct ControlActions {
    bool light_changed = false;        // write LIGHT_PIN, publish state/light from state.light_on
    bool publish_sleep_state = false;  // publish state/sleep from state.sleep_enabled
    bool bme_normal_mode = false;      // call set_bme280_normal_mode()
    bool go_sleep = false;             // call go_sleep(true)
};
ControlActions apply_command(ControlState &s, Command c);
bool parse_on_off(const uint8_t *payload, unsigned int len, bool &on);  // true only for exactly "1" or "0"
```

Transition table. Any row not listed is a no-op: state unchanged and all actions false.

| Command | Precondition | State change | Actions |
|---|---|---|---|
| LightOn | `!light_on` | `light_on=1`; if `sleep_enabled`: `sleep_enabled=0`, `sleep_disabled_by_light=1` | light_changed, publish_sleep_state, bme_normal_mode |
| LightOff | `light_on` | `light_on=0`; if `sleep_disabled_by_light`: `sleep_enabled=1`, `sleep_disabled_by_light=0` | light_changed; publish_sleep_state if sleep was re-enabled |
| SleepOn | `!sleep_enabled && light_on` | `sleep_disabled_by_light=1` (refused for now; sleep resumes when the light goes off) | publish_sleep_state |
| SleepOn | `!sleep_enabled && !light_on` | `sleep_enabled=1` | go_sleep |
| SleepOff | `sleep_enabled` | `sleep_enabled=0` | publish_sleep_state, bme_normal_mode |
| SleepOff | `!sleep_enabled && sleep_disabled_by_light` | `sleep_disabled_by_light=0` | none |

- [ ] **Step 1: Write the failing tests** (each starts from `pool::ControlState s;`)

```cpp
// test_light_on_disables_sleep
auto a = pool::apply_command(s, pool::Command::LightOn);
TEST_ASSERT_TRUE(s.light_on); TEST_ASSERT_FALSE(s.sleep_enabled); TEST_ASSERT_TRUE(s.sleep_disabled_by_light);
TEST_ASSERT_TRUE(a.light_changed && a.publish_sleep_state && a.bme_normal_mode); TEST_ASSERT_FALSE(a.go_sleep);
// test_light_off_restores_sleep_disabled_by_light
pool::apply_command(s, pool::Command::LightOn); a = pool::apply_command(s, pool::Command::LightOff);
TEST_ASSERT_TRUE(s.sleep_enabled); TEST_ASSERT_TRUE(a.light_changed && a.publish_sleep_state);
// test_light_off_keeps_sleep_disabled_by_user
pool::apply_command(s, pool::Command::SleepOff); pool::apply_command(s, pool::Command::LightOn);
pool::apply_command(s, pool::Command::LightOff); TEST_ASSERT_FALSE(s.sleep_enabled);
// test_refused_sleep_on_applies_after_light_off
pool::apply_command(s, pool::Command::SleepOff); pool::apply_command(s, pool::Command::LightOn);
pool::apply_command(s, pool::Command::SleepOn);  a = pool::apply_command(s, pool::Command::LightOff);
TEST_ASSERT_TRUE(s.sleep_enabled); TEST_ASSERT_TRUE(a.publish_sleep_state);
// test_sleep_on_refused_while_light_on
pool::apply_command(s, pool::Command::LightOn); a = pool::apply_command(s, pool::Command::SleepOn);
TEST_ASSERT_FALSE(s.sleep_enabled); TEST_ASSERT_TRUE(a.publish_sleep_state); TEST_ASSERT_FALSE(a.go_sleep);
// test_sleep_on_goes_to_sleep
pool::apply_command(s, pool::Command::SleepOff); a = pool::apply_command(s, pool::Command::SleepOn);
TEST_ASSERT_TRUE(a.go_sleep);
// test_repeated_commands_are_noops: LightOn twice, then SleepOff twice; the second call's actions are all false
// test_retained_order_light_then_sleep_off / test_retained_order_sleep_off_then_light:
//   both end with light_on=1, sleep_enabled=0, sleep_disabled_by_light=0, and a following LightOff leaves sleep_enabled=0
// test_parse_on_off_accepts: "1" -> true/on=true; "0" -> true/on=false
// test_parse_on_off_rejects_ha_defaults: "ON", "OFF", "true", "", "10" -> false
```

- [ ] **Step 2: Run the tests and confirm they fail**

Run: `pio test -e native`
Expected: compile error, `apply_command` not declared.

- [ ] **Step 3: Implement** `apply_command` and `parse_on_off` from the table.

- [ ] **Step 4: Run the tests and confirm they pass**

Run: `pio test -e native`
Expected: all tests PASS.

- [ ] **Step 5: Wire into `src/main.cpp`**

- Replace `light_enabled` / `sleep_enabled` with `static pool::ControlState control;`.
- Callback signature becomes `void callback(char *topic, byte *payload, unsigned int length)`. Match topics with `strcmp`. Ignore the message if `parse_on_off` returns false.
- Apply the actions in this order: light_changed, bme_normal_mode, publish_sleep_state, go_sleep. When `publish_sleep_state && control.sleep_enabled && !go_sleep` is true, set `time_stamp_sleep = millis()`.
- `low_battery_control` keeps its current behavior on `control`, and clears `sleep_disabled_by_light`.

- [ ] **Step 6: Build the firmware**

Run: `pio run -e esp01_1m_USB`
Expected: `SUCCESS`.

- [ ] **Step 7: Update `CLAUDE.md` and commit**

```bash
git add lib/pool_logic test/test_pool_logic src/main.cpp CLAUDE.md
git commit -m "fix: Restore sleep mode after light off, ignore unknown payloads"
```

---

### Task 3: Availability and clean shutdown (#1, #4, #5, #14, spec §5)

**Files:**
- Modify: `lib/defs/def.h` (MQTT block), `src/main.cpp` (`go_sleep`, `setup`, callers of `go_sleep`), `CLAUDE.md`

**Interfaces:**
- Consumes: `control` from Task 2.
- Produces in `def.h`. These replace `MQTT_WILL_TOPIC`, `MQTT_WILL_MESSAGE`, `MQTT_QOS`, `MQTT_RETAIN` and `MQTT_AVAILABILITY_MESSAGE`, which are deleted:

```cpp
#define MQTT_SUBSCRIBE_TOPIC       DEFAULT_TOPIC "set/#"
#define MQTT_AVAILABILITY_TOPIC    DEFAULT_TOPIC "availability"
#define MQTT_PAYLOAD_AVAILABLE     "online"
#define MQTT_PAYLOAD_NOT_AVAILABLE "offline"
#define MQTT_WILL_QOS              1
#define MQTT_WILL_RETAIN           true
#define GO_SLEEP_SETTLE_MS         20    // TCP stack settle time after disconnect
```

- `void go_sleep(bool publish_state);` The `delay_before_sleep` parameter and `DELAY_AFTER_PUBLISH_MS` are removed. With the flush on disconnect they only cost battery, and `delay()` never processed MQTT anyway.

- [ ] **Step 1: Change the MQTT macros in `def.h`** as listed above.

- [ ] **Step 2: Change `setup()`**

`connect(HOSTNAME, MQTT_LOGIN, MQTT_PASSWORD, MQTT_AVAILABILITY_TOPIC, MQTT_WILL_QOS, MQTT_WILL_RETAIN, MQTT_PAYLOAD_NOT_AVAILABLE)`. Right after a successful connect, publish `online` retained, then subscribe, then publish the states.

- [ ] **Step 3: Rewrite `go_sleep(bool publish_state)`**

Order: `asleep_sensors()`, then the optional `state/sleep=1` (retained), then `if (mqttClient.connected()) mqttClient.disconnect();` (sends DISCONNECT so no LWT fires; `WiFiClient::stop()` flushes and waits for the ACK), then `delay(GO_SLEEP_SETTLE_MS)`, then the Task 0 RTC write, then deep sleep. Update all call sites: `go_sleep(0, 0)` and `go_sleep(0, 200)` become `go_sleep(false)`, and `go_sleep(1, DELAY_AFTER_PUBLISH_MS)` becomes `go_sleep(true)`.

- [ ] **Step 4: Build the firmware**

Run: `pio run -e esp01_1m_USB`
Expected: `SUCCESS`.

- [ ] **Step 5: Check on hardware (user)**

Run `mosquitto_sub -v -t '/pool-thermometer/#'` over 3 or more cycles. Expected:
- Retained `online` on every wake, and no `offline` after a normal sleep.
- With retained `set/light=1` and `LIGHT_CUTOFF_MV` temporarily set to 5000, retained `set/light=0` and `set/sleep=1` arrive before the board goes silent.
- Cutting power while awake makes a retained `offline` appear about 23 s later.

- [ ] **Step 6: Update `CLAUDE.md` and commit**

```bash
git add lib/defs/def.h src/main.cpp CLAUDE.md
git commit -m "fix: Correct MQTT availability, subscribe only to commands, disconnect before sleep"
```

---

### Task 4: Reconnect to MQTT while awake (#7, mitigates #6)

**Files:**
- Modify: `lib/defs/def.h`, `src/main.cpp` (`setup`, `loop`), `CLAUDE.md` (Runtime behavior 4)

**Interfaces:**
- Consumes: Task 3 macros, `control`.
- Produces: `#define MQTT_RECONNECT_INTERVAL_MS 5000`, and `bool mqtt_connect();`. It connects with the LWT, publishes `online`, subscribes, publishes `state/*` from `control` (current values, not defaults), and returns `mqttClient.connected()`.

- [ ] **Step 1: Extract `mqtt_connect()`** from `setup()`. `setup()` keeps its current success and failure paths.

- [ ] **Step 2: Reconnect in `loop()` when sleep is off**

When `!connected_to_broker && WiFi.status() == WL_CONNECTED && millis() - last_reconnect_ms > MQTT_RECONNECT_INTERVAL_MS`, set `last_reconnect_ms = millis()` and call `mqtt_connect()`. The `SLEEP_AFTER_DISCONNECT_MS` fallback stays.

- [ ] **Step 3: Build the firmware**

Run: `pio run -e esp01_1m_USB`
Expected: `SUCCESS`.

- [ ] **Step 4: Check on hardware (user)**

With sleep off and the light on, restart Mosquitto. Within about 5 s of it coming back, `online` and `state/light=1` reappear and the light stays on. With the broker down for more than 2 min, the board sleeps.

- [ ] **Step 5: Update `CLAUDE.md` and commit**

```bash
git add lib/defs/def.h src/main.cpp CLAUDE.md
git commit -m "feat: Reconnect to MQTT broker while awake"
```

---

### Task 5: BME280 forced read and `def.h` cleanup (#9, #13)

**Files:**
- Modify: `src/main.cpp`, `lib/defs/def.h`, `CLAUDE.md` (Layout: `def.h` line)

**Interfaces:**
- Produces: `def.h` contains only macros, has the guard `POOL_THERMOMETER_DEF_H`, includes no headers, and can be included from native tests (Task 6). The two DS18B20 addresses move to `src/main.cpp` as `static const DeviceAddress upper_water_thermometer` / `bottom_water_thermometer` (DallasTemperature 3.9 takes `const uint8_t*`).

- [ ] **Step 1: Trigger the BME280 measurement explicitly**

Call `bme280.takeForcedMeasurement()` inside `if (bme280_ready)` before reading. In normal mode it returns immediately.

- [ ] **Step 2: Clean up `def.h`**

Move the addresses to `main.cpp`, rename the guard, fix the `#endif` comment (remove the stray `c`), and end the file with a newline.

- [ ] **Step 3: Build the firmware and run the tests**

Run: `pio run -e esp01_1m_USB` and then `pio test -e native`
Expected: `SUCCESS` / PASS, with no new warnings.

- [ ] **Step 4: Check on hardware (user)**

`bme280/*` values change between wakes. With the BME280 unplugged, no `bme280/*` topics are published and everything else works.

- [ ] **Step 5: Update `CLAUDE.md` and commit**

```bash
git add src/main.cpp lib/defs/def.h CLAUDE.md
git commit -m "fix: Trigger BME280 forced measurement explicitly, clean up def.h"
```

---

### Task 6: Sleep constants, HA discovery, RSSI and sleep_time (spec §1–4, §6)

**Files:**
- Modify: `lib/defs/def.h` (constants), `src/main.cpp`, `lib/pool_logic/pool_logic.{h,cpp}`
- Create: `lib/ha_discovery/ha_discovery.h`, `test/test_discovery/test_main.cpp`
- Modify: `test/test_pool_logic/test_main.cpp`, `CLAUDE.md`

**Interfaces:**
- Consumes: `RtcData` (Task 0), Task 3 availability macros, macro-only `def.h` (Task 5).
- Produces in `def.h`. `SLEEP_STEP_MS` and `PUBLISH_INTERVAL_MS` are replaced:

```cpp
#define FIRMWARE_VERSION       "1.1.0"
#define SLEEP_TIME_S           30    // deep sleep interval: 30 s while testing the new firmware
#define PUBLISH_INTERVAL_S     10    // publish interval while awake (sleep mode off)
#define AWAKE_TIME_S           4     // typical awake time per cycle, rounded up from the Task 0 measurement
#define AVAILABILITY_TIMEOUT_S 170   // literal so it can be put into the JSON string
static_assert(AVAILABILITY_TIMEOUT_S == 5 * (SLEEP_TIME_S + AWAKE_TIME_S), "update AVAILABILITY_TIMEOUT_S");
#define MQTT_RSSI_TOPIC        DEFAULT_TOPIC "rssi"
#define MQTT_SLEEP_TIME_TOPIC  DEFAULT_TOPIC "sleep_time"
```

`SLEEP_TIME_S` and `AVAILABILITY_TIMEOUT_S` must be plain integer literals, because they are stringified into the JSON.

- Produces in `pool_logic`:
  - `uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len);` Standard CRC-32 (IEEE, reflected, start `0xFFFFFFFF`, final XOR done by the caller via `crc32_final`).
  - `uint32_t crc32_final(uint32_t crc);`
  - `bool discovery_needed(bool deep_sleep_wake, bool rtc_valid, uint32_t stored_crc, uint32_t current_crc);` returns false only if all three hold: it is a deep-sleep wake, RTC data is valid, and the stored CRC equals the current one.
  - `bool rssi_valid(int rssi);` returns true for `[-120, -1]`. `WiFi.RSSI()` returns `31` on error.
- Produces in `ha_discovery.h`: `HA_DISCOVERY_TOPIC` and `static const char HA_DISCOVERY_PAYLOAD[] PROGMEM`, with `#ifndef PROGMEM #define PROGMEM #endif` so the host test can include it. Follow the Air-Quality-Station `ha_discovery.h` layout: root `dev`, `o`, the shared `avty_t` / `pl_avail` / `pl_not_avail`, and `cmps` keyed by `unique_id`. Use a component macro `HA_CMP(platform, uniq_id, entity_id, name, topic)` that emits `p`, `name`, `uniq_id`, `default_entity_id`, and `stat_t` with the full topic. Every value comes from the spec §3–4 tables, with `sug_dsp_prc` for precision and `ic` for the icon. `exp_aft` is `HA_STR(AVAILABILITY_TIMEOUT_S)`, a two-level stringify macro, because the value must be a literal inside the JSON string. Add `static_assert(sizeof(HA_DISCOVERY_PAYLOAD) > 1500, ...)` as the guard against a truncated payload.
- `bool publish_discovery();` in `main.cpp`. It streams the payload in 256-byte chunks with `beginPublish(HA_DISCOVERY_TOPIC, length, true)` / `write` / `endPublish` and computes the CRC on the same chunks. On any short write it calls `espClient.stop()` and returns false. It is the same as Air-Quality-Station's `publish_discovery` but without Serial.

- [ ] **Step 1: Write the failing pool_logic tests**

```cpp
const char *s = "123456789";
TEST_ASSERT_EQUAL_HEX32(0xCBF43926, pool::crc32_final(pool::crc32_update(0xFFFFFFFF, (const uint8_t*)s, 9)));  // test_crc32_check_value
uint32_t c = pool::crc32_update(0xFFFFFFFF, (const uint8_t*)s, 4); c = pool::crc32_update(c, (const uint8_t*)s + 4, 5);
TEST_ASSERT_EQUAL_HEX32(0xCBF43926, pool::crc32_final(c));                     // test_crc32_chunked
TEST_ASSERT_FALSE(pool::discovery_needed(true,  true,  0x1234, 0x1234));       // test_discovery_needed_skips_same_on_sleep_wake
TEST_ASSERT_TRUE (pool::discovery_needed(false, true,  0x1234, 0x1234));       // test_discovery_needed_on_cold_boot
TEST_ASSERT_TRUE (pool::discovery_needed(true,  false, 0x1234, 0x1234));       // test_discovery_needed_rtc_garbage
TEST_ASSERT_TRUE (pool::discovery_needed(true,  true,  0x1234, 0x5678));       // test_discovery_needed_on_change
TEST_ASSERT_TRUE (pool::rssi_valid(-67)); TEST_ASSERT_FALSE(pool::rssi_valid(31)); TEST_ASSERT_FALSE(pool::rssi_valid(0));  // test_rssi_valid
```

- [ ] **Step 2: Write the failing discovery tests in `test/test_discovery/test_main.cpp`**

Include `ha_discovery.h` and ArduinoJson, and deserialize `HA_DISCOVERY_PAYLOAD`:

```cpp
// test_discovery_is_valid_json
TEST_ASSERT_EQUAL(DeserializationError::Ok, err.code());
// test_discovery_device_block
TEST_ASSERT_EQUAL_STRING("pool_monitor", doc["dev"]["ids"][0]); TEST_ASSERT_EQUAL_STRING("Backyard", doc["dev"]["sa"]);
TEST_ASSERT_EQUAL_STRING(FIRMWARE_VERSION, doc["dev"]["sw"]);   TEST_ASSERT_EQUAL_STRING(FIRMWARE_VERSION, doc["o"]["sw"]);
TEST_ASSERT_EQUAL_STRING("/pool-thermometer/availability", doc["avty_t"]);
// test_discovery_components: a table of the 10 spec rows {uniq_id, default_entity_id, stat_t}; for each:
//   doc["cmps"][uniq_id]["uniq_id"] == uniq_id, ["default_entity_id"] == entity_id, ["stat_t"] == full topic; cmps size == 10
// test_discovery_expire_after: every sensor except pool_monitor_sleep_time has exp_aft == AVAILABILITY_TIMEOUT_S; sleep_time has none
// test_discovery_switches: light/sleep_mode cmd_t full topics, pl_on "1", pl_off "0", ret true, opt false; sleep_mode ent_cat "config", ic "mdi:sleep"
// test_discovery_bottom_template: val_tpl == "{{ (value | float(0) - 0.33) | round(2, default=none) }}"; no other component has val_tpl
// test_discovery_size: TEST_MESSAGE with sizeof(HA_DISCOVERY_PAYLOAD) - 1, for the report
```

- [ ] **Step 3: Run the tests and confirm they fail**

Run: `pio test -e native`
Expected: compile errors, the new functions and `ha_discovery.h` do not exist yet.

- [ ] **Step 4: Implement the `def.h` constants, the `pool_logic` functions, and `ha_discovery.h`**

- [ ] **Step 5: Run the tests and confirm they pass**

Run: `pio test -e native -v`
Expected: all tests PASS. Note the size printed by `test_discovery_size`.

- [ ] **Step 6: Wire into `src/main.cpp`**

- Replace `SLEEP_STEP_MS` and `PUBLISH_INTERVAL_MS` with the new constants (`sleep_duration_us(SLEEP_TIME_S)`, `PUBLISH_INTERVAL_S * 1000`).
- In `read_send_sensors_data`, publish `WiFi.RSSI()` to `MQTT_RSSI_TOPIC` as an integer, non-retained, only if `rssi_valid`.
- In `setup()`, after the first sensor publish: compute the payload CRC (chunked `memcpy_P` into `crc32_update`; it can't be read directly because flash needs aligned access). Read `RtcData`. If `discovery_needed(reset_reason == REASON_DEEP_SLEEP_AWAKE, magic ok, rtc.discovery_crc, crc)`, call `publish_discovery()`, then publish `SLEEP_TIME_S` retained to `MQTT_SLEEP_TIME_TOPIC`. Only if both succeed, write the CRC to RTC (`go_sleep` keeps the other fields).

- [ ] **Step 7: Build the firmware**

Run: `pio run -e esp01_1m_USB`
Expected: `SUCCESS`. RAM use is about the same, because the payload lives in flash.

- [ ] **Step 8: Check on hardware (user)**

Before flashing, the user removes the old YAML entities and reloads the MQTT integration. While YAML entities with the same `unique_id` exist, HA ignores the discovered ones.

Run `mosquitto_sub -v -t 'homeassistant/device/pool_monitor/config' -t '/pool-thermometer/#'`. Expected:
- Discovery and `sleep_time` appear after flashing or power-on, and do not appear on the following deep-sleep wakes.
- `rssi` appears on every wake.
- In HA, the entities keep their old entity IDs and history.
- With a DS18B20 unplugged, its topic is missing, and after `AVAILABILITY_TIMEOUT_S` that sensor shows unavailable.

- [ ] **Step 9: Update `CLAUDE.md` and commit**

Add discovery and RTC logic to Runtime behavior, `lib/ha_discovery` to Layout, and the HA-side notes.

```bash
git add lib/defs/def.h lib/pool_logic lib/ha_discovery test src/main.cpp CLAUDE.md
git commit -m "feat: Add Home Assistant MQTT discovery, RSSI and sleep interval sensors"
```

---

### Task 7: After measurement and report to the user

- [ ] **Step 1: Measure the awake time after the changes**

Same as Task 0 Step 3 with the debug build of the final firmware. If it differs from `AWAKE_TIME_S` by more than 1 s, update `AWAKE_TIME_S` and `AVAILABILITY_TIMEOUT_S`, rerun `pio test -e native`, and commit `fix: Update awake time estimate`.

- [ ] **Step 2: Report (spec "What I expect back")**

The report covers:
1. The commit list.
2. The values of `SLEEP_TIME_S`, `PUBLISH_INTERVAL_S` and `AVAILABILITY_TIMEOUT_S`.
3. The pretty-printed discovery JSON (generated from the test with `serializeJsonPretty`) and its size.
4. The library and `platformio.ini` changes: `native` env, ArduinoJson only for tests, no MQTT buffer change because of streaming.
5. The awake time before and after.
6. The deviations listed above.
7. The spec's test plan.

`SLEEP_AFTER_MS` (2 s waiting for retained messages) is the biggest controllable part of the awake time. At a 30 s interval, a 4 s awake time is about 12 % of the cycle. Propose lowering it based on the measurement, but don't change it without the user's approval.

---

## Follow-up (not part of this execution): adaptive sleep interval

**User request (2026-12-10):** once the firmware is tested, wake once a minute when the battery is well charged, and lengthen the interval as it drains, up to once every 10 minutes. This needs its own brainstorming and plan. Constraints and design notes collected so far:

- **Decided (2026-12-11): tiers in the firmware**, chosen from `vcc_mv`, current tier kept in `RtcData`. Thresholds from the HA SoC compensation table (`packages/pool_monitor.yaml`):

  | vcc, mV | SoC | Sleep interval |
  |---|---|---|
  | ≥ 3850 | ≥ 55 % | 60 s |
  | 3750 – 3850 | 25–55 % | 120 s |
  | 3690 – 3750 | 10–25 % | 300 s |
  | < 3690 | < 10 % | 600 s |

  A step to a *shorter* interval needs `vcc > threshold + 30 mV` (hysteresis). A step to a longer interval happens at once.
- **Decided (2026-12-11): `LIGHT_CUTOFF_MV = 3500`** (was 3200, below 0 % in the SoC table). Already applied before the first OTA flash.
- **`exp_aft` is fixed, sized for the longest tier (user decision, 2026-12-10):** `AVAILABILITY_TIMEOUT_S = 3 × (MAX_SLEEP_TIME_S + AWAKE_TIME_S)` = `3 × (600 + 4)` = **1812 s** (about 30 min). The discovery payload stays one compile-time constant and is not republished on tier changes. The tier only changes `sleep_time`. A factor of 3 tolerates two missed or late wakes at the longest tier (WiFi not connected, deep-sleep timer drift), so the HA `offline` automation does not fire on a single glitch.
  - Accepted trade-off: at the 60 s tier a dead device is noticed after about 30 min instead of 5 min.
- **`sleep_time` reports the current tier.** It is retained and republished only when the tier changes.
- **The current tier is stored in `RtcData`** (one more field), so the hysteresis works across deep sleeps.
- **HA side:** the user's `offline` automation is triggered by sensor expiry, so it keeps working at any tier.

## Follow-up: battery SoC in the firmware (user request, 2026-12-11)

Move the SoC calculation from the HA `compensation` sensor (`sensor.pool_monitor_battery_soc`) into the firmware. Findings from research (see the session report):

- **No current sensor, so no coulomb counting**: SoC comes from the open-circuit voltage (OCV) via a lookup table with linear interpolation. This is the standard approach for sleep-heavy devices, where the cell rests most of the time.
- **Measure at rest**: OCV is only valid without load. After 30–600 s of deep sleep (~20 µA) the cell is close to rest, so read VCC **at the very start of `setup()`, before `WiFi.begin()`**. Today it is read after the WiFi connect, under ~70–170 mA load, which lowers it by tens of mV (internal resistance ~70–100 mΩ plus wiring) and makes the reading depend on WiFi activity. Keep a second, loaded reading for the low-battery light cutoff: the light is a load, so the cutoff must look at the voltage under load.
- **Table**: start with the user's 21-point table from `packages/pool_monitor.yaml` (4200 mV = 100 % … 3270 mV = 0 %), as a `static const` array in `pool_logic`, with `soc_from_mv()` interpolation unit-tested on the host (endpoints, clamping, monotonicity, a point between entries).
- **Temperature (decided 2026-12-11: compensate, using the BME280 temperature)**. Research shows the true OCV barely depends on temperature (ΔOCV ≈ 0.1 mV per 20 K, far below the ADC noise). The cold effect comes from the load: internal resistance roughly doubles from 25 °C to 0 °C, and relaxation after a load takes minutes. The "rest" reading at the start of `setup()` is still under the boot/RF-calibration current, so compensate that drop:
  `v_ocv = v_rest + BOOT_CURRENT_MA × R25_MOHM × (1 + R_TEMP_COEF × (25 − T)) / 1000`, with T clamped to [-20, 45] °C and no correction above 25 °C beyond the R25 term.
  Starting values in `def.h`: `BOOT_CURRENT_MA 70`, `R25_MOHM 100`, `R_TEMP_COEF 0.04` (per K). They are estimates: publish the raw rest voltage (`vcc_rest`, diagnostic) and calibrate them from a few days of history. Use the BME280 temperature from the *previous* wake (kept in `RtcData`), because the rest voltage is read before the BME280 is initialised. On a cold boot without a stored temperature, use 25 °C.
- **Light cutoff** keeps using the loaded voltage with the fixed 3500 mV threshold (more conservative in the cold, protects the cell).
- **Smoothing**: an EMA in `RtcData` (e.g. α = 0.25) so the SoC doesn't jump between wakes. The adaptive sleep tiers are then defined on SoC (55 / 25 / 10 %) instead of raw mV, with hysteresis of a few % (equivalent to the +30 mV).
- **HA side**: new non-retained topic `/pool-thermometer/soc` with `dev_cla: battery`, `unit: %`, `exp_aft: T`. To keep the history, the discovery entity must get `default_entity_id: sensor.pool_monitor_battery_soc`. When the SoC firmware is flashed, remove the `compensation:` block from `packages/pool_monitor.yaml` (user approved, 2026-12-11) and delete the old `compensation` registry entry in the UI (the SSH token gets 401 from the Core API), otherwise the entity ID is taken and HA appends `_2`. Choose a `unique_id` (e.g. `pool_monitor_battery_soc`).
