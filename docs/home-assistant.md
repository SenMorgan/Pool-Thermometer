# Home Assistant

The device announces itself via [MQTT discovery](https://www.home-assistant.io/integrations/mqtt/#mqtt-discovery), no YAML is needed. Home Assistant 2026.12.2 or later. The entities are in the [README](../README.md#home-assistant).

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

- `sensor_status` is `ok`, `upper_water_failed`, `bottom_water_failed`, `air_failed` or `multiple_failed`.
- Commands are retained, because the device is asleep most of the time: it reads them right after every wake-up.
- There is no availability topic. The sensors become unavailable 31 minutes (three of the longest sleeps) after the last message. The two switches keep showing their last state.
- After a restart of Home Assistant the sensors are unavailable until the next wake-up.
