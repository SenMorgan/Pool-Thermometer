# Settings

| Setting | Meaning |
|---|---|
| `ota_password`, `ota_host` | OTA password (firmware and upload), address of the device |
| `WIFI_SSID`, `WIFI_PASSWORD` | WiFi |
| `MQTT_HOST`, `MQTT_PORT`, `MQTT_PASSWORD` | broker; the login is the slug, `pool-thermometer` |
| `DS18B20_UPPER_ROM`, `DS18B20_BOTTOM_ROM` | addresses of the two water probes |
| `VCC_CORR_COEFFICIENT`, `VCC_CORR_OFFSET_MV` | optional: calibration of the voltage measurement |
| `BOTTOM_WATER_OFFSET_C` | optional: added to the readings of the bottom probe |

An empty mandatory setting stops the build. `platformio_override.ini` contains your credentials and is ignored by git: never commit it.

## OTA update
The device listens for updates only while it is awake. Update only with a battery rest voltage of at least 3750 mV, and do not interrupt the power until the first values of the new firmware have arrived.
1. Switch **Sleep mode** off in Home Assistant and wait for the next wake-up. The device then stays awake and publishes every 10 s.
2. `pio run -e esp01_1m_OTA -t upload`
3. Switch **Sleep mode** back on.

If the device doesn't obey the switch, power-cycle it: it then listens for 60 s after the start, whatever the broker says (not on a nearly empty battery). [CLAUDE.md](../CLAUDE.md) has the exact commands for this window and for going back to 1.3.0.

An image must stay below ~380 kB, or the next one doesn't fit next to it.
