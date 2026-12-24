/**
 * @file def.h
 * @author SenMorgan https://github.com/SenMorgan
 * @date 2021-11-16
 *
 * @copyright Copyright (c) 2021 Sen Morgan
 *
 */

#ifndef POOL_THERMOMETER_DEF_H
#define POOL_THERMOMETER_DEF_H

// Macros only: this header is also included by the native host tests

// Identity (ha-device-kit). A second unit overrides the first two in platformio_override.ini
#ifndef HAKIT_SLUG
#define HAKIT_SLUG      "pool-thermometer" // topic root, host name, MQTT client id and login
#define HAKIT_DEVICE_ID "pool_thermometer"
#endif
#define HAKIT_DEVICE_CLASS   'B' // battery
#define HAKIT_FW_VERSION     "2.0.0"
#define HAKIT_REPO_URL       "https://github.com/SenMorgan/Pool-Thermometer"
// Sensors in HA expire after 3 x the longest sleep + 60 s. A bare integer: it is stringified
// into the discovery JSON
#define HAKIT_EXPIRE_AFTER_S 1860

// Options of the sensor_status entity, see pool::sensor_status()
#define POOL_SENSOR_STATUS_OPS "\"ok\",\"upper_water_failed\",\"bottom_water_failed\",\"air_failed\",\"multiple_failed\""
// Size of the JSON state document, and of the MQTT buffer that sends it in one socket write
#define STATE_JSON_BYTES  400
#define MQTT_BUFFER_BYTES 512

// Firmware version, reported to Home Assistant via MQTT discovery
#define FIRMWARE_VERSION "1.3.0"

// MQTT definitions
#define DEFAULT_TOPIC             "pool-thermometer/"
// Only the commands, so the device doesn't receive its own publications back
#define MQTT_SUBSCRIBE_TOPIC       DEFAULT_TOPIC "set/#"
// Availability: retained "online" after every connect, retained "offline" as the LWT.
// The board disconnects cleanly before deep sleep, so the LWT fires only on a real fault.
#define MQTT_AVAILABILITY_TOPIC    DEFAULT_TOPIC "availability"
#define MQTT_PAYLOAD_AVAILABLE     "online"
#define MQTT_PAYLOAD_NOT_AVAILABLE "offline"
#define MQTT_WILL_QOS              1
#define MQTT_WILL_RETAIN           true
#define MQTT_CMD_TOPIC_LIGHT      DEFAULT_TOPIC "set/light"
#define MQTT_STATE_TOPIC_LIGHT    DEFAULT_TOPIC "state/light"
#define MQTT_CMD_TOPIC_SLEEP      DEFAULT_TOPIC "set/sleep"
#define MQTT_STATE_TOPIC_SLEEP    DEFAULT_TOPIC "state/sleep"
// Measurements, not retained
#define MQTT_UPPER_WATER_TOPIC     DEFAULT_TOPIC "ds18b20/upper-water-temp"
#define MQTT_BOTTOM_WATER_TOPIC    DEFAULT_TOPIC "ds18b20/bottom-water-temp"
#define MQTT_AIR_TEMP_TOPIC        DEFAULT_TOPIC "bme280/temp"
#define MQTT_AIR_HUM_TOPIC         DEFAULT_TOPIC "bme280/hum"
#define MQTT_AIR_PRESS_TOPIC       DEFAULT_TOPIC "bme280/press"
#define MQTT_VCC_TOPIC             DEFAULT_TOPIC "vcc" // voltage under load, mV
// Diagnostic sensors
#define MQTT_RSSI_TOPIC            DEFAULT_TOPIC "rssi"
#define MQTT_SLEEP_TIME_TOPIC      DEFAULT_TOPIC "sleep_time" // retained, current sleep interval, s
#define MQTT_SOC_TOPIC             DEFAULT_TOPIC "soc"      // battery state of charge, %
#define MQTT_VCC_REST_TOPIC        DEFAULT_TOPIC "vcc_rest" // raw rest voltage, mV
#define MQTT_CMD_ON               "1"
#define MQTT_CMD_OFF              "0"

// Shortest deep sleep interval in seconds (first of SLEEP_TIERS_S below)
#define MIN_SLEEP_TIME_S          60
// Longest deep sleep interval in seconds (last of SLEEP_TIERS_S below)
#define MAX_SLEEP_TIME_S          600
// Typical awake time per cycle in seconds (rounded up, see the debug awake time build)
#define AWAKE_TIME_S              7
// Sensors in HA expire after this time without a message: 3 * (MAX_SLEEP_TIME_S + AWAKE_TIME_S),
// so three wakes can be missed at the longest tier. Plain integer literal: it is
// stringified into the discovery JSON; checked by static_asserts.
#define AVAILABILITY_TIMEOUT_S    1821
// Republish discovery every N wakes (~50 min at the 60 s tier, ~8 h at 600 s), in case
// the broker lost its retained messages or the device was deleted in HA
#define DISCOVERY_REFRESH_WAKES   50
// Wait for the retained commands from the broker before going to sleep
#define SLEEP_AFTER_MS            2000
// Longest wait for the echo of our own message, which ends the wait for the retained commands
#define COMMAND_WAIT_FALLBACK_MS  2000
// Wait after the light went off while the board was held awake
#define LIGHT_OFF_LINGER_MS       2000
// Broker timeouts: TCP connect and writes, and the answer to CONNECT
#define TCP_TIMEOUT_MS            2000
#define MQTT_TIMEOUT_S            3
// Home Assistant needs this long to subscribe to the state topic of a device it just discovered
#define DISCOVERY_SETTLE_MS       1000
// Republish discovery once a day, in case the broker lost it or the device was deleted in HA
#define DISCOVERY_REFRESH_S       86400
// OTA stays open until this time after a power-on or an update: the way back into a board that
// doesn't obey commands. Never on an ordinary wake. 0 disables it
#define RESCUE_WINDOW_MS          60000
// The same window when WiFi works but the broker doesn't (e.g. a wrong password in a new
// firmware): on this consecutive failed wake, then every so many further ones (~6 h at 600 s)
#define BROKERLESS_WINDOW_FIRST   8
#define BROKERLESS_WINDOW_EVERY   36
// Boots in a row that didn't end in deep sleep before only OTA is started (crash loop), and
// how often such a boot opens the OTA window: every Nth, the others sleep at once
#define CRASH_BOOT_LIMIT          3
#define SAFE_WINDOW_EVERY         6
// Awake this long without a crash: the firmware is considered healthy
#define STABLE_AWAKE_MS           60000
// Starting the sensors takes ~0.2 s. A BME280 that hangs is then skipped for some wakes
#define SENSOR_TIMEOUT_MS         5000
#define AIR_SKIP_WAKES            10
// An OTA upload that stalls (the PC disappeared) must not keep the board awake
#define OTA_TIMEOUT_MS            180000
// Time to wait before going to sleep if the connection is lost to the broker
#define SLEEP_AFTER_DISCONNECT_MS 120000
// Interval between sensor readings and publish in non-sleep mode, seconds
#define PUBLISH_INTERVAL_S        10
// Pause between MQTT reconnect attempts while awake: doubles from the first to the second value
#define MQTT_RECONNECT_INTERVAL_MS 5000
#define MQTT_RECONNECT_MAX_MS      60000
// WiFi: connect to the access point of the previous wake without a scan and with the same
// IP address (saves ~3 s), then fall back to a scan and DHCP; sleep if both time out
// Joins ~1.5 s after boot; a lost authentication frame is retried after 1 s, leave time for two
#define WIFI_FAST_TIMEOUT_MS      4500
// Joining after a scan takes 4-5 s, a lost DHCP packet adds 2 s: 5 s was cutting it off
#define WIFI_TIMEOUT_MS           8000
// Longest use of the cached access point and IP address, even if the DHCP lease is longer
#define WIFI_CACHE_MAX_S          14400 // 4 h
// DS18B20 conversion time at 12 bit (datasheet maximum)
#define DS18B20_CONVERSION_MS     750
// setup() must finish within this time, otherwise the board is forced to sleep
#define SETUP_TIMEOUT_MS          30000
// TCP stack settle time after MQTT disconnect, before deep sleep
#define GO_SLEEP_SETTLE_MS        20
// Adaptive deep sleep: tier N is used while the battery rest voltage (OCV estimate)
// is >= SLEEP_TIER_MIN_MV[N]; the last tier has no lower limit. A step to a shorter
// interval needs SLEEP_TIER_HYST_MV more, a step to a longer one happens at once.
#define SLEEP_TIERS_S             {60, 120, 300, 600}
#define SLEEP_TIER_MIN_MV         {3850, 3750, 3690}
#define SLEEP_TIER_HYST_MV        30
// Battery rest voltage: read before WiFi starts, still under the boot / RF calibration
// current. The drop I * R(T) is added back, R grows in the cold (BME280 temperature).
// Estimates, checked against 286 h of history (Dec 2026, 0-11 C): vcc_rest doesn't depend
// on temperature measurably, the correction (~13 mV at 4 C) can't be fitted any better.
#define BOOT_CURRENT_MA           70
#define BATTERY_R25_MOHM          100
#define BATTERY_R_TEMP_COEF       0.04f  // relative resistance increase per K below 25 C
// Smoothing of the OCV estimate between wakes
#define BATTERY_EMA_ALPHA         0.25f

// Low-battery cutoff for the light and for staying awake, compared with vcc under load
// (WiFi on, light on): ~0-5 % SoC, with margin for the sag under the light load
#define LIGHT_CUTOFF_MV           3500

// IO pins
// GPIO2 is used for I2C, so the onboard status LED is not available
#define SDA_PIN      0
#define SCL_PIN      2
#define ONE_WIRE_BUS 1 // TX: no Serial output in this firmware
#define LIGHT_PIN    3 // RX

#endif // POOL_THERMOMETER_DEF_H
