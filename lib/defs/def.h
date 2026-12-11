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

// Firmware version, reported to Home Assistant via MQTT discovery
#define FIRMWARE_VERSION "1.1.0"

// MQTT definitions
#define DEFAULT_TOPIC             "/pool-thermometer/"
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
// Diagnostic sensors
#define MQTT_RSSI_TOPIC            DEFAULT_TOPIC "rssi"
#define MQTT_SLEEP_TIME_TOPIC      DEFAULT_TOPIC "sleep_time" // retained
#define MQTT_CMD_ON               "1"
#define MQTT_CMD_OFF              "0"

// Deep sleep interval in seconds: 30 s while testing the new firmware.
// SLEEP_TIME_S and AVAILABILITY_TIMEOUT_S must stay plain integer literals:
// they are stringified into the discovery JSON.
#define SLEEP_TIME_S              30
// Typical awake time per cycle in seconds (rounded up, see the debug awake time build)
#define AWAKE_TIME_S              4
// Sensors in HA expire after this time without a message: 5 * (SLEEP_TIME_S + AWAKE_TIME_S),
// checked by a static_assert in ha_discovery.h
#define AVAILABILITY_TIMEOUT_S    170
// Republish discovery about once an hour, in case the broker lost its retained messages
#define DISCOVERY_REFRESH_WAKES   (3600 / (SLEEP_TIME_S + AWAKE_TIME_S))
// Some delay to process MQTT messages before going to sleep
#define SLEEP_AFTER_MS            2000
// Time to wait before going to sleep if we loose connection to the broker
#define SLEEP_AFTER_DISCONNECT_MS 120000
// Interval between sensor readings and publish in non-sleep mode, seconds
#define PUBLISH_INTERVAL_S        10
// Interval between MQTT reconnect attempts while awake
#define MQTT_RECONNECT_INTERVAL_MS 5000
// TCP stack settle time after MQTT disconnect, before deep sleep
#define GO_SLEEP_SETTLE_MS        20
// VCC offset coefficient
#define VCC_CORR_COEFFICIENT      0.958
// Resulted offset in millivolts
#define VCC_CORR_OFFSET_MV        32.4
// Light voltage cutoff: ~0-5 % SoC, with margin for the sag under the light load
#define LIGHT_CUTOFF_MV           3500

// IO pins
// #define STATUS_LED   2 // Can't use if I2C is enabled
#define SDA_PIN      0
#define SCL_PIN      2
#define ONE_WIRE_BUS 1
#define LIGHT_PIN    3

// DS18B20 ROM addresses, used in main.cpp
#define UPPER_WATER_THERMOMETER_ADDR  {0x28, 0x8A, 0xBC, 0x48, 0xF6, 0xFC, 0x3C, 0x3C}
#define BOTTOM_WATER_THERMOMETER_ADDR {0x28, 0xB1, 0x44, 0x48, 0xF6, 0xA6, 0x3C, 0x21}

#endif // POOL_THERMOMETER_DEF_H
