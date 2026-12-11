/**
 * @file ha_discovery.h
 * @brief Home Assistant MQTT device-based discovery payload.
 *
 * The whole payload is a compile-time constant stored in flash (PROGMEM),
 * so it costs no RAM and can never be published empty or half-built.
 * It is streamed to the broker in small chunks, see publish_discovery().
 *
 * Notes:
 * - Topics are written in full: a root-level "~" is NOT inherited by the
 *   components in device-based discovery, only shared options are
 *   (availability, state/command topic, qos...).
 * - unique_id values must stay exactly as they are: they match the entities
 *   previously created from YAML and keep their history.
 * - Validated by the native tests in test/test_discovery.
 */

#pragma once

#include "def.h"

// The native tests include this header without Arduino
#ifndef PROGMEM
#define PROGMEM
#endif

#define HA_DISCOVERY_TOPIC "homeassistant/device/pool_monitor/config"

#define HA_STR_(x) #x
#define HA_STR(x)  HA_STR_(x)

static_assert(AVAILABILITY_TIMEOUT_S == 3 * (MAX_SLEEP_TIME_S + AWAKE_TIME_S), "update AVAILABILITY_TIMEOUT_S in def.h");

// Common part of every component: platform, name, unique_id, default_entity_id, state topic
#define HA_CMP(platform, uniq_id, entity_id, name, topic)            \
    "\"" uniq_id "\":{"                                              \
    "\"p\":\"" platform "\","                                        \
    "\"name\":\"" name "\","                                         \
    "\"uniq_id\":\"" uniq_id "\","                                   \
    "\"default_entity_id\":\"" platform "." entity_id "\","          \
    "\"stat_t\":\"" topic "\""

#define HA_MEASUREMENT ",\"stat_cla\":\"measurement\""
#define HA_DIAGNOSTIC  ",\"ent_cat\":\"diagnostic\""
#define HA_EXPIRE      ",\"exp_aft\":" HA_STR(AVAILABILITY_TIMEOUT_S)
#define HA_SWITCH(cmd_topic) \
    ",\"cmd_t\":\"" cmd_topic "\",\"pl_on\":\"" MQTT_CMD_ON "\",\"pl_off\":\"" MQTT_CMD_OFF "\",\"ret\":true,\"opt\":false"

// clang-format off
#define HA_DISCOVERY_JSON                                                                               \
    "{"                                                                                                 \
    "\"dev\":{"                                                                                         \
        "\"ids\":[\"pool_monitor\"],"                                                                   \
        "\"name\":\"Pool Monitor\","                                                                    \
        "\"mf\":\"SenMorgan (DIY)\","                                                                   \
        "\"mdl\":\"Pool Monitor (2× DS18B20 + BME280)\","                                               \
        "\"sw\":\"" FIRMWARE_VERSION "\","                                                              \
        "\"sa\":\"Backyard\""                                                                           \
    "},"                                                                                                \
    "\"o\":{\"name\":\"pool-thermometer\",\"sw\":\"" FIRMWARE_VERSION "\"},"                            \
    /* Shared by all components */                                                                      \
    "\"avty_t\":\"" MQTT_AVAILABILITY_TOPIC "\","                                                       \
    "\"pl_avail\":\"" MQTT_PAYLOAD_AVAILABLE "\","                                                      \
    "\"pl_not_avail\":\"" MQTT_PAYLOAD_NOT_AVAILABLE "\","                                              \
    "\"cmps\":{"                                                                                        \
        HA_CMP("sensor", "upper_water_temperature", "pool_monitor_upper_water_temperature",            \
               "Upper Water Temperature", DEFAULT_TOPIC "ds18b20/upper-water-temp")                    \
            ",\"dev_cla\":\"temperature\",\"unit_of_meas\":\"°C\""                                      \
            HA_MEASUREMENT ",\"sug_dsp_prc\":1" HA_EXPIRE "},"                                          \
        /* Bottom probe calibration stays in HA: the firmware publishes the raw value.  */            \
        /* A non-numeric payload gives none (unknown), not float(0) - 0.33 = -0.33 C,   */            \
        /* which would be a fake reading in the history and would reset exp_aft.        */            \
        HA_CMP("sensor", "bottom_water_temperature", "pool_monitor_bottom_water_temperature",          \
               "Bottom Water Temperature", DEFAULT_TOPIC "ds18b20/bottom-water-temp")                  \
            ",\"dev_cla\":\"temperature\",\"unit_of_meas\":\"°C\""                                      \
            HA_MEASUREMENT ",\"sug_dsp_prc\":1" HA_EXPIRE                                               \
            ",\"val_tpl\":\"{{ (value | float - 0.33) | round(2) if value | is_number else none }}\"},"               \
        HA_CMP("sensor", "air_temperature", "pool_monitor_air_temperature",                            \
               "Air Temperature", DEFAULT_TOPIC "bme280/temp")                                         \
            ",\"dev_cla\":\"temperature\",\"unit_of_meas\":\"°C\""                                      \
            HA_MEASUREMENT ",\"sug_dsp_prc\":1" HA_EXPIRE "},"                                          \
        HA_CMP("sensor", "air_humidity", "pool_monitor_air_humidity",                                  \
               "Air Humidity", DEFAULT_TOPIC "bme280/hum")                                             \
            ",\"dev_cla\":\"humidity\",\"unit_of_meas\":\"%\""                                          \
            HA_MEASUREMENT ",\"sug_dsp_prc\":0" HA_EXPIRE "},"                                          \
        HA_CMP("sensor", "air_pressure", "pool_monitor_air_pressure",                                  \
               "Air Pressure", DEFAULT_TOPIC "bme280/press")                                           \
            ",\"dev_cla\":\"atmospheric_pressure\",\"unit_of_meas\":\"hPa\""                            \
            HA_MEASUREMENT ",\"sug_dsp_prc\":0" HA_EXPIRE "},"                                          \
        HA_CMP("sensor", "battery_voltage", "pool_monitor_battery_voltage",                            \
               "Battery Voltage", DEFAULT_TOPIC "vcc")                                                 \
            ",\"dev_cla\":\"voltage\",\"unit_of_meas\":\"mV\""                                          \
            HA_MEASUREMENT ",\"sug_dsp_prc\":0" HA_EXPIRE HA_DIAGNOSTIC "},"                            \
        HA_CMP("sensor", "pool_monitor_rssi", "pool_monitor_wi_fi_signal",                             \
               "Wi-Fi Signal", MQTT_RSSI_TOPIC)                                                         \
            ",\"dev_cla\":\"signal_strength\",\"unit_of_meas\":\"dBm\""                                 \
            HA_MEASUREMENT ",\"sug_dsp_prc\":0" HA_EXPIRE HA_DIAGNOSTIC "},"                            \
        /* Battery: from the rest voltage, published once per wake (not while awake under load), */ \
        /* so no exp_aft (it would expire while the light keeps the board awake for long);    */ \
        /* a dead device goes unavailable via the HA "offline" automation on availability    */ \
        HA_CMP("sensor", "pool_monitor_battery_soc", "pool_monitor_battery_soc",                       \
               "Battery SoC", MQTT_SOC_TOPIC)                                                           \
            ",\"dev_cla\":\"battery\",\"unit_of_meas\":\"%\"" HA_MEASUREMENT ",\"sug_dsp_prc\":0},"        \
        HA_CMP("sensor", "pool_monitor_battery_voltage_rest", "pool_monitor_battery_voltage_rest",     \
               "Battery Rest Voltage", MQTT_VCC_REST_TOPIC)                                             \
            ",\"dev_cla\":\"voltage\",\"unit_of_meas\":\"mV\""                                          \
            HA_MEASUREMENT ",\"sug_dsp_prc\":0" HA_DIAGNOSTIC "},"                                      \
        /* Retained, published with discovery and on tier changes, so it must not expire */             \
        HA_CMP("sensor", "pool_monitor_sleep_time", "pool_monitor_sleep_interval",                     \
               "Sleep Interval", MQTT_SLEEP_TIME_TOPIC)                                                 \
            ",\"dev_cla\":\"duration\",\"unit_of_meas\":\"s\",\"sug_dsp_prc\":0" HA_DIAGNOSTIC "},"     \
        HA_CMP("switch", "light", "pool_monitor_light", "Light", MQTT_STATE_TOPIC_LIGHT)               \
            HA_SWITCH(MQTT_CMD_TOPIC_LIGHT) "},"                                                        \
        HA_CMP("switch", "sleep_mode", "pool_monitor_sleep_mode", "Sleep Mode", MQTT_STATE_TOPIC_SLEEP) \
            HA_SWITCH(MQTT_CMD_TOPIC_SLEEP) ",\"ent_cat\":\"config\",\"ic\":\"mdi:sleep\"}"             \
    "}"                                                                                                 \
    "}"
// clang-format on

static const char HA_DISCOVERY_PAYLOAD[] PROGMEM = HA_DISCOVERY_JSON;

// Guard against ever publishing an empty retained config (it deletes the device in HA)
static_assert(sizeof(HA_DISCOVERY_PAYLOAD) > 1500, "Discovery payload looks truncated");
