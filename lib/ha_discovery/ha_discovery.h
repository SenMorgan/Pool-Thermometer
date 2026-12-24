/**
 * @file ha_discovery.h
 * @brief The Home Assistant discovery document, built at compile time from the kit macros.
 *
 * Include it in ONE translation unit of the firmware: every further one adds a copy to the flash.
 * The unique ids and keys are frozen. contract/discovery.json is written from this document by
 * test_discovery and is what the contract tests feed to a real Home Assistant.
 */

#pragma once

#include "def.h"
#include "migration_ids.h"

#include <hakit/config_check.h>
#include <hakit/discovery.h>
#include <hakit/discovery_macros.h>

HAKIT_CHECK_IDS();
static_assert(HAKIT_EXPIRE_AFTER_S == 3 * MAX_SLEEP_TIME_S + 60,
              "HAKIT_EXPIRE_AFTER_S must be 3 x the longest sleep + 60 s");

// HA_BEGIN adds rssi, restart_reason and awake_ms. sleep_interval has no state class: it never had one
HAKIT_DISCOVERY(kDiscoveryPayload,
    HA_BEGIN("Pool Monitor", "SenMorgan (DIY)", "Pool Monitor (2x DS18B20 + BME280)", "ESP-01")
    HA_SENSOR(upper_water_temperature,  HA_NAME("Upper water temperature")  HA_MEASUREMENT("temperature", "°C", 1))
    HA_SENSOR(bottom_water_temperature, HA_NAME("Bottom water temperature") HA_MEASUREMENT("temperature", "°C", 1))
    HA_SENSOR(air_temperature,          HA_NAME("Air temperature")          HA_MEASUREMENT("temperature", "°C", 1))
    HA_SENSOR(air_humidity,             HA_NAME("Air humidity")             HA_MEASUREMENT("humidity", "%", 0))
    HA_SENSOR(air_pressure,             HA_NAME("Air pressure")             HA_MEASUREMENT("atmospheric_pressure", "hPa", 0))
    HA_SENSOR(battery,                                                      HA_MEASUREMENT("battery", "%", 0))
    HA_SENSOR(battery_voltage,          HA_NAME("Battery voltage")          HA_MEASUREMENT("voltage", "mV", 0) HA_DIAGNOSTIC)
    HA_SENSOR(battery_voltage_rest,     HA_NAME("Battery rest voltage")     HA_MEASUREMENT("voltage", "mV", 0) HA_DIAGNOSTIC)
    HA_SENSOR(sleep_interval,           HA_NAME("Sleep interval") HA_DEV_CLA("duration") HA_UNIT("s") HA_PRECISION(0) HA_DIAGNOSTIC)
    HA_SENSOR(sensor_status,            HA_NAME("Sensor status") HA_ENUM(POOL_SENSOR_STATUS_OPS) HA_DIAGNOSTIC)
    HA_SWITCH(light,                    HA_NAME("Light"))
    HA_SWITCH(sleep_mode,               HA_NAME("Sleep mode") HA_CONFIG HA_ICON("mdi:sleep"))
    HA_END);
