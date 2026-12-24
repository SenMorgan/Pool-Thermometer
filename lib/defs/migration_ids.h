/**
 * @file migration_ids.h
 * @brief Entity ids of the 1.x firmware, kept so that history and statistics continue.
 *
 * Permanent: Home Assistant applies def_ent_id again whenever a deleted device is announced
 * again, so removing a line later would silently rename the entity (docs/EXPERIMENTS.md e9 of
 * ha-device-kit). The leading comma is required by the kit's HA_OID() macro.
 */

#ifndef POOL_THERMOMETER_MIGRATION_IDS_H
#define POOL_THERMOMETER_MIGRATION_IDS_H

#define HA_OID_upper_water_temperature  , "pool_monitor_upper_water_temperature"
#define HA_OID_bottom_water_temperature , "pool_monitor_bottom_water_temperature"
#define HA_OID_air_temperature          , "pool_monitor_air_temperature"
#define HA_OID_air_humidity             , "pool_monitor_air_humidity"
#define HA_OID_air_pressure             , "pool_monitor_air_pressure"
#define HA_OID_battery                  , "pool_monitor_battery_soc"
#define HA_OID_battery_voltage          , "pool_monitor_battery_voltage"
#define HA_OID_battery_voltage_rest     , "pool_monitor_battery_voltage_rest"
#define HA_OID_sleep_interval           , "pool_monitor_sleep_interval"
#define HA_OID_rssi                     , "pool_monitor_wi_fi_signal"
#define HA_OID_light                    , "pool_monitor_light"
#define HA_OID_sleep_mode               , "pool_monitor_sleep_mode"

#endif // POOL_THERMOMETER_MIGRATION_IDS_H
