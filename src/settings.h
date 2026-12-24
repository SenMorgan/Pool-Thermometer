/**
 * @file settings.h
 * @brief Settings from platformio_override.ini. An empty mandatory one stops the build.
 */

#ifndef POOL_THERMOMETER_SETTINGS_H
#define POOL_THERMOMETER_SETTINGS_H

#include <hakit/config_check.h>

#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASSWORD
#define WIFI_PASSWORD ""
#endif
#ifndef MQTT_HOST
#define MQTT_HOST ""
#endif
#ifndef MQTT_PORT
#define MQTT_PORT 0
#endif
#ifndef MQTT_PASSWORD
#define MQTT_PASSWORD ""
#endif
#ifndef OTA_PASSWORD
#define OTA_PASSWORD ""
#endif
// ROM addresses of the water probes, family code (0x28) in the most significant byte
#ifndef DS18B20_UPPER_ROM
#define DS18B20_UPPER_ROM 0ULL
#endif
#ifndef DS18B20_BOTTOM_ROM
#define DS18B20_BOTTOM_ROM 0ULL
#endif

// Calibration of one unit: mV = raw * VCC_CORR_COEFFICIENT + VCC_CORR_OFFSET_MV
#ifndef VCC_CORR_COEFFICIENT
#define VCC_CORR_COEFFICIENT 1.0
#endif
#ifndef VCC_CORR_OFFSET_MV
#define VCC_CORR_OFFSET_MV 0.0
#endif
// Added to every valid reading of the bottom probe
#ifndef BOTTOM_WATER_OFFSET_C
#define BOTTOM_WATER_OFFSET_C 0.0
#endif

HAKIT_REQUIRE_STRING(WIFI_SSID);
HAKIT_REQUIRE_STRING(WIFI_PASSWORD);
HAKIT_REQUIRE_STRING(MQTT_HOST);
HAKIT_REQUIRE_NONZERO(MQTT_PORT);
HAKIT_REQUIRE_STRING(MQTT_PASSWORD);
HAKIT_REQUIRE_STRING(OTA_PASSWORD);
HAKIT_REQUIRE_NONZERO(DS18B20_UPPER_ROM);
HAKIT_REQUIRE_NONZERO(DS18B20_BOTTOM_ROM);
static_assert(DS18B20_UPPER_ROM != DS18B20_BOTTOM_ROM, "DS18B20_UPPER_ROM and DS18B20_BOTTOM_ROM are the same probe");

#endif // POOL_THERMOMETER_SETTINGS_H
