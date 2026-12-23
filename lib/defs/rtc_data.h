/**
 * @file rtc_data.h
 * @brief Data kept in RTC user memory across deep sleep.
 *
 * RTC user memory survives deep sleep but not a power loss, so the content
 * is only trusted when the magic matches (and only after a deep-sleep wake).
 */

#ifndef POOL_THERMOMETER_RTC_DATA_H
#define POOL_THERMOMETER_RTC_DATA_H

#include <stdint.h>

#define RTC_DATA_MAGIC  0x504F4F34UL // "POO4", change it together with the struct layout
// Offset in 4-byte blocks: blocks 0-31 are used by eboot for OTA updates
#define RTC_DATA_OFFSET 32

struct RtcData
{
    uint32_t magic;
    uint32_t awake_ms;      // millis() just before the previous deep sleep
    uint32_t discovery_crc; // CRC32 of the last successfully published discovery payload
    uint32_t discovery_age; // wakes since the last successful discovery publish
    float ocv_ema_mv;       // smoothed battery OCV estimate, 0 = none yet
    float air_temp_c;       // BME280 temperature of the previous wake, NaN = none
    uint32_t sleep_tier;    // current adaptive sleep tier
    uint8_t wifi_bssid[6];  // access point of the last connection, to skip the scan
    uint8_t wifi_channel;   // its channel, 0 = none
    uint8_t debug_variant;  // debug build: 1 = left the access point before the last sleep
    // Published by the debug build only. Reasons: SDK disconnect reason, 0 = none reported,
    // 255 = joined the access point but got no IP address
    uint8_t fast_fails;       // failed connects without a scan since a cold boot
    uint8_t fast_fail_reason; // the last of them
    uint8_t wifi_fails;       // failed wakes since a cold boot
    uint8_t wifi_fail_reason; // the last of them
    // DHCP lease of the last connect with a scan, reused until its renewal time
    uint32_t ip;
    uint32_t gateway;
    uint32_t netmask;
    uint32_t dns;
    uint32_t lease_left_s; // time left before the lease has to be renewed
};

// rtcUserMemoryRead/Write work in whole 4-byte blocks
static_assert(sizeof(RtcData) % 4 == 0, "RtcData size must be a multiple of 4 bytes");

#endif // POOL_THERMOMETER_RTC_DATA_H
