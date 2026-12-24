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

#include "def.h"

#define RTC_DATA_MAGIC  0x504F4F34UL // "POO4", change it together with the struct layout
// Offset in 4-byte blocks: blocks 0-31 are used by eboot for OTA updates
#define RTC_DATA_OFFSET 32

struct RtcDataLegacy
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
    uint8_t reserved;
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
static_assert(sizeof(RtcDataLegacy) % 4 == 0, "RtcDataLegacy size must be a multiple of 4 bytes");

#define RTC_BLOB_MAGIC   0x504F4F35UL // "POO5"
#define RTC_BLOB_VERSION 1            // change it together with the struct layout
#define RTC_BLOB_BYTES   128          // blocks 32-63
#define RTC_GUARD_BLOCK  64           // blocks 64-69, see boot_guard.h
#define RTC_GUARD_BYTES  24

namespace pool
{

    // published_controls: bit 0 light on, bit 1 sleep enabled, as last sent to the broker;
    // bits 4 and 5: the matching one is not known
    static constexpr uint8_t CONTROLS_UNKNOWN = 0x30;

    /**
     * @brief Kept across deep sleep as a kit blob (16-byte header with a CRC). Used only after a
     * deep-sleep wake; anything else is a cold boot.
     */
    struct RtcData
    {
        uint32_t awake_ms;          // millis() just before the previous deep sleep
        uint32_t discovery_crc;     // CRC of the last successfully published discovery
        uint32_t discovery_age_s;   // seconds since that publish
        float ocv_ema_mv;           // smoothed battery OCV estimate, 0 = none yet
        float air_temp_c;           // BME280 temperature of the previous wake, NaN = none
        uint8_t sleep_tier;         // current adaptive sleep tier
        uint8_t fail_streak;        // consecutive wakes without a delivered state document
        uint8_t published_controls; // see CONTROLS_UNKNOWN
        uint8_t wifi_channel;       // of the last access point, 0 = no cache
        uint8_t wifi_bssid[6];
        // Published by the debug build only. Reasons: SDK disconnect reason, 0 = none reported,
        // 255 = joined the access point but got no IP address
        uint8_t fast_fails;       // failed connects without a scan since a cold boot
        uint8_t fast_fail_reason; // the last of them
        uint8_t wifi_fails;       // failed wakes since a cold boot
        uint8_t wifi_fail_reason; // the last of them
        uint16_t sentinel_ms;     // previous wake: sentinel sent -> echo seen, 0xFFFF = no echo
        // DHCP lease of the last connect with a scan, reused until its renewal time
        uint32_t ip, gateway, netmask, dns;
        uint32_t lease_left_s;      // time left before the lease has to be renewed
        uint8_t rescue_pending;     // an OTA window is owed since the last power-on or update
        uint8_t brokerless_wakes;   // consecutive wakes with WiFi but without the broker
        uint8_t skip_air_wakes;     // BME280 hung: leave it alone for so many wakes
        uint8_t reserved;
    };

    static_assert(sizeof(RtcData) + 16 <= RTC_BLOB_BYTES, "RtcData does not fit the RTC blob");
    static_assert(32 + RTC_BLOB_BYTES / 4 <= RTC_GUARD_BLOCK, "the RTC ranges overlap");

} // namespace pool

#endif // POOL_THERMOMETER_RTC_DATA_H
