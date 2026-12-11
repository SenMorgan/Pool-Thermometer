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

#define RTC_DATA_MAGIC  0x504F4F4CUL // "POOL"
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
    uint32_t sleep_tier_published; // tier last published to sleep_time, UINT32_MAX = none
};

// rtcUserMemoryRead/Write work in whole 4-byte blocks
static_assert(sizeof(RtcData) % 4 == 0, "RtcData size must be a multiple of 4 bytes");

#endif // POOL_THERMOMETER_RTC_DATA_H
