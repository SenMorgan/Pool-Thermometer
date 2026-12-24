/**
 * @file pool_logic.h
 * @brief Hardware-independent decision logic of the firmware.
 *
 * Must not include Arduino or board headers: it is unit-tested on the host
 * with "pio test -e native".
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace pool
{

    /**
     * @brief Check a DS18B20 reading before publishing it.
     * Rejects -127 (disconnected / CRC error), exactly 85.0 (power-on reset value,
     * conversion was not completed), NaN and anything out of the sensor range.
     */
    bool ds18b20_reading_valid(float temp_c);

    /**
     * @brief Inclusive range check that is false for NaN
     */
    bool in_range(float v, float lo, float hi);

    /**
     * @brief Average raw VCC samples, then apply the calibration once
     *
     * @return Rounded voltage in mV, 0 if there are no samples
     */
    int vcc_average_mv(const uint16_t *raw_mv, uint8_t count, float coef, float offset_mv);

    /**
     * @brief Deep sleep duration in microseconds without 32-bit overflow
     */
    uint64_t sleep_duration_us(uint32_t seconds);

    /**
     * @brief Milliseconds left of duration_ms started at start_ms, 0 if it has elapsed.
     * Safe across a millis() overflow.
     */
    uint32_t remaining_ms(uint32_t start_ms, uint32_t now_ms, uint32_t duration_ms);

    /**
     * @brief Battery state of charge from its open-circuit voltage (18650 Li-ion
     * table, linear interpolation), clamped to 0-100 %
     */
    int soc_from_mv(int ocv_mv);

    /**
     * @brief Estimate the open-circuit voltage from a reading taken under a known
     * small current: add back I * R(T), R(T) = R25 * (1 + coef * (25 - T)).
     * T is clamped to [-20, 45] C; NaN (no BME280) is treated as 25 C.
     */
    int ocv_estimate_mv(int measured_mv, float temp_c, uint16_t current_ma, uint16_t r25_mohm, float r_temp_coef);

    /**
     * @brief Exponential moving average
     */
    float ema(float prev, float sample, float alpha);

    /**
     * @brief Sleep tier for a voltage, without hysteresis (0 = shortest interval)
     */
    uint8_t sleep_tier_for_mv(int ocv_mv);

    /**
     * @brief Next sleep tier: longer at once, shorter only with SLEEP_TIER_HYST_MV margin
     */
    uint8_t next_sleep_tier(uint8_t current_tier, int ocv_mv);

    /**
     * @brief Deep sleep interval of a tier in seconds (out of range: the longest)
     */
    uint32_t sleep_tier_seconds(uint8_t tier);

    /**
     * @brief Sleep after fail_streak consecutive wakes without a delivered state document.
     * The first failure doesn't lengthen the sleep (3-4 % of the wakes are lost in normal
     * operation), every further one doubles it, up to max_s.
     */
    uint32_t sleep_with_backoff(uint32_t base_s, uint8_t fail_streak, uint32_t max_s);

    /**
     * @brief The coming deep sleep in seconds, always MIN_SLEEP_TIME_S .. MAX_SLEEP_TIME_S
     *
     * @param min_once sleep only MIN_SLEEP_TIME_S, whatever the battery tier
     */
    uint32_t next_sleep_seconds(uint8_t tier, uint8_t fail_streak, bool min_once);

    /**
     * @brief Age of something at the next wake, saturating
     */
    uint32_t age_after_sleep(uint32_t age_s, uint32_t awake_ms, uint32_t sleep_s);

    /**
     * @brief DS18B20 ROM address from its 64-bit setting, most significant byte first
     */
    void rom_from_u64(uint64_t rom, uint8_t out[8]);

    /**
     * @brief Commands received on the retained light/set and sleep_mode/set topics
     */
    enum class Command : uint8_t
    {
        LightOn,
        LightOff,
        SleepOn,
        SleepOff
    };

    /**
     * @brief Light and sleep state, rebuilt from retained commands on every wake
     */
    struct ControlState
    {
        bool light_on = false;
        bool sleep_enabled = true;
        // Sleep is off only because the light is on: turn it back on with the light off
        bool sleep_disabled_by_light = false;
    };

    /**
     * @brief Side effects the firmware must perform after a command
     */
    struct ControlActions
    {
        bool light_changed = false;       // write LIGHT_PIN and publish state/light
        bool publish_sleep_state = false; // publish state/sleep
        bool bme_normal_mode = false;     // switch BME280 to normal mode
        bool go_sleep = false;            // go to deep sleep now
    };

    /**
     * @brief Apply a command to the state. A repeated command is a no-op, so the
     * broker can redeliver retained commands on every (re)subscription.
     */
    ControlActions apply_command(ControlState &s, Command c);

    /**
     * @brief Low-battery cutoff: light off and sleep on, whoever turned sleep off.
     * No-op in the normal sleep cycle. For every action the caller must also overwrite
     * the matching retained command, or it undoes the cutoff on the next wake.
     */
    ControlActions apply_low_battery(ControlState &s);

    /**
     * @brief The state as last sent to the broker: bit 0 light on, bit 1 sleep enabled
     */
    uint8_t control_bits(const ControlState &s);

    /**
     * @brief Parse a command payload: only exactly "1" or "0" is accepted
     *
     * @return false for anything else (empty retained payload, "ON", "true"...)
     */
    bool parse_on_off(const uint8_t *payload, unsigned int len, bool &on);

    /**
     * @brief CRC-32 (IEEE, reflected) over data, can be called chunk by chunk.
     * Start with 0xFFFFFFFF and finish with crc32_final().
     */
    uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len);
    uint32_t crc32_final(uint32_t crc);

    /**
     * @brief Whether the retained discovery config must be (re)published.
     * Skipped only on a deep-sleep wake with valid RTC memory holding the CRC of
     * the same payload, i.e. it is sent on a cold boot and after any change.
     * It is also refreshed every refresh_wakes wakes, in case the broker lost its
     * retained messages or the device was deleted in HA.
     */
    bool discovery_needed(bool deep_sleep_wake, bool rtc_valid, uint32_t stored_crc, uint32_t current_crc,
                          uint32_t wakes_since_publish, uint32_t refresh_wakes);

    /**
     * @brief Whether the access point kept in RTC memory can be used to connect without
     * a scan, together with the IP address leased there.
     *
     * @param channel 1-13, 0 = nothing cached
     * @param lease_left_s time left before the DHCP lease has to be renewed
     */
    bool wifi_cache_usable(bool rtc_valid, uint8_t channel, uint32_t lease_left_s);

    /**
     * @brief Lease time left at the next wake, 0 if it is used up
     *
     * @param awake_ms time awake in this cycle
     * @param sleep_s the coming deep sleep
     */
    uint32_t lease_left_after_sleep(uint32_t lease_left_s, uint32_t awake_ms, uint32_t sleep_s);

    /**
     * @brief WiFi.RSSI() returns 31 on error, a valid value is negative
     */
    bool rssi_valid(int rssi);

} // namespace pool
