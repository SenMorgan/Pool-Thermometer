/**
 * @file wake_cycle.h
 * @brief One wake of the board, from the first line of setup() to deep sleep.
 *
 * Everything the firmware decides is here and runs on the host (testing/fake_hal.h). What decides
 * the battery life: an ordinary wake sends two messages (sentinel, state document) and sleeps as
 * soon as the sentinel comes back, because the broker delivers the retained commands before it.
 *
 * Every path ends in deepSleep(): in goSleep(), or in onWatchdog() if something hangs.
 */

#pragma once

#include <stdio.h>
#include <string.h>

#include "def.h"
#include "migration_ids.h"

#include <hakit/discovery.h>
#include <hakit/discovery_macros.h>
#include <hakit/discovery_schedule.h>
#include <hakit/inbox.h>
#include <hakit/json_state.h>
#include <hakit/parse.h>
#include <hakit/persist.h>
#include <hakit/reconnect_policy.h>

#include "boot_guard.h"
#include "hal.h"
#include "pool_logic.h"
#include "rtc_data.h"
#include "state_doc.h"

namespace pool
{

    struct Settings
    {
        const char *mqtt_host = "";
        uint16_t mqtt_port = 0;
        const char *mqtt_password = "";
        const char *discovery = nullptr; // PROGMEM
        size_t discovery_length = 0;
        float bottom_offset_c = 0;
        bool debug_topics = false; // timing measurements, costs awake time
    };

    template <class Client, class Sock>
    class WakeCycle : public HalEvents
    {
    public:
        WakeCycle(Hal &hal, Client &mqtt, Sock &sock, hakit::Storage &rtc, hakit::Storage &guard,
                  const Settings &settings)
            : hal_(hal), mqtt_(mqtt), sock_(sock), storage_(rtc), guard_(guard), settings_(settings)
        {
            hal_.setEvents(this);
        }

        bool asleep() const { return asleep_; }
        const ControlState &control() const { return control_; }
        const RtcData &rtc() const { return rtc_; }

        void setup()
        {
            hal_.setLight(false);
            mode_ = guard_.begin();
            reason_ = hal_.restartReason(); // on every boot: reading it removes the crash mark
            hal_.armWatchdog(SETUP_TIMEOUT_MS);
            vcc_rest_mv_ = hal_.readVccMv(); // before WiFi starts
            if (mode_ != BootGuard::Mode::Normal)
                return safeBoot();

            loadRtc();
            updateBattery();

            if (!connectWifi())
            {
                if (!asleep_)
                {
                    failedWake();
                    goSleep();
                }
                return;
            }

            mqtt_.setServer(settings_.mqtt_host, settings_.mqtt_port);
            mqtt_.setSocketTimeout(MQTT_TIMEOUT_S);
            mqtt_.setBufferSize(MQTT_BUFFER_BYTES);
            previous_sentinel_ms_ = rtc_.sentinel_ms;
            rtc_.sentinel_ms = 0xFFFF;
            if (!openSession(true))
                return brokerFailed();
            if (settings_.debug_topics)
                publishDebug();
            if (!updateDiscovery())
                return brokerFailed();
            sendState();

            if (takeRescueWindow())
                holdForOta();
        }

        void loop()
        {
            if (asleep_)
                return;
            if (ota_begun_)
                hal_.otaHandle();
            if (mode_ != BootGuard::Mode::Normal)
            {
                if (!holding())
                    goSleep();
                return;
            }

            // Nothing is read before this point: the wait for the commands starts here
            if (!reading_)
            {
                reading_ = true;
                reading_from_ = hal_.now();
            }
            const bool up = mqtt_.loop();
            handleMessages();
            if (asleep_)
                return;
            lowBatteryCutoff();
            if (asleep_)
                return;

            if (!stable_ && hal_.now() >= STABLE_AWAKE_MS)
            {
                stable_ = true;
                guard_.healthy();
            }

            if (control_.sleep_enabled)
                sleepWhenDone(up);
            else
                stayAwake(up);
        }

        /**
         * @brief MQTT callback: only queues, loop() acts
         */
        void onMessage(const char *topic, const uint8_t *payload, size_t length)
        {
            inbox_.push(topic, payload, length);
        }

        // ArduinoOTA waits without a timeout if the sender disappears. The new image becomes active
        // only after the last byte, so a forced sleep leaves the old one
        void onOtaStart() override
        {
            hal_.setLight(false);
            phase_ = Phase::Ota;
            hal_.armWatchdog(OTA_TIMEOUT_MS);
        }

        void onOtaEnd(bool success) override
        {
            hal_.disarmWatchdog();
            phase_ = Phase::Other;
            if (success)
            {
                guard_.planRestart();
                return;
            }
            hal_.setLight(control_.light_on);
            if (control_.sleep_enabled)
                hal_.armWatchdog(RESCUE_WINDOW_MS + SETUP_TIMEOUT_MS);
        }

        // Something hangs: sleep now, the next wake starts from scratch
        void onWatchdog() override
        {
            if (asleep_)
                return;
            asleep_ = true;
            if (mode_ != BootGuard::Mode::Normal)
            {
                guard_.safeSleep();
                hal_.deepSleep(MAX_SLEEP_TIME_S);
                return;
            }
            // A known cause is dealt with. After any other one the boot counts as crashed, so a
            // firmware that hangs on every wake still ends in the OTA window
            if (phase_ == Phase::Air)
                rtc_.skip_air_wakes = AIR_SKIP_WAKES;
            if (phase_ != Phase::Other)
                guard_.healthy();
            if (phase_ == Phase::Ota)
                min_once_ = true; // the next attempt soon
            else
                failedWake();
            const uint32_t sleep_s = sleepSeconds();
            saveRtc(sleep_s);
            hal_.deepSleep(sleep_s);
        }

    private:
        enum class Phase : uint8_t
        {
            Other,
            Air, // a BME280 lost at the wrong moment hangs its library
            Ota
        };

        // ------------------------------------------------------------ start of the wake

        /**
         * @brief The last boots all crashed: touch nothing but WiFi and OTA, and mostly sleep
         */
        void safeBoot()
        {
            hakit::eraseStorage(storage_); // in case its content is what crashes the firmware
            if (mode_ == BootGuard::Mode::SafeWindow && vcc_rest_mv_ >= LIGHT_CUTOFF_MV)
            {
                hal_.wifiBegin(nullptr);
                if (hal_.wifiWait(WIFI_TIMEOUT_MS))
                    return holdForOta();
            }
            goSleep();
        }

        void loadRtc()
        {
            const bool woke = hal_.deepSleepWake();
            const bool ok = hakit::loadBlob(storage_, RTC_BLOB_MAGIC, RTC_BLOB_VERSION, rtc_) == hakit::LoadResult::Ok;
            if (!ok)
                hakit::eraseStorage(storage_); // a foreign blob would refuse the next write
            rtc_valid_ = woke && ok;
            if (!rtc_valid_)
            {
                memset(&rtc_, 0, sizeof rtc_);
                rtc_.air_temp_c = NAN;
                rtc_.published_controls = CONTROLS_UNKNOWN;
            }

            // Somebody switched the board on, pressed reset or updated it. Not after a crash
            const bool expected = strcmp(reason_, "power_on") == 0 || strcmp(reason_, "external") == 0 ||
                                  (strcmp(reason_, "software") == 0 && guard_.restartWasPlanned());
            anomaly_ = woke ? !ok : !expected;
            if (!woke && expected)
                rtc_.rescue_pending = RESCUE_WINDOW_MS > 0;
        }

        /**
         * @brief Sleep tier from the battery at rest. The boot current is added back with the air
         * temperature of the previous wake
         */
        void updateBattery()
        {
            const int ocv = ocv_estimate_mv(vcc_rest_mv_, rtc_.air_temp_c, BOOT_CURRENT_MA,
                                            BATTERY_R25_MOHM, BATTERY_R_TEMP_COEF);
            if (rtc_valid_ && rtc_.ocv_ema_mv > 0)
            {
                rtc_.ocv_ema_mv = ema(rtc_.ocv_ema_mv, ocv, BATTERY_EMA_ALPHA);
                rtc_.sleep_tier = next_sleep_tier(rtc_.sleep_tier, lroundf(rtc_.ocv_ema_mv));
            }
            else
            {
                rtc_.ocv_ema_mv = ocv; // no history, no hysteresis
                rtc_.sleep_tier = sleep_tier_for_mv(ocv);
            }
        }

        /**
         * @brief Start WiFi, start the sensors and prepare the discovery meanwhile, wait for WiFi.
         * If the cached access point doesn't answer, forget it and connect with a scan and DHCP
         */
        bool connectWifi()
        {
            cached_ip_ = wifi_cache_usable(rtc_valid_, rtc_.wifi_channel, rtc_.lease_left_s);
            const uint32_t started = hal_.now();
            if (cached_ip_)
            {
                WifiLease l;
                memcpy(l.bssid, rtc_.wifi_bssid, sizeof l.bssid);
                l.channel = rtc_.wifi_channel;
                l.ip = rtc_.ip;
                l.gateway = rtc_.gateway;
                l.netmask = rtc_.netmask;
                l.dns = rtc_.dns;
                l.renew_s = rtc_.lease_left_s;
                hal_.wifiBegin(&l);
            }
            else
            {
                rtc_.wifi_channel = 0;
                hal_.wifiBegin(nullptr);
            }

            startSensors();
            if (asleep_)
                return false;
            char serial[13];
            hal_.serialNumber(serial);
            discovery_ = hakit::makeDiscoverySource(HA_TOPIC_DISCOVERY, settings_.discovery,
                                                    settings_.discovery_length, serial);
            discovery_crc_ = hakit::discoveryCrc(discovery_);

            if (cached_ip_)
            {
                if (hal_.wifiWait(remaining_ms(started, hal_.now(), WIFI_FAST_TIMEOUT_MS)))
                {
                    wifi_ready_ms_ = hal_.now();
                    return !asleep_;
                }
                rtc_.fast_fails++;
                rtc_.fast_fail_reason = hal_.wifiFailReason();
                rtc_.wifi_channel = 0;
                cached_ip_ = false;
                if (asleep_)
                    return false;
                hal_.wifiBegin(nullptr);
            }
            if (!hal_.wifiWait(WIFI_TIMEOUT_MS))
            {
                rtc_.wifi_fails++;
                rtc_.wifi_fail_reason = hal_.wifiFailReason();
                return false;
            }
            wifi_ready_ms_ = hal_.now();
            WifiLease l;
            hal_.wifiCurrent(l);
            memcpy(rtc_.wifi_bssid, l.bssid, sizeof rtc_.wifi_bssid);
            rtc_.wifi_channel = l.channel;
            rtc_.ip = l.ip;
            rtc_.gateway = l.gateway;
            rtc_.netmask = l.netmask;
            rtc_.dns = l.dns;
            rtc_.lease_left_s = l.renew_s < WIFI_CACHE_MAX_S ? l.renew_s : WIFI_CACHE_MAX_S;
            return !asleep_;
        }

        void startSensors()
        {
            const bool with_air = rtc_.skip_air_wakes == 0;
            if (!with_air)
                rtc_.skip_air_wakes--;
            phase_ = with_air ? Phase::Air : Phase::Other;
            hal_.armWatchdog(SENSOR_TIMEOUT_MS);
            hal_.sensorsBegin(with_air);
            if (asleep_)
                return;
            conversion_started_ = hal_.now();
            conversion_fresh_ = true;
            phase_ = Phase::Other;
            hal_.armWatchdog(remaining_ms(0, hal_.now(), SETUP_TIMEOUT_MS));
        }

        // ------------------------------------------------------------ broker

        /**
         * @param sentinel send a message to ourselves behind the subscription: when it comes back,
         * all retained commands have been delivered
         */
        bool openSession(bool sentinel)
        {
            // No will: the board is offline most of the time, the sensors expire instead
            if (!mqtt_.connect(HAKIT_SLUG, HAKIT_SLUG, settings_.mqtt_password))
                return false;
            if (!mqtt_.subscribe(HA_SUB_COMMANDS))
            {
                sock_.stop();
                return false;
            }
            if (!sentinel)
                return true;
            snprintf(nonce_, sizeof nonce_, "%08lx", (unsigned long)hal_.random());
            sentinel_sent_ = hal_.now();
            return publish(HA_TOPIC_SET(sync), nonce_, false);
        }

        /**
         * @brief A failed publish may have left half a packet behind: the connection is closed
         */
        bool publish(const char *topic, const char *payload, bool retain)
        {
            if (!mqtt_.connected())
                return false;
            if (mqtt_.publish(topic, reinterpret_cast<const uint8_t *>(payload), strlen(payload), retain))
                return true;
            sock_.stop();
            return false;
        }

        /**
         * @brief WiFi works, the broker doesn't. If that lasts, the reason may be a wrong setting
         * in this firmware: open the OTA window now and then
         */
        void brokerFailed()
        {
            if (asleep_)
                return;
            failedWake();
            rtc_.wifi_channel = 0; // the cached IP address may be wrong: use DHCP next time
            bool open = takeRescueWindow();
            rtc_.brokerless_wakes++;
            if (rtc_.brokerless_wakes == BROKERLESS_WINDOW_FIRST)
                open = open || vcc_rest_mv_ >= LIGHT_CUTOFF_MV;
            else if (rtc_.brokerless_wakes >= BROKERLESS_WINDOW_FIRST + BROKERLESS_WINDOW_EVERY)
            {
                rtc_.brokerless_wakes = BROKERLESS_WINDOW_FIRST;
                open = open || vcc_rest_mv_ >= LIGHT_CUTOFF_MV;
            }
            if (open)
                holdForOta();
            else
                goSleep();
        }

        /**
         * @brief Publish the discovery document if it is new, changed or a day old
         *
         * @return false if the broker is gone
         */
        bool updateDiscovery()
        {
            rtc_.brokerless_wakes = 0;
            const bool same = rtc_valid_ && rtc_.discovery_crc == discovery_crc_;
            if (!hakit::discoveryNeeded(rtc_valid_, rtc_.discovery_crc, discovery_crc_, rtc_.discovery_age_s,
                                        DISCOVERY_REFRESH_S))
                return true;
            // A failed one is repeated on the next wake; the values of this wake still go out
            if (!hakit::publishDiscovery(mqtt_, sock_, discovery_))
                return !asleep_ && openSession(true);

            rtc_.discovery_crc = discovery_crc_;
            rtc_.discovery_age_s = 0;
            rtc_.published_controls = CONTROLS_UNKNOWN;
            discovery_sent_ = hal_.now();
            settle_ = true;
            // Home Assistant may have missed this state: send the next one soon. Not after a
            // crash or with an unreadable RTC memory: a lasting fault must not shorten the sleeps
            min_once_ = !same && !anomaly_;
            return true;
        }

        void publishControl(bool light)
        {
            const bool on = light ? control_.light_on : control_.sleep_enabled;
            const uint8_t bit = light ? 1 : 2;
            if (!publish(light ? HA_TOPIC_CONTROL_STATE(light) : HA_TOPIC_CONTROL_STATE(sleep_mode), on ? "ON" : "OFF", true))
                return;
            rtc_.published_controls &= ~(bit | bit << 4);
            if (on)
                rtc_.published_controls |= bit;
        }

        void publishChangedControls()
        {
            const uint8_t differs = rtc_.published_controls ^ control_bits(control_);
            for (uint8_t bit = 1; bit <= 2; bit++)
                if (differs & (bit | bit << 4))
                    publishControl(bit == 1);
        }

        void sendState()
        {
            if (conversion_fresh_)
                hal_.wait(remaining_ms(conversion_started_, hal_.now(), DS18B20_CONVERSION_MS));
            else
                hal_.sensorsRequest();
            conversion_fresh_ = false;

            vcc_mv_ = hal_.readVccMv();
            RawReadings raw;
            hal_.readSensors(raw);
            if (settle_)
                hal_.wait(remaining_ms(discovery_sent_, hal_.now(), DISCOVERY_SETTLE_MS));
            settle_ = false;
            if (asleep_)
                return;

            StateValues v;
            v.rssi_dbm = hal_.rssi();
            v.restart_reason = reason_;
            v.awake_ms_valid = rtc_valid_;
            v.awake_ms = rtc_.awake_ms;
            v.readings = validated(raw, settings_.bottom_offset_c);
            v.battery_percent = soc_from_mv(lroundf(rtc_.ocv_ema_mv));
            v.battery_mv = vcc_mv_;
            v.battery_rest_mv = vcc_rest_mv_;
            v.sleep_interval_s = next_sleep_seconds(rtc_.sleep_tier, 0, min_once_);
            if (!isnan(v.readings.air_temp_c))
                rtc_.air_temp_c = v.readings.air_temp_c;

            char json[STATE_JSON_BYTES];
            hakit::JsonState doc(json, sizeof json);
            last_publish_ = hal_.now();
            if (write_state_json(doc, v) && publish(HA_TOPIC_STATE, json, false))
            {
                rtc_.fail_streak = 0;
                failed_ = false;
            }
            else
                failedWake();
        }

        void publishDebug()
        {
            char text[24];
            const auto number = [&](const char *topic, uint32_t value)
            {
                snprintf(text, sizeof text, "%lu", (unsigned long)value);
                publish(topic, text, false);
            };
            if (rtc_valid_)
            {
                number(HAKIT_SLUG "/debug/awake_ms", rtc_.awake_ms); // of the previous wake
                number(HAKIT_SLUG "/debug/sentinel_ms", previous_sentinel_ms_);
            }
            number(HAKIT_SLUG "/debug/wifi_fast", cached_ip_);
            number(HAKIT_SLUG "/debug/lease_left_s", rtc_.lease_left_s);
            number(HAKIT_SLUG "/debug/wifi_joined_ms", hal_.wifiJoinedMs());
            number(HAKIT_SLUG "/debug/wifi_ready_ms", wifi_ready_ms_);
            number(HAKIT_SLUG "/debug/fail_streak", rtc_.fail_streak);
            // count:reason of the failures without a scan / of the failed wakes
            snprintf(text, sizeof text, "%u:%u/%u:%u", rtc_.fast_fails, rtc_.fast_fail_reason, rtc_.wifi_fails,
                     rtc_.wifi_fail_reason);
            publish(HAKIT_SLUG "/debug/wifi_fails", text, false);
        }

        // ------------------------------------------------------------ commands

        void handleMessages()
        {
            typename Queue::Message m;
            while (!asleep_ && inbox_.pop(m))
            {
                if (strcmp(m.topic, HA_TOPIC_SET(sync)) == 0)
                {
                    if (!sentinel_seen_ && strcmp(m.payload, nonce_) == 0)
                    {
                        sentinel_seen_ = true;
                        const uint32_t ms = hal_.now() - sentinel_sent_;
                        rtc_.sentinel_ms = ms < 0xFFFF ? ms : 0xFFFE;
                    }
                    continue;
                }
                const bool light = strcmp(m.topic, HA_TOPIC_SET(light)) == 0;
                if (!light && strcmp(m.topic, HA_TOPIC_SET(sleep_mode)) != 0)
                    continue;

                const bool held = !control_.sleep_enabled;
                bool on;
                ControlActions a;
                if (hakit::parseOnOff(reinterpret_cast<const uint8_t *>(m.payload), m.length, on))
                    a = apply_command(control_, light ? (on ? Command::LightOn : Command::LightOff)
                                                      : (on ? Command::SleepOn : Command::SleepOff));
                perform(a);
                // While somebody is watching, every command is answered, also a refused one. A
                // retained command that changes nothing on an ordinary wake costs no message
                if (held && !asleep_ && !(light ? a.light_changed : a.publish_sleep_state))
                    publishControl(light);
            }
        }

        void perform(const ControlActions &a)
        {
            if (a.light_changed)
            {
                hal_.setLight(control_.light_on);
                publishControl(true);
            }
            if (a.bme_normal_mode)
                hal_.bmeNormalMode();
            if (a.publish_sleep_state)
                publishControl(false);
            if (a.go_sleep)
                goSleep();
        }

        /**
         * @brief Light off and sleep on, and overwrite the retained commands, so they don't undo
         * it on the next wake
         */
        void lowBatteryCutoff()
        {
            if (vcc_mv_ <= 0 || vcc_mv_ >= LIGHT_CUTOFF_MV)
                return;
            const ControlActions a = apply_low_battery(control_);
            if (a.light_changed)
                publish(HA_TOPIC_SET(light), "OFF", true);
            if (a.go_sleep)
                publish(HA_TOPIC_SET(sleep_mode), "ON", true);
            perform(a);
        }

        // ------------------------------------------------------------ awake or asleep

        void sleepWhenDone(bool up)
        {
            const uint32_t now = hal_.now();
            if (held_)
            {
                // The light went off: another command may follow
                held_ = false;
                lingering_ = true;
                linger_from_ = now;
                hal_.armWatchdog(RESCUE_WINDOW_MS + SETUP_TIMEOUT_MS);
            }
            if (lingering_)
            {
                if (now - linger_from_ < LIGHT_OFF_LINGER_MS)
                    return;
            }
            else if (!sentinel_seen_)
            {
                if (!up)
                    failedWake(); // nothing more will arrive
                else
                {
                    // One packet is read per loop(): don't sleep with commands left in the socket,
                    // but a broker that never stops sending can't keep the board awake
                    const uint32_t waited = now - reading_from_;
                    if (waited < COMMAND_WAIT_FALLBACK_MS || (waited < COMMAND_READ_LIMIT_MS && sock_.available() > 0))
                        return;
                }
            }
            if (!holding())
                goSleep();
        }

        void stayAwake(bool up)
        {
            const uint32_t now = hal_.now();
            if (!held_)
            {
                held_ = true;
                lingering_ = false;
                hal_.disarmWatchdog(); // somebody wants the board awake, an update may take long
                beginOta();
                link_was_up_ = true;
            }

            if (now - last_publish_ >= PUBLISH_INTERVAL_S * 1000UL)
            {
                last_publish_ = now;
                if (up)
                    sendState();
                else
                    vcc_mv_ = hal_.readVccMv(); // the cutoff has to work without the broker
            }

            // DHCP has to renew the lease from now on
            if (cached_ip_ && now / 1000 >= rtc_.lease_left_s)
            {
                cached_ip_ = false;
                hal_.wifiUseDhcp();
            }

            if (up)
            {
                link_was_up_ = true;
                return;
            }
            if (link_was_up_)
            {
                link_was_up_ = false;
                lost_at_ = now;
                reconnect_.succeeded();
                reconnect_.failed(now);
            }
            if (hal_.now() - lost_at_ >= SLEEP_AFTER_DISCONNECT_MS)
            {
                rtc_.wifi_channel = 0;
                goSleep();
            }
            else if (hal_.wifiUp() && reconnect_.due(hal_.now()))
            {
                if (openSession(false))
                {
                    link_was_up_ = true;
                    publishControl(true);
                    publishControl(false);
                }
                else
                    reconnect_.failed(hal_.now());
            }
        }

        /**
         * @brief The OTA window owed since the last power-on or update. Only with enough battery
         */
        bool takeRescueWindow()
        {
            const bool open = rtc_.rescue_pending && vcc_rest_mv_ >= LIGHT_CUTOFF_MV;
            rtc_.rescue_pending = 0;
            return open && !asleep_;
        }

        void holdForOta()
        {
            holding_ = true;
            hal_.armWatchdog(RESCUE_WINDOW_MS + SETUP_TIMEOUT_MS);
            beginOta();
        }

        bool holding() { return holding_ && hal_.now() < RESCUE_WINDOW_MS; }

        void beginOta()
        {
            if (!ota_begun_)
                hal_.otaBegin();
            ota_begun_ = true;
        }

        // At most once per wake
        void failedWake()
        {
            if (!failed_ && rtc_.fail_streak < 255)
                rtc_.fail_streak++;
            failed_ = true;
        }

        uint32_t sleepSeconds() const { return next_sleep_seconds(rtc_.sleep_tier, rtc_.fail_streak, min_once_); }

        void saveRtc(uint32_t sleep_s)
        {
            rtc_.awake_ms = hal_.now();
            rtc_.lease_left_s = lease_left_after_sleep(rtc_.lease_left_s, rtc_.awake_ms, sleep_s);
            rtc_.discovery_age_s = age_after_sleep(rtc_.discovery_age_s, rtc_.awake_ms, sleep_s);
            hakit::saveBlob(storage_, RTC_BLOB_MAGIC, RTC_BLOB_VERSION, rtc_);
        }

        void goSleep()
        {
            if (asleep_)
                return;
            uint32_t sleep_s = MAX_SLEEP_TIME_S;
            if (mode_ == BootGuard::Mode::Normal)
            {
                hal_.sensorsSleep();
                if (mqtt_.connected())
                {
                    publishChangedControls();
                    if (mqtt_.connected())
                        mqtt_.disconnect(); // also flushes what was published
                }
                hal_.wait(GO_SLEEP_SETTLE_MS);
                if (asleep_)
                    return; // the watchdog was faster
                sleep_s = sleepSeconds();
                saveRtc(sleep_s);
                guard_.healthy();
            }
            else
                guard_.safeSleep();
            asleep_ = true;
            hal_.deepSleep(sleep_s);
        }

        using Queue = hakit::Inbox<4, 40, 16>;
        static_assert(sizeof(HA_TOPIC_SET(sleep_mode)) - 1 <= 40, "the command topics don't fit the queue");

        Hal &hal_;
        Client &mqtt_;
        Sock &sock_;
        hakit::Storage &storage_;
        BootGuard guard_;
        const Settings &settings_;

        RtcData rtc_ = {};
        bool rtc_valid_ = false; // a deep-sleep wake with an intact blob
        const char *reason_ = "";
        BootGuard::Mode mode_ = BootGuard::Mode::Normal;
        volatile Phase phase_ = Phase::Other;
        volatile bool asleep_ = false;

        Queue inbox_;
        ControlState control_; // rebuilt from the retained commands on every wake
        hakit::DiscoverySource discovery_ = {};
        uint32_t discovery_crc_ = 0;
        hakit::ReconnectPolicy reconnect_{MQTT_RECONNECT_INTERVAL_MS, MQTT_RECONNECT_MAX_MS};
        char nonce_[9] = "";

        int vcc_mv_ = 0;      // under load (WiFi on)
        int vcc_rest_mv_ = 0; // before WiFi starts
        uint32_t conversion_started_ = 0, discovery_sent_ = 0, sentinel_sent_ = 0, last_publish_ = 0;
        uint32_t reading_from_ = 0, linger_from_ = 0, lost_at_ = 0, wifi_ready_ms_ = 0;
        uint16_t previous_sentinel_ms_ = 0;
        bool anomaly_ = false;   // a crash, or a wake with an unreadable RTC memory
        bool cached_ip_ = false; // the IP address comes from RTC memory, DHCP is off
        bool conversion_fresh_ = false, settle_ = false, min_once_ = false, failed_ = false;
        bool reading_ = false, sentinel_seen_ = false, held_ = false, lingering_ = false, link_was_up_ = false;
        bool holding_ = false, ota_begun_ = false, stable_ = false;
    };

} // namespace pool
