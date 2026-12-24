/**
 * @file fake_hal.h
 * @brief Host tests only: a simulated board, and a World that runs whole wakes on it.
 */

#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <string.h>
#include <unity.h>

#include <hakit/testing/fake_broker.h>
#include <hakit/testing/fake_clock.h>
#include <hakit/testing/fake_pubsubclient.h>
#include <hakit/testing/fake_storage.h>

#include "../wake_cycle.h"

namespace pool
{
    namespace testing
    {

        class FakeHal : public Hal
        {
        public:
            explicit FakeHal(hakit::testing::FakeClock &clock) : clock_(clock) {}

            // The world
            bool deepSleepWakeFlag = false;
            const char *reason = "power_on";
            int vccMv = 3900;
            uint32_t fastJoinMs = 1500; // above the timeout: the join fails
            uint32_t scanJoinMs = 4200;
            WifiLease lease = {{1, 2, 3, 4, 5, 6}, 11, 0x0A0000C8, 0x0A000001, 0x00FFFFFF, 0x0A000001, 1800};
            RawReadings readings;
            bool airHangs = false; // Adafruit_BME280::begin() has a loop without a timeout

            // What the firmware did
            bool lightOn = true; // the pin floats after a reset
            bool wifiIsUp = false, otaBegun = false, watchdogArmed = false, lastBeginCached = false;
            bool airStarted = false, bmeNormal = false, dhcpOn = false, reasonRead = false;
            int otaHandles = 0, wifiBegins = 0, sleeps = 0, sensorBegins = 0;
            uint32_t sleptSeconds = 0, sleepAtMs = 0, watchdogAt = 0, lastWaitMs = 0;

            uint32_t now() override { return clock_.ms; }
            void wait(uint32_t ms) override
            {
                lastWaitMs = ms;
                for (; ms > 0 && !sleeps; ms--)
                    tick();
            }
            uint32_t random() override { return 0x1234abcd; }
            bool deepSleepWake() override { return deepSleepWakeFlag; }
            const char *restartReason() override
            {
                reasonRead = true;
                return deepSleepWakeFlag ? "deep_sleep" : reason;
            }
            void serialNumber(char out[13]) override
            {
                TEST_ASSERT_TRUE_MESSAGE(wifiBegins > 0, "serialNumber() before wifiBegin()");
                strcpy(out, "0123456789ab");
            }
            int readVccMv() override
            {
                wait(40);
                return vccMv;
            }

            void wifiBegin(const WifiLease *cached) override
            {
                TEST_ASSERT_TRUE_MESSAGE(watchdogArmed, "WiFi started without a watchdog");
                TEST_ASSERT_FALSE_MESSAGE(lightOn, "WiFi started with the light on");
                wifiBegins++;
                lastBeginCached = cached != nullptr;
                if (cached)
                    TEST_ASSERT_EQUAL_HEX32(lease.ip, cached->ip);
                joinAt_ = now() + (cached ? fastJoinMs : scanJoinMs);
            }
            bool wifiWait(uint32_t timeout_ms) override
            {
                const uint32_t end = now() + timeout_ms;
                while (now() < end && now() < joinAt_ && !sleeps)
                    tick();
                return wifiIsUp = !sleeps && now() >= joinAt_;
            }
            bool wifiUp() override { return wifiIsUp; }
            void wifiCurrent(WifiLease &out) override { out = lease; }
            uint32_t wifiJoinedMs() override { return joinAt_; }
            uint8_t wifiFailReason() override { return 201; }
            void wifiUseDhcp() override { dhcpOn = true; }
            int rssi() override { return -75; }

            void sensorsBegin(bool with_air) override
            {
                sensorBegins++;
                airStarted = with_air;
                while (with_air && airHangs && !sleeps)
                    tick();
                wait(130);
            }
            void sensorsRequest() override { wait(750); }
            void readSensors(RawReadings &out) override
            {
                wait(20);
                out = readings;
                if (!airStarted)
                    out.air_temp_c = out.air_humidity = out.air_pressure_hpa = NAN;
            }
            void bmeNormalMode() override { bmeNormal = true; }
            void sensorsSleep() override {}
            void setLight(bool on) override { lightOn = on; }
            void otaBegin() override { otaBegun = true; }
            void otaHandle() override { otaHandles++; }
            void armWatchdog(uint32_t ms) override
            {
                watchdogArmed = true;
                watchdogAt = now() + ms;
            }
            void disarmWatchdog() override { watchdogArmed = false; }
            void deepSleep(uint32_t seconds) override
            {
                sleeps++;
                sleptSeconds = seconds;
                sleepAtMs = now();
                watchdogArmed = false;
                wifiIsUp = false;
            }

            void tick()
            {
                clock_.advance(1);
                checkWatchdog();
            }
            // The clock may have been moved by a blocking client call
            void checkWatchdog()
            {
                if (watchdogArmed && now() >= watchdogAt)
                {
                    watchdogArmed = false;
                    events_->onWatchdog();
                }
            }
            void otaStart() { events_->onOtaStart(); }
            void otaEnd(bool ok) { events_->onOtaEnd(ok); }

            void reset()
            {
                lightOn = true;
                wifiIsUp = otaBegun = watchdogArmed = lastBeginCached = false;
                airStarted = bmeNormal = dhcpOn = reasonRead = false;
                otaHandles = wifiBegins = sleeps = sensorBegins = 0;
                sleptSeconds = sleepAtMs = lastWaitMs = 0;
            }

        private:
            hakit::testing::FakeClock &clock_;
            uint32_t joinAt_ = 0;
        };

        struct WakeSocket : hakit::testing::FakeSocket
        {
            std::function<int()> unread;
            int available() { return unread ? unread() : 0; }
        };

        /**
         * @brief The kit's client, plus what the real one does while reading: one packet per
         * loop(), the first one is the SUBACK, and the socket tells whether more is waiting
         */
        class WakeClient : public hakit::testing::FakePubSubClient
        {
        public:
            WakeClient(hakit::testing::FakeBroker &broker, hakit::testing::FakeClock &clock, WakeSocket &sock)
                : FakePubSubClient(broker, clock, sock), broker_(broker), clock_(clock)
            {
                sock.unread = [this]() { return connected() && (flood || subacks_ > 0 || fetch()) ? 1 : 0; };
            }

            uint32_t loopBlocksMs = 0; // reading one packet takes so long
            bool flood = false;        // the broker never stops sending foreign messages

            void setCallback(std::function<void(char *, uint8_t *, size_t)> callback) { callback_ = callback; }

            bool connect(const char *id, const char *user, const char *pass)
            {
                subacks_ = 0;
                queue_.clear();
                return FakePubSubClient::connect(id, user, pass);
            }

            bool subscribe(const char *topic)
            {
                const bool ok = FakePubSubClient::subscribe(topic);
                subacks_ += ok;
                return ok;
            }

            bool loop()
            {
                if (linkDown || !connected())
                    return FakePubSubClient::loop();
                if (!flood && subacks_ == 0 && !fetch())
                    return true;
                clock_.advance(loopBlocksMs);
                hakit::testing::Message m{"pool-thermometer/foreign/set", "x", false};
                if (subacks_ > 0)
                {
                    subacks_--;
                    return true;
                }
                if (!flood)
                {
                    m = queue_.front();
                    queue_.erase(queue_.begin());
                }
                callback_(&m.topic[0], reinterpret_cast<uint8_t *>(&m.payload[0]), m.payload.size());
                return true;
            }

        private:
            bool fetch()
            {
                hakit::testing::Message m;
                while (broker_.pollDelivery(session(), m))
                    queue_.push_back(m);
                return !queue_.empty();
            }

            hakit::testing::FakeBroker &broker_;
            hakit::testing::FakeClock &clock_;
            std::function<void(char *, uint8_t *, size_t)> callback_;
            std::vector<hakit::testing::Message> queue_;
            int subacks_ = 0;
        };

        /**
         * @brief RTC memory, broker and board survive between the wakes, everything else is new
         */
        struct World
        {
            using Client = WakeClient;
            using Socket = WakeSocket;
            using Cycle = WakeCycle<Client, Socket>;

            hakit::testing::FakeClock clock;
            hakit::testing::FakeBroker broker;
            FakeHal hal{clock};
            hakit::testing::FakeRtc rtc{RTC_BLOB_BYTES};
            hakit::testing::FakeRtc guard{RTC_GUARD_BYTES};
            Settings settings;
            const char *login = "secret";
            // 1 kB with the serial number slot
            std::string payload = "{\"dev\":{\"sn\":\"############\"},\"cmps\":{\"x\":\"" + std::string(1000, 'x') + "\"}}";

            // Applied to the client of every new wake
            uint32_t connectBlocksMs = 30;
            uint32_t writeBlocksMs = 0;
            uint32_t loopBlocksMs = 0;
            bool flood = false;
            int failWriteAfterBytes = -1;
            int failPublishes = 0;
            int failSubscribes = 0;

            struct Session
            {
                Socket sock;
                Client mqtt;
                Cycle cycle;
                explicit Session(World &w)
                    : mqtt(w.broker, w.clock, sock), cycle(w.hal, mqtt, sock, w.rtc, w.guard, w.settings)
                {
                    mqtt.setCallback([this](char *t, uint8_t *p, size_t n) { cycle.onMessage(t, p, n); });
                }
            };
            std::unique_ptr<Session> s;

            World()
            {
                hal.readings.upper_c = 12.34f;
                hal.readings.bottom_c = 12.34f;
                hal.readings.air_temp_c = 10.5f;
                hal.readings.air_humidity = 88.12f;
                hal.readings.air_pressure_hpa = 1013.25f;
                settings.mqtt_host = "broker";
                settings.mqtt_port = 1883;
                settings.mqtt_password = login;
                settings.bottom_offset_c = -0.33f;
            }

            Cycle &cycle() { return s->cycle; }
            const RtcData &data() { return s->cycle.rtc(); }

            void boot(bool after_deep_sleep = true)
            {
                s.reset();
                clock.set(0);
                hal.reset();
                hal.deepSleepWakeFlag = after_deep_sleep;
                settings.discovery = payload.c_str();
                settings.discovery_length = payload.size();
                s.reset(new Session(*this));
                s->mqtt.connectBlocksMs = connectBlocksMs;
                s->mqtt.writeBlocksMs = writeBlocksMs;
                s->mqtt.loopBlocksMs = loopBlocksMs;
                s->mqtt.flood = flood;
                s->mqtt.failWriteAfterBytes = failWriteAfterBytes;
                s->mqtt.failPublishes = failPublishes;
                s->mqtt.failSubscribes = failSubscribes;
                s->cycle.setup();
            }

            // loop() until the board sleeps or the time is over. True if it sleeps
            bool run(uint32_t for_ms = 300000)
            {
                const uint32_t end = clock.ms + for_ms;
                while (!s->cycle.asleep() && clock.ms < end)
                {
                    s->cycle.loop();
                    if (!s->cycle.asleep())
                        hal.tick();
                }
                return s->cycle.asleep();
            }

            // One whole wake
            bool wake(bool after_deep_sleep = true)
            {
                boot(after_deep_sleep);
                return run();
            }

            // Power-on with all its extras and one more wake: the next ones are ordinary
            void settle()
            {
                TEST_ASSERT_TRUE(wake(false));
                TEST_ASSERT_TRUE(wake());
                broker.clearLog();
            }

            void send(const char *topic, const char *value) { broker.publishFrom(topic, value, true); }
            int count(const char *topic) const { return (int)broker.count(topic); }
            std::string lastOf(const char *topic) const
            {
                const hakit::testing::Message *m = broker.last(topic);
                return m ? m->payload : "";
            }
            std::string retained(const char *topic) const
            {
                const std::string *v = broker.retained(topic);
                return v ? *v : "";
            }
        };

    } // namespace testing
} // namespace pool
