/**
 * @file hal.h
 * @brief What the wake cycle needs from the hardware. The ESP8266 implementation is
 * src/esp_hal.h, the one for host tests is testing/fake_hal.h.
 */

#pragma once

#include <stdint.h>

#include "state_doc.h"

namespace pool
{

    struct WifiLease
    {
        uint8_t bssid[6];
        uint8_t channel;
        uint32_t ip, gateway, netmask, dns;
        uint32_t renew_s; // time until the DHCP lease has to be renewed, 0 = unknown
    };

    class HalEvents
    {
    public:
        virtual void onOtaStart() = 0;
        virtual void onOtaEnd(bool success) = 0;
        // Runs in the SDK timer context: no waiting, no network
        virtual void onWatchdog() = 0;

    protected:
        ~HalEvents() = default;
    };

    class Hal
    {
    public:
        virtual ~Hal() = default;
        void setEvents(HalEvents *events) { events_ = events; }

        virtual uint32_t now() = 0; // milliseconds since boot
        virtual void wait(uint32_t ms) = 0;
        virtual uint32_t random() = 0;
        virtual bool deepSleepWake() = 0;
        virtual const char *restartReason() = 0;     // a token of HA_RESTART_REASON_OPS
        virtual void serialNumber(char out[13]) = 0; // only after wifiBegin()
        virtual int readVccMv() = 0;                 // averaged and calibrated

        virtual void wifiBegin(const WifiLease *cached) = 0; // nullptr: scan and DHCP
        virtual bool wifiWait(uint32_t timeout_ms) = 0;      // true: joined, with an address
        virtual bool wifiUp() = 0;
        virtual void wifiCurrent(WifiLease &out) = 0;
        virtual uint32_t wifiJoinedMs() = 0;  // when the access point was joined, before DHCP
        virtual uint8_t wifiFailReason() = 0; // SDK reason, 255 = joined without an address
        virtual void wifiUseDhcp() = 0;
        virtual int rssi() = 0;

        virtual void sensorsBegin(bool with_air) = 0; // starts the DS18B20 conversion
        virtual void sensorsRequest() = 0;            // a further DS18B20 conversion, blocking
        virtual void readSensors(RawReadings &out) = 0;
        virtual void bmeNormalMode() = 0; // continuous readings while held awake
        virtual void sensorsSleep() = 0;
        virtual void setLight(bool on) = 0;

        virtual void otaBegin() = 0;
        virtual void otaHandle() = 0;
        virtual void armWatchdog(uint32_t ms) = 0; // one shot, replaces the running one
        virtual void disarmWatchdog() = 0;
        virtual void deepSleep(uint32_t seconds) = 0; // does not return on the device

    protected:
        HalEvents *events_ = nullptr;
    };

} // namespace pool
