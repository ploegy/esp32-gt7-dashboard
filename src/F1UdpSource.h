#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>

class F1UdpSource {
public:
    WiFiUDP udp;
    bool socketReady = false;
    uint8_t buf[1600];
    int32_t bestLapMs = -1;
    uint8_t totalLaps = 0;

    static uint16_t u16(const uint8_t *p) { return uint16_t(p[0]) | (uint16_t(p[1]) << 8); }
    static uint32_t u32(const uint8_t *p) { return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24); }
    static int16_t  i16(const uint8_t *p) { return static_cast<int16_t>(u16(p)); }
    static float    flt(const uint8_t *p) { uint32_t u = u32(p); float f; memcpy(&f, &u, 4); return f; }

    template <typename StateT, typename StatusT, typename FormatLapFn, typename FormatDeltaFn>
    bool poll(StateT &state, StatusT &status, FormatLapFn fmtLap, FormatDeltaFn fmtDelta) {
        if (!socketReady) {
            WiFi.setSleep(false);
            esp_wifi_set_ps(WIFI_PS_NONE);
            udp.begin(20777);
            socketReady = true;
            state.fuelLabel = "ERS";
        }

        bool gotTel = false, gotLap = false, gotStat = false;
        uint16_t speed = 0, rpmVal = 0;
        int8_t gearVal = 0;
        uint8_t drsVal = 0, revPct = 0, t0 = 0, t1 = 0, t2 = 0, t3 = 0;
        int thrPct = 0, brkPct = 0;

        int32_t lastMs = 0, curMs = 0;
        float deltaSec = 0.0f;
        uint8_t pos = 0, lap = 0, inv = 0;

        uint8_t tc = 0, absOn = 0;
        int ersPct = 0;

        int packetsDrained = 0;
        while (udp.parsePacket() > 0 && packetsDrained++ < 32) {
            int len = udp.read(buf, sizeof(buf));
            if (len < 29) continue;
            const uint8_t pid  = buf[6];
            const uint8_t pIdx = buf[27];
            if (pIdx >= 24) continue;

            if (pid == 6 && len >= 29 + 24 * 50 + 3) {
                const int stride = (len - 29 - 3) / 24;
                const int off = 29 + pIdx * stride;
                speed   = u16(buf + off + 0);
                thrPct  = constrain(int(lroundf(flt(buf + off + 2) * 100.0f)), 0, 100);
                brkPct  = constrain(int(lroundf(flt(buf + off + 10) * 100.0f)), 0, 100);
                gearVal = static_cast<int8_t>(buf[off + 15]);
                rpmVal  = u16(buf + off + 16);
                drsVal  = buf[off + 18];
                revPct  = buf[off + 19];
                if (off + 30 <= len) {
                    t0 = buf[off + 24]; t1 = buf[off + 25];
                    t2 = buf[off + 22]; t3 = buf[off + 23];
                }
                gotTel = true;
            }
            else if (pid == 2 && len >= 29 + 24 * 45 + 2) {
                const int stride = (len - 29 - 2) / 24;
                const int off = 29 + pIdx * stride;
                lastMs   = static_cast<int32_t>(u32(buf + off + 0));
                curMs    = static_cast<int32_t>(u32(buf + off + 4));
                deltaSec = float(int8_t(buf[off + 16]) * 60000L + i16(buf + off + 14)) / 1000.0f;
                pos      = buf[off + 32];
                lap      = buf[off + 33];
                inv      = buf[off + 36];
                gotLap = true;
            }
            else if (pid == 1 && len >= 33) {
                totalLaps = buf[32];
            }
            else if (pid == 7 && len >= 29 + 24 * 45) {
                const int stride = (len - 29) / 24;
                const int off = 29 + pIdx * stride;
                tc     = buf[off + 0];
                absOn  = buf[off + 1];
                ersPct = constrain(int(lroundf((flt(buf + off + 47) / 4000000.0f) * 100.0f)), 0, 100);
                gotStat = true;
            }
            else if (pid == 11 && len >= 37 && buf[29] == pIdx) {
                const uint8_t bLap = buf[32];
                if (bLap >= 1 && bLap <= 100 && 36 + (bLap - 1) * 11 + 4 <= len) {
                    const int32_t bMs = static_cast<int32_t>(u32(buf + 36 + (bLap - 1) * 11));
                    if (bMs > 0) { bestLapMs = bMs; state.bestLapTime = fmtLap(bestLapMs); }
                }
            }
        }

        if (gotTel) {
            state.speed = String(speed);
            state.gear  = gearVal < 0 ? "R" : (gearVal == 0 ? "N" : String(gearVal));
            state.engineRpm = rpmVal;
            state.rpmPercent = constrain(int(revPct), 0, 100);
            state.rpmRedLineSetting = 85;
            state.rpmAlertRangeValid = true;
            state.revLimitAlertActive = revPct >= 95;
            state.tyrePressureFrontLeft = drsVal > 0 ? "DRS" : "--";
            state.tcLevel = state.tcFilteredLevel = String(thrPct);
            state.absLevel = state.absFilteredLevel = String(brkPct);
            state.tyreTemperatures[0] = float(t0);
            state.tyreTemperatures[1] = float(t1);
            state.tyreTemperatures[2] = float(t2);
            state.tyreTemperatures[3] = float(t3);
            status.received = true; status.time = millis(); status.running = true;
            state.gameRunning = "True";
        }
        if (gotLap) {
            state.lastLapTime    = lastMs > 0 ? fmtLap(lastMs) : "--:--.---";
            state.currentLapTime = curMs > 0 ? fmtLap(curMs) : "00:00.000";
            if (lastMs > 0 && (bestLapMs <= 0 || lastMs < bestLapMs)) bestLapMs = lastMs;
            state.bestLapTime = bestLapMs > 0 ? fmtLap(bestLapMs) : "--:--.---";
            state.sessionBestLiveDeltaSeconds = fmtDelta(deltaSec);
            state.sessionBestLiveDeltaProgressSeconds = "";
            state.tyrePressureFrontRight = pos > 0 ? String(pos) : "--";
            state.tyrePressureRearLeft   = totalLaps > 0 ? (String(lap) + "/" + String(totalLaps)) : String(lap);
            state.lapInvalidated = inv > 0 ? "True" : "False";
            status.received = true; status.time = millis(); status.running = true;
            state.gameRunning = "True";
        }
        if (gotStat) {
            state.tcActive = tc > 0 ? "True" : "False";
            state.absActive = absOn > 0 ? "True" : "False";
            state.fuelIsEV = true; state.fuelValueValid = true; state.fuelLabel = "ERS";
            state.fuelDisplayValue = state.brakeBias = String(ersPct);
            state.fuelProgressPercent = ersPct;
            state.fuelAlertActive = String(ersPct);
        }

        return gotTel || gotLap || gotStat;
    }
};
