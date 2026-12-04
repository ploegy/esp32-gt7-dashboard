#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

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
            udp.begin(20777);
            socketReady = true;
            state.fuelLabel = "ERS";
        }
        bool updated = false;
        while (udp.parsePacket() > 0) {
            int len = udp.read(buf, sizeof(buf));
            if (len < 29) continue;
            const uint8_t pid  = buf[6];
            const uint8_t pIdx = buf[27];
            if (pIdx >= 24) continue;

            if (pid == 6 && len >= 29 + 24 * 50 + 3) {
                const int stride = (len - 29 - 3) / 24;
                const int off = 29 + pIdx * stride;
                const int8_t g = static_cast<int8_t>(buf[off + 15]);
                const uint8_t rev = buf[off + 19];

                state.speed = String(u16(buf + off + 0));
                state.gear  = g < 0 ? "R" : (g == 0 ? "N" : String(g));
                state.engineRpm = u16(buf + off + 16);
                state.rpmPercent = constrain(int(rev), 0, 100);
                state.rpmRedLineSetting = 85;
                state.rpmAlertRangeValid = true;
                state.revLimitAlertActive = rev >= 95;
                state.tyrePressureFrontLeft = buf[off + 18] > 0 ? "DRS" : "--";

                const int thr = constrain(int(lroundf(flt(buf + off + 2) * 100.0f)), 0, 100);
                const int brk = constrain(int(lroundf(flt(buf + off + 10) * 100.0f)), 0, 100);
                state.tcLevel = state.tcFilteredLevel = String(thr);
                state.absLevel = state.absFilteredLevel = String(brk);

                if (off + 30 <= len) {
                    state.tyreTemperatures[0] = float(buf[off + 24]);
                    state.tyreTemperatures[1] = float(buf[off + 25]);
                    state.tyreTemperatures[2] = float(buf[off + 22]);
                    state.tyreTemperatures[3] = float(buf[off + 23]);
                }
                status.received = true; status.time = millis(); status.running = true;
                state.gameRunning = "True";
                updated = true;
            }
            else if (pid == 2 && len >= 29 + 24 * 45 + 2) {
                const int stride = (len - 29 - 2) / 24;
                const int off = 29 + pIdx * stride;
                const int32_t lastMs = static_cast<int32_t>(u32(buf + off + 0));
                const int32_t curMs  = static_cast<int32_t>(u32(buf + off + 4));
                const float deltaSec = float(int8_t(buf[off + 16]) * 60000L + i16(buf + off + 14)) / 1000.0f;

                state.lastLapTime    = lastMs > 0 ? fmtLap(lastMs) : "--:--.---";
                state.currentLapTime = curMs > 0 ? fmtLap(curMs) : "00:00.000";
                if (lastMs > 0 && (bestLapMs <= 0 || lastMs < bestLapMs)) bestLapMs = lastMs;
                state.bestLapTime = bestLapMs > 0 ? fmtLap(bestLapMs) : "--:--.---";
                state.sessionBestLiveDeltaSeconds = fmtDelta(deltaSec);
                state.sessionBestLiveDeltaProgressSeconds = "";
                state.tyrePressureFrontRight = buf[off + 32] > 0 ? String(buf[off + 32]) : "--";
                state.tyrePressureRearLeft   = totalLaps > 0 ? (String(buf[off + 33]) + "/" + String(totalLaps)) : String(buf[off + 33]);
                state.lapInvalidated = buf[off + 36] > 0 ? "True" : "False";

                status.received = true; status.time = millis(); status.running = true;
                state.gameRunning = "True";
                updated = true;
            }
            else if (pid == 1 && len >= 33) {
                totalLaps = buf[32];
            }
            else if (pid == 7 && len >= 29 + 24 * 45) {
                const int stride = (len - 29) / 24;
                const int off = 29 + pIdx * stride;
                const int ersPct = constrain(int(lroundf((flt(buf + off + 47) / 4000000.0f) * 100.0f)), 0, 100);
                state.tcActive = buf[off + 0] > 0 ? "True" : "False";
                state.absActive = buf[off + 1] > 0 ? "True" : "False";
                state.fuelIsEV = true; state.fuelValueValid = true; state.fuelLabel = "ERS";
                state.fuelDisplayValue = state.brakeBias = String(ersPct);
                state.fuelProgressPercent = ersPct;
                state.fuelAlertActive = String(ersPct);
                updated = true;
            }
            else if (pid == 11 && len >= 37 && buf[29] == pIdx) {
                const uint8_t bLap = buf[32];
                if (bLap >= 1 && bLap <= 100 && 36 + (bLap - 1) * 11 + 4 <= len) {
                    const int32_t bMs = static_cast<int32_t>(u32(buf + 36 + (bLap - 1) * 11));
                    if (bMs > 0) { bestLapMs = bMs; state.bestLapTime = fmtLap(bestLapMs); updated = true; }
                }
            }
        }
        return updated;
    }
};
