#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

class BeamNGUdpSource {
public:
    WiFiUDP udp;
    bool socketReady = false;
    uint8_t buf[128];
    float observedMaxRpm = 7500.0f;

    static uint32_t u32(const uint8_t *p) {
        return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
    }
    static float flt(const uint8_t *p) {
        uint32_t u = u32(p);
        float f;
        memcpy(&f, &u, 4);
        return f;
    }

    template <typename StateT, typename StatusT>
    bool poll(StateT &state, StatusT &status) {
        if (!socketReady) {
            udp.begin(4444);
            socketReady = true;
            state.fuelLabel = "FUEL";
        }
        bool updated = false;
        while (udp.parsePacket() > 0) {
            int len = udp.read(buf, sizeof(buf));
            // OutGauge packet is 92 bytes (without ID) or 96 bytes (with ID)
            if (len < 92) continue;

            // OutGauge offsets:
            // 0: time (u32), 4: car (4B), 8: flags (u16), 10: gear (u8: 0=R, 1=N, 2=1st...),
            // 11: plid (u8), 12: speed (float m/s), 16: rpm (float), 20: turbo (float),
            // 24: engTemp (float), 28: fuel (float 0..1), 32: oilPressure, 36: oilTemp,
            // 40: dashLights (u32), 44: showLights (u32), 48: throttle (float 0..1),
            // 52: brake (float 0..1), 56: clutch (float 0..1)
            const uint8_t rawGear = buf[10];
            const float speedMs   = flt(buf + 12);
            const float rpmVal    = flt(buf + 16);
            const float fuelNorm  = flt(buf + 28);
            const uint32_t showLights = u32(buf + 44);
            const float throttle  = flt(buf + 48);
            const float brake     = flt(buf + 52);

            if (!isfinite(speedMs) || !isfinite(rpmVal)) continue;

            if (rpmVal > observedMaxRpm && rpmVal < 20000.0f) {
                observedMaxRpm = rpmVal;
            }
            const int rpmPct = constrain(int(lroundf((rpmVal / observedMaxRpm) * 100.0f)), 0, 100);

            // OutGauge dash light bits: Shift = 1<<0, ABS = 1<<10, TC = 1<<4
            const bool shiftOn = (showLights & (1U << 0)) != 0;
            const bool tcOn    = (showLights & (1U << 4)) != 0;
            const bool absOn   = (showLights & (1U << 10)) != 0;

            state.speed = String(max(0, int(lroundf(speedMs * 3.6f))));
            state.gear  = (rawGear == 0) ? "R" : (rawGear == 1 ? "N" : String(rawGear - 1));
            state.engineRpm = max(0, int(lroundf(rpmVal)));
            state.rpmPercent = rpmPct;
            state.rpmRedLineSetting = 88;
            state.rpmAlertRangeValid = true;
            state.revLimitAlertActive = shiftOn || rpmPct >= 95;

            state.currentLapTime = "--:--.---";
            state.lastLapTime    = "--:--.---";
            state.bestLapTime    = "--:--.---";
            state.sessionBestLiveDeltaSeconds = "+0.000";
            state.sessionBestLiveDeltaProgressSeconds = "";
            state.tyrePressureFrontLeft  = "--";
            state.tyrePressureFrontRight = "--";
            state.tyrePressureRearLeft   = "--";

            const int fuelPct = constrain(int(lroundf(fuelNorm * 100.0f)), 0, 100);
            state.fuelIsEV = false;
            state.fuelValueValid = true;
            state.fuelLabel = "FUEL";
            state.fuelDisplayValue = state.brakeBias = String(fuelPct);
            state.fuelProgressPercent = fuelPct;
            state.fuelAlertActive = String(fuelPct);

            const int thrPct = constrain(int(lroundf(throttle * 100.0f)), 0, 100);
            const int brkPct = constrain(int(lroundf(brake * 100.0f)), 0, 100);
            state.tcLevel = state.tcFilteredLevel = String(thrPct);
            state.absLevel = state.absFilteredLevel = String(brkPct);
            state.tcActive  = tcOn ? "True" : "False";
            state.absActive = absOn ? "True" : "False";
            state.lapInvalidated = "False";

            status.received = true;
            status.time = millis();
            status.running = true;
            state.gameRunning = "True";
            updated = true;
        }
        return updated;
    }
};
