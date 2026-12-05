#pragma once
#include <stdint.h>

enum class TelemetryMode : uint8_t { Auto = 0, GT7 = 1, SimHub = 2 };
enum class TelemetrySource : uint8_t { None, GT7, SimHub, F1, BeamNG };

class TelemetrySelector {
public:
    static constexpr uint32_t timeoutMs = 4000;
    struct Status {
        bool received = false;
        bool running = false;
        uint32_t time = 0;
        bool alive(uint32_t now) const { return received && uint32_t(now - time) < timeoutMs; }
    };
    Status gt7, simhub, f1, beamng;
    TelemetryMode mode = TelemetryMode::Auto;
    TelemetrySource active = TelemetrySource::None;

    TelemetrySource update(uint32_t now) {
        if (mode == TelemetryMode::GT7) {
            if (active == TelemetrySource::F1 && f1.alive(now)) return active;
            if (active == TelemetrySource::BeamNG && beamng.alive(now)) return active;
            if (active == TelemetrySource::GT7 && gt7.alive(now)) return active;
            if (f1.alive(now) && f1.running) return active = TelemetrySource::F1;
            if (beamng.alive(now) && beamng.running) return active = TelemetrySource::BeamNG;
            if (gt7.alive(now) && gt7.running) return active = TelemetrySource::GT7;
            if (f1.alive(now)) return active = TelemetrySource::F1;
            if (beamng.alive(now)) return active = TelemetrySource::BeamNG;
            if (gt7.alive(now)) return active = TelemetrySource::GT7;
            return active = TelemetrySource::None;
        }
        if (mode == TelemetryMode::SimHub)
            return active = simhub.alive(now) ? TelemetrySource::SimHub : TelemetrySource::None;

        if (gt7.alive(now) && gt7.running) return active = TelemetrySource::GT7;
        if (f1.alive(now) && f1.running) return active = TelemetrySource::F1;
        if (beamng.alive(now) && beamng.running) return active = TelemetrySource::BeamNG;
        if (simhub.alive(now) && simhub.running) return active = TelemetrySource::SimHub;
        if (gt7.alive(now)) return active = TelemetrySource::GT7;
        if (f1.alive(now)) return active = TelemetrySource::F1;
        if (beamng.alive(now)) return active = TelemetrySource::BeamNG;
        if (simhub.alive(now)) return active = TelemetrySource::SimHub;
        return active = TelemetrySource::None;
    }
};
