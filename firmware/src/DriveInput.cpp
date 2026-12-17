#include "DriveInput.h"

#include <Arduino.h>
#include <math.h>

#include "DeviceLog.h"

namespace DriveInput {

bool modulesAllowed = true;
bool carSteerReverse = true;

namespace {

struct Input {
    float turn = 0, speed = 0;
    uint32_t updatedMs = 0;  // last update (0 = never)
    uint32_t activeMs = 0;   // last update while off-centre (or, for modules, asking to drive)
    bool drive = false;      // modules: asking to drive
};

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Input web, gamepad, modules[MAX_MODULES];
bool navRequested = false;
bool navArmed = false;
uint32_t navLastMs = 0;
Demand used = { 0, 0, Source::None, 0 };
Source loggedSource = Source::None;
uint8_t loggedModule = 0;

bool offCentre(float t, float s) { return fabsf(t) > ACTIVE_THRESHOLD || fabsf(s) > ACTIVE_THRESHOLD; }

float clamp1(float v) {
    if (!isfinite(v)) return 0;
    return v < -1 ? -1 : v > 1 ? 1 : v;
}

void store(Input &in, float turn, float speed, bool active) {
    const uint32_t now = millis() | 1;
    portENTER_CRITICAL(&lock);
    in.turn = clamp1(turn);
    in.speed = clamp1(speed);
    in.updatedMs = now;
    if (active) in.activeMs = now;
    // Manual input cancels navigation
    if (active && (&in == &web || &in == &gamepad)) {
        navArmed = false;
    }
    portEXIT_CRITICAL(&lock);
}

// Signed difference: another core may have stored an update stamped a
// millisecond AFTER the caller read `now` (or in the same millisecond, with
// the |1 above); unsigned `now - updatedMs` would then wrap to ~4e9 and the
// input would look stale for one control step.
bool fresh(const Input &in, uint32_t now, uint32_t timeout) {
    return in.updatedMs && (int32_t)(now - in.updatedMs) <= (int32_t)timeout;
}
// Check whether navigation messages are still recent
bool navFresh(uint32_t now) {
    return navLastMs &&
        (int32_t)(now - navLastMs) <= (int32_t)MODULE_TIMEOUT_MS;
}

// Check current joystick activity
bool manualActive(uint32_t now) {
    return
        (fresh(web, now, WEB_TIMEOUT_MS) &&
         offCentre(web.turn, web.speed)) ||
        (fresh(gamepad, now, GAMEPAD_TIMEOUT_MS) &&
         offCentre(gamepad.turn, gamepad.speed));
}

// Disarm navigation when any safety condition fails
void refreshNavigation(uint32_t now) {
    if (!modulesAllowed || manualActive(now) ||
        !navRequested || !navFresh(now)) {
        navArmed = false;
    }
}
} // namespace

void setWeb(float turn, float speed) { store(web, turn, speed, offCentre(turn, speed)); }
void setGamepad(float turn, float speed) { store(gamepad, turn, speed, offCentre(turn, speed)); }

void setModule(uint8_t id, float turn, float speed, bool drive) {
    if (id >= MAX_MODULES) return;

    if (id == 15) {
        const NavStatus nav = navigationStatus();

        // Only accept navigation when safety checks pass
        drive = drive && nav.wouldDrive;

        // Initial test: limited turning, no forward motion
        turn = constrain(turn, -0.05f, 0.05f);
        speed = 0.0f;
    }

    store(modules[id], turn, speed, drive);

    portENTER_CRITICAL(&lock);
    modules[id].drive = drive;
    portEXIT_CRITICAL(&lock);
}
// Store C3 navigation requests for safety testing
void setNavigationRequest(bool requested) {
    const uint32_t now = millis() | 1;

    portENTER_CRITICAL(&lock);
    navRequested = requested;
    navLastMs = now;

    if (!requested) navArmed = false;
    portEXIT_CRITICAL(&lock);
}

// Disarm navigation after a timeout
void disarmNavigation() {
    portENTER_CRITICAL(&lock);
    navArmed = false;
    portEXIT_CRITICAL(&lock);
}

// Reactivate navigation only after modules are enabled again
void setModulesAllowed(bool allowed) {
    const uint32_t now = millis();

    portENTER_CRITICAL(&lock);

    const bool enableEdge = !modulesAllowed && allowed;
    modulesAllowed = allowed;

    if (!allowed) {
        navArmed = false;
    } else if (enableEdge) {
        navArmed =
            navRequested &&
            navFresh(now) &&
            !manualActive(now);
    }

    portEXIT_CRITICAL(&lock);
}


// Preview navigation without activating motor control
NavStatus navigationStatus() {
    const uint32_t now = millis();

    portENTER_CRITICAL(&lock);

    refreshNavigation(now);

    const bool manual = manualActive(now);
    const bool requested = navRequested && navFresh(now);

    // Preserve priority of existing CAN modules
    bool otherModuleActive = false;

    for (uint8_t i = 0; i < 15; i++) {
        const Input &m = modules[i];

        if (m.drive && fresh(m, now, MODULE_TIMEOUT_MS)) {
            otherModuleActive = true;
            break;
        }
    }

    const bool wouldDrive =
        navArmed &&
        requested &&
        modulesAllowed &&
        !manual &&
        !otherModuleActive &&
        fresh(modules[15], now, MODULE_TIMEOUT_MS);

    NavStatus status = {
        requested,
        manual,
        navArmed,
        wouldDrive,
        wouldDrive ? modules[15].turn : 0.0f,
        wouldDrive ? modules[15].speed : 0.0f
    };

    portEXIT_CRITICAL(&lock);

    return status;
}
Demand current() {
    const uint32_t now = millis();
    Demand d = { 0, 0, Source::None, 0 };

    portENTER_CRITICAL(&lock);
    const bool webOn = fresh(web, now, WEB_TIMEOUT_MS) && offCentre(web.turn, web.speed);
    const bool gpOn = fresh(gamepad, now, GAMEPAD_TIMEOUT_MS) && offCentre(gamepad.turn, gamepad.speed);
    refreshNavigation(now);
    if (webOn && (!gpOn || web.activeMs >= gamepad.activeMs)) {
        d = { web.turn, web.speed, Source::Web, 0 };
    } else if (gpOn) {
        d = { gamepad.turn, gamepad.speed, Source::Gamepad, 0 };
    } else if (modulesAllowed) {
        for (uint8_t i = 0; i < MAX_MODULES; i++) {
            // Navigation must remain armed and connected
            if (i == 15 &&
                !(navArmed && navRequested && navFresh(now))) {
                continue;
            }
            const Input &m = modules[i];
            if (m.drive && fresh(m, now, MODULE_TIMEOUT_MS)) {
                d = { m.turn, m.speed, Source::Module, i };
                break;
            }
        }
    }
    if (carSteerReverse && (d.source == Source::Web || d.source == Source::Gamepad) && d.speed < -ACTIVE_THRESHOLD)
        d.turn = -d.turn;
    used = d;
    portEXIT_CRITICAL(&lock);

    // Log changes of who's driving (not the frequent web <-> none flicker as
    // the joystick is released and grabbed again).
    if (d.source != loggedSource || (d.source == Source::Module && d.module != loggedModule)) {
        if (d.source == Source::Module || loggedSource == Source::Module ||
            d.source == Source::Gamepad || loggedSource == Source::Gamepad) {
            if (d.source == Source::Module) DeviceLog::printf("[drive] now driven by CAN module %u\n", d.module);
            else DeviceLog::printf("[drive] now driven by: %s\n", sourceName(d.source));
        }
        loggedSource = d.source;
        loggedModule = d.module;
    }
    return d;
}

Demand lastUsed() {
    portENTER_CRITICAL(&lock);
    const Demand d = used;
    portEXIT_CRITICAL(&lock);
    return d;
}

const char *sourceName(Source s) {
    switch (s) {
        case Source::None:    return "none";
        case Source::Web:     return "web";
        case Source::Gamepad: return "gamepad";
        case Source::Module:  return "module";
    }
    return "?";
}

} // namespace DriveInput
