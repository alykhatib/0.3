#include "input/InputManager.h"
#include "physics/VehicleController.h"  // for VehicleInput

#include <SDL3/SDL_log.h>
#include <algorithm>
#include <cmath>

namespace ArcadeRacer {

// ============================================================
//  SteerRamp::Update
//  Gives digital steering a smooth feel – gradually ramps up,
//  returns to centre faster than it turns in.
// ============================================================
void InputManager::SteerRamp::Update(float target, float dt) {
    float speed = (std::abs(target) > 0.01f) ? rampSpeed : returnSpeed;
    float diff  = target - value;
    float maxDelta = speed * dt;
    value += std::clamp(diff, -maxDelta, maxDelta);
    value  = std::clamp(value, -1.0f, 1.0f);
}

// ============================================================
//  Init / Shutdown
// ============================================================
void InputManager::Init(GamepadBindings gbinds, KeyboardBindings kbinds) {
    m_gpBinds = gbinds;
    m_kbBinds = kbinds;
    m_axisValues.fill(0);
    OpenFirstGamepad();
}

void InputManager::Shutdown() {
    CloseGamepad();
}

void InputManager::OpenFirstGamepad() {
    // SDL3: enumerate with SDL_GetGamepads
    int count = 0;
    SDL_JoystickID* ids = SDL_GetGamepads(&count);
    if (ids && count > 0) {
        m_gamepad = SDL_OpenGamepad(ids[0]);
        if (m_gamepad) {
            SDL_Log("[InputManager] Gamepad opened: %s",
                    SDL_GetGamepadName(m_gamepad));
        }
        SDL_free(ids);
    } else {
        SDL_Log("[InputManager] No gamepad found; keyboard-only mode");
    }
}

void InputManager::CloseGamepad() {
    if (m_gamepad) {
        SDL_CloseGamepad(m_gamepad);
        m_gamepad = nullptr;
    }
}

// ============================================================
//  ProcessEvent
//  Handle hot-plug, button events, and axis tracking.
// ============================================================
void InputManager::ProcessEvent(const SDL_Event& event) {
    switch (event.type) {

    // ---- Gamepad hot-plug ----
    case SDL_EVENT_GAMEPAD_ADDED:
        if (!m_gamepad) {
            m_gamepad = SDL_OpenGamepad(event.gdevice.which);
            SDL_Log("[InputManager] Gamepad connected: %s",
                    m_gamepad ? SDL_GetGamepadName(m_gamepad) : "unknown");
        }
        break;

    case SDL_EVENT_GAMEPAD_REMOVED:
        if (m_gamepad &&
            SDL_GetGamepadID(m_gamepad) == event.gdevice.which) {
            SDL_Log("[InputManager] Gamepad disconnected");
            CloseGamepad();
        }
        break;

    // ---- Gamepad axis (track live values for polling) ----
    case SDL_EVENT_GAMEPAD_AXIS_MOTION:
        if (event.gaxis.axis < SDL_GAMEPAD_AXIS_COUNT) {
            m_axisValues[event.gaxis.axis] = event.gaxis.value;
        }
        break;

    // ---- Gamepad buttons ----
    case SDL_EVENT_GAMEPAD_BUTTON_DOWN: {
        auto btn = static_cast<SDL_GamepadButton>(event.gbutton.button);
        if (btn == m_gpBinds.handbrakeButton) m_keys.handbrake = true;
        if (btn == m_gpBinds.nitroButton)     m_keys.nitro     = true;
        if (btn == m_gpBinds.resetButton && m_resetCb) m_resetCb();
        break;
    }
    case SDL_EVENT_GAMEPAD_BUTTON_UP: {
        auto btn = static_cast<SDL_GamepadButton>(event.gbutton.button);
        if (btn == m_gpBinds.handbrakeButton) m_keys.handbrake = false;
        if (btn == m_gpBinds.nitroButton)     m_keys.nitro     = false;
        break;
    }

    // ---- Keyboard ----
    case SDL_EVENT_KEY_DOWN: {
        auto sc = event.key.scancode;
        if (sc == m_kbBinds.throttleKey  || sc == m_kbBinds.throttleAlt)  m_keys.throttle   = true;
        if (sc == m_kbBinds.brakeKey     || sc == m_kbBinds.brakeAlt)     m_keys.brake      = true;
        if (sc == m_kbBinds.steerLeft    || sc == m_kbBinds.steerLeftAlt) m_keys.steerLeft  = true;
        if (sc == m_kbBinds.steerRight   || sc == m_kbBinds.steerRightAlt)m_keys.steerRight = true;
        if (sc == m_kbBinds.handbrakeKey)                                  m_keys.handbrake  = true;
        if (sc == m_kbBinds.nitroKey)                                      m_keys.nitro      = true;
        break;
    }
    case SDL_EVENT_KEY_UP: {
        auto sc = event.key.scancode;
        if (sc == m_kbBinds.throttleKey  || sc == m_kbBinds.throttleAlt)  m_keys.throttle   = false;
        if (sc == m_kbBinds.brakeKey     || sc == m_kbBinds.brakeAlt)     m_keys.brake      = false;
        if (sc == m_kbBinds.steerLeft    || sc == m_kbBinds.steerLeftAlt) m_keys.steerLeft  = false;
        if (sc == m_kbBinds.steerRight   || sc == m_kbBinds.steerRightAlt)m_keys.steerRight = false;
        if (sc == m_kbBinds.handbrakeKey)                                  m_keys.handbrake  = false;
        if (sc == m_kbBinds.nitroKey)                                      m_keys.nitro      = false;
        break;
    }

    default: break;
    }
}

// ============================================================
//  BuildVehicleInput
//
//  Priority: Gamepad > Keyboard.
//  If a gamepad is connected and its analog axes are active,
//  those values win.  Keyboard fills in where gamepad is absent
//  or when no gamepad is connected.
// ============================================================
VehicleInput InputManager::BuildVehicleInput() const {
    VehicleInput vi{};

    if (m_gamepad) {
        // ---- Steering (left stick X) ----
        float steer = m_gpBinds.steerConfig.Apply(
            m_axisValues[m_gpBinds.steerAxis]);

        // ---- Throttle (right trigger: SDL range [0, 32767]) ----
        float throttle = m_gpBinds.triggerConfig.Apply(
            m_axisValues[m_gpBinds.throttleAxis]);
        throttle = std::max(0.0f, throttle);   // trigger is unipolar

        // ---- Brake (left trigger) ----
        float brake = m_gpBinds.triggerConfig.Apply(
            m_axisValues[m_gpBinds.brakeAxis]);
        brake = std::max(0.0f, brake);

        vi.steer     = steer;
        vi.throttle  = throttle;
        vi.brake     = brake;
        vi.handbrake = m_keys.handbrake;
        vi.nitro     = m_keys.nitro;

        // Fall through to keyboard for any axis that wasn't touched
        // (gamepad connected but triggers at zero → allow keyboard throttle)
        if (std::abs(vi.throttle) < 0.02f && m_keys.throttle) vi.throttle = 1.0f;
        if (std::abs(vi.brake)    < 0.02f && m_keys.brake)    vi.brake    = 1.0f;
        if (std::abs(vi.steer)    < 0.02f) {
            if (m_keys.steerLeft && !m_keys.steerRight) vi.steer = -1.0f;
            if (m_keys.steerRight && !m_keys.steerLeft) vi.steer =  1.0f;
        }

    } else {
        // ---- Keyboard-only path ----
        // Steering: smooth ramp so it doesn't feel snappy
        // Note: SteerRamp is mutable state; we handle it externally
        // via the fixed-step tick.  Here we return raw digital values.
        // (The ramp update lives in FixedUpdate below for correctness.)
        if (m_keys.steerLeft  && !m_keys.steerRight) vi.steer = -1.0f;
        if (m_keys.steerRight && !m_keys.steerLeft)  vi.steer =  1.0f;

        vi.throttle  = m_keys.throttle ? 1.0f : 0.0f;
        vi.brake     = m_keys.brake    ? 1.0f : 0.0f;
        vi.handbrake = m_keys.handbrake;
        vi.nitro     = m_keys.nitro;
    }

    return vi;
}

} // namespace ArcadeRacer
