#pragma once

#include <SDL3/SDL.h>
#include <array>
#include <cstdint>
#include <functional>
#include <algorithm> 
#include <cmath>

namespace ArcadeRacer {

// Forward-declared from VehicleController.h
struct VehicleInput;

// ============================================================
//  DeadzonedAxis
//
//  Maps a raw SDL gamepad axis value (int16_t ±32768) to a
//  clean float, applying a circular or linear deadzone and
//  an optional response curve for analog feel.
// ============================================================
struct DeadzonedAxis {
    float deadzone    = 0.12f;  // 0..1: ignore input below this
    float saturation  = 0.98f;  // 0..1: treat anything above this as 1.0
    float exponent    = 1.8f;   // >1 = progressive (gentle near centre, sharp at edge)

    float Apply(int16_t rawValue) const {
        float v = static_cast<float>(rawValue) / 32767.0f;
        v = std::clamp(v, -1.0f, 1.0f);

        float sign = (v >= 0.0f) ? 1.0f : -1.0f;
        float abs  = std::abs(v);

        // Dead-zone + saturation remap → [0, 1]
        if (abs < deadzone)    return 0.0f;
        if (abs > saturation)  return sign;

        float t = (abs - deadzone) / (saturation - deadzone);
        return sign * std::pow(t, exponent);
    }
};

// ============================================================
//  GamepadBindings  – which physical axes/buttons map to what
// ============================================================
struct GamepadBindings {
    // Axes
    SDL_GamepadAxis steerAxis    = SDL_GAMEPAD_AXIS_LEFTX;
    SDL_GamepadAxis throttleAxis = SDL_GAMEPAD_AXIS_RIGHT_TRIGGER;
    SDL_GamepadAxis brakeAxis    = SDL_GAMEPAD_AXIS_LEFT_TRIGGER;

    // Buttons
    SDL_GamepadButton handbrakeButton = SDL_GAMEPAD_BUTTON_EAST;   // B / Circle
    SDL_GamepadButton nitroButton     = SDL_GAMEPAD_BUTTON_SOUTH;  // A / Cross
    SDL_GamepadButton resetButton     = SDL_GAMEPAD_BUTTON_START;

    // Deadzone configs per axis
    DeadzonedAxis steerConfig    { .deadzone = 0.10f, .exponent = 1.6f };
    DeadzonedAxis triggerConfig  { .deadzone = 0.04f, .exponent = 1.4f }; // triggers
};

// ============================================================
//  KeyboardBindings  – WASD / Arrow keys mapping
// ============================================================
struct KeyboardBindings {
    SDL_Scancode throttleKey  = SDL_SCANCODE_W;
    SDL_Scancode brakeKey     = SDL_SCANCODE_S;
    SDL_Scancode steerLeft    = SDL_SCANCODE_A;
    SDL_Scancode steerRight   = SDL_SCANCODE_D;
    SDL_Scancode throttleAlt  = SDL_SCANCODE_UP;
    SDL_Scancode brakeAlt     = SDL_SCANCODE_DOWN;
    SDL_Scancode steerLeftAlt = SDL_SCANCODE_LEFT;
    SDL_Scancode steerRightAlt= SDL_SCANCODE_RIGHT;
    SDL_Scancode handbrakeKey = SDL_SCANCODE_SPACE;
    SDL_Scancode nitroKey     = SDL_Scancode(SDL_SCANCODE_LSHIFT);
};

// ============================================================
//  InputManager
//
//  Owns SDL gamepad handles and translates raw events +
//  polled axis state into a clean VehicleInput every tick.
//
//  Usage:
//    InputManager input;
//    input.Init();
//    // in SDL event loop:
//    input.ProcessEvent(sdlEvent);
//    // in physics tick:
//    VehicleInput vi = input.BuildVehicleInput();
//    vehicle.FixedUpdate(physics, vi, dt);
// ============================================================
class InputManager {
public:
    InputManager() = default;
    ~InputManager() { Shutdown(); }

    void Init(GamepadBindings  gbinds = {},
              KeyboardBindings kbinds = {});
    void Shutdown();

    // Feed every SDL_Event here (call inside your event loop)
    void ProcessEvent(const SDL_Event& event);

    // Call once per physics tick – merges keyboard + gamepad
    // Gamepad wins over keyboard when a gamepad is connected.
    VehicleInput BuildVehicleInput() const;

    // True if at least one gamepad is open
    bool HasGamepad() const { return m_gamepad != nullptr; }

    // Callbacks for optional game-level bindings
    using ButtonCallback = std::function<void()>;
    void OnReset(ButtonCallback cb) { m_resetCb = std::move(cb); }

private:
    void OpenFirstGamepad();
    void CloseGamepad();

    // Keyboard digital state
    struct KeyState {
        bool throttle    = false;
        bool brake       = false;
        bool steerLeft   = false;
        bool steerRight  = false;
        bool handbrake   = false;
        bool nitro       = false;
    };

    // Keyboard steering ramp (smooth digital→analog)
    struct SteerRamp {
        float value      = 0.0f;   // current [-1, +1]
        float rampSpeed  = 3.5f;   // units/second to ramp up
        float returnSpeed= 6.0f;   // units/second to return to centre
        void Update(float target, float dt);
    };

    SDL_Gamepad*      m_gamepad  = nullptr;
    GamepadBindings   m_gpBinds;
    KeyboardBindings  m_kbBinds;

    KeyState          m_keys;
    SteerRamp         m_steerRamp;

    ButtonCallback    m_resetCb;

    // Track last known gamepad axis values
    std::array<int16_t, SDL_GAMEPAD_AXIS_COUNT> m_axisValues{};
};

} // namespace ArcadeRacer
