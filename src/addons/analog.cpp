#include "addons/analog.h"
#include "config.pb.h"
#include "enums.pb.h"
#include "hardware/adc.h"
#include "helper.h"
#include "storagemanager.h"
#include "drivermanager.h"
#include "pico/platform.h"
#include "hardware/gpio.h"
#include "pico/time.h"

#include <algorithm>
#include <math.h>

#define ADC_MAX ((1 << 12) - 1) // 4095
#define ADC_PIN_OFFSET ADC_BASE_PIN
#define ANALOG_MAX 1.0f
#define ANALOG_CENTER 0.5f
#define ANALOG_MINIMUM 0.0f
#define ANALOG_MIN_DEADZONE_BAND 0.01f

bool AnalogInput::available() {
    return Storage::getInstance().getAddonOptions().analogOptions.enabled;
}

bool AnalogInput::isAdcPin(Pin_t pin) {
    return pin >= static_cast<Pin_t>(ADC_PIN_OFFSET) && pin < static_cast<Pin_t>(ADC_PIN_OFFSET + NUM_ADC_CHANNELS - 1);
}

uint16_t AnalogInput::readCalibrationSample(Pin_t pin) {
    if (!isAdcPin(pin)) {
        return 0;
    }

    adc_gpio_init(pin);
    adc_select_input(pin - ADC_PIN_OFFSET);
    uint32_t sum = 0;
    
    for (int i = 0; i < 16; i++) {
        sum += adc_read();
    }

    return (sum + 8) / 16;
}

AnalogInput* AnalogInput::active = nullptr;

// Reads one stick's tunable options from storage. Safe to call while running:
// pins and calibration are left alone.
void AnalogInput::loadTuning(int i) {
    const AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
    adc_instance& s = adc_pairs[i];
    const bool first = (i == 0);

    const bool emaWas = s.ema_option;
    s.analog_invert = first ? o.analogAdc1Invert : o.analogAdc2Invert;
    s.analog_dpad = first ? o.analogAdc1Mode : o.analogAdc2Mode;
    s.ema_option = first ? o.analog_smoothing : o.analog_smoothing2;
    const float strength = first ? o.smoothing_factor : o.smoothing_factor2;
    s.error_rate = (first ? o.analog_error : o.analog_error2) / 1000.0f;
    s.in_deadzone = (first ? o.inner_deadzone : o.inner_deadzone2) / 100.0f;
    s.out_deadzone = (first ? o.outer_deadzone : o.outer_deadzone2) / 100.0f;
    s.forced_circularity = first ? o.forced_circularity : o.forced_circularity2;

    s.in_deadzone = std::clamp(s.in_deadzone, ANALOG_MINIMUM, ANALOG_MAX - ANALOG_MIN_DEADZONE_BAND);
    s.out_deadzone = std::clamp(s.out_deadzone, s.in_deadzone + ANALOG_MIN_DEADZONE_BAND, ANALOG_MAX);
    inverse_deadzone_span[i] = 1.0f / (s.out_deadzone - s.in_deadzone);

    s.ema_option = s.ema_option && strength > 0.0f && strength <= 10.0f;
    s.ema_smoothing = s.ema_option ? powf(10.0f, -0.5f * strength) : 0.0f;
    if (s.ema_option != emaWas) {
        s.x_ema_initialized = false;
        s.y_ema_initialized = false;
    }
    if (s.error_rate <= 0.0f || s.error_rate > 1.0f) {
        s.error_rate = 1.0f;
    }

    // Stick as D-pad / keyboard
    uint32_t press = first ? o.dpad_press_threshold : o.dpad_press_threshold2;
    uint32_t release = first ? o.dpad_release_threshold : o.dpad_release_threshold2;
    press = std::clamp<uint32_t>(press, 5, 100);
    release = std::clamp<uint32_t>(release, 1, press);
    s.dpad_press = press / 100.0f;
    s.dpad_release = release / 100.0f;
    s.dpad_directions = ((first ? o.dpad_directions : o.dpad_directions2) == 4) ? 4 : 8;
    if (s.analog_dpad != DpadMode::DPAD_MODE_DIGITAL) {
        s.dpad_state = 0;
        s.sector = -1;
    }
    const uint32_t ka = first ? o.stick_keys_a : o.stick_keys_a2;
    const uint32_t kb = first ? o.stick_keys_b : o.stick_keys_b2;
    for (int k = 0; k < 4; k++) {
        s.keys[k] = (uint8_t)((ka >> (8 * k)) & 0xFF);
        s.keys[k + 4] = (uint8_t)((kb >> (8 * k)) & 0xFF);
    }

    // Stick click (SW)
    const int32_t swPin = first ? o.sw_pin : o.sw_pin2;
    s.sw_button = (uint8_t)std::min<uint32_t>(first ? o.sw_button : o.sw_button2, 13);
    s.sw_key = (uint8_t)((first ? o.sw_key : o.sw_key2) & 0xFF);
    s.sw_mods = (uint8_t)((first ? o.sw_mods : o.sw_mods2) & 0x0F);
    s.key_mods = first ? o.stick_mods : o.stick_mods2;
    if (swPin != s.sw_pin) {
        s.sw_pin = (swPin >= 0 && swPin < (int32_t)NUM_BANK0_GPIOS) ? swPin : -1;
        s.sw_pressed = false;
        s.sw_raw = false;
        setupSwPin(i);
    }

    // Rotation, tenths of a degree
    int32_t tenths = std::clamp<int32_t>(first ? o.rotation : o.rotation2, -450, 450);
    const float rad = (tenths / 10.0f) * (float)M_PI / 180.0f;
    s.rotation_cos = cosf(rad);
    s.rotation_sin = sinf(rad);
}

void AnalogInput::setupSwPin(int i) {
    const int32_t pin = adc_pairs[i].sw_pin;
    if (pin < 0) {
        return;
    }
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);
}

void AnalogInput::reinit() {
    // A profile change re-initialises the standard GPIO; keep the SW pins set up
    for (int i = 0; i < ADC_COUNT; i++) {
        setupSwPin(i);
    }
}

// Debounced stick click. Pressed = pin pulled low.
void __not_in_flash_func(AnalogInput::readSw)(adc_instance & s, Gamepad * gamepad) {
    if (s.sw_pin < 0) {
        return;
    }
    const bool raw = !gpio_get(s.sw_pin);
    const uint32_t now = to_ms_since_boot(get_absolute_time());
    if (raw != s.sw_raw) {
        s.sw_raw = raw;
        s.sw_changed_ms = now;
    } else if (raw != s.sw_pressed && (now - s.sw_changed_ms) >= ANALOG_SW_DEBOUNCE_MS) {
        s.sw_pressed = raw;
    }
    // In Keyboard input mode the click sends its key (getStickKeys)
    if (s.sw_pressed && !keyboard_mode) {
        gamepad->state.buttons |= (1U << s.sw_button);
    }
}

void AnalogInput::reloadTuning() {
    for (int i = 0; i < ADC_COUNT; i++) {
        loadTuning(i);
    }
}

void AnalogInput::getLive(int stick_num, AnalogLiveStick& out) const {
    out = {};
    if (stick_num < 0 || stick_num >= ADC_COUNT) {
        return;
    }
    const adc_instance& s = adc_pairs[stick_num];
    out.present = isValidPin(s.x_pin) || isValidPin(s.y_pin);
    out.raw_x = s.raw_x;
    out.raw_y = s.raw_y;
    out.out_x = s.out_x;
    out.out_y = s.out_y;
    out.dpad = s.dpad_state;
    out.sector = s.sector;
    out.sw = s.sw_pressed;
}

// Adds a key and its modifiers (bit 0 Ctrl, 1 Shift, 2 Alt, 3 Win)
static void addKey(uint8_t* codes, uint8_t& n, uint8_t max, uint8_t key, uint8_t mods) {
    for (int b = 0; b < 4; b++) {
        if ((mods & (1 << b)) && n < max) codes[n++] = (uint8_t)(0xE0 + b);
    }
    if (key != 0 && n < max) codes[n++] = key;
}

uint8_t AnalogInput::getStickKeys(uint8_t* codes, uint8_t max) const {
    uint8_t n = 0;
    if (!keyboard_mode) {
        return 0;
    }
    for (int i = 0; i < ADC_COUNT; i++) {
        const adc_instance& s = adc_pairs[i];
        if (s.sw_pressed && (s.sw_key != 0 || s.sw_mods != 0)) {
            addKey(codes, n, max, s.sw_key, s.sw_mods);
        }
        if (s.analog_dpad != DpadMode::DPAD_MODE_DIGITAL || s.sector < 0) {
            continue;
        }
        const int sec = s.sector;
        auto modsOf = [&](int d) { return (uint8_t)((s.key_mods >> (4 * d)) & 0xF); };
        auto bound = [&](int d) { return s.keys[d] != 0 || modsOf(d) != 0; };
        if (bound(sec)) {
            addKey(codes, n, max, s.keys[sec], modsOf(sec));
        } else if (sec & 1) {
            // Empty diagonal: press both neighbours, each with its modifiers
            addKey(codes, n, max, s.keys[sec - 1], modsOf(sec - 1));
            addKey(codes, n, max, s.keys[(sec + 1) & 7], modsOf((sec + 1) & 7));
        }
    }
    return n;
}

void AnalogInput::setup() {
    const AnalogOptions& analogOptions = Storage::getInstance().getAddonOptions().analogOptions;

    // Pins and calibration (set once per boot)
    adc_pairs[0].x_pin = analogOptions.analogAdc1PinX;
    adc_pairs[0].y_pin = analogOptions.analogAdc1PinY;
    adc_pairs[0].auto_calibration = analogOptions.auto_calibrate;
    adc_pairs[0].joystick_center_x = analogOptions.joystick_center_x;
    adc_pairs[0].joystick_center_y = analogOptions.joystick_center_y;
    adc_pairs[0].x_min = analogOptions.joystick_min_x;
    adc_pairs[0].x_max = analogOptions.joystick_max_x;
    adc_pairs[0].y_min = analogOptions.joystick_min_y;
    adc_pairs[0].y_max = analogOptions.joystick_max_y;
    adc_pairs[1].x_pin = analogOptions.analogAdc2PinX;
    adc_pairs[1].y_pin = analogOptions.analogAdc2PinY;
    adc_pairs[1].auto_calibration = analogOptions.auto_calibrate2;
    adc_pairs[1].joystick_center_x = analogOptions.joystick_center_x2;
    adc_pairs[1].joystick_center_y = analogOptions.joystick_center_y2;
    adc_pairs[1].x_min = analogOptions.joystick_min_x2;
    adc_pairs[1].x_max = analogOptions.joystick_max_x2;
    adc_pairs[1].y_min = analogOptions.joystick_min_y2;
    adc_pairs[1].y_max = analogOptions.joystick_max_y2;

    // Setup defaults and helpers
    sampleCount = 0;
    for (int i = 0; i < ADC_COUNT; i++) {
        if (!isAdcPin(adc_pairs[i].x_pin)) {
            adc_pairs[i].x_pin = -1;
        }
        if (!isAdcPin(adc_pairs[i].y_pin)) {
            adc_pairs[i].y_pin = -1;
        }

        adc_pairs[i].x_pin_adc = adc_pairs[i].x_pin - ADC_PIN_OFFSET;
        adc_pairs[i].y_pin_adc = adc_pairs[i].y_pin - ADC_PIN_OFFSET;
        if (isValidPin(adc_pairs[i].x_pin)) samples[sampleCount++] = { (uint8_t)i, true, adc_pairs[i].x_pin_adc };
        if (isValidPin(adc_pairs[i].y_pin)) samples[sampleCount++] = { (uint8_t)i, false, adc_pairs[i].y_pin_adc };
        adc_pairs[i].x_value = ANALOG_CENTER;
        adc_pairs[i].y_value = ANALOG_CENTER;
        adc_pairs[i].xy_magnitude = 0.0f;
        adc_pairs[i].x_magnitude = 0.0f;
        adc_pairs[i].y_magnitude = 0.0f;
        adc_pairs[i].x_ema_initialized = false;
        adc_pairs[i].y_ema_initialized = false;
        adc_pairs[i].x_ema = ANALOG_CENTER;
        adc_pairs[i].y_ema = ANALOG_CENTER;
        adc_pairs[i].ema_option = false;
        adc_pairs[i].dpad_state = 0;
        adc_pairs[i].sector = -1;
        adc_pairs[i].sw_pin = -2;   // forces loadTuning to set the pin up
        adc_pairs[i].sw_pressed = false;
        adc_pairs[i].sw_raw = false;
        adc_pairs[i].sw_changed_ms = 0;
        adc_pairs[i].raw_x = adc_pairs[i].raw_y = ANALOG_CENTER;
        adc_pairs[i].out_x = adc_pairs[i].out_y = ANALOG_CENTER;
        loadTuning(i);
    }

    // Intialize and auto center X/Y for each pair
    for (int i = 0; i < ADC_COUNT; i++) {
        if(isValidPin(adc_pairs[i].x_pin)) {
            adc_gpio_init(adc_pairs[i].x_pin);
            if (adc_pairs[i].auto_calibration) {
                adc_pairs[i].x_center = readCalibrationSample(adc_pairs[i].x_pin);
            } else {
                // if auto calibration is disabled, attempt to use stored manual calibration value
                adc_pairs[i].x_center = adc_pairs[i].joystick_center_x;
            }
        }
        if(isValidPin(adc_pairs[i].y_pin)) {
            adc_gpio_init(adc_pairs[i].y_pin);
            if (adc_pairs[i].auto_calibration) {
                adc_pairs[i].y_center = readCalibrationSample(adc_pairs[i].y_pin);
            } else {
                // if auto calibration is disabled, attempt to use stored manual calibration value
                adc_pairs[i].y_center = adc_pairs[i].joystick_center_y;
            }
        }
    }

    active = this;
}

void __force_inline AnalogInput::processStick(
        int stick_num, Gamepad *gamepad, uint32_t joystickMax) {
    adc_instance &stick = adc_pairs[stick_num];
    stick.raw_x = stick.x_value;
    stick.raw_y = stick.y_value;
    rotateStick(stick);
    stick.xy_magnitude = magnitudeCalculation(stick_num, stick);
    if (stick.xy_magnitude <= stick.in_deadzone) {
        stick.x_value = ANALOG_CENTER;
        stick.y_value = ANALOG_CENTER;
    } else {
        radialDeadzone(stick_num, stick);
    }
    stick.out_x = stick.x_value;
    stick.out_y = stick.y_value;

    // D-pad / keyboard mode: turn the stick direction into D-pad presses.
    if (stick.analog_dpad == DpadMode::DPAD_MODE_DIGITAL) {
        stick.dpad_state = stickToDpad(stick);
        // In Keyboard input mode the stick sends its own keys (getStickKeys);
        // elsewhere it drives the D-pad
        if (!keyboard_mode) {
            gamepad->state.dpad |= stick.dpad_state;
        }
        return;
    }

    if (stick.x_value == ANALOG_CENTER && stick.y_value == ANALOG_CENTER) {
        return;
    }

    // If MID is 0x8000, clamp our max to 0xFFFF in case we are at 0x10000. 0x7FFF will max at 0xFFFE.
    uint16_t const clampedX = static_cast<uint16_t>(std::min(
        static_cast<uint32_t>(joystickMax * std::min(stick.x_value, 1.0f)), UINT32_C(0xFFFF)));
    uint16_t const clampedY = static_cast<uint16_t>(std::min(
        static_cast<uint32_t>(joystickMax * std::min(stick.y_value, 1.0f)), UINT32_C(0xFFFF)));

    if (stick.analog_dpad == DpadMode::DPAD_MODE_LEFT_ANALOG) {
        gamepad->state.lx = clampedX;
        gamepad->state.ly = clampedY;
    } else if (stick.analog_dpad == DpadMode::DPAD_MODE_RIGHT_ANALOG) {
        gamepad->state.rx = clampedX;
        gamepad->state.ry = clampedY;
    }
}

void __not_in_flash_func(AnalogInput::process)() {
    uint32_t joystickMid = GAMEPAD_JOYSTICK_MID;
    uint32_t joystickMax = GAMEPAD_JOYSTICK_MAX;

    if (sampleCount != 0) {
        adc_select_input(samples[0].input);
        hw_set_bits(&adc_hw->cs, ADC_CS_START_ONCE_BITS);
    }

    Gamepad *gamepad = Storage::getInstance().GetGamepad();
    // The input mode is set after the add-ons load, so it is read here
    keyboard_mode = (DriverManager::getInstance().getInputMode() == INPUT_MODE_KEYBOARD);
    for (int i = 0; i < ADC_COUNT; i++) {
        readSw(adc_pairs[i], gamepad);
    }
    if (DriverManager::getInstance().getDriver() != nullptr) {
        joystickMid = DriverManager::getInstance().getDriver()->GetJoystickMidValue();
        joystickMax = joystickMid * 2; // 0x8000 mid must be 0x10000 max, but we reduce by 1 if we're maxed out
    }

    for (uint sample = 0; sample < sampleCount; sample++) {
        while (!(adc_hw->cs & ADC_CS_READY_BITS)) tight_loop_contents();
        uint16_t adcValue = (uint16_t)adc_hw->result;

        if (sample + 1 < sampleCount) {
            adc_select_input(samples[sample + 1].input);
            hw_set_bits(&adc_hw->cs, ADC_CS_START_ONCE_BITS);
        }

        AxisSample& axis = samples[sample];
        adc_instance& stick = adc_pairs[axis.stick];
        if (axis.stick == cal_stick) {
            if (axis.xAxis) {
                stick.cal_min_x = std::min(stick.cal_min_x, adcValue);
                stick.cal_max_x = std::max(stick.cal_max_x, adcValue);
            } else {
                stick.cal_min_y = std::min(stick.cal_min_y, adcValue);
                stick.cal_max_y = std::max(stick.cal_max_y, adcValue);
            }
        }
        float value = axis.xAxis
            ? normalizePin(adcValue, stick.x_center, stick.x_min, stick.x_max)
            : normalizePin(adcValue, stick.y_center, stick.y_min, stick.y_max);
        if (axis.xAxis) {
            if (stick.analog_invert == InvertMode::INVERT_X || stick.analog_invert == InvertMode::INVERT_XY) value = ANALOG_MAX - value;
            if (stick.ema_option) {
                if (stick.x_ema_initialized)
                    value = emaCalculation(axis.stick, value, stick.x_ema);
                stick.x_ema = value;
                stick.x_ema_initialized = true;
            }
            stick.x_value = value;
        } else {
            if (stick.analog_invert == InvertMode::INVERT_Y || stick.analog_invert == InvertMode::INVERT_XY) value = ANALOG_MAX - value;
            if (stick.ema_option) {
                if (stick.y_ema_initialized)
                    value = emaCalculation(axis.stick, value, stick.y_ema);
                stick.y_ema = value;
                stick.y_ema_initialized = true;
            }
            stick.y_value = value;
        }

        if (sample + 1 == sampleCount || samples[sample + 1].stick != axis.stick) {
            processStick(axis.stick, gamepad, joystickMax);
        }
    }
}

float __not_in_flash_func(AnalogInput::normalizePin)(uint16_t adc_value, uint32_t center, uint32_t minimum, uint32_t maximum) {
    // Only a valid calibration changes the raw ADC scaling
    if (minimum < center && center < maximum && maximum <= ADC_MAX) {
        const float delta = (float)adc_value - center;
        const float span = adc_value < center ? center - minimum : maximum - center;
        return std::clamp(ANALOG_CENTER + ANALOG_CENTER * (delta / span), ANALOG_MINIMUM, ANALOG_MAX);
    }
    return ((float)adc_value) / ADC_MAX;
}

float AnalogInput::emaCalculation(int stick_num, float ema_value, float ema_previous) {
    return ema_previous + adc_pairs[stick_num].ema_smoothing * (ema_value - ema_previous);
}

float AnalogInput::magnitudeCalculation(int stick_num, adc_instance & adc_inst) {
    adc_inst.x_magnitude = adc_inst.x_value - ANALOG_CENTER;
    adc_inst.y_magnitude = adc_inst.y_value - ANALOG_CENTER;
    return adc_pairs[stick_num].error_rate * std::sqrt((adc_inst.x_magnitude * adc_inst.x_magnitude) + (adc_inst.y_magnitude * adc_inst.y_magnitude));
}

void __not_in_flash_func(AnalogInput::radialDeadzone)(int stick_num, adc_instance & adc_inst) {
    float scaling_factor = (adc_inst.xy_magnitude - adc_pairs[stick_num].in_deadzone) * inverse_deadzone_span[stick_num];
    if (adc_pairs[stick_num].forced_circularity == true) {
        scaling_factor = std::fmin(scaling_factor, ANALOG_CENTER * adc_inst.error_rate);
    }
    scaling_factor /= adc_inst.xy_magnitude;
    adc_inst.x_value = (adc_inst.x_magnitude * scaling_factor) + ANALOG_CENTER;
    adc_inst.y_value = (adc_inst.y_magnitude * scaling_factor) + ANALOG_CENTER;
    adc_inst.x_value = std::clamp(adc_inst.x_value, ANALOG_MINIMUM, ANALOG_MAX);
    adc_inst.y_value = std::clamp(adc_inst.y_value, ANALOG_MINIMUM, ANALOG_MAX);
}

// Rotate the raw stick position around the center (before deadzones).
void __not_in_flash_func(AnalogInput::rotateStick)(adc_instance & adc_inst) {
    if (adc_inst.rotation_sin == 0.0f) {
        return;
    }
    // Screen coordinates: +x right, +y down, so this rotates clockwise for positive angles.
    const float dx = adc_inst.x_value - ANALOG_CENTER;
    const float dy = adc_inst.y_value - ANALOG_CENTER;
    adc_inst.x_value = std::clamp(ANALOG_CENTER + dx * adc_inst.rotation_cos - dy * adc_inst.rotation_sin, ANALOG_MINIMUM, ANALOG_MAX);
    adc_inst.y_value = std::clamp(ANALOG_CENTER + dx * adc_inst.rotation_sin + dy * adc_inst.rotation_cos, ANALOG_MINIMUM, ANALOG_MAX);
}

// Convert the (deadzone-processed) stick position to a D-pad mask.
// Uses angle sectors so diagonals need a real diagonal push, plus hysteresis on
// the travel so a key does not flicker when the stick sits near the threshold.
uint8_t __not_in_flash_func(AnalogInput::stickToDpad)(adc_instance & adc_inst) {
    const float dx = adc_inst.x_value - ANALOG_CENTER;   // -0.5 .. 0.5, + = right
    const float dy = adc_inst.y_value - ANALOG_CENTER;   // -0.5 .. 0.5, + = down
    const float travel = std::sqrt(dx * dx + dy * dy) / ANALOG_CENTER;  // 0 .. ~1

    const float threshold = adc_inst.dpad_state ? adc_inst.dpad_release : adc_inst.dpad_press;
    if (travel < threshold) {
        adc_inst.sector = -1;
        return 0;
    }

    // Angle in degrees, 0 = right, 90 = down (screen coordinates)
    float angle = atan2f(dy, dx) * 180.0f / (float)M_PI;
    if (angle < 0.0f) angle += 360.0f;

    static const uint8_t dirs8[8] = {
        GAMEPAD_MASK_RIGHT,
        GAMEPAD_MASK_RIGHT | GAMEPAD_MASK_DOWN,
        GAMEPAD_MASK_DOWN,
        GAMEPAD_MASK_DOWN | GAMEPAD_MASK_LEFT,
        GAMEPAD_MASK_LEFT,
        GAMEPAD_MASK_LEFT | GAMEPAD_MASK_UP,
        GAMEPAD_MASK_UP,
        GAMEPAD_MASK_UP | GAMEPAD_MASK_RIGHT,
    };
    static const uint8_t dirs4[4] = {
        GAMEPAD_MASK_RIGHT, GAMEPAD_MASK_DOWN, GAMEPAD_MASK_LEFT, GAMEPAD_MASK_UP,
    };

    if (adc_inst.dpad_directions == 4) {
        int sector = (int)((angle + 45.0f) / 90.0f) % 4;
        adc_inst.sector = (int8_t)(sector * 2);
        return dirs4[sector];
    }
    int sector = (int)((angle + 22.5f) / 45.0f) % 8;
    adc_inst.sector = (int8_t)sector;
    return dirs8[sector];
}

// ---------------------------------------------------------------------------
// Calibration (live tuning)

bool AnalogInput::calibrateCenter(int i) {
    if (i < 0 || i >= ADC_COUNT) return false;
    adc_instance& s = adc_pairs[i];
    if (!isValidPin(s.x_pin) && !isValidPin(s.y_pin)) return false;
    AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
    const bool first = (i == 0);
    if (isValidPin(s.x_pin)) {
        s.x_center = readCalibrationSample(s.x_pin);
        if (first) { o.joystick_center_x = s.x_center; o.has_joystick_center_x = true; }
        else { o.joystick_center_x2 = s.x_center; o.has_joystick_center_x2 = true; }
    }
    if (isValidPin(s.y_pin)) {
        s.y_center = readCalibrationSample(s.y_pin);
        if (first) { o.joystick_center_y = s.y_center; o.has_joystick_center_y = true; }
        else { o.joystick_center_y2 = s.y_center; o.has_joystick_center_y2 = true; }
    }
    // The stored center is used from now on instead of sampling at boot
    s.auto_calibration = false;
    if (first) { o.auto_calibrate = false; o.has_auto_calibrate = true; }
    else { o.auto_calibrate2 = false; o.has_auto_calibrate2 = true; }
    s.x_ema_initialized = false;
    s.y_ema_initialized = false;
    return true;
}

bool AnalogInput::beginRangeCalibration(int i) {
    if (i < 0 || i >= ADC_COUNT) return false;
    adc_instance& s = adc_pairs[i];
    if (!isValidPin(s.x_pin) && !isValidPin(s.y_pin)) return false;
    s.cal_min_x = s.cal_min_y = ADC_MAX;
    s.cal_max_x = s.cal_max_y = 0;
    cal_stick = i;
    return true;
}

bool AnalogInput::endRangeCalibration(int i, bool keep) {
    if (i < 0 || i >= ADC_COUNT || cal_stick != i) return false;
    cal_stick = -1;
    if (!keep) return true;
    adc_instance& s = adc_pairs[i];
    // Each axis must have moved well past its center on both sides
    const uint32_t MIN_SWING = ADC_MAX / 8;
    auto okAxis = [&](bool valid, uint32_t lo, uint32_t hi, uint32_t center) {
        return !valid || (lo + MIN_SWING < center && center + MIN_SWING < hi);
    };
    if (!okAxis(isValidPin(s.x_pin), s.cal_min_x, s.cal_max_x, s.x_center) ||
        !okAxis(isValidPin(s.y_pin), s.cal_min_y, s.cal_max_y, s.y_center)) {
        return false;
    }
    // Pull the ends in slightly so a full push reliably reaches 100%
    auto inset = [](uint32_t edge, uint32_t center) {
        return (edge < center) ? edge + (center - edge) / 64 : edge - (edge - center) / 64;
    };
    AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
    const bool first = (i == 0);
    if (isValidPin(s.x_pin)) {
        s.x_min = inset(s.cal_min_x, s.x_center);
        s.x_max = inset(s.cal_max_x, s.x_center);
        if (first) { o.joystick_min_x = s.x_min; o.joystick_max_x = s.x_max; o.has_joystick_min_x = o.has_joystick_max_x = true;
                     o.joystick_center_x = s.x_center; o.has_joystick_center_x = true; }
        else { o.joystick_min_x2 = s.x_min; o.joystick_max_x2 = s.x_max; o.has_joystick_min_x2 = o.has_joystick_max_x2 = true;
               o.joystick_center_x2 = s.x_center; o.has_joystick_center_x2 = true; }
    }
    if (isValidPin(s.y_pin)) {
        s.y_min = inset(s.cal_min_y, s.y_center);
        s.y_max = inset(s.cal_max_y, s.y_center);
        if (first) { o.joystick_min_y = s.y_min; o.joystick_max_y = s.y_max; o.has_joystick_min_y = o.has_joystick_max_y = true;
                     o.joystick_center_y = s.y_center; o.has_joystick_center_y = true; }
        else { o.joystick_min_y2 = s.y_min; o.joystick_max_y2 = s.y_max; o.has_joystick_min_y2 = o.has_joystick_max_y2 = true;
               o.joystick_center_y2 = s.y_center; o.has_joystick_center_y2 = true; }
    }
    // Keep the center that the range was measured around
    s.auto_calibration = false;
    if (first) { o.auto_calibrate = false; o.has_auto_calibrate = true; }
    else { o.auto_calibrate2 = false; o.has_auto_calibrate2 = true; }
    return true;
}

bool AnalogInput::resetCalibration(int i) {
    if (i < 0 || i >= ADC_COUNT) return false;
    if (cal_stick == i) cal_stick = -1;
    adc_instance& s = adc_pairs[i];
    AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
    const bool first = (i == 0);
    s.x_min = s.y_min = 0;
    s.x_max = s.y_max = ADC_MAX;
    if (first) { o.joystick_min_x = o.joystick_min_y = 0; o.joystick_max_x = o.joystick_max_y = ADC_MAX;
                 o.has_joystick_min_x = o.has_joystick_min_y = o.has_joystick_max_x = o.has_joystick_max_y = true; }
    else { o.joystick_min_x2 = o.joystick_min_y2 = 0; o.joystick_max_x2 = o.joystick_max_y2 = ADC_MAX;
           o.has_joystick_min_x2 = o.has_joystick_min_y2 = o.has_joystick_max_x2 = o.has_joystick_max_y2 = true; }
    return calibrateCenter(i);
}
