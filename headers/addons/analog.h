#ifndef _Analog_H
#define _Analog_H

#include "gpaddon.h"
#include "GamepadEnums.h"
#include "BoardConfig.h"
#include "enums.pb.h"
#include "types.h"

#ifndef ANALOG_INPUT_ENABLED
#define ANALOG_INPUT_ENABLED 0
#endif

#ifndef ANALOG_ADC_1_VRX
#define ANALOG_ADC_1_VRX    -1
#endif

#ifndef ANALOG_ADC_1_VRY
#define ANALOG_ADC_1_VRY    -1
#endif

#ifndef ANALOG_ADC_1_MODE
#define ANALOG_ADC_1_MODE DPAD_MODE_LEFT_ANALOG
#endif

#ifndef ANALOG_ADC_1_INVERT
#define ANALOG_ADC_1_INVERT INVERT_NONE
#endif

#ifndef ANALOG_ADC_2_VRX
#define ANALOG_ADC_2_VRX    -1
#endif

#ifndef ANALOG_ADC_2_VRY
#define ANALOG_ADC_2_VRY    -1
#endif

#ifndef ANALOG_ADC_2_MODE
#define ANALOG_ADC_2_MODE DPAD_MODE_RIGHT_ANALOG
#endif

#ifndef ANALOG_ADC_2_INVERT
#define ANALOG_ADC_2_INVERT INVERT_NONE
#endif

#ifndef FORCED_CIRCULARITY_ENABLED
#define FORCED_CIRCULARITY_ENABLED 0
#endif

#ifndef FORCED_CIRCULARITY2_ENABLED
#define FORCED_CIRCULARITY2_ENABLED 0
#endif

#ifndef DEFAULT_INNER_DEADZONE
#define DEFAULT_INNER_DEADZONE 5
#endif

#ifndef DEFAULT_INNER_DEADZONE2
#define DEFAULT_INNER_DEADZONE2 5
#endif

#ifndef DEFAULT_OUTER_DEADZONE
#define DEFAULT_OUTER_DEADZONE 95
#endif

#ifndef DEFAULT_OUTER_DEADZONE2
#define DEFAULT_OUTER_DEADZONE2 95
#endif

#ifndef AUTO_CALIBRATE_ENABLED
#define AUTO_CALIBRATE_ENABLED 0
#endif

#ifndef AUTO_CALIBRATE2_ENABLED
#define AUTO_CALIBRATE2_ENABLED 0
#endif

#ifndef ANALOG_SMOOTHING_ENABLED
#define ANALOG_SMOOTHING_ENABLED 0
#endif

#ifndef ANALOG_SMOOTHING2_ENABLED
#define ANALOG_SMOOTHING2_ENABLED 0
#endif

#ifndef SMOOTHING_FACTOR
#define SMOOTHING_FACTOR 2
#endif

#ifndef SMOOTHING_FACTOR2
#define SMOOTHING_FACTOR2 2
#endif

#ifndef ANALOG_ERROR
#define ANALOG_ERROR 1000
#endif

#ifndef ANALOG_ERROR2
#define ANALOG_ERROR2 1000
#endif

// Analog Module Name
#define AnalogName "Analog"

// ---- Stick -> D-pad / keyboard (WASD) defaults ------------------------------
// When a stick's mode is "D-Pad / Keyboard" (DPAD_MODE_DIGITAL), the stick
// drives the D-pad instead of an analog stick. In Keyboard input mode the
// D-pad is sent as the keys set in Keyboard Mapping (e.g. W/A/S/D).
// These are the defaults; they are stored per stick and can be changed live
// from the live tuning page (see liveconfig.h).
// Percent of travel needed to press a direction.
#ifndef ANALOG_DPAD_PRESS_THRESHOLD
#define ANALOG_DPAD_PRESS_THRESHOLD 50
#endif
// Percent of travel at which the direction is released (hysteresis).
#ifndef ANALOG_DPAD_RELEASE_THRESHOLD
#define ANALOG_DPAD_RELEASE_THRESHOLD 40
#endif
// 8 = allow diagonals (two keys at once), 4 = only up/down/left/right.
#ifndef ANALOG_DPAD_DIRECTIONS
#define ANALOG_DPAD_DIRECTIONS 8
#endif
// Stick rotation in tenths of a degree (positive = clockwise).
#ifndef ANALOG_ROTATION
#define ANALOG_ROTATION 0
#endif
// Keyboard keys for the 8 directions in Keyboard input mode (HID key codes,
// one per byte). A: right, down-right, down, down-left. B: left, up-left, up,
// up-right. Defaults: D, -, S, - / A, -, W, - (diagonals press both neighbours).
#ifndef ANALOG_STICK_KEYS_A
#define ANALOG_STICK_KEYS_A 0x00160007
#endif
#ifndef ANALOG_STICK_KEYS_B
#define ANALOG_STICK_KEYS_B 0x001A0004
#endif
// Stick click (SW) default gamepad buttons: bit index, 10 = L3, 11 = R3
#ifndef ANALOG_SW_BUTTON
#define ANALOG_SW_BUTTON 10
#endif
#ifndef ANALOG_SW_BUTTON2
#define ANALOG_SW_BUTTON2 11
#endif
#ifndef ANALOG_SW_PIN
#define ANALOG_SW_PIN -1
#endif
#ifndef ANALOG_SW_KEY
#define ANALOG_SW_KEY 0
#endif
#ifndef ANALOG_SW_PIN2
#define ANALOG_SW_PIN2 -1
#endif
#ifndef ANALOG_SW_KEY2
#define ANALOG_SW_KEY2 0
#endif
#define ANALOG_SW_DEBOUNCE_MS 5

#define ADC_COUNT 2

typedef struct
{
    Pin_t x_pin;
    Pin_t y_pin;
    Pin_t x_pin_adc;
    Pin_t y_pin_adc;
    float x_value;
    float y_value;
    uint32_t x_center;
    uint32_t y_center;
    uint32_t x_min;
    uint32_t x_max;
    uint32_t y_min;
    uint32_t y_max;
    float xy_magnitude;
    float x_magnitude;
    float y_magnitude;
    InvertMode analog_invert;
    DpadMode analog_dpad;
    float x_ema;
    float y_ema;
    bool x_ema_initialized;
    bool y_ema_initialized;
    bool ema_option;
    float ema_smoothing;
    float error_rate;
    float in_deadzone;
    float out_deadzone;
    bool auto_calibration;
    bool forced_circularity;
    uint32_t joystick_center_x;
    uint32_t joystick_center_y;
    // Stick as D-pad / keyboard
    uint8_t dpad_state;      // current D-pad mask when used as a D-pad
    float dpad_press;        // 0.0 - 1.0 of travel
    float dpad_release;      // 0.0 - 1.0 of travel
    uint8_t dpad_directions; // 4 or 8
    int8_t sector;           // direction pressed: 0 right .. 7 up-right (clockwise), -1 none
    uint8_t keys[8];         // keyboard key per direction (Keyboard input mode)
    // Stick click (SW)
    int32_t sw_pin;          // GPIO, -1 = none
    uint8_t sw_button;       // gamepad button bit
    uint8_t sw_key;          // keyboard key
    uint8_t sw_mods;         // its modifiers (Ctrl, Shift, Alt, Win)
    uint32_t key_mods;       // modifiers per direction, 4 bits each
    bool sw_pressed;         // debounced
    bool sw_raw;
    uint32_t sw_changed_ms;
    // Range calibration in progress: raw ADC extremes seen
    uint16_t cal_min_x, cal_max_x, cal_min_y, cal_max_y;
    // Rotation
    float rotation_cos;
    float rotation_sin;
    // Live view: position after calibration/invert/smoothing, and the output
    float raw_x;
    float raw_y;
    float out_x;
    float out_y;
} adc_instance;

// One stick's live state for the tuning page
struct AnalogLiveStick {
    bool present;
    float raw_x, raw_y;   // 0.0 - 1.0, 0.5 = center
    float out_x, out_y;   // 0.0 - 1.0, 0.5 = center
    uint8_t dpad;         // D-pad mask in D-pad mode
    int8_t sector;        // direction pressed, 0..7 clockwise from right, -1 none
    bool sw;              // stick click pressed
};

class AnalogInput : public GPAddon {
public:
    static bool isAdcPin(Pin_t pin);
    static uint16_t readCalibrationSample(Pin_t pin);
    virtual bool available();
    virtual void setup();       // Analog Setup
    virtual void process();     // Analog Process
    virtual void preprocess() {}
    virtual void postprocess(bool sent) {}
    virtual void reinit();
    virtual std::string name() { return AnalogName; }

    // The loaded analog add-on, or nullptr (for the live tuning interface)
    static AnalogInput* getActive() { return active; }
    // Re-reads the tunable options (deadzones, mode, thresholds, rotation...)
    // from storage without touching pins or calibration. Core 0.
    void reloadTuning();
    void getLive(int stick_num, AnalogLiveStick& out) const;
    // Keyboard input mode: key codes the sticks in D-pad mode press now.
    // Returns how many were written to codes (at most max).
    uint8_t getStickKeys(uint8_t* codes, uint8_t max) const;

    // Calibration (live tuning). Changes apply at once and go to storage;
    // a save writes them to flash.
    bool calibrateCenter(int stick_num);       // current position becomes the center
    bool beginRangeCalibration(int stick_num); // start recording the extremes
    bool endRangeCalibration(int stick_num, bool keep); // keep = store the recorded range
    bool resetCalibration(int stick_num);      // full ADC range, center = now
    int rangeCalibrationStick() const { return cal_stick; }
private:
    static AnalogInput* active;
    bool keyboard_mode = false;  // Keyboard input mode: sticks send their own keys
    int cal_stick = -1;          // stick under range calibration, -1 none
    void loadTuning(int stick_num);
    void setupSwPin(int stick_num);
    void readSw(adc_instance & stick, Gamepad * gamepad);
    struct AxisSample {
        uint8_t stick;
        bool xAxis;
        Pin_t input;
    };

    float normalizePin(uint16_t adc_value, uint32_t center, uint32_t minimum, uint32_t maximum);
    float emaCalculation(int stick_num, float ema_value, float ema_previous);
    float magnitudeCalculation(int stick_num, adc_instance & adc_inst);
    void radialDeadzone(int stick_num, adc_instance & adc_inst);
    void processStick(int stick_num, Gamepad *gamepad, uint32_t joystickMax);
    void rotateStick(adc_instance & adc_inst);
    uint8_t stickToDpad(adc_instance & adc_inst);
    adc_instance adc_pairs[ADC_COUNT];
    float inverse_deadzone_span[ADC_COUNT];
    AxisSample samples[ADC_COUNT * 2];
    uint8_t sampleCount = 0;
};

#endif  // _Analog_H_
