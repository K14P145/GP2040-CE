/*
 * SPDX-License-Identifier: MIT
 */

#ifndef _LIVECONFIG_H_
#define _LIVECONFIG_H_

#include <stdint.h>

#include "gpusbfunction.h"

// Live tuning interface.
//
// A vendor-defined HID interface (usage page 0xFF4A) that a web page talks to
// over WebHID while the controller stays a controller. Changes apply at once
// (in RAM); SAVE writes them to flash. No reboot into web config is needed.
//
// Reports: 64 bytes, no report IDs, little-endian.
//   Request: [0] command, [1] sequence, [2..] payload
//   Reply:   [0] command | 0x80, [1] sequence, [2] status, [3..] data
//
// Commands:
//   0x01 HELLO       -> [3] protocol, [4] stick count, [5] analog add-on loaded,
//                       [6..15] "GP2040LIVE", [16] input mode (3 = Keyboard)
//   0x02 GET_PARAMS  [2] stick, [3] page -> [3] stick | page << 4, [4..] int32 per
//                    parameter, 15 per page (page 0 = 1..15, page 1 = 16..)
//   0x03 SET_PARAM   [2] stick, [3] parameter, [4..7] int32 value
//                    -> same data as GET_PARAMS (the page holding the parameter)
//   0x04 SAVE        -> writes the settings to flash
//   0x05 GET_LIVE    -> per stick, 12 bytes from [3]: present, raw x, raw y,
//                       output x, output y (uint16, 0..65535, 32768 = center),
//                       D-pad mask, direction (0..7 clockwise from right, 0xFF none),
//                       stick click pressed; then [27..30] GPIO levels (bit per pin)
//   0x06 REBOOT      [2] 1 = web config, 2 = BOOTSEL (firmware update), 3 = controller
//   0x07 CALIBRATE   [2] stick, [3] 1 = center now, 2 = start range, 3 = finish range,
//                    4 = cancel range, 5 = reset to full range (and center now)
//                    -> [3] stick (status 2 if the range was too small)
//   0x08 PROFILE     [2] 0 = info, 1 = switch to profile [3] (0..7). The profile
//                    left keeps its unsaved changes in RAM; the new one's stick
//                    settings apply at once. SAVE writes all profiles, the choice
//                    and the input mode to flash.
//                    -> [3] active profile, [4] profile count,
//                       [6] 1 = saving will restart into another input mode
//
//   0x09 INPUT_MODE  [2] 0 = get, 1 = set [3] mode for the active profile (applied
//                    when the profile is saved; only modes this interface works in:
//                    XInput 0, Keyboard 3, Generic HID 14, SInput 17)
//                    -> [3] running mode, [4] mode set for the active profile
//
// The input mode belongs to the profile. SAVE restarts the controller only when
// the profile's input mode differs from the running one; it returns [5] = 1
// when a restart follows.
//
// HELLO also returns [17..20] the stick pins: X1, Y1, X2, Y2 (0xFF = none),
// and SAVE stores the active settings into the active profile before writing.
//
// Parameters (per stick):
//   1 mode (0 D-pad/keyboard, 1 left stick, 2 right stick)
//   2 invert (0 none, 1 X, 2 Y, 3 X+Y)
//   3 inner deadzone %     4 outer deadzone %
//   5 forced circularity   6 error rate (per mille, 1..1000)
//   7 smoothing on/off     8 smoothing factor x100
//   9 D-pad press %        10 D-pad release %
//   11 D-pad directions (4 or 8)
//   12 rotation, tenths of a degree (-450..450, + = clockwise)
//   13 keys A (HID codes, a byte each: right, down-right, down, down-left)
//   14 keys B (HID codes, a byte each: left, up-left, up, up-right)
//   15 stick click (SW): byte 0 GPIO (0xFF none), byte 1 gamepad button bit
//      (0 B1 .. 13 A2), byte 2 keyboard key, byte 3 its modifiers. Setting a GPIO assigns that pin
//      to the add-on in the pin mapping (and frees the stick's previous pin).
//   16 key modifiers per direction (4 bits each, directions as in keys A/B:
//      bit 0 Ctrl, 1 Shift, 2 Alt, 3 Win), so a direction can be e.g. Ctrl+W

#define LIVECONFIG_PROTOCOL_VERSION 8
#define LIVECONFIG_PROFILE_COUNT    8   // = max_count of AnalogOptions.profiles in config.proto
#define LIVECONFIG_PARAM_COUNT      16
#define LIVECONFIG_PARAMS_PER_PAGE  15

// XInput mode: OFF, ON or AUTO (AUTO = PC only; consoles keep the stock identity)
#ifndef LIVECONFIG_XINPUT_SETTING
#define LIVECONFIG_XINPUT_SETTING USBFunctionSetting::AUTO
#endif

static const uint8_t liveconfig_report_descriptor[] __attribute__((unused)) =
{
	0x06, 0x4A, 0xFF,  // USAGE_PAGE (Vendor Defined 0xFF4A)
	0x09, 0x01,        // USAGE (0x01)
	0xA1, 0x01,        // COLLECTION (Application)
	0x15, 0x00,        //   LOGICAL_MINIMUM (0)
	0x26, 0xFF, 0x00,  //   LOGICAL_MAXIMUM (255)
	0x75, 0x08,        //   REPORT_SIZE (8)
	0x95, 0x40,        //   REPORT_COUNT (64)
	0x09, 0x01,        //   USAGE (0x01)
	0x81, 0x02,        //   INPUT (Data,Var,Abs)
	0x09, 0x02,        //   USAGE (0x02)
	0x91, 0x02,        //   OUTPUT (Data,Var,Abs)
	0xC0               // END_COLLECTION
};

class LiveConfig : public GPUSBFunction {
public:
	LiveConfig(LiveConfig const&) = delete;
	void operator=(LiveConfig const&) = delete;
	static LiveConfig& getInstance()
	{
		static LiveConfig instance;
		return instance;
	}

	USBFunctionSetting setting(InputMode mode) override;
	const uint8_t* getReportDescriptor() override { return liveconfig_report_descriptor; }
	uint16_t getReportDescriptorLength() override { return sizeof(liveconfig_report_descriptor); }
	bool hasOutEndpoint() override { return true; }
	uint16_t getReport(uint8_t report_id, hid_report_type_t report_type, uint8_t* buffer, uint16_t reqlen) override;
	void setReport(uint8_t report_id, hid_report_type_t report_type, const uint8_t* buffer, uint16_t bufsize) override;
	void reportComplete() override { send(); }
	void usbUnmounted() override { replyPending = false; }
	void process() override { send(); }

	static constexpr uint16_t REPORT_SIZE = 64;

private:
	LiveConfig() = default;

	void send();
	void handle(const uint8_t* req);
	void writeParams(uint8_t stick, uint8_t page);
	bool getParam(uint8_t stick, uint8_t param, int32_t& value);
	bool setParam(uint8_t stick, uint8_t param, int32_t value);
	bool assignSwPin(uint8_t stick, int32_t pin);
	void ensureProfiles();
	void storeActiveProfile();
	bool loadProfile(uint8_t index);
	static bool liveModeAllowed(uint8_t mode);
	static bool needsRestart();

	uint8_t reply[REPORT_SIZE] = {};
	bool replyPending = false;
};

#endif
