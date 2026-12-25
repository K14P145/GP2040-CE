/*
 * SPDX-License-Identifier: MIT
 */

#include "liveconfig.h"

#include <string.h>
#include <algorithm>

#include "BoardConfig.h"
#include "config.pb.h"
#include "enums.pb.h"
#include "eventmanager.h"
#include "inputmodes.h"
#include "storagemanager.h"
#include "system.h"
#include "addons/analog.h"
#include "drivermanager.h"
#include "gamepad.h"
#include "hardware/gpio.h"
#include "events/GPRestartEvent.h"
#include "events/GPStorageSaveEvent.h"

// Commands
#define CMD_HELLO       0x01
#define CMD_GET_PARAMS  0x02
#define CMD_SET_PARAM   0x03
#define CMD_SAVE        0x04
#define CMD_GET_LIVE    0x05
#define CMD_REBOOT      0x06
#define CMD_CALIBRATE   0x07
#define CMD_PROFILE     0x08
#define CMD_INPUT_MODE  0x09
#define REPLY_FLAG      0x80

// Status
#define STATUS_OK          0
#define STATUS_UNKNOWN     1
#define STATUS_BAD_ARG     2
#define STATUS_NO_ANALOG   3

// Parameters
#define P_MODE         1
#define P_INVERT       2
#define P_INNER_DZ     3
#define P_OUTER_DZ     4
#define P_CIRCULAR     5
#define P_ERROR        6
#define P_SMOOTHING    7
#define P_SMOOTH_FACT  8
#define P_DPAD_PRESS   9
#define P_DPAD_RELEASE 10
#define P_DPAD_DIRS    11
#define P_ROTATION     12
#define P_KEYS_A       13
#define P_KEYS_B       14
#define P_SW           15
#define P_KEY_MODS     16

static inline void put32(uint8_t* p, int32_t v) {
	p[0] = (uint8_t)(v & 0xFF);
	p[1] = (uint8_t)((v >> 8) & 0xFF);
	p[2] = (uint8_t)((v >> 16) & 0xFF);
	p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static inline int32_t get32(const uint8_t* p) {
	return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

static inline void put16(uint8_t* p, uint16_t v) {
	p[0] = (uint8_t)(v & 0xFF);
	p[1] = (uint8_t)(v >> 8);
}

static inline uint16_t toU16(float v) {
	return (uint16_t)std::clamp(v * 65535.0f + 0.5f, 0.0f, 65535.0f);
}

USBFunctionSetting LiveConfig::setting(InputMode mode) {
	const InputModeAttributes* attributes = inputModeAttributes(mode);
	if ((attributes == nullptr) || !(attributes->capabilities & INPUT_MODE_USB_FUNCTIONS))
		return USBFunctionSetting::OFF;
	if (mode == INPUT_MODE_XINPUT)
		return LIVECONFIG_XINPUT_SETTING;
	return USBFunctionSetting::ON;
}

uint16_t LiveConfig::getReport(uint8_t report_id, hid_report_type_t report_type, uint8_t* buffer, uint16_t reqlen) {
	(void)report_id;
	(void)report_type;
	// GET_REPORT returns the last reply
	const uint16_t length = std::min<uint16_t>(reqlen, REPORT_SIZE);
	memcpy(buffer, reply, length);
	return length;
}

void LiveConfig::setReport(uint8_t report_id, hid_report_type_t report_type, const uint8_t* buffer, uint16_t bufsize) {
	(void)report_id;
	// OUT endpoint data and SET_REPORT output requests
	if ((report_type != HID_REPORT_TYPE_INVALID) && (report_type != HID_REPORT_TYPE_OUTPUT))
		return;
	if (bufsize == 0)
		return;
	uint8_t req[REPORT_SIZE] = {};
	memcpy(req, buffer, std::min<uint16_t>(bufsize, REPORT_SIZE));
	handle(req);
	send();
}

void LiveConfig::send() {
	const int instance = getHIDInstance();
	if (!replyPending || (instance < 0) || !tud_hid_n_ready((uint8_t)instance))
		return;
	if (tud_hid_n_report((uint8_t)instance, 0, reply, REPORT_SIZE))
		replyPending = false;
}

void LiveConfig::handle(const uint8_t* req) {
	const uint8_t cmd = req[0];
	if ((cmd == 0) || (cmd & REPLY_FLAG))
		return;

	memset(reply, 0, sizeof(reply));
	reply[0] = cmd | REPLY_FLAG;
	reply[1] = req[1];
	reply[2] = STATUS_OK;
	AnalogInput* analog = AnalogInput::getActive();

	switch (cmd) {
		case CMD_HELLO: {
			reply[3] = LIVECONFIG_PROTOCOL_VERSION;
			reply[4] = ADC_COUNT;
			reply[5] = (analog != nullptr) ? 1 : 0;
			memcpy(&reply[6], "GP2040LIVE", 10);
			reply[16] = (uint8_t)DriverManager::getInstance().getInputMode();
			{
				const AnalogOptions& ao = Storage::getInstance().getAddonOptions().analogOptions;
				const int32_t pins[] = { ao.analogAdc1PinX, ao.analogAdc1PinY, ao.analogAdc2PinX, ao.analogAdc2PinY };
				for (int k = 0; k < 4; k++)
					reply[17 + k] = (pins[k] >= 0 && pins[k] < 30) ? (uint8_t)pins[k] : 0xFF;
			}
			break;
		}
		case CMD_GET_PARAMS: {
			const uint8_t stick = req[2];
			if (stick >= ADC_COUNT) { reply[2] = STATUS_BAD_ARG; break; }
			writeParams(stick, req[3]);
			break;
		}
		case CMD_SET_PARAM: {
			const uint8_t stick = req[2];
			if (stick >= ADC_COUNT) { reply[2] = STATUS_BAD_ARG; break; }
			if (!setParam(stick, req[3], get32(&req[4]))) {
				reply[2] = STATUS_BAD_ARG;
			} else if (analog != nullptr) {
				analog->reloadTuning();
			}
			writeParams(stick, req[3] ? (uint8_t)((req[3] - 1) / LIVECONFIG_PARAMS_PER_PAGE) : 0);
			break;
		}
		case CMD_SAVE: {
			storeActiveProfile();
			const bool restart = needsRestart();
			EventManager::getInstance().triggerEvent(new GPStorageSaveEvent(true, restart));
			reply[5] = restart ? 1 : 0;
			break;
		}
		case CMD_GET_LIVE: {
			if (analog == nullptr) { reply[2] = STATUS_NO_ANALOG; break; }
			for (int i = 0; i < ADC_COUNT; i++) {
				AnalogLiveStick live;
				analog->getLive(i, live);
				uint8_t* p = &reply[3 + i * 12];
				p[0] = live.present ? 1 : 0;
				put16(&p[1], toU16(live.raw_x));
				put16(&p[3], toU16(live.raw_y));
				put16(&p[5], toU16(live.out_x));
				put16(&p[7], toU16(live.out_y));
				p[9] = live.dpad;
				p[10] = (live.sector < 0) ? 0xFF : (uint8_t)live.sector;
				p[11] = live.sw ? 1 : 0;
			}
			put32(&reply[3 + ADC_COUNT * 12], (int32_t)gpio_get_all());
			break;
		}
		case CMD_REBOOT: {
			System::BootMode mode;
			switch (req[2]) {
				case 1: mode = System::BootMode::WEBCONFIG; break;
				case 2: mode = System::BootMode::USB; break;
				case 3: mode = System::BootMode::GAMEPAD; break;
				default: reply[2] = STATUS_BAD_ARG; replyPending = true; return;
			}
			EventManager::getInstance().triggerEvent(new GPRestartEvent(mode));
			break;
		}
		case CMD_CALIBRATE: {
			const uint8_t stick = req[2];
			reply[3] = stick;
			if (analog == nullptr) { reply[2] = STATUS_NO_ANALOG; break; }
			bool ok = false;
			switch (req[3]) {
				case 1: ok = analog->calibrateCenter(stick); break;
				case 2: ok = analog->beginRangeCalibration(stick); break;
				case 3: ok = analog->endRangeCalibration(stick, true); break;
				case 4: ok = analog->endRangeCalibration(stick, false); break;
				case 5: ok = analog->resetCalibration(stick); break;
				default: break;
			}
			if (!ok) reply[2] = STATUS_BAD_ARG;
			break;
		}
		case CMD_PROFILE: {
			ensureProfiles();
			AnalogOptions& ao = Storage::getInstance().getAddonOptions().analogOptions;
			if (req[2] == 1) {
				// The profile's stick settings apply at once; its input mode and the
				// profile choice itself are kept only when the page saves
				// Keep the current profile's unsaved changes (RAM only) before leaving it
				if (req[3] < LIVECONFIG_PROFILE_COUNT && req[3] != ao.active_profile) storeActiveProfile();
				if (!loadProfile(req[3])) { reply[2] = STATUS_BAD_ARG; }
				else if (analog != nullptr) { analog->reloadTuning(); }
				reply[6] = needsRestart() ? 1 : 0;
			}
			reply[3] = (uint8_t)ao.active_profile;
			reply[4] = LIVECONFIG_PROFILE_COUNT;
			break;
		}
		case CMD_INPUT_MODE: {
			GamepadOptions& go = Storage::getInstance().getGamepadOptions();
			if (req[2] == 1) {
				const uint8_t mode = req[3];
				// Only modes where this interface (and so the tuning page) still works
				if (!liveModeAllowed(mode)) {
					reply[2] = STATUS_BAD_ARG;
				} else {
					// Takes effect when the profile is saved
					go.inputMode = (InputMode)mode;
					go.has_inputMode = true;
				}
			}
			reply[3] = (uint8_t)DriverManager::getInstance().getInputMode();
			reply[4] = (uint8_t)go.inputMode;
			break;
		}
		default:
			reply[2] = STATUS_UNKNOWN;
			break;
	}
	replyPending = true;
}

void LiveConfig::writeParams(uint8_t stick, uint8_t page) {
	reply[3] = (uint8_t)(stick | (page << 4));
	const uint8_t first = (uint8_t)(1 + page * LIVECONFIG_PARAMS_PER_PAGE);
	for (uint8_t k = 0; k < LIVECONFIG_PARAMS_PER_PAGE; k++) {
		const uint8_t p = (uint8_t)(first + k);
		if (p > LIVECONFIG_PARAM_COUNT) break;
		int32_t value = 0;
		getParam(stick, p, value);
		put32(&reply[4 + k * 4], value);
	}
}

bool LiveConfig::getParam(uint8_t stick, uint8_t param, int32_t& value) {
	const AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
	const bool s1 = (stick == 0);
	switch (param) {
		case P_MODE:         value = s1 ? o.analogAdc1Mode : o.analogAdc2Mode; return true;
		case P_INVERT:       value = s1 ? o.analogAdc1Invert : o.analogAdc2Invert; return true;
		case P_INNER_DZ:     value = s1 ? o.inner_deadzone : o.inner_deadzone2; return true;
		case P_OUTER_DZ:     value = s1 ? o.outer_deadzone : o.outer_deadzone2; return true;
		case P_CIRCULAR:     value = (s1 ? o.forced_circularity : o.forced_circularity2) ? 1 : 0; return true;
		case P_ERROR:        value = s1 ? o.analog_error : o.analog_error2; return true;
		case P_SMOOTHING:    value = (s1 ? o.analog_smoothing : o.analog_smoothing2) ? 1 : 0; return true;
		case P_SMOOTH_FACT:  value = (int32_t)((s1 ? o.smoothing_factor : o.smoothing_factor2) * 100.0f + 0.5f); return true;
		case P_DPAD_PRESS:   value = s1 ? o.dpad_press_threshold : o.dpad_press_threshold2; return true;
		case P_DPAD_RELEASE: value = s1 ? o.dpad_release_threshold : o.dpad_release_threshold2; return true;
		case P_DPAD_DIRS:    value = s1 ? o.dpad_directions : o.dpad_directions2; return true;
		case P_ROTATION:     value = s1 ? o.rotation : o.rotation2; return true;
		case P_KEYS_A:       value = (int32_t)(s1 ? o.stick_keys_a : o.stick_keys_a2); return true;
		case P_KEYS_B:       value = (int32_t)(s1 ? o.stick_keys_b : o.stick_keys_b2); return true;
		case P_SW: {
			const int32_t pin = s1 ? o.sw_pin : o.sw_pin2;
			value = (int32_t)(((pin < 0) ? 0xFF : (pin & 0xFF))
				| (((s1 ? o.sw_button : o.sw_button2) & 0xFF) << 8)
				| (((s1 ? o.sw_key : o.sw_key2) & 0xFF) << 16)
				| (((s1 ? o.sw_mods : o.sw_mods2) & 0x0F) << 24));
			return true;
		}
		case P_KEY_MODS:     value = (int32_t)(s1 ? o.stick_mods : o.stick_mods2); return true;
		default: return false;
	}
}

// Writes one option into the stored configuration (RAM). SAVE writes it to flash.
#define SET_OPT(field, v) do { o.field = (v); o.has_##field = true; } while (0)

bool LiveConfig::setParam(uint8_t stick, uint8_t param, int32_t v) {
	AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
	const bool s1 = (stick == 0);
	switch (param) {
		case P_MODE:
			if (v < DPAD_MODE_DIGITAL || v > DPAD_MODE_RIGHT_ANALOG) return false;
			if (s1) SET_OPT(analogAdc1Mode, (DpadMode)v); else SET_OPT(analogAdc2Mode, (DpadMode)v);
			return true;
		case P_INVERT:
			if (v < INVERT_NONE || v > INVERT_XY) return false;
			if (s1) SET_OPT(analogAdc1Invert, (InvertMode)v); else SET_OPT(analogAdc2Invert, (InvertMode)v);
			return true;
		case P_INNER_DZ:
			if (v < 0 || v > 99) return false;
			if (s1) SET_OPT(inner_deadzone, (uint32_t)v); else SET_OPT(inner_deadzone2, (uint32_t)v);
			return true;
		case P_OUTER_DZ:
			if (v < 1 || v > 100) return false;
			if (s1) SET_OPT(outer_deadzone, (uint32_t)v); else SET_OPT(outer_deadzone2, (uint32_t)v);
			return true;
		case P_CIRCULAR:
			if (s1) SET_OPT(forced_circularity, v != 0); else SET_OPT(forced_circularity2, v != 0);
			return true;
		case P_ERROR:
			if (v < 1 || v > 1000) return false;
			if (s1) SET_OPT(analog_error, (uint32_t)v); else SET_OPT(analog_error2, (uint32_t)v);
			return true;
		case P_SMOOTHING:
			if (s1) SET_OPT(analog_smoothing, v != 0); else SET_OPT(analog_smoothing2, v != 0);
			return true;
		case P_SMOOTH_FACT:
			if (v < 1 || v > 1000) return false;
			if (s1) SET_OPT(smoothing_factor, v / 100.0f); else SET_OPT(smoothing_factor2, v / 100.0f);
			return true;
		case P_DPAD_PRESS:
			if (v < 5 || v > 100) return false;
			if (s1) SET_OPT(dpad_press_threshold, (uint32_t)v); else SET_OPT(dpad_press_threshold2, (uint32_t)v);
			return true;
		case P_DPAD_RELEASE:
			if (v < 1 || v > 100) return false;
			if (s1) SET_OPT(dpad_release_threshold, (uint32_t)v); else SET_OPT(dpad_release_threshold2, (uint32_t)v);
			return true;
		case P_DPAD_DIRS:
			if (v != 4 && v != 8) return false;
			if (s1) SET_OPT(dpad_directions, (uint32_t)v); else SET_OPT(dpad_directions2, (uint32_t)v);
			return true;
		case P_ROTATION:
			if (v < -450 || v > 450) return false;
			if (s1) SET_OPT(rotation, v); else SET_OPT(rotation2, v);
			return true;
		case P_KEYS_A:
			if (s1) SET_OPT(stick_keys_a, (uint32_t)v); else SET_OPT(stick_keys_a2, (uint32_t)v);
			return true;
		case P_KEYS_B:
			if (s1) SET_OPT(stick_keys_b, (uint32_t)v); else SET_OPT(stick_keys_b2, (uint32_t)v);
			return true;
		case P_SW: {
			const uint8_t pinByte = (uint8_t)(v & 0xFF);
			const uint32_t button = (uint32_t)((v >> 8) & 0xFF);
			const uint32_t key = (uint32_t)((v >> 16) & 0xFF);
			const uint32_t mods = (uint32_t)((v >> 24) & 0x0F);
			if (button > 13) return false;
			const int32_t pin = (pinByte == 0xFF) ? -1 : pinByte;
			if (!assignSwPin(stick, pin)) return false;
			if (s1) { SET_OPT(sw_button, button); SET_OPT(sw_key, key); SET_OPT(sw_mods, mods); }
			else { SET_OPT(sw_button2, button); SET_OPT(sw_key2, key); SET_OPT(sw_mods2, mods); }
			return true;
		}
		case P_KEY_MODS:
			if (s1) SET_OPT(stick_mods, (uint32_t)v); else SET_OPT(stick_mods2, (uint32_t)v);
			return true;
		default:
			return false;
	}
}

// Moves a stick's click to GPIO pin (-1 = none). The pin is taken over from
// the pin mapping (ASSIGNED_TO_ADDON) so its old button does not fire too,
// and the stick's previous pin goes back to unassigned.
bool LiveConfig::assignSwPin(uint8_t stick, int32_t pin) {
	Storage& storage = Storage::getInstance();
	AnalogOptions& o = storage.getAddonOptions().analogOptions;
	GpioMappings& base = storage.getGpioMappings();
	GpioMappingInfo* functional = storage.getProfilePinMappings();
	const bool s1 = (stick == 0);
	const int32_t oldPin = s1 ? o.sw_pin : o.sw_pin2;
	if (pin == oldPin)
		return true;

	if (pin >= 0) {
		if (pin >= (int32_t)NUM_BANK0_GPIOS || pin >= (int32_t)base.pins_count)
			return false;
		// Not a stick's analog pin, nor the other stick's click
		const int32_t used[] = { o.analogAdc1PinX, o.analogAdc1PinY, o.analogAdc2PinX, o.analogAdc2PinY,
			s1 ? o.sw_pin2 : o.sw_pin };
		for (int32_t u : used) {
			if (u == pin)
				return false;
		}
		// Not a pin reserved or owned by another add-on
		const GpioAction action = base.pins[pin].action;
		if (action == GpioAction::RESERVED || action == GpioAction::ASSIGNED_TO_ADDON)
			return false;
	}

	bool remapped = false;
	if (oldPin >= 0 && oldPin < (int32_t)base.pins_count &&
			base.pins[oldPin].action == GpioAction::ASSIGNED_TO_ADDON) {
		base.pins[oldPin].action = GpioAction::NONE;
		base.pins[oldPin].has_action = true;
		functional[oldPin].action = GpioAction::NONE;
		remapped = true;
	}
	if (pin >= 0) {
		if (base.pins[pin].action != GpioAction::NONE)
			remapped = true;
		base.pins[pin].action = GpioAction::ASSIGNED_TO_ADDON;
		base.pins[pin].has_action = true;
		functional[pin].action = GpioAction::ASSIGNED_TO_ADDON;
	}
	if (s1) SET_OPT(sw_pin, pin); else SET_OPT(sw_pin2, pin);

	// Rebuild the gamepad's pin masks so the pin's old button stops
	if (remapped)
		storage.GetGamepad()->reinit();
	return true;
}

// ---------------------------------------------------------------------------
// Profiles: the AnalogOptions fields are the active settings; profiles hold
// copies. Calibration, pins and the click's GPIO are shared by all profiles.

static void toStick(const AnalogOptions& o, bool s1, AnalogStickProfile& p) {
	p = AnalogStickProfile_init_zero;
#define PUT(field, value) do { p.field = (value); p.has_##field = true; } while (0)
	PUT(mode, s1 ? o.analogAdc1Mode : o.analogAdc2Mode);
	PUT(invert, s1 ? o.analogAdc1Invert : o.analogAdc2Invert);
	PUT(inner_deadzone, s1 ? o.inner_deadzone : o.inner_deadzone2);
	PUT(outer_deadzone, s1 ? o.outer_deadzone : o.outer_deadzone2);
	PUT(forced_circularity, s1 ? o.forced_circularity : o.forced_circularity2);
	PUT(analog_error, s1 ? o.analog_error : o.analog_error2);
	PUT(smoothing, s1 ? o.analog_smoothing : o.analog_smoothing2);
	PUT(smoothing_factor, s1 ? o.smoothing_factor : o.smoothing_factor2);
	PUT(dpad_press_threshold, s1 ? o.dpad_press_threshold : o.dpad_press_threshold2);
	PUT(dpad_release_threshold, s1 ? o.dpad_release_threshold : o.dpad_release_threshold2);
	PUT(dpad_directions, s1 ? o.dpad_directions : o.dpad_directions2);
	PUT(rotation, s1 ? o.rotation : o.rotation2);
	PUT(keys_a, s1 ? o.stick_keys_a : o.stick_keys_a2);
	PUT(keys_b, s1 ? o.stick_keys_b : o.stick_keys_b2);
	PUT(sw_button, s1 ? o.sw_button : o.sw_button2);
	PUT(sw_key, s1 ? o.sw_key : o.sw_key2);
	PUT(key_mods, s1 ? o.stick_mods : o.stick_mods2);
	PUT(sw_mods, s1 ? o.sw_mods : o.sw_mods2);
#undef PUT
}

static void fromStick(AnalogOptions& o, bool s1, const AnalogStickProfile& p) {
#define GET(pfield, f1, f2) do { if (p.has_##pfield) { \
		if (s1) { o.f1 = p.pfield; o.has_##f1 = true; } else { o.f2 = p.pfield; o.has_##f2 = true; } } } while (0)
	GET(mode, analogAdc1Mode, analogAdc2Mode);
	GET(invert, analogAdc1Invert, analogAdc2Invert);
	GET(inner_deadzone, inner_deadzone, inner_deadzone2);
	GET(outer_deadzone, outer_deadzone, outer_deadzone2);
	GET(forced_circularity, forced_circularity, forced_circularity2);
	GET(analog_error, analog_error, analog_error2);
	GET(smoothing, analog_smoothing, analog_smoothing2);
	GET(smoothing_factor, smoothing_factor, smoothing_factor2);
	GET(dpad_press_threshold, dpad_press_threshold, dpad_press_threshold2);
	GET(dpad_release_threshold, dpad_release_threshold, dpad_release_threshold2);
	GET(dpad_directions, dpad_directions, dpad_directions2);
	GET(rotation, rotation, rotation2);
	GET(keys_a, stick_keys_a, stick_keys_a2);
	GET(keys_b, stick_keys_b, stick_keys_b2);
	GET(sw_button, sw_button, sw_button2);
	GET(sw_key, sw_key, sw_key2);
	GET(key_mods, stick_mods, stick_mods2);
	GET(sw_mods, sw_mods, sw_mods2);
#undef GET
}

bool LiveConfig::liveModeAllowed(uint8_t mode) {
	return mode == INPUT_MODE_XINPUT || mode == INPUT_MODE_KEYBOARD ||
		mode == INPUT_MODE_GENERIC || mode == INPUT_MODE_SINPUT;
}

// The stored input mode differs from the one running: a restart applies it
bool LiveConfig::needsRestart() {
	return Storage::getInstance().getGamepadOptions().inputMode != DriverManager::getInstance().getInputMode();
}

// Profiles never stored start as copies of the active settings. A board can
// give every profile but the first another input mode and stick 1 mode.
void LiveConfig::ensureProfiles() {
	AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
	if (o.active_profile >= LIVECONFIG_PROFILE_COUNT) {
		o.active_profile = 0;
		o.has_active_profile = true;
	}
	while (o.profiles_count < LIVECONFIG_PROFILE_COUNT) {
		const uint32_t index = o.profiles_count++;
		AnalogProfile& p = o.profiles[index];
		p = AnalogProfile_init_zero;
		toStick(o, true, p.stick1);  p.has_stick1 = true;
		toStick(o, false, p.stick2); p.has_stick2 = true;
		p.input_mode = Storage::getInstance().getGamepadOptions().inputMode;
		p.has_input_mode = true;
#ifdef ANALOG_EXTRA_PROFILES_INPUT_MODE
		if (index != 0) p.input_mode = ANALOG_EXTRA_PROFILES_INPUT_MODE;
#endif
#ifdef ANALOG_EXTRA_PROFILES_STICK1_MODE
		if (index != 0) p.stick1.mode = ANALOG_EXTRA_PROFILES_STICK1_MODE;
#endif
	}
}

void LiveConfig::storeActiveProfile() {
	ensureProfiles();
	AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
	AnalogProfile& p = o.profiles[o.active_profile];
	toStick(o, true, p.stick1);  p.has_stick1 = true;
	toStick(o, false, p.stick2); p.has_stick2 = true;
	p.input_mode = Storage::getInstance().getGamepadOptions().inputMode;
	p.has_input_mode = true;
}

bool LiveConfig::loadProfile(uint8_t index) {
	if (index >= LIVECONFIG_PROFILE_COUNT)
		return false;
	ensureProfiles();
	AnalogOptions& o = Storage::getInstance().getAddonOptions().analogOptions;
	const AnalogProfile& p = o.profiles[index];
	if (p.has_stick1) fromStick(o, true, p.stick1);
	if (p.has_stick2) fromStick(o, false, p.stick2);
	if (p.has_input_mode && liveModeAllowed((uint8_t)p.input_mode)) {
		GamepadOptions& go = Storage::getInstance().getGamepadOptions();
		go.inputMode = p.input_mode;
		go.has_inputMode = true;
	}
	o.active_profile = index;
	o.has_active_profile = true;
	return true;
}
