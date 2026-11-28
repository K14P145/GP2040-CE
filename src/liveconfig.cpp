/*
 * SPDX-License-Identifier: MIT
 */

#include "liveconfig.h"

#include <string.h>
#include <algorithm>

#include "config.pb.h"
#include "enums.pb.h"
#include "eventmanager.h"
#include "inputmodes.h"
#include "storagemanager.h"
#include "system.h"
#include "addons/analog.h"
#include "drivermanager.h"
#include "events/GPRestartEvent.h"
#include "events/GPStorageSaveEvent.h"

// Commands
#define CMD_HELLO       0x01
#define CMD_GET_PARAMS  0x02
#define CMD_SET_PARAM   0x03
#define CMD_SAVE        0x04
#define CMD_GET_LIVE    0x05
#define CMD_REBOOT      0x06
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
			break;
		}
		case CMD_GET_PARAMS: {
			const uint8_t stick = req[2];
			if (stick >= ADC_COUNT) { reply[2] = STATUS_BAD_ARG; break; }
			writeParams(stick);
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
			writeParams(stick);
			break;
		}
		case CMD_SAVE: {
			EventManager::getInstance().triggerEvent(new GPStorageSaveEvent(true));
			break;
		}
		case CMD_GET_LIVE: {
			if (analog == nullptr) { reply[2] = STATUS_NO_ANALOG; break; }
			for (int i = 0; i < ADC_COUNT; i++) {
				AnalogLiveStick live;
				analog->getLive(i, live);
				uint8_t* p = &reply[3 + i * 11];
				p[0] = live.present ? 1 : 0;
				put16(&p[1], toU16(live.raw_x));
				put16(&p[3], toU16(live.raw_y));
				put16(&p[5], toU16(live.out_x));
				put16(&p[7], toU16(live.out_y));
				p[9] = live.dpad;
				p[10] = (live.sector < 0) ? 0xFF : (uint8_t)live.sector;
			}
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
		default:
			reply[2] = STATUS_UNKNOWN;
			break;
	}
	replyPending = true;
}

void LiveConfig::writeParams(uint8_t stick) {
	reply[3] = stick;
	for (uint8_t p = 1; p <= LIVECONFIG_PARAM_COUNT; p++) {
		int32_t value = 0;
		getParam(stick, p, value);
		put32(&reply[4 + (p - 1) * 4], value);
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
		default:
			return false;
	}
}
