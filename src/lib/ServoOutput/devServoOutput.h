#pragma once
#if defined(TARGET_RX)

#include "device.h"
#include "elrs_common.h"

#if defined(PLATFORM_ESP32)
#if defined(PLATFORM_ESP32) && !defined(PLATFORM_ESP32_C2)
#include "DShotRMT.h"
#endif
#endif

extern device_t ServoOut_device;

// Notify this unit that new channel data has arrived
void servoNewChannelsAvailable();
// Copy the current output values to the config's failsafe values
void servoCurrentToFailsafeConfig();

#endif
