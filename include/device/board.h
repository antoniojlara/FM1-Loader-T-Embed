#pragma once
#include <stdint.h>

namespace board {

// The T-Embed's USB-C socket is normally a charging input. To act as a USB host
// for the FM-1 it must output 5 V, which the BQ25896 charger does in OTG boost
// mode. OTG cannot be enabled while external VBUS is present.
enum class HostPower : uint8_t { Ok, PmuMissing, UsbPowered, Failed };

bool begin();
HostPower enableHostPower();
void disableHostPower();
void restart();
void powerOff();
bool pmuReady();
uint16_t batteryMillivolts();

}  // namespace board
