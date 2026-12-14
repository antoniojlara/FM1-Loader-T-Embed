// Board support for the LilyGO T-Embed CC1101: power rail, BQ25896 USB OTG
// (5 V output on the USB-C socket) and battery voltage.
#define XPOWERS_CHIP_BQ25896
#include <Arduino.h>
#include <Wire.h>
#include <XPowersLib.h>

#include "device/board.h"

namespace board {
namespace {

constexpr uint8_t kSda = 8;
constexpr uint8_t kScl = 18;
constexpr uint8_t kPwrEnable = 15;

// Same addresses as the T-Embed factory firmware.
constexpr uint8_t kPmuAddress = 0x6B;

XPowersPPM pmu;
bool pmuOnline = false;

}  // namespace

bool begin() {
  // The 3.3 V rail for the panel, SD and radio section is gated by GPIO15.
  pinMode(kPwrEnable, OUTPUT);
  digitalWrite(kPwrEnable, HIGH);
  delay(20);

  Wire.begin(kSda, kScl);
  Wire.setClock(100000U);
  Wire.setTimeOut(20);

  pmuOnline = pmu.init(Wire, kSda, kScl, kPmuAddress);
  if (!pmuOnline) return false;

  // Keep the factory charge profile; only enable measurements and make sure a
  // previous session did not leave the boost converter running.
  pmu.setChargeTargetVoltage(4208);
  pmu.enableMeasure(XPowersPPM::CONTINUOUS);
  pmu.disableOTG();
  return true;
}

HostPower enableHostPower() {
  if (!pmuOnline) return HostPower::PmuMissing;
  // OTG and charging input are mutually exclusive. This also protects the
  // board when the USB-C socket is plugged into a charger or a PC.
  if (pmu.isVbusIn()) return HostPower::UsbPowered;
  if (!pmu.enableOTG()) return HostPower::Failed;
  delay(80);
  if (!pmu.isEnableOTG()) return HostPower::Failed;
  return HostPower::Ok;
}

void disableHostPower() {
  if (pmuOnline) pmu.disableOTG();
}

void restart() { ESP.restart(); }

void powerOff() {
  // BQ25896 shutdown: closes the battery power path so the unit turns off.
  if (pmuOnline) pmu.shutdown();
}

bool pmuReady() { return pmuOnline; }

uint16_t batteryMillivolts() {
  if (!pmuOnline) return 0;
  return pmu.getBattVoltage();
}

}  // namespace board
