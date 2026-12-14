// Application adapter for the FM-1 USB loader protocol (derived from FM-1 Flip,
// GPL-3.0-only). All package validation, protected-region checks, sector
// readback and boot-confirmation rules are kept unchanged.
#include <device/transport.h>
#include <device/board.h>

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "jl.h"
#include "uboot_host.h"
#include "usbkey.h"
#include "usb_bus.h"
#include "crash_record.h"

#include <fm1/package.hpp>
#include <fm1/writer.hpp>
#include <fm1/midi.hpp>

#include <ArduinoJson.h>
#include <mbedtls/sha256.h>
#include <atomic>
#include <algorithm>
#include <memory>
#include <esp_system.h>
#include <SD.h>

namespace device {
namespace {

fs::FS* disk;
SemaphoreHandle_t lock;
QueueHandle_t commands;
TaskHandle_t workerTask;
TransportStatus state;
jl::Info chip{};
bool hostStarted = false;
bool identifiedFm1 = false;
uint32_t backupCrc = 0;
String backupPath;
String observedFirmware;

// 0 idle, 1 preflight, 2 stop requested, 3 writing (sector-boundary stop),
// 4 rebooting.
std::atomic<uint8_t> cancellation{0};
constexpr uint32_t FlashSize = 0x100000;
uint8_t buffer[4096];

struct Command {
  uint8_t kind;
  char path[160];
};

void update(const char* stage, const String& detail, uint32_t done = 0,
            uint32_t total = 0) {
  xSemaphoreTake(lock, portMAX_DELAY);
  state.stage = stage;
  state.detail = detail;
  state.completed = done;
  state.total = total;
  xSemaphoreGive(lock);
}

String uniqueId() {
  if (!chip.has_unique_id) return "";
  char value[17];
  for (size_t i = 0; i < 8; i++) snprintf(value + i * 2, 3, "%02x", chip.unique_id[i]);
  return value;
}

void setMode(TransportMode mode, bool romReady = false) {
  xSemaphoreTake(lock, portMAX_DELAY);
  state.mode = mode;
  state.connected = romReady;
  if (mode != TransportMode::RunningFirmware) state.firmwareLive = false;
  xSemaphoreGive(lock);
}

void trace(const char* fmt, ...) {
  // USB diagnostics stay off the UI: the status line is reserved for progress.
  // Serial (UART0) is not initialised on this board and its pins are shared with
  // the radio header, so the trace is intentionally silent.
  (void)fmt;
}

bool cancelled(const usbkey::KeyStats*) { return cancellation.load() == 2; }
bool noCancel() { return cancellation.load() == 2; }

bool commitWrite(String& error) {
  uint8_t expected = 1;
  if (cancellation.compare_exchange_strong(expected, 3)) return true;
  error = "Cancelled before flash writes";
  return false;
}

bool queryFirmware(String& product, String& error) {
  uint8_t response[fm1::MaxSysExBytes];
  char err[160]{};
  for (unsigned attempt = 0; attempt < 3; attempt++) {
    if (cancellation.load() == 2) {
      error = "Identity query cancelled";
      return false;
    }
    if (!host::midi_send_sysex(fm1::IdentityQuery, sizeof fm1::IdentityQuery, err,
                               sizeof err)) {
      error = err;
      return false;
    }
    uint32_t length = 0;
    if (host::midi_receive_sysex(response, sizeof response, &length, 1800, err,
                                 sizeof err)) {
      fm1::FirmwareIdentity identity;
      if (fm1::parseFirmwareIdentity(response, length, identity) &&
          !identity.updateMode) {
        product = identity.product;
        observedFirmware = product;
        xSemaphoreTake(lock, portMAX_DELAY);
        state.firmwareProduct = product;
        state.firmwareKnown = true;
        state.firmwareLive = true;
        state.mode = TransportMode::RunningFirmware;
        state.connected = false;
        state.backupVerified = false;
        xSemaphoreGive(lock);
        return true;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(200));
  }
  error = "No valid running FM-1 identity response";
  return false;
}

// A USB session spans the whole operation: 5 V output on, pins and PHY reset to
// a known state before the host starts, and returned to idle (5 V off) when the
// session ends or fails.
bool usbSession = false;

bool beginUsbSession(String& error) {
  if (usbSession) return true;
  switch (board::enableHostPower()) {
    case board::HostPower::Ok:
      break;
    case board::HostPower::PmuMissing:
      error =
          "Battery charger (BQ25896) not found; the 5 V USB output is unavailable.";
      return false;
    case board::HostPower::UsbPowered:
      error =
          "USB power is connected. Unplug the USB cable so the T-Embed can output "
          "5 V to the FM-1.";
      return false;
    case board::HostPower::Failed:
      error =
          "Could not enable the 5 V USB output. Charge the T-Embed and try again.";
      return false;
  }
  usbSession = true;
  usbbus::prepare_for_host(trace);
  return true;
}

void endUsbSession() {
  if (!usbSession && !hostStarted) return;
  bool clean = true;
  if (hostStarted) {
    clean = host::stop();
    if (clean) hostStarted = false;
  }
  if (clean) usbbus::restore_idle(trace);
  board::disableHostPower();
  usbSession = false;
}

bool startAndWait(uint16_t& vid, uint16_t& pid, String& error) {
  char err[160]{};
  if (!host::start()) {
    error = "USB host initialization failed";
    return false;
  }
  hostStarted = true;
  if (!host::wait_device(12000, &vid, &pid, trace, err, sizeof err)) {
    error = err;
    return false;
  }
  return true;
}

bool connectDevice(String& error) {
  identifiedFm1 = false;
  observedFirmware = "";
  chip = {};
  xSemaphoreTake(lock, portMAX_DELAY);
  state.connected = false;
  state.backupVerified = false;
  state.firmwareLive = false;
  state.mode = TransportMode::Unknown;
  state.flashId = 0;
  state.uniqueId = "";
  xSemaphoreGive(lock);

  if (hostStarted) {
    if (!host::stop()) {
      error = "USB cleanup failed; restart the loader before reconnecting";
      return false;
    }
    hostStarted = false;
  }

  uint16_t vid = 0, pid = 0;
  char err[160]{};
  if (!beginUsbSession(error)) return false;

  auto presence = usbbus::probe(trace);
  if (presence == usbbus::Presence::Fault) {
    error =
        "Both USB data lines read high: check the cable or adapter for a short, "
        "then retry.";
    return false;
  }
  if (presence == usbbus::Presence::Unstable) {
    error =
        "The FM-1 is driving its USB lines instead of connecting. Switch it off "
        "and on, wait for its normal screen, then retry.";
    return false;
  }
  update("Connect",
         presence == usbbus::Presence::Device
             ? "FM-1 USB detected; enumerating."
             : "Looking for FM-1 USB. It must be on with its screen lit, on a "
               "data cable (not charge-only).");

  bool enumerated = startAndWait(vid, pid, error);
  if (!enumerated) {
    // A visible unsupported device is not a reason to drive raw recovery
    // pulses, and neither is a bus that toggles with nothing attached.
    if (vid || cancellation.load() == 2 || host::port_attached() ||
        host::last_wait_unstable())
      return false;
    if (!host::stop()) {
      error = "USB cleanup failed; restart the loader before reconnecting";
      return false;
    }
    hostStarted = false;
    update("Boot-key connection",
           "No USB device found. Keep the cable attached; turn the FM-1 OFF then "
           "ON now.");
    usbkey::init();
    usbkey::KeyStats stats{};
    auto result = usbkey::send_key(&stats, 20000, cancelled);
    if (result == usbkey::TIMEOUT || result == usbkey::CANCELLED) {
      usbkey::bus_float();
      error = cancellation.load() == 2
                  ? "Connection cancelled; flash unchanged"
                  : "No FM-1 response. Use a data cable, charge the FM-1, and if "
                    "its screen is dark turn it off and on, then retry.";
      return false;
    }
    if (result != usbkey::DP_HIGH_AT_START) {
      update("Clock calibration", "FM-1 ROM answered; synchronizing its USB clock");
      auto pulse = usbkey::calibrate(noCancel);
      if (pulse.cancelled || pulse.rmt_error) {
        usbkey::bus_float();
        error = "USB clock calibration failed or cancelled";
        return false;
      }
    }
    if (cancellation.load() == 2) {
      usbkey::bus_float();
      error = "Connection cancelled before USB host startup";
      return false;
    }
    usbkey::bus_float();
    usbbus::prepare_for_host(trace);
    if (!startAndWait(vid, pid, error)) return false;
  }

  if (host::is_midi()) {
    update("Identify", "Querying running FM-1 firmware before requesting ROM mode");
    if (!queryFirmware(observedFirmware, error)) return false;
    if (cancellation.load() == 2) {
      error = "Connection cancelled; flash unchanged";
      return false;
    }
    setMode(TransportMode::Unknown);
    update("Entering ROM",
           "Requesting FM-1 boot mode. Its screen may go dark; waiting for USB "
           "to reconnect.");
    if (!host::midi_send_sysex(fm1::RomEntryRequest, sizeof fm1::RomEntryRequest,
                               err, sizeof err)) {
      error = err;
      return false;
    }
    if (!host::wait_reconnect(12000, &vid, &pid, trace, err, sizeof err)) {
      error = String("FM-1 ROM handoff failed: ") + err +
              ". Power-cycle the FM-1 and retry; flash unchanged.";
      return false;
    }
  }

  char descriptor[96];
  snprintf(descriptor, sizeof descriptor, "Enumerated %04x:%04x (%s)", vid, pid,
           host::is_midi() ? "USB MIDI" : "bulk interface");
  trace("%s", descriptor);
  if (vid != 0x4c4a || pid != 0x8057) {
    error = String(descriptor) +
            " is not FM-1 ROM 4c4a:8057. Check the connected device.";
    return false;
  }
  update("Identify hardware",
         "FM-1 ROM found; loading RAM helper and checking model / flash chip");
  if (!jl::start(&chip, trace, err, sizeof err)) {
    error = err;
    return false;
  }
  if (cancellation.load() == 2) {
    error = "Connection cancelled; flash unchanged. Restart the loader to reconnect.";
    return false;
  }
  uint8_t a[32], b[32];
  if (!jl::read(0xc1220, a, sizeof a, err, sizeof err) ||
      !jl::read(0xff000, b, sizeof b, err, sizeof err)) {
    error = err;
    return false;
  }
  if (chip.chip_key != 0x980f ||
      (chip.flash_id != 0x856014 && chip.flash_id != 0xb36014) ||
      !memcmp(a + 4, "trimdat\0", 8) || !memcmp(b, "TRIMCOPY", 8)) {
    error = "Unknown device or SMK-37 detected: FM-1 operations refused";
    return false;
  }
  identifiedFm1 = true;
  xSemaphoreTake(lock, portMAX_DELAY);
  state.connected = true;
  state.backupVerified = false;
  state.firmwareLive = false;
  state.mode = TransportMode::Rom;
  state.flashId = chip.flash_id;
  state.uniqueId = uniqueId();
  xSemaphoreGive(lock);
  char text[120];
  snprintf(text, sizeof text, "FM-1 flash %06lx; loader %s ready.",
           (unsigned long)chip.flash_id, chip.loader);
  update("Connected", text);
  return true;
}

bool backupDevice(const String& baseName, String& error) {
  char err[160]{};
  if (!identifiedFm1 || !host::connected()) {
    error = "Connect and identify an FM-1 first";
    return false;
  }
  disk->mkdir("/backups");
  String base = baseName;
  if (!base.length()) {
    for (uint32_t n = 1; n < 100000; n++) {
      base = String("/backups/backup-") + n;
      if (!disk->exists(base + ".bin") && !disk->exists(base + ".part") &&
          !disk->exists(base + ".json"))
        break;
      base = "";
    }
    if (!base.length()) {
      error = "Backup filenames exhausted";
      return false;
    }
  }
  // A verified backup is 1 MiB; leave room for the temporary copy and metadata.
  // SDClass exposes the card capacity; the generic FS interface does not.
  const uint64_t total = SD.totalBytes(), used = SD.usedBytes();
  if (total > used && total - used < (uint64_t)FlashSize + 65536) {
    error = "Not enough free space on the SD card for a 1 MiB backup";
    return false;
  }
  String part = base + ".part", final = base + ".bin";
  uint32_t expected = 0, crc = 0;
  if (!jl::crc32(0, FlashSize, &expected, err, sizeof err)) {
    error = err;
    return false;
  }
  File file = disk->open(part, FILE_WRITE);
  if (!file) {
    error = "Cannot create backup; check the SD card";
    return false;
  }
  for (uint32_t off = 0; off < FlashSize; off += sizeof buffer) {
    if (cancellation.load() == 2) {
      file.close();
      disk->remove(part);
      error = "Backup cancelled; FM-1 flash unchanged";
      return false;
    }
    if (!jl::read(off, buffer, sizeof buffer, err, sizeof err)) {
      file.close();
      disk->remove(part);
      error = err;
      return false;
    }
    if (file.write(buffer, sizeof buffer) != sizeof buffer) {
      file.close();
      disk->remove(part);
      error = "Backup storage full or removed";
      return false;
    }
    crc = jl::crc32_update(crc, buffer, sizeof buffer);
    update("Backup", "Reading FM-1 flash", off + sizeof buffer, FlashSize * 2);
    vTaskDelay(1);
  }
  file.flush();
  file.close();
  if (crc != expected) {
    disk->remove(part);
    error = "Backup CRC differs from device";
    return false;
  }
  file = disk->open(part, FILE_READ);
  crc = 0;
  if (!file || file.size() != FlashSize) {
    error = "Backup size verification failed";
    return false;
  }
  for (uint32_t off = 0; off < FlashSize; off += sizeof buffer) {
    if (cancellation.load() == 2) {
      file.close();
      disk->remove(part);
      error = "Backup verification cancelled; FM-1 flash unchanged";
      return false;
    }
    if (file.read(buffer, sizeof buffer) != sizeof buffer) {
      file.close();
      error = "Backup reread failed";
      return false;
    }
    crc = jl::crc32_update(crc, buffer, sizeof buffer);
    update("Backup", "Verifying stored backup", FlashSize + off + sizeof buffer,
           FlashSize * 2);
    vTaskDelay(1);
  }
  file.close();
  if (crc != expected || !disk->rename(part, final)) {
    error = "Backup verification/commit failed";
    return false;
  }
  File metadata = disk->open(base + ".json", FILE_WRITE);
  if (!metadata) {
    error = "Backup saved but metadata failed; cannot mark verified";
    return false;
  }
  char json[384];
  snprintf(json, sizeof json,
           "{\"model\":\"FM-1\",\"size\":%lu,\"crc32\":\"%08lx\","
           "\"flash_id\":\"%06lx\",\"chip_key\":\"%04x\",\"unique_id\":\"%s\","
           "\"firmware\":\"%s\",\"verified\":true}\n",
           (unsigned long)FlashSize, (unsigned long)crc,
           (unsigned long)chip.flash_id, chip.chip_key, uniqueId().c_str(),
           observedFirmware.c_str());
  bool wrote = metadata.print(json) == strlen(json);
  metadata.close();
  if (!wrote) {
    error = "Backup metadata write failed";
    return false;
  }
  backupPath = final;
  backupCrc = crc;
  xSemaphoreTake(lock, portMAX_DELAY);
  state.backupVerified = true;
  state.lastBackupPath = backupPath;
  xSemaphoreGive(lock);
  update("Backup verified", final, FlashSize * 2, FlashSize * 2);
  return true;
}

class PackageReader final : public fm1::Reader {
  File& f;

 public:
  explicit PackageReader(File& file) : f(file) {}
  uint64_t size() const override { return f.size(); }
  bool read(uint64_t off, uint8_t* out, size_t n) override {
    return off <= UINT32_MAX && f.seek(uint32_t(off)) && f.read(out, n) == n;
  }
};

String packageHash(File& file) {
  mbedtls_sha256_context sha;
  mbedtls_sha256_init(&sha);
  mbedtls_sha256_starts(&sha, 0);
  file.seek(0);
  while (file.available()) {
    int n = file.read(buffer, sizeof buffer);
    if (n <= 0) {
      mbedtls_sha256_free(&sha);
      return "";
    }
    mbedtls_sha256_update(&sha, buffer, n);
    vTaskDelay(1);
  }
  uint8_t digest[32];
  mbedtls_sha256_finish(&sha, digest);
  mbedtls_sha256_free(&sha);
  char text[65];
  for (int i = 0; i < 32; i++) snprintf(text + i * 2, 3, "%02x", digest[i]);
  return text;
}

class RomFlash final : public fm1::Flash {
 public:
  char error[160]{};
  uint32_t size() const override { return FlashSize; }
  bool read(uint32_t address, uint8_t* out, size_t count) override {
    return address <= FlashSize && count <= FlashSize - address &&
           jl::read(address, out, count, error, sizeof error);
  }
  bool eraseSector(uint32_t address) override {
    return fm1::writableSector(address, 4096) &&
           jl::erase(address, 4096, error, sizeof error);
  }
  bool program(uint32_t address, const uint8_t* source, size_t count) override {
    return fm1::writableSector(address, count) &&
           jl::program(address, source, count, error, sizeof error);
  }
};

bool writeCancelled(void*) { return cancellation.load() == 2; }

void writeProgress(uint32_t completed, uint32_t total, uint32_t, void*) {
  update("Writing / verifying",
         "Keep power connected; changed sectors read back", completed, total);
  vTaskDelay(1);
}

bool restartAndConfirm(const String& expected, String& error) {
  uint8_t expectedPhase = 3;
  if (!cancellation.compare_exchange_strong(expectedPhase, 4)) {
    error =
        "Cancelled; the FM-1 remains in loader mode. Reinstall or restore before "
        "restarting.";
    return false;
  }
  char err[160]{};
  bool acknowledged = jl::restart(err, sizeof err);
  identifiedFm1 = false;
  xSemaphoreTake(lock, portMAX_DELAY);
  state.connected = false;
  state.backupVerified = false;
  state.firmwareLive = false;
  state.mode = TransportMode::Unknown;
  xSemaphoreGive(lock);
  update("Checking boot", acknowledged
                             ? "Restart acknowledged; waiting for firmware USB MIDI"
                             : "Restart unconfirmed; checking for firmware USB MIDI");
  uint16_t vid = 0, pid = 0;
  if (!host::wait_reconnect(12000, &vid, &pid, trace, err, sizeof err)) {
    error = String("Transfer verified; boot unconfirmed: ") + err;
    return false;
  }
  if (!host::is_midi()) {
    error = "Transfer verified; normal USB MIDI firmware did not enumerate";
    return false;
  }
  String actual;
  if (!queryFirmware(actual, error)) {
    error = "Transfer verified; boot identity unconfirmed: " + error;
    return false;
  }
  observedFirmware = actual;
  if (!expected.isEmpty() && actual != expected) {
    error = "Transfer verified, but FM-1 reports " + actual + " instead of " +
            expected;
    return false;
  }
  return true;
}

bool validPackagePath(const String& p) {
  // Flat layout only: /fm1/<name>.fwsc, no subfolders or traversal.
  return p.startsWith("/fm1/") && p.endsWith(".fwsc") &&
         p.indexOf("..") < 0 && p.indexOf('\\') < 0 && p.indexOf('/', 5) < 0;
}

bool validBackupPath(const String& p) {
  return p.startsWith("/backups/") && p.endsWith(".bin") &&
         p.indexOf("..") < 0 && p.indexOf('\\') < 0 && p.indexOf('/', 9) < 0;
}

bool deleteDevice(const char* path, String& error) {
  String selected = path;
  const bool isBackup = selected.startsWith("/backups/") && selected.endsWith(".bin");
  const bool isPackage = selected.startsWith("/fm1/") && selected.endsWith(".fwsc");
  if (!isBackup && !isPackage) {
    error = "Invalid delete path";
    return false;
  }
  if (!disk) {
    error = "Storage unavailable";
    return false;
  }
  const int dot = selected.lastIndexOf('.');
  String base = (dot > 0) ? selected.substring(0, dot) : selected;
  if (!disk->remove(selected)) {
    error = "Cannot remove the file; check the SD card";
    return false;
  }
  disk->remove(String(base) + ".json");
  return true;
}

bool installDevice(const char* path, String& error) {
  String selected = path;
  if (!validPackagePath(selected)) {
    error = "Invalid package path";
    return false;
  }
  File file = disk->open(path, FILE_READ);
  if (!file) {
    error = "Package missing";
    return false;
  }
  PackageReader reader(file);
  fm1::PackageInfo package;
  update("Preflight", "Validating the complete package before any write");
  auto valid = fm1::validatePackage(reader, fm1::DeviceModel::Fm1, package);
  if (valid != fm1::PackageError::None) {
    error = fm1::errorMessage(valid);
    return false;
  }
  String hash = packageHash(file);
  if (hash.length() != 64) {
    error = "Cannot hash package";
    return false;
  }
  JsonDocument document;
  bool matched = false;
  String support;
  File sidecar = disk->open(selected + ".json", FILE_READ);
  if (sidecar && sidecar.size() <= 16384) {
    if (!deserializeJson(document, sidecar)) {
      String expected = document["sha256"] | "";
      if (expected.length() == 64 && expected.equalsIgnoreCase(hash)) {
        String candidate = document["chip"] | "";
        if (candidate == "new" || candidate == "old") {
          support = candidate;
          matched = true;
        }
      }
    }
  }
  sidecar.close();
  // Unknown builds are allowed after the physical install confirmation.
  // Package validation, live hardware identification and writer checks apply.
  if (!matched) {
    update("Preflight", "Unlisted package; checking package and connected FM-1");
  }
  if (cancellation.load() == 2) {
    error = "Install cancelled before connection; flash unchanged";
    return false;
  }
  if (!identifiedFm1 || !host::connected()) {
    if (!connectDevice(error)) return false;
  }
  if (chip.flash_id == 0xb36014 && support == "old") {
    error = "Package supports older flash only; newer FM-1 flash detected";
    return false;
  }
  // The direct writer keeps protected-region checks and sector readback in RAM.
  RomFlash flash;
  if (packageHash(file) != hash) {
    error = "Package changed before installation; no writes performed";
    return false;
  }
  if (!commitWrite(error)) return false;
  update("Preflight",
         "Checking live sectors and protected regions; no backup file is saved");
  auto report = fm1::writePackageWithoutBackup(
      flash, reader, fm1::DeviceModel::Fm1, writeProgress, nullptr, writeCancelled);
  if (report.error == fm1::WriteError::Cancelled) {
    error =
        "Install cancelled. The FM-1 remains in loader mode; reinstall or restore "
        "before restarting.";
    return false;
  }
  if (report.error != fm1::WriteError::None) {
    error = String(fm1::errorMessage(report.error)) + " at " +
            String(report.address, HEX) + "; " + flash.error +
            ". Restart withheld.";
    return false;
  }
  uint32_t changed = report.changedSectors;
  uint32_t end = std::min<uint32_t>(package.flashSize, 0xff000);
  if (packageHash(file) != hash) {
    error = "Package changed during installation; restart withheld";
    return false;
  }
  file.close();
  if (!restartAndConfirm(package.product, error)) return false;
  update("Boot identity confirmed",
         observedFirmware + "; " + String(changed) +
             " sectors changed; no backup saved",
         end - 0x4000, end - 0x4000);
  return true;
}

bool restoreDevice(const char* path, String& error, bool safetyCopy = true) {
  String selected = path;
  if (!validBackupPath(selected)) {
    error = "Invalid backup path";
    return false;
  }
  if (!identifiedFm1 || !host::connected()) {
    if (!connectDevice(error)) return false;
  }
  File desired = disk->open(selected, FILE_READ);
  String metaPath = selected.substring(0, selected.length() - 4) + ".json";
  File metadata = disk->open(metaPath, FILE_READ);
  JsonDocument meta;
  if (!desired || desired.size() != FlashSize || !metadata ||
      metadata.size() > 4096 || deserializeJson(meta, metadata) ||
      meta["model"] != "FM-1" || meta["verified"] != true ||
      meta["size"].as<uint32_t>() != FlashSize) {
    error = "Restore requires a complete backup with verified FM-1 metadata";
    desired.close();
    metadata.close();
    return false;
  }
  String flashId = meta["flash_id"] | "", key = meta["chip_key"] | "",
         crcText = meta["crc32"] | "", uid = meta["unique_id"] | "";
  char expectedFlash[9], expectedKey[5];
  snprintf(expectedFlash, sizeof expectedFlash, "%06lx",
           (unsigned long)chip.flash_id);
  snprintf(expectedKey, sizeof expectedKey, "%04x", chip.chip_key);
  bool validCrc = crcText.length() == 8;
  for (auto c : crcText) validCrc = validCrc && isxdigit((unsigned char)c);
  if (!validCrc || flashId != expectedFlash || key != expectedKey ||
      (chip.has_unique_id && uid != uniqueId())) {
    error = "Backup identity/flash metadata differs from connected FM-1";
    desired.close();
    metadata.close();
    return false;
  }
  String expectedFirmware = meta["firmware"] | "";
  uint32_t desiredCrc = strtoul(crcText.c_str(), nullptr, 16);
  meta.clear();
  metadata.close();

  std::unique_ptr<fm1::Reader> currentReader;
  uint32_t currentCrc = 0;
  File current;  // used only by the safety-copy path
  if (safetyCopy) {
    update("Restore preflight",
           "Saving a fresh safety backup before restoring application data");
    if (!backupDevice(String(), error)) {
      desired.close();
      return false;
    }
    current = disk->open(backupPath, FILE_READ);
    if (!current) {
      desired.close();
      error = "Fresh backup unavailable";
      return false;
    }
    currentReader.reset(new PackageReader(current));
    currentCrc = backupCrc;
  } else {
    update("Restore preflight",
           "Fast restore: no safety copy; direct verified write");
  }

  PackageReader desiredReader(desired);
  RomFlash flash;
  if (!commitWrite(error)) {
    desired.close();
    current.close();
    return false;
  }
  auto report = safetyCopy
                    ? fm1::restoreBackup(flash, desiredReader, *currentReader,
                                         desiredCrc, currentCrc, writeProgress,
                                         nullptr, writeCancelled)
                    : fm1::restoreDirect(flash, desiredReader, desiredCrc,
                                         writeProgress, nullptr, writeCancelled);
  if (report.error == fm1::WriteError::Cancelled) {
    desired.close();
    current.close();
    error =
        "Restore cancelled. Reinstall or restore before restarting the FM-1.";
    return false;
  }
  if (report.error != fm1::WriteError::None) {
    desired.close();
    current.close();
    error = String(fm1::errorMessage(report.error)) + "; " + flash.error +
            ". Restart withheld.";
    return false;
  }
  desired.close();
  current.close();
  if (!restartAndConfirm(expectedFirmware, error)) return false;
  update("Restore boot confirmed",
         observedFirmware + "; " + String(report.changedSectors) +
             (safetyCopy ? " sectors restored; safety copy kept."
                         : " sectors restored; no safety copy (fast)."));
  return true;
}

void worker(void*) {
  Command cmd;
  for (;;) {
    if (xQueueReceive(commands, &cmd, pdMS_TO_TICKS(1000)) == pdTRUE) {
      String error;
      bool ok = false;
      if (cmd.kind == 1) {
        ok = connectDevice(error);
      } else if (cmd.kind == 2) {
        ok = identifiedFm1 && host::connected();
        if (!ok) ok = connectDevice(error);
        if (ok) ok = backupDevice(cmd.path, error);
      } else if (cmd.kind == 6) {
        ok = deleteDevice(cmd.path, error);
      } else if (cmd.kind == 3) {
        ok = installDevice(cmd.path, error);
      } else if (cmd.kind == 4) {
        ok = restoreDevice(cmd.path, error, true);
      } else if (cmd.kind == 7) {
        ok = restoreDevice(cmd.path, error, false);
      } else if (cmd.kind == 5) {
        if (identifiedFm1 && host::connected()) {
          char err[160]{};
          jl::restart(err, sizeof err);
        }
        identifiedFm1 = false;
        endUsbSession();
        ok = true;
        update("Disconnected", "FM-1 session closed; the 5 V output is off.");
      }
      if (ok && cmd.kind == 2) {
        // A standalone backup leaves the FM-1 in ROM mode. Restart it so it
        // returns to its firmware before the 5 V output is switched off.
        char restartError[160]{};
        if (!jl::restart(restartError, sizeof restartError)) {
          update("Backup saved", String(backupPath) +
                                     " is verified. The FM-1 did not restart; "
                                     "power-cycle it.");
        }
        identifiedFm1 = false;
        xSemaphoreTake(lock, portMAX_DELAY);
        state.connected = false;
        state.mode = TransportMode::Unknown;
        xSemaphoreGive(lock);
      }
      if (!ok) {
        update(cancellation.load() == 2 ? "Cancelled" : "Error", error);
      }
      // A successful install/restore/backup has already restarted the FM-1 and
      // released USB; cut the 5 V output instead of powering it indefinitely.
      if (ok && (cmd.kind == 2 || cmd.kind == 3 || cmd.kind == 4 ||
                 cmd.kind == 7)) {
        endUsbSession();
      } else if (cmd.kind == 6) {
        // A delete only touches the SD card; release any open USB session.
        endUsbSession();
      } else if (!host::connected()) {
        endUsbSession();
      }
      cancellation.store(0);
      xSemaphoreTake(lock, portMAX_DELAY);
      state.busy = false;
      state.connected = identifiedFm1 && host::connected();
      if (!host::connected()) {
        state.firmwareLive = false;
        state.mode = TransportMode::Disconnected;
      } else if (state.connected) {
        state.mode = TransportMode::Rom;
      } else if (!state.firmwareLive) {
        state.mode = TransportMode::Unknown;
      }
      xSemaphoreGive(lock);
    } else if (identifiedFm1) {
      crashrec::mark("idle: checking FM-1 link");
      if (!host::connected() || !jl::ping()) {
        crashrec::mark("idle: FM-1 link lost");
        identifiedFm1 = false;
        xSemaphoreTake(lock, portMAX_DELAY);
        state.connected = false;
        state.backupVerified = false;
        state.firmwareLive = false;
        state.mode = TransportMode::Disconnected;
        state.stage = "Disconnected";
        state.detail = "FM-1 connection lost; choose an operation to reconnect";
        xSemaphoreGive(lock);
        if (!host::connected()) endUsbSession();
      }
    } else if (!host::connected()) {
      endUsbSession();
      xSemaphoreTake(lock, portMAX_DELAY);
      if (state.firmwareLive) {
        state.firmwareLive = false;
        state.mode = TransportMode::Disconnected;
        state.stage = "Disconnected";
        state.detail = "Last observed firmware retained in memory";
      }
      xSemaphoreGive(lock);
    }
  }
}

bool submit(uint8_t kind, const String& path = "") {
  if (!commands || path.length() >= sizeof(Command::path)) return false;
  xSemaphoreTake(lock, portMAX_DELAY);
  if (state.busy) {
    xSemaphoreGive(lock);
    return false;
  }
  state.busy = true;
  xSemaphoreGive(lock);
  cancellation.store(1);
  Command cmd{};
  cmd.kind = kind;
  strlcpy(cmd.path, path.c_str(), sizeof cmd.path);
  if (xQueueSend(commands, &cmd, 0) == pdTRUE) return true;
  cancellation.store(0);
  xSemaphoreTake(lock, portMAX_DELAY);
  state.busy = false;
  xSemaphoreGive(lock);
  return false;
}

}  // namespace

void transportBegin(fs::FS& fs) {
  crashrec::install();
  disk = &fs;
  lock = xSemaphoreCreateMutex();
  commands = xQueueCreate(1, sizeof(Command));
  state.stage = "Idle";
  state.detail = "Ready";
  if (!lock || !commands ||
      xTaskCreatePinnedToCore(worker, "fm1_engine", 24576, nullptr, 2,
                              &workerTask, 1) != pdPASS) {
    commands = nullptr;
    state.stage = "Unavailable";
    state.detail = "Insufficient memory for the FM-1 worker";
  }
}

const char* transportModeName(TransportMode mode) {
  switch (mode) {
    case TransportMode::Disconnected:
      return "disconnected";
    case TransportMode::Rom:
      return "rom";
    case TransportMode::RunningFirmware:
      return "firmware";
    case TransportMode::Unknown:
      return "unknown";
  }
  return "unknown";
}

TransportStatus transportStatus() {
  if (!lock) return state;
  xSemaphoreTake(lock, portMAX_DELAY);
  auto copy = state;
  xSemaphoreGive(lock);
  return copy;
}

bool transportBackup(const String& baseName) { return submit(2, baseName); }
bool transportInstall(const String& path) { return submit(3, path); }
bool transportRestore(const String& path, bool safetyCopy) {
  return submit(safetyCopy ? 4 : 7, path);
}
bool transportDelete(const String& path) { return submit(6, path); }
bool transportDisconnect() { return submit(5); }

bool transportCanCancel() {
  const auto phase = cancellation.load();
  return phase == 1 || phase == 3;
}

bool transportCancel() {
  uint8_t phase = cancellation.load();
  while (phase == 1 || phase == 3) {
    if (cancellation.compare_exchange_weak(phase, 2)) return true;
  }
  return phase == 2;
}

}  // namespace device
