#pragma once
#include <Arduino.h>
#include <FS.h>

namespace device {

enum class TransportMode : uint8_t { Disconnected, Rom, RunningFirmware, Unknown };
const char* transportModeName(TransportMode mode);

struct TransportStatus {
  // connected means an identified FM-1 ROM/loader is ready for guarded writes.
  bool busy = false, connected = false, backupVerified = false;
  // A cached product remains known, but is live only after a successful MIDI
  // identity query in this session.
  bool firmwareLive = false, firmwareKnown = false;
  TransportMode mode = TransportMode::Disconnected;
  String firmwareProduct, uniqueId, lastBackupPath;
  uint32_t flashId = 0;
  uint32_t completed = 0, total = 0;
  String stage = "Idle", detail = "Ready";
};

void transportBegin(fs::FS&);
TransportStatus transportStatus();
// baseName is the SD base path of the backup (for example "/backups/mi-backup");
// an empty baseName selects the next free auto-named backup.
bool transportBackup(const String& baseName = "");
bool transportInstall(const String& path);
// safetyCopy=true keeps the current verified pre-restore backup workflow;
// false restores without writing a safety copy (faster, still fully verified
// against the connected FM-1).
bool transportRestore(const String& path, bool safetyCopy = true);
bool transportDelete(const String& path);
// Restarts an identified FM-1 (leaving loader mode) and releases the USB host
// and the 5 V OTG output.
bool transportDisconnect();
bool transportCancel();
bool transportCanCancel();

}  // namespace device
