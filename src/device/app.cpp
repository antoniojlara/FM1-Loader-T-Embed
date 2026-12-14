// FM1 Loader - minimal rotary-encoder UI for the LilyGO T-Embed CC1101.
// No Wi-Fi, no web server and no online catalogue: firmware and backups come
// only from the SD card.
#include <Arduino.h>
#include <FS.h>
#include <SD.h>
#include <SPI.h>
#include <TFT_eSPI.h>

#include <algorithm>
#include <vector>

#include "device/board.h"
#include "device/transport.h"

namespace {

// ---------------------------------------------------------------- board pins
constexpr int kPinEncA = 4;
constexpr int kPinEncB = 5;
constexpr int kPinKey = 0;
constexpr int kPinBack = 6;  // Extra T-Embed user button, used as BACK
constexpr int kPinSdCs = 13;
constexpr int kPinTftCs = 41;
constexpr int kPinRadioCs = 12;
constexpr int kPinNrfCs = 44;
constexpr int kPinBacklight = 21;

constexpr int W = 320;
constexpr int H = 170;
constexpr int kHeaderH = 22;
constexpr int kFooterH = 14;

constexpr uint16_t C_BG = 0x0841;
constexpr uint16_t C_PANEL = 0x1082;
constexpr uint16_t C_CARD = 0x18C3;
constexpr uint16_t C_EDGE = 0x31A6;
constexpr uint16_t C_ACCENT = 0x55FF;
constexpr uint16_t C_MUTED = 0x9CD3;
constexpr uint16_t C_GREEN = 0x07E0;
constexpr uint16_t C_RED = 0xF800;
constexpr uint16_t C_ORANGE = 0xFD20;
const char kNameCharset[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_";
constexpr const char* kVersion = "1.7";

// ------------------------------------------------------------------ display
TFT_eSPI tft;
TFT_eSprite canvas(&tft);
bool spriteOk = false;
TFT_eSPI* g = nullptr;

void clearFrame() {
  if (spriteOk)
    canvas.fillSprite(C_BG);
  else
    tft.fillScreen(C_BG);
}

void present() {
  if (spriteOk) canvas.pushSprite(0, 0);
}

int textW(const String& s, uint8_t font) { return g->textWidth(s, font); }

String fitTo(const String& s, uint8_t font, int maxW) {
  if (maxW <= 0 || textW(s, font) <= maxW) return s;
  String out = s;
  while (out.length() > 0 && textW(out + "..", font) > maxW) {
    out.remove(out.length() - 1);
  }
  return out.length() ? out + ".." : String();
}

std::vector<String> wrapText(const String& in, uint8_t font, int maxW,
                             size_t maxLines) {
  std::vector<String> lines;
  String line;
  size_t i = 0;
  while (i < in.length() && lines.size() < maxLines) {
    const char c = in[i];
    if (c == '\n') {
      lines.push_back(line);
      line = "";
      ++i;
      continue;
    }
    String candidate = line;
    candidate += c;
    if (textW(candidate, font) > maxW && line.length() > 0) {
      lines.push_back(line);
      line = "";
      if (lines.size() == maxLines) break;
      continue;  // re-process this character on the next line
    }
    line = candidate;
    ++i;
  }
  if (lines.size() < maxLines) {
    if (line.length()) lines.push_back(line);
  } else if (i < in.length() || line.length()) {
    String last = lines.back();
    while (last.length() && textW(last + "..", font) > maxW) {
      last.remove(last.length() - 1);
    }
    lines.back() = last + "..";
  }
  return lines;
}

void text(int x, int y, const String& s, uint16_t color, uint8_t font) {
  g->setTextFont(font);
  g->setTextColor(color);
  g->drawString(s, x, y);
}

void textCentered(int y, const String& s, uint16_t color, uint8_t font) {
  text((W - textW(s, font)) / 2, y, s, color, font);
}

void drawHeader(const String& title, const String& right = "") {
  g->fillRect(0, 0, W, kHeaderH, C_PANEL);
  g->drawFastHLine(0, kHeaderH, W, C_EDGE);
  g->setTextFont(2);
  g->setTextColor(C_ACCENT);
  g->drawString(fitTo(title, 2, right.length() ? W - 70 : W - 16), 8, 3);
  if (right.length()) {
    g->setTextFont(1);
    g->setTextColor(C_MUTED);
    g->drawString(fitTo(right, 1, 96), W - 8 - textW(fitTo(right, 1, 96), 1), 7);
  }
}

void drawFooter(const String& hint) {
  g->fillRect(0, H - kFooterH, W, kFooterH, C_PANEL);
  g->drawFastHLine(0, H - kFooterH, W, C_EDGE);
  g->setTextFont(1);
  g->setTextColor(C_MUTED);
  g->drawString(fitTo(hint, 1, W - 12), 6, H - 10);
}

void drawRow(int y, int h, bool selected, const String& label,
             const String& detail, uint8_t font) {
  g->fillRoundRect(4, y, W - 8, h, 6, C_CARD);
  if (selected) {
    g->drawRoundRect(3, y - 1, W - 6, h + 2, 7, C_ACCENT);
    g->fillRect(4, y + 3, 3, h - 6, C_ACCENT);
  } else {
    g->drawRoundRect(4, y, W - 8, h, 6, C_EDGE);
  }
  int detailW = detail.length() ? textW(detail, 1) : 0;
  const int labelW = W - 24 - (detailW ? detailW + 10 : 0);
  g->setTextFont(font);
  g->setTextColor(selected ? TFT_WHITE : TFT_WHITE);
  g->drawString(fitTo(label, font, labelW), 13,
                y + (h - g->fontHeight(font)) / 2);
  if (detailW) {
    g->setTextFont(1);
    g->setTextColor(C_MUTED);
    g->drawString(fitTo(detail, 1, detailW), W - 12 - detailW,
                  y + (h - 8) / 2);
  }
}

// -------------------------------------------------------------------- input
const int8_t kEncTable[4][4] = {
    {0, -1, 1, 0},
    {1, 0, 0, -1},
    {-1, 0, 0, 1},
    {0, 1, -1, 0},
};
volatile int32_t encoderRaw = 0;
volatile uint8_t encoderPrev = 0;
int32_t encoderSnapshot = 0;

void IRAM_ATTR onEncoderChange() {
  const uint8_t a = digitalRead(kPinEncA);
  const uint8_t b = digitalRead(kPinEncB);
  const uint8_t current = (a << 1) | b;
  encoderRaw += kEncTable[encoderPrev][current];
  encoderPrev = current;
}

int takeEncoderDelta() {
  const int32_t delta = (encoderRaw - encoderSnapshot) / 2;
  if (delta != 0) encoderSnapshot += delta * 2;
  return delta;
}

bool keyDown = false;
bool keyLongFired = false;
uint32_t keyChangedAt = 0;
uint32_t keyPressedAt = 0;
bool shortPress = false;
bool longPress = false;

void pollKey() {
  const bool raw = digitalRead(kPinKey) == LOW;
  const uint32_t now = millis();
  if (raw != keyDown && now - keyChangedAt >= 25) {
    keyChangedAt = now;
    keyDown = raw;
    if (raw) {
      keyPressedAt = now;
      keyLongFired = false;
    } else if (!keyLongFired) {
      shortPress = true;
    }
  }
  if (keyDown && !keyLongFired && now - keyPressedAt >= 1100) {
    keyLongFired = true;
    longPress = true;
  }
}

bool backDown = false;
bool backPressed = false;
uint32_t backChangedAt = 0;

void pollBack() {
  const bool raw = digitalRead(kPinBack) == LOW;
  const uint32_t now = millis();
  if (raw != backDown && now - backChangedAt >= 25) {
    backChangedAt = now;
    backDown = raw;
    if (!raw) backPressed = true;
  }
}

// --------------------------------------------------------------------- state
enum class Page : uint8_t {
  Splash,
  SdError,
  Home,
  Firmware,
  Backup,
  Confirm,
  Progress,
  Result,
  Info,
  NameEntry,
  Delete,
  Power
};
enum class Op : uint8_t { None, Install, Restore, Backup, Disconnect, Delete };

struct Entry {
  String label;
  String path;
  uint32_t size = 0;
};

Page page = Page::Splash;
int cursor = 0;
int scroll = 0;
std::vector<Entry> items;
Op op = Op::None;
bool opSafetyCopy = true;
String opPath;
String opLabel;
bool opWasBusy = false;
String resultTitle;
String resultDetail;
bool resultOk = false;
bool dirty = true;
bool sdReady = false;
bool transportStarted = false;
uint32_t mountedHz = 0;
uint16_t batteryMv = 0;
uint64_t sdTotal = 0;
uint64_t sdUsed = 0;
int firmwareCount = 0;
int backupCount = 0;
String nameBuf;
int namePos = 0;
device::TransportStatus st;

String fmtBytes(uint64_t bytes) {
  if (bytes >= (1ULL << 30))
    return String(bytes / (double)(1ULL << 30), 1) + " GB";
  if (bytes >= (1ULL << 20))
    return String(bytes / (double)(1ULL << 20), 1) + " MB";
  return String((unsigned long)(bytes / 1024)) + " KB";
}

void refreshSpace() {
  if (!sdReady) return;
  sdTotal = SD.totalBytes();
  sdUsed = SD.usedBytes();
}

void refreshBattery() {
  const uint16_t mv = board::batteryMillivolts();
  if (mv && (batteryMv == 0 || abs((int)mv - (int)batteryMv) >= 15)) {
    batteryMv = mv;
    dirty = true;
  }
}

String batteryLabel() {
  if (!batteryMv) return "";
  return String(batteryMv / 1000.0, 1) + "V";
}

String modeLabel() {
  if (st.connected) return "ROM";
  if (st.mode == device::TransportMode::RunningFirmware) return "FIRMWARE";
  if (st.mode == device::TransportMode::Unknown) return "UNKNOWN";
  return "OFF";
}

// --------------------------------------------------------------- SD storage
void deselectSharedSpi() {
  pinMode(kPinTftCs, OUTPUT);
  digitalWrite(kPinTftCs, HIGH);
  pinMode(kPinRadioCs, OUTPUT);
  digitalWrite(kPinRadioCs, HIGH);
  pinMode(kPinNrfCs, OUTPUT);
  digitalWrite(kPinNrfCs, HIGH);
  pinMode(kPinSdCs, OUTPUT);
  digitalWrite(kPinSdCs, HIGH);
}

bool mountSd() {
  const uint32_t rates[] = {10000000UL, 4000000UL, 1000000UL};
  for (uint32_t rate : rates) {
    SD.end();
    deselectSharedSpi();
    delay(30);
    if (SD.begin(kPinSdCs, tft.getSPIinstance(), rate)) {
      mountedHz = rate;
      return true;
    }
  }
  return false;
}

void beginTransportOnce() {
  if (transportStarted) return;
  device::transportBegin(SD);
  transportStarted = true;
}

int countFiles(const char* dir, const char* suffix) {
  int count = 0;
  File d = SD.open(dir);
  if (!d) return 0;
  for (File f = d.openNextFile(); f; f = d.openNextFile()) {
    if (!f.isDirectory()) {
      String name = f.name();
      const int slash = name.lastIndexOf('/');
      if (slash >= 0) name = name.substring(slash + 1);
      String lower = name;
      lower.toLowerCase();
      if (!suffix || lower.endsWith(suffix)) count++;
    }
    f.close();
    if (count > 500) break;
  }
  d.close();
  return count;
}

void scanItems(bool firmware) {
  items.clear();
  const char* dir = firmware ? "/fm1" : "/backups";
  File d = SD.open(dir);
  if (d) {
    for (File f = d.openNextFile(); f; f = d.openNextFile()) {
      if (!f.isDirectory()) {
        String name = f.name();
        const int slash = name.lastIndexOf('/');
        if (slash >= 0) name = name.substring(slash + 1);
        String lower = name;
        lower.toLowerCase();
        const bool match = firmware ? lower.endsWith(".fwsc")
                                    : lower.endsWith(".bin");
        if (match) {
          Entry e;
          e.label = name;
          e.path = String(dir) + "/" + name;
          e.size = f.size();
          if (!firmware) {
            String meta = e.path.substring(0, e.path.length() - 4) + ".json";
            if (!SD.exists(meta)) e.path = "";  // ignore orphans
          }
          if (e.path.length()) items.push_back(e);
        }
      }
      f.close();
      if (items.size() >= 80) break;
    }
    d.close();
  }
  std::sort(items.begin(), items.end(),
            [](const Entry& a, const Entry& b) { return a.label < b.label; });
  if (firmware)
    firmwareCount = items.size();
  else
    backupCount = items.size();
  cursor = 0;
  scroll = 0;
}

// -------------------------------------------------------------------- pages
void drawSplash() {
  clearFrame();
  textCentered(48, "FM1 LOADER", C_ACCENT, 4);
  textCentered(80, "T-Embed CC1101", TFT_WHITE, 2);
  textCentered(104, "SD-card firmware manager", C_MUTED, 1);
  textCentered(122, String("v") + kVersion, C_MUTED, 1);
  textCentered(140, "starting...", C_MUTED, 1);
  // Discreet credit line: channels, not part of the product name.
  textCentered(154, "@Antoniojlara   @toniolg81", C_MUTED, 1);
  present();
}

void drawHome() {
  clearFrame();
  drawHeader("FM1 LOADER", batteryLabel());
  const char* labels[5] = {"Firmware", "Backups", "New backup", "Device", "Power"};
  String details[5] = {"/fm1", "/backups", "Read FM-1", "Status", "Restart / Off"};
  details[3] = st.connected ? "FM-1 ready" : "No FM-1";
  for (int i = 0; i < 5; i++) {
    drawRow(24 + i * 22, 20, i == cursor, labels[i], details[i], 4);
  }
  drawFooter("TURN: MOVE   PRESS: SELECT   HOLD: STOP FM-1");
  present();
}

void drawList(bool firmware) {
  clearFrame();
  drawHeader(firmware ? "FIRMWARE" : "BACKUPS",
             String((int)items.size()) + " FILE" +
                 (items.size() == 1 ? "" : "S"));
  const int visible = 4;
  const int backIndex = (int)items.size();  // "< Back"
  const int delIndex = backIndex + 1;       // "< Delete"
  if (cursor < scroll) scroll = cursor;
  if (cursor >= scroll + visible) scroll = cursor - visible + 1;
  for (int row = 0; row < visible; row++) {
    const int index = scroll + row;
    const int y = 25 + row * 32;
    if (index < (int)items.size()) {
      const Entry& e = items[index];
      drawRow(y, 30, index == cursor, e.label, fmtBytes(e.size), 2);
    } else if (index == backIndex) {
      drawRow(y, 30, index == cursor, "< Back", "", 2);
    } else if (index == delIndex) {
      drawRow(y, 30, index == cursor, "< Delete", "", 2);
    }
  }
  if (items.empty()) {
    textCentered(96, firmware ? "No .fwsc files in /fm1"
                              : "No verified backups in /backups",
                 C_MUTED, 2);
    textCentered(116, firmware ? "Copy packages to /fm1"
                               : "Create one with New backup",
                 C_MUTED, 1);
  }
  drawFooter("TURN: MOVE   PRESS: OPEN   DEL: DELETE   BACK: HOME");
  present();
}

void drawConfirm() {
  clearFrame();
  const bool install = op == Op::Install;
  drawHeader("CONFIRM", "");
  text(10, 24, install ? "INSTALL?" : "RESTORE?", TFT_WHITE, 4);
  const auto lines = wrapText(opLabel, 2, W - 20, 2);
  for (size_t i = 0; i < lines.size(); i++)
    text(10, 50 + i * 16, lines[i], C_ACCENT, 2);
  if (install) {
    text(10, 88, "Package is validated before any erase.", C_MUTED, 1);
    text(10, 98, "Boot and calibration sectors are preserved.", C_MUTED, 1);
    drawRow(108, 22, cursor == 0, "INSTALL", "", 2);
    drawRow(132, 22, cursor == 1, "CANCEL", "", 2);
  } else {
    text(10, 86, "Safe: writes a fresh safety copy first.", C_MUTED, 1);
    text(10, 96, "Fast: no copy; the backup must be correct.", C_MUTED, 1);
    drawRow(104, 20, cursor == 0, "RESTORE + COPY", "", 2);
    drawRow(126, 20, cursor == 1, "RESTORE FAST", "", 2);
    drawRow(148, 20, cursor == 2, "CANCEL", "", 2);
  }
  present();
}

void drawProgress() {
  clearFrame();
  drawHeader("WORKING", "");
  text(10, 26, fitTo(st.stage, 2, W - 20), C_ACCENT, 2);
  const auto lines = wrapText(st.detail, 2, W - 20, 3);
  for (size_t i = 0; i < lines.size(); i++)
    text(10, 44 + i * 16, lines[i], C_MUTED, 2);

  g->fillRoundRect(8, 98, W - 16, 14, 5, C_CARD);
  g->drawRoundRect(8, 98, W - 16, 14, 5, C_EDGE);
  int percent = -1;
  if (st.total > 0) {
    uint32_t done = st.completed > st.total ? st.total : st.completed;
    percent = (int)((uint64_t)done * 100 / st.total);
    const int fill = (int)((uint64_t)(W - 22) * done / st.total);
    if (fill > 0) g->fillRoundRect(10, 100, fill, 10, 4, C_ACCENT);
  }
  if (percent >= 0) {
    String p = String(percent) + " %";
    textCentered(118, p, TFT_WHITE, 2);
  } else {
    textCentered(118, "working", C_MUTED, 2);
  }
  drawFooter(device::transportCanCancel() ? "KEEP CABLE - PRESS TO CANCEL"
                                           : "KEEP CABLE - PLEASE WAIT");
  present();
}

void drawResult() {
  clearFrame();
  drawHeader(resultOk ? "DONE" : "STOPPED", "");
  text(10, 24, resultTitle, resultOk ? C_GREEN : C_RED, 4);
  const auto lines = wrapText(resultDetail, 2, W - 20, 5);
  for (size_t i = 0; i < lines.size(); i++)
    text(10, 56 + i * 16, lines[i], TFT_WHITE, 2);
  drawFooter(st.connected ? "PRESS: BACK   HOLD: STOP FM-1"
                          : "PRESS: BACK");
  present();
}

void drawInfo() {
  clearFrame();
  drawHeader("DEVICE", batteryLabel());
  String lines[6];
  lines[0] = String("FM-1: ") + modeLabel();
  if (st.connected && st.flashId)
    lines[0] += String("  0x") + String(st.flashId, HEX);
  lines[1] = "Firmware: " + (st.firmwareProduct.length() ? st.firmwareProduct
                                                         : String("-"));
  lines[2] = "Unique ID: " + (st.uniqueId.length() ? st.uniqueId : String("-"));
  const uint64_t freeBytes = sdTotal > sdUsed ? sdTotal - sdUsed : 0;
  lines[3] = "SD free: " + fmtBytes(freeBytes);
  lines[4] = String("/fm1: ") + firmwareCount + " files";
  lines[5] = String("/backups: ") + backupCount + " backups";
  for (int i = 0; i < 6; i++)
    text(10, 26 + i * 18, fitTo(lines[i], 2, W - 20), TFT_WHITE, 2);
  textCentered(138, "@Antoniojlara   @toniolg81", C_MUTED, 1);
  drawFooter(st.connected ? "PRESS: BACK   HOLD: STOP FM-1"
                          : "PRESS: BACK");
  present();
}

void drawSdError() {
  clearFrame();
  drawHeader("STORAGE", "");
  textCentered(38, "NO MICROSD", C_RED, 4);
  textCentered(74, "Insert a FAT32 microSD card", TFT_WHITE, 2);
  textCentered(94, "with /fm1 and /backups folders.", C_MUTED, 2);
  textCentered(126, "PRESS TO RETRY", C_ACCENT, 2);
  drawFooter("T-Embed CC1101   |   FM1 Loader");
  present();
}

void drawNameEntry() {
  clearFrame();
  drawHeader("BACKUP NAME", "");
  g->setTextFont(2);
  g->setTextColor(C_ACCENT);
  const String shown = fitTo(nameBuf, 2, W - 20);
  g->drawString(shown, 10, 38);
  // Cursor: underline under the letter being edited, or after the last letter.
  const int lineY = 38 + g->fontHeight(2) + 2;
  if (namePos < (int)shown.length()) {
    const int x = 10 + textW(shown.substring(0, namePos), 2);
    const int w = textW(shown.substring(namePos, namePos + 1), 2);
    g->fillRect(x, lineY, w, 2, C_ACCENT);
  } else if ((int)shown.length() < 16) {
    g->fillRect(10 + textW(shown, 2), lineY, 10, 2, C_MUTED);
  }
  g->setTextFont(1);
  g->setTextColor(C_MUTED);
  g->drawString("TURN: CHOOSE LETTER", 10, 74);
  g->drawString("PRESS: OK/NEXT", 10, 88);
  g->drawString("OK AT END STARTS BACKUP", 10, 102);
  drawFooter("TURN: LETTER   PRESS: OK   BACK: CANCEL");
  present();
}

void drawDelete() {
  clearFrame();
  drawHeader("DELETE", String((int)items.size()) + " FILE" +
                          (items.size() == 1 ? "" : "S"));
  const int visible = 4;
  if (cursor < scroll) scroll = cursor;
  if (cursor >= scroll + visible) scroll = cursor - visible + 1;
  for (int row = 0; row < visible; row++) {
    const int index = scroll + row;
    const int y = 25 + row * 32;
    if (index < (int)items.size()) {
      const Entry& e = items[index];
      drawRow(y, 30, index == cursor, e.label, "tap to delete", 2);
    } else if (index == (int)items.size()) {
      drawRow(y, 30, index == cursor, "< Back", "", 2);
    }
  }
  if (items.empty()) {
    textCentered(60, "Nothing to delete here", C_MUTED, 2);
    textCentered(84, "No files match this source", C_MUTED, 1);
  }
  drawFooter("TURN: MOVE   PRESS: DEL   LAST ROW: BACK");
  present();
}

void drawPower() {
  clearFrame();
  drawHeader("POWER", "");
  drawRow(30, 40, cursor == 0, "RESTART", "Reboot the T-Embed", 4);
  drawRow(80, 40, cursor == 1, "POWER OFF", "Shut down via BQ25896", 4);
  text(10, 126, "To turn on again, reconnect the USB-C cable", C_MUTED, 1);
  text(10, 142, "to the T-Embed USB-C port.", C_MUTED, 1);
  drawFooter("TURN: MOVE   PRESS: OK   BACK: HOME");
  present();
}

void render() {
  g->setTextDatum(TL_DATUM);
  switch (page) {
    case Page::Splash: drawSplash(); break;
    case Page::SdError: drawSdError(); break;
    case Page::Home: drawHome(); break;
    case Page::Firmware: drawList(true); break;
    case Page::Backup: drawList(false); break;
    case Page::Confirm: drawConfirm(); break;
    case Page::Progress: drawProgress(); break;
    case Page::Result: drawResult(); break;
    case Page::Info: drawInfo(); break;
    case Page::NameEntry: drawNameEntry(); break;
    case Page::Delete: drawDelete(); break;
    case Page::Power: drawPower(); break;
  }
}

// --------------------------------------------------------------- operations
void toHome() {
  page = Page::Home;
  cursor = 0;
  refreshSpace();
  dirty = true;
}

void openList(bool firmware) {
  if (st.busy) return;
  scanItems(firmware);
  page = firmware ? Page::Firmware : Page::Backup;
  dirty = true;
}

void openNameEntry() {
  if (st.busy) return;
  nameBuf = "";
  namePos = 0;
  page = Page::NameEntry;
  dirty = true;
}

void openDeleteList(bool firmware) {
  if (st.busy) return;
  items.clear();
  const char* dir = firmware ? "/fm1" : "/backups";
  const char* suffix = firmware ? ".fwsc" : ".bin";
  File d = SD.open(dir);
  if (d) {
    for (File f = d.openNextFile(); f; f = d.openNextFile()) {
      if (!f.isDirectory()) {
        String name = f.name();
        const int slash = name.lastIndexOf('/');
        if (slash >= 0) name = name.substring(slash + 1);
        String lower = name;
        lower.toLowerCase();
        if (lower.endsWith(suffix)) {
          Entry e;
          e.label = name;
          e.path = String(dir) + "/" + name;
          items.push_back(e);
        }
      }
      f.close();
      if (items.size() >= 80) break;
    }
    d.close();
  }
  std::sort(items.begin(), items.end(),
            [](const Entry& a, const Entry& b) { return a.label < b.label; });
  if (firmware)
    firmwareCount = (int)items.size();
  else
    backupCount = (int)items.size();
  page = Page::Delete;
  cursor = 0;
  scroll = 0;
  dirty = true;
}

void openConfirm(bool install) {
  if (cursor >= (int)items.size()) {
    toHome();
    return;
  }
  op = install ? Op::Install : Op::Restore;
  opPath = items[cursor].path;
  opLabel = items[cursor].label;
  page = Page::Confirm;
  cursor = install ? 1 : 2;  // Cancel is the safe default
  dirty = true;
}

void beginOperation(Op which, const String& path, const String& label) {
  op = which;
  opPath = path;
  opLabel = label;
  bool started = false;
  if (which == Op::Install)
    started = device::transportInstall(path);
  else if (which == Op::Restore)
    started = device::transportRestore(path, opSafetyCopy);
  else if (which == Op::Backup)
    started = device::transportBackup(path);
  else if (which == Op::Delete)
    started = device::transportDelete(path);
  else if (which == Op::Disconnect)
    started = device::transportDisconnect();

  if (!started) {
    resultOk = false;
    resultTitle = "BUSY";
    resultDetail = "Another FM-1 operation is still running.";
    page = Page::Result;
    dirty = true;
    return;
  }
  opWasBusy = true;
  page = Page::Progress;
  dirty = true;
}

void finishOperation(device::TransportStatus& s) {
  opWasBusy = false;
  const bool cancelled = s.stage == "Cancelled";
  const bool failed = s.stage == "Error";
  resultOk = !failed && !cancelled;
  if (op == Op::Disconnect) {
    resultOk = true;
    resultTitle = "STOPPED";
  } else if (op == Op::Delete) {
    resultTitle = "DELETED";
  } else if (resultOk) {
    resultTitle = op == Op::Backup ? "BACKUP SAVED"
                                  : op == Op::Restore ? "RESTORED" : "INSTALLED";
  } else {
    resultTitle = cancelled ? "CANCELLED" : "FAILED";
  }
  resultDetail = s.detail;
  page = Page::Result;
  refreshSpace();
  dirty = true;
}

void pollTransport() {
  device::TransportStatus s = device::transportStatus();
  const bool changed = s.busy != st.busy || s.connected != st.connected ||
                       s.mode != st.mode || s.stage != st.stage ||
                       s.detail != st.detail || s.completed != st.completed ||
                       s.total != st.total ||
                       s.firmwareProduct != st.firmwareProduct;
  st = s;
  if (changed) dirty = true;
  if (page == Page::Progress && opWasBusy && !st.busy) {
    finishOperation(st);
  }
}

void handlePress() {
  if (page == Page::SdError) {
    if (mountSd()) {
      SD.mkdir("/fm1");
      SD.mkdir("/backups");
      sdReady = true;
      beginTransportOnce();
      refreshSpace();
      firmwareCount = countFiles("/fm1", ".fwsc");
      backupCount = countFiles("/backups", ".bin");
      toHome();
    } else {
      dirty = true;
    }
    return;
  }
  if (page == Page::Home) {
    if (st.busy) return;
    if (cursor == 0) openList(true);
    else if (cursor == 1) openList(false);
    else if (cursor == 2) openNameEntry();
    else if (cursor == 3) {
      refreshSpace();
      page = Page::Info;
      dirty = true;
    } else if (cursor == 4) {
      page = Page::Power;
      dirty = true;
    }
    return;
  }
  if (page == Page::Power) {
    if (cursor == 0) {
      board::restart();
      toHome();
    } else {
      board::powerOff();
    }
    return;
  }
  if (page == Page::Firmware) {
    if (cursor == (int)items.size()) toHome();
    else if (cursor == (int)items.size() + 1) openDeleteList(true);
    else if (cursor < (int)items.size()) openConfirm(true);
    return;
  }
  if (page == Page::Backup) {
    if (cursor == (int)items.size()) toHome();
    else if (cursor == (int)items.size() + 1) openDeleteList(false);
    else if (cursor < (int)items.size()) openConfirm(false);
    return;
  }
  if (page == Page::Delete) {
    if (cursor >= (int)items.size())
      toHome();
    else
      beginOperation(Op::Delete, items[cursor].path, items[cursor].label);
    return;
  }
  if (page == Page::NameEntry) {
    if (namePos < (int)nameBuf.length()) {
      namePos++;  // accept this letter and move on to the next position
    } else {
      beginOperation(Op::Backup, nameBuf.length() ? String("/backups/") + nameBuf
                                                   : "",
                     "Create backup");
    }
    return;
  }
  if (page == Page::Confirm) {
    if (op == Op::Install) {
      if (cursor == 0) {
        beginOperation(op, opPath, opLabel);
      } else {
        page = Page::Firmware;
        dirty = true;
      }
    } else if (cursor == 0) {
      opSafetyCopy = true;
      beginOperation(op, opPath, opLabel);
    } else if (cursor == 1) {
      opSafetyCopy = false;
      beginOperation(op, opPath, opLabel);
    } else {
      page = Page::Backup;
      dirty = true;
    }
    return;
  }
  if (page == Page::Progress) {
    if (device::transportCanCancel()) device::transportCancel();
    return;
  }
  if (page == Page::Result || page == Page::Info) {
    toHome();
    return;
  }
}

void handleLong() {
  if (st.busy) return;
  if (page == Page::Home || page == Page::Result || page == Page::Info) {
    if (st.connected) beginOperation(Op::Disconnect, "", "Stop FM-1");
  }
}

void handleBack() {
  if (st.busy) return;
  switch (page) {
    case Page::Firmware:
    case Page::Backup:
    case Page::Delete:
      toHome();
      break;
    case Page::Confirm:
      page = (op == Op::Install) ? Page::Firmware : Page::Backup;
      cursor = 0;
      scroll = 0;
      dirty = true;
      break;
    case Page::Result:
    case Page::Info:
      toHome();
      break;
    case Page::NameEntry:
      toHome();
      break;
    case Page::Power:
      toHome();
      break;
    default:
      break;
  }
}

void handleRotate(int delta) {
  if (delta == 0) return;
  if (page == Page::Home) {
    cursor = (cursor + delta + 5) % 5;
    dirty = true;
  } else if (page == Page::Firmware || page == Page::Backup) {
    const int count = (int)items.size() + 2;  // items + "< Back" + "< Delete"
    cursor += delta;
    if (cursor < 0) cursor = 0;
    if (cursor >= count) cursor = count - 1;
    dirty = true;
  } else if (page == Page::Delete) {
    const int count = (int)items.size() + 1;  // items + "< Back"
    cursor += delta;
    if (cursor < 0) cursor = 0;
    if (cursor >= count) cursor = count - 1;
    dirty = true;
  } else if (page == Page::NameEntry) {
    const int n = (int)(sizeof(kNameCharset) - 1);
    if (namePos < (int)nameBuf.length()) {
      // Change the letter at the edit position, keeping the name length.
      const char c = nameBuf[namePos];
      int cur = 0;
      for (int i = 0; i < n; i++) {
        if (kNameCharset[i] == c) { cur = i; break; }
      }
      const int nxt = delta > 0 ? (cur + 1) % n : (cur - 1 + n) % n;
      nameBuf[namePos] = kNameCharset[nxt];
    } else if ((int)nameBuf.length() < 16) {
      // Empty slot: add the first letter, then edit that same letter.
      nameBuf += kNameCharset[delta > 0 ? 0 : n - 1];
      namePos = (int)nameBuf.length() - 1;
    }
    dirty = true;
  } else if (page == Page::Power) {
    cursor = (cursor + delta + 2) % 2;
    dirty = true;
  } else if (page == Page::Confirm) {
    const int maxCursor = (op == Op::Install) ? 1 : 2;
    cursor += delta;
    if (cursor < 0) cursor = 0;
    if (cursor > maxCursor) cursor = maxCursor;
    dirty = true;
  }
}

}  // namespace

void setup() {
  // 3.3 V rail, PMU (BQ25896) and the shared SPI bus.
  board::begin();
  deselectSharedSpi();
  delay(20);

  pinMode(kPinBacklight, OUTPUT);
  digitalWrite(kPinBacklight, LOW);
  tft.init();
  tft.setRotation(3);  // 320 x 170 landscape
  tft.fillScreen(C_BG);
  digitalWrite(kPinBacklight, HIGH);

  canvas.setColorDepth(16);
  spriteOk = canvas.createSprite(W, H) != nullptr;
  g = spriteOk ? (TFT_eSPI*)&canvas : &tft;

  pinMode(kPinKey, INPUT_PULLUP);
  pinMode(kPinBack, INPUT_PULLUP);
  pinMode(kPinEncA, INPUT_PULLUP);
  pinMode(kPinEncB, INPUT_PULLUP);
  encoderPrev = (digitalRead(kPinEncA) << 1) | digitalRead(kPinEncB);
  attachInterrupt(digitalPinToInterrupt(kPinEncA), onEncoderChange, CHANGE);
  attachInterrupt(digitalPinToInterrupt(kPinEncB), onEncoderChange, CHANGE);

  page = Page::Splash;
  drawSplash();
  delay(700);

  sdReady = mountSd();
  if (sdReady) {
    SD.mkdir("/fm1");
    SD.mkdir("/backups");
    beginTransportOnce();
    refreshSpace();
    firmwareCount = countFiles("/fm1", ".fwsc");
    backupCount = countFiles("/backups", ".bin");
    toHome();
  } else {
    page = Page::SdError;
    dirty = true;
  }
  pollTransport();
  refreshBattery();
}

void loop() {
  pollKey();
  pollBack();
  const int delta = takeEncoderDelta();
  if (delta) handleRotate(delta);
  if (backPressed) {
    backPressed = false;
    handleBack();
  }
  if (shortPress) {
    shortPress = false;
    handlePress();
  }
  if (longPress) {
    longPress = false;
    handleLong();
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 80) {
    lastStatus = millis();
    pollTransport();
  }
  static uint32_t lastBattery = 0;
  if (millis() - lastBattery >= 5000) {
    lastBattery = millis();
    refreshBattery();
  }

  if (dirty) {
    dirty = false;
    render();
  }
  delay(2);
}
