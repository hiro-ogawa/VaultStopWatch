// VaultStopWatch StopWatch keyboard
//
// Small touch keyboard on the StopWatch round display.
// Sends keystrokes over BLE HID (to the AtomS3R adapter).
// USB HID output is disabled for now; the USB port is only for
// flashing / Serial logs.
//
// Board: M5StopWatch. Key output assumes a JIS keyboard layout on the host.

#include <Arduino.h>
#include <M5Unified.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <Wire.h>

namespace {

#define DBG(fmt, ...) \
  Serial.printf("[%lu] " fmt "\n", millis(), ##__VA_ARGS__)

// ---------------------------------------------------------------- BLE HID
const uint8_t kReportMap[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01, 0x05, 0x07, 0x19, 0xE0,
    0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x03, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08,
    0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x03,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00,
    0x29, 0x65, 0x81, 0x00, 0xC0,
};

NimBLECharacteristic* g_input_report = nullptr;
bool g_ble_connected = false;

class ServerCallbacks : public NimBLEServerCallbacks {
  void onDisconnect(NimBLEServer*, NimBLEConnInfo&, int reason) override {
    DBG("BLE disconnected reason=%d", reason);
    g_ble_connected = false;
    NimBLEDevice::startAdvertising();
  }
  void onAuthenticationComplete(NimBLEConnInfo& info) override {
    g_ble_connected = info.isEncrypted() && info.isBonded();
    DBG("BLE auth encrypted=%d bonded=%d connected=%d", info.isEncrypted(),
        info.isBonded(), g_ble_connected);
  }
};

// ------------------------------------------------------------- key sending
// JIS layout: character -> (modifier, keycode). Returns false if unmapped.
bool char_to_hid(char c, uint8_t* modifier, uint8_t* keycode) {
  *modifier = 0;
  if (c >= 'a' && c <= 'z') {
    *keycode = 0x04 + (c - 'a');
    return true;
  }
  if (c >= 'A' && c <= 'Z') {
    *modifier = 0x02;  // Left Shift
    *keycode = 0x04 + (c - 'A');
    return true;
  }
  if (c >= '1' && c <= '9') {
    *keycode = 0x1E + (c - '1');
    return true;
  }
  // JIS layout mapping (host PC set to Japanese keyboard).
  switch (c) {
    case '0': *keycode = 0x27; return true;
    case ' ': *keycode = 0x2C; return true;
    case '\n': *keycode = 0x28; return true;
    case '\b': *keycode = 0x2A; return true;
    case '\t': *keycode = 0x2B; return true;
    case '-': *keycode = 0x2D; return true;
    case '=': *modifier = 0x02; *keycode = 0x2D; return true;
    case '^': *keycode = 0x2E; return true;
    case '~': *modifier = 0x02; *keycode = 0x2E; return true;
    case '\\': *keycode = 0x87; return true;  // Intl1
    case '|': *modifier = 0x02; *keycode = 0x87; return true;
    case '@': *keycode = 0x2F; return true;
    case '`': *modifier = 0x02; *keycode = 0x2F; return true;
    case '[': *keycode = 0x30; return true;
    case '{': *modifier = 0x02; *keycode = 0x30; return true;
    case ';': *keycode = 0x33; return true;
    case '+': *modifier = 0x02; *keycode = 0x33; return true;
    case ':': *keycode = 0x34; return true;
    case '*': *modifier = 0x02; *keycode = 0x34; return true;
    case ']': *keycode = 0x32; return true;
    case '}': *modifier = 0x02; *keycode = 0x32; return true;
    case ',': *keycode = 0x36; return true;
    case '<': *modifier = 0x02; *keycode = 0x36; return true;
    case '.': *keycode = 0x37; return true;
    case '>': *modifier = 0x02; *keycode = 0x37; return true;
    case '/': *keycode = 0x38; return true;
    case '?': *modifier = 0x02; *keycode = 0x38; return true;
    case '_': *modifier = 0x02; *keycode = 0x87; return true;
    case '!': *modifier = 0x02; *keycode = 0x1E; return true;
    case '"': *modifier = 0x02; *keycode = 0x1F; return true;
    case '#': *modifier = 0x02; *keycode = 0x20; return true;
    case '$': *modifier = 0x02; *keycode = 0x21; return true;
    case '%': *modifier = 0x02; *keycode = 0x22; return true;
    case '&': *modifier = 0x02; *keycode = 0x23; return true;
    case '\'': *modifier = 0x02; *keycode = 0x24; return true;
    case '(': *modifier = 0x02; *keycode = 0x25; return true;
    case ')': *modifier = 0x02; *keycode = 0x26; return true;
    default: return false;
  }
}

void send_report(uint8_t modifier, uint8_t keycode) {
  uint8_t press[8] = {modifier, 0, keycode, 0, 0, 0, 0, 0};
  uint8_t release[8] = {0};
  if (g_ble_connected && g_input_report != nullptr) {
    g_input_report->setValue(press, sizeof(press));
    g_input_report->notify();
    delay(20);
    g_input_report->setValue(release, sizeof(release));
    g_input_report->notify();
  }
}

void send_char(char c) {
  uint8_t modifier = 0;
  uint8_t keycode = 0;
  if (char_to_hid(c, &modifier, &keycode)) {
    DBG("send char='%c' (0x%02X) modifier=0x%02X keycode=0x%02X ble=%d",
        (c >= 0x20 && c < 0x7F) ? c : '?', c, modifier, keycode,
        g_ble_connected);
    send_report(modifier, keycode);
  } else {
    DBG("unmapped char 0x%02X", c);
  }
}

// ------------------------------------------------------------------- UI
enum class Layer { kAlpha, kSymbol };
Layer g_layer = Layer::kAlpha;
bool g_shift = false;

enum class Mode { kKeyboard, kPassword, kSettings };
Mode g_mode = Mode::kKeyboard;

Preferences g_prefs;
bool g_vibration_enabled = true;
bool g_repeat_enabled = true;
String g_pin;  // password-mode PIN entry (vault not implemented yet)

struct Key {
  const char* label;
  char output;       // 0 for special keys
  int16_t x, y, w, h;
};

constexpr int kMaxKeys = 40;
Key g_keys[kMaxKeys];
int g_key_count = 0;

void add_key(const char* label, char output, int16_t x, int16_t y, int16_t w,
             int16_t h) {
  if (g_key_count < kMaxKeys) {
    g_keys[g_key_count++] = {label, output, x, y, w, h};
  }
}

// Rows of plain character keys, centered. Returns the y below the row.
int add_char_row(const char* chars, int y, int key_w, int key_h) {
  const int n = strlen(chars);
  const int total_w = n * key_w;
  int x = (M5.Display.width() - total_w) / 2;
  static char labels[kMaxKeys][2];
  for (int i = 0; i < n; ++i) {
    char c = chars[i];
    if (g_layer == Layer::kAlpha && g_shift && c >= 'a' && c <= 'z') {
      c = c - 'a' + 'A';
    }
    labels[g_key_count][0] = c;
    labels[g_key_count][1] = '\0';
    add_key(labels[g_key_count], c, x, y, key_w, key_h);
    x += key_w;
  }
  return y + key_h;
}

void build_layout() {
  g_key_count = 0;
  const int w = M5.Display.width();
  if (g_mode == Mode::kPassword) {
    // PIN pad: 1-9, CLR 0 BS, ENT
    const char* rows[] = {"123", "456", "789"};
    int y = 150;
    for (const char* row : rows) {
      int x = 83;
      for (int i = 0; i < 3; ++i) {
        static char labels[9][2];
        const int idx = (y - 150) / 62 * 3 + i;
        labels[idx][0] = row[i];
        labels[idx][1] = '\0';
        add_key(labels[idx], 0, x, y, 100, 62);
        x += 100;
      }
      y += 62;
    }
    add_key("CLR", 0, 83, y, 100, 62);
    add_key("0", 0, 183, y, 100, 62);
    add_key("BS", 0, 283, y, 100, 62);
    y += 62;
    add_key("ENT", 0, 183, y, 100, 62);
    return;
  }
  if (g_mode == Mode::kSettings) {
    static char vib_label[24];
    static char rep_label[24];
    snprintf(vib_label, sizeof(vib_label), "Vibration: %s",
             g_vibration_enabled ? "ON" : "OFF");
    snprintf(rep_label, sizeof(rep_label), "Key repeat: %s",
             g_repeat_enabled ? "ON" : "OFF");
    add_key(vib_label, 0, 83, 150, 300, 62);
    add_key(rep_label, 0, 83, 222, 300, 62);
    add_key("Erase BLE bond", 0, 83, 294, 300, 62);
    return;
  }
  const int key_h = 62;
  int y = 92;
  if (g_layer == Layer::kAlpha) {
    y = add_char_row("qwertyuiop", y, 42, key_h);
    y = add_char_row("asdfghjkl", y, 42, key_h);
    // shift + zxcvbnm + backspace
    add_key("SH", 0, 28, y, 56, key_h);
    const int zx_y = y;
    int x = 84;
    static char labels[8][2];
    const char* zx = "zxcvbnm";
    for (int i = 0; i < 7; ++i) {
      char c = zx[i];
      if (g_shift) c = c - 'a' + 'A';
      labels[i][0] = c;
      labels[i][1] = '\0';
      add_key(labels[i], c, x, zx_y, 42, key_h);
      x += 42;
    }
    add_key("BS", '\b', x, zx_y, 56, key_h);
    y += key_h;
  } else {
    y = add_char_row("1234567890", y, 42, key_h);
    y = add_char_row("-=[]\\;'", y, 42, key_h);
    y = add_char_row("`,./", y, 42, key_h);
    add_key("BS", '\b', w - 84, y - key_h, 56, key_h);
  }
  // Bottom row: layer toggle, space, enter
  add_key(g_layer == Layer::kAlpha ? "123" : "abc", 0, 56, y, 72, key_h);
  add_key("space", ' ', 128, y, 210, key_h);
  add_key("ENT", '\n', 338, y, 72, key_h);
}

int g_pressed_key = -1;
uint32_t g_vibration_off_ms = 0;
char g_repeat_char = 0;        // character being held for key repeat
uint32_t g_repeat_next_ms = 0; // when the next repeat fires

void draw_key(int i, bool pressed) {
  const Key& k = g_keys[i];
  const bool active_shift = g_shift && strcmp(k.label, "SH") == 0;
  const uint32_t bg =
      pressed ? TFT_ORANGE : (active_shift ? TFT_DARKGREEN : TFT_DARKGREY);
  M5.Display.fillRoundRect(k.x + 2, k.y + 2, k.w - 4, k.h - 4, 8, bg);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(TFT_WHITE, bg);
  M5.Display.setTextSize(strlen(k.label) > 2 ? 2 : 3);
  M5.Display.drawString(k.label, k.x + k.w / 2, k.y + k.h / 2);
}

void vibrate() {
  if (!g_vibration_enabled) return;
  M5.Power.setVibration(160);
  g_vibration_off_ms = millis() + 40;
}

void draw() {
  build_layout();
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextDatum(middle_center);
  // Mode tabs
  const char* tabs[] = {"KB", "PW", "SET"};
  for (int i = 0; i < 3; ++i) {
    const int x = 83 + i * 100;
    const bool active = static_cast<int>(g_mode) == i;
    M5.Display.fillRoundRect(x + 2, 24, 96, 44, 8,
                             active ? TFT_DARKGREEN : TFT_DARKGREY);
    M5.Display.setTextColor(TFT_WHITE,
                            active ? TFT_DARKGREEN : TFT_DARKGREY);
    M5.Display.setTextSize(2);
    M5.Display.drawString(tabs[i], x + 50, 46);
  }
  // BLE status dot
  M5.Display.fillCircle(M5.Display.width() / 2, 84, 6,
                        g_ble_connected ? TFT_GREEN : TFT_DARKGREY);
  if (g_mode == Mode::kPassword) {
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setTextSize(2);
    String dots;
    for (size_t i = 0; i < g_pin.length(); ++i) dots += "*";
    M5.Display.drawString(g_pin.isEmpty() ? "Enter PIN" : dots.c_str(),
                          M5.Display.width() / 2, 118);
  }
  for (int i = 0; i < g_key_count; ++i) {
    draw_key(i, i == g_pressed_key);
  }
}

void handle_tap(int16_t x, int16_t y) {
  // Mode tabs
  if (y >= 24 && y < 68 && x >= 83 && x < 383) {
    const Mode next = static_cast<Mode>((x - 83) / 100);
    if (next != g_mode) {
      g_mode = next;
      g_pin = "";
      g_repeat_char = 0;
      DBG("mode=%d", static_cast<int>(g_mode));
      vibrate();
      draw();
    }
    return;
  }
  for (int i = 0; i < g_key_count; ++i) {
    const Key& k = g_keys[i];
    if (x >= k.x && x < k.x + k.w && y >= k.y && y < k.y + k.h) {
      g_pressed_key = i;
      draw_key(i, true);
      vibrate();
      DBG("tap key='%s' at (%d,%d)", k.label, x, y);
      if (g_mode == Mode::kPassword) {
        if (strlen(k.label) == 1 && k.label[0] >= '0' && k.label[0] <= '9') {
          if (g_pin.length() < 12) g_pin += k.label[0];
        } else if (strcmp(k.label, "CLR") == 0) {
          g_pin = "";
        } else if (strcmp(k.label, "BS") == 0) {
          if (!g_pin.isEmpty()) g_pin.remove(g_pin.length() - 1);
        } else if (strcmp(k.label, "ENT") == 0) {
          // Vault unlock is not implemented yet; never log the PIN itself.
          DBG("PIN entered (length=%u), vault not implemented",
              g_pin.length());
          g_pin = "";
        }
        draw();
      } else if (g_mode == Mode::kSettings) {
        if (strncmp(k.label, "Vibration", 9) == 0) {
          g_vibration_enabled = !g_vibration_enabled;
          g_prefs.putBool("vibration", g_vibration_enabled);
          DBG("vibration=%d", g_vibration_enabled);
        } else if (strncmp(k.label, "Key repeat", 10) == 0) {
          g_repeat_enabled = !g_repeat_enabled;
          g_prefs.putBool("repeat", g_repeat_enabled);
          DBG("repeat=%d", g_repeat_enabled);
        } else if (strcmp(k.label, "Erase BLE bond") == 0) {
          NimBLEDevice::deleteAllBonds();
          DBG("BLE bonds erased");
        }
        draw();
      } else if (strcmp(k.label, "SH") == 0) {
        g_shift = !g_shift;
        DBG("shift=%d", g_shift);
        draw();
      } else if (strcmp(k.label, "123") == 0 ||
                 strcmp(k.label, "abc") == 0) {
        g_layer =
            g_layer == Layer::kAlpha ? Layer::kSymbol : Layer::kAlpha;
        g_shift = false;
        DBG("layer=%d", static_cast<int>(g_layer));
        draw();
      } else if (k.output != 0) {
        send_char(k.output);
        g_repeat_char = k.output;
        g_repeat_next_ms = millis() + 400;  // initial delay before repeat
        if (g_shift && g_layer == Layer::kAlpha) {
          g_shift = false;  // one-shot shift
          draw();
        }
      }
      return;
    }
  }
}

}  // namespace

void setup() {
  // Wait for the M5IOE1 expander before M5.begin() (cold-start display
  // workaround; see BleHidTest).
  Wire.begin(47, 48);
  const uint32_t deadline = millis() + 2000;
  while (millis() < deadline) {
    Wire.beginTransmission(0x4F);
    if (Wire.endTransmission() == 0) break;
    delay(10);
  }
  Wire.end();

  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  g_prefs.begin("vsw-kb", false);
  g_vibration_enabled = g_prefs.getBool("vibration", true);
  g_repeat_enabled = g_prefs.getBool("repeat", true);

  NimBLEDevice::init("VaultStopWatch");
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());
  NimBLEService* hid = server->createService(NimBLEUUID((uint16_t)0x1812));

  auto* hid_info = hid->createCharacteristic(NimBLEUUID((uint16_t)0x2A4A),
                                             NIMBLE_PROPERTY::READ);
  const uint8_t hid_info_value[] = {0x11, 0x01, 0x00, 0x02};
  hid_info->setValue(hid_info_value, sizeof(hid_info_value));

  auto* report_map = hid->createCharacteristic(NimBLEUUID((uint16_t)0x2A4B),
                                               NIMBLE_PROPERTY::READ);
  report_map->setValue(kReportMap, sizeof(kReportMap));

  auto* protocol_mode = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4E),
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE_NR);
  const uint8_t protocol = 1;
  protocol_mode->setValue(&protocol, 1);

  g_input_report = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4D),
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  const uint8_t input_ref[] = {0x01, 0x01};
  g_input_report->createDescriptor(NimBLEUUID((uint16_t)0x2908))
      ->setValue(input_ref, sizeof(input_ref));
  const uint8_t empty_report[8] = {0};
  g_input_report->setValue(empty_report, sizeof(empty_report));

  auto* output_report = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4D),
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
          NIMBLE_PROPERTY::WRITE_NR);
  const uint8_t output_ref[] = {0x01, 0x02};
  output_report->createDescriptor(NimBLEUUID((uint16_t)0x2908))
      ->setValue(output_ref, sizeof(output_ref));

  hid->createCharacteristic(NimBLEUUID((uint16_t)0x2A4C),
                            NIMBLE_PROPERTY::WRITE_NR);
  hid->start();

  NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
  advertising->setName("VaultStopWatch");
  advertising->addServiceUUID(NimBLEUUID((uint16_t)0x1812));
  advertising->setAppearance(0x03C1);
  advertising->start();

  draw();
  DBG("ready: advertising as VaultStopWatch");
}

void loop() {
  M5.update();
  static bool was_connected = false;
  if (g_ble_connected != was_connected) {
    was_connected = g_ble_connected;
    draw();
  }
  if (g_vibration_off_ms != 0 && millis() >= g_vibration_off_ms) {
    M5.Power.setVibration(0);
    g_vibration_off_ms = 0;
  }
  auto touch = M5.Touch.getDetail();
  if (touch.wasPressed()) {
    handle_tap(touch.x, touch.y);
  }
  if (touch.isPressed() && g_repeat_enabled && g_repeat_char != 0 &&
      millis() >= g_repeat_next_ms) {
    send_char(g_repeat_char);
    g_repeat_next_ms = millis() + 80;  // repeat interval
  }
  if (touch.wasReleased() && g_pressed_key >= 0) {
    const int released = g_pressed_key;
    g_pressed_key = -1;
    g_repeat_char = 0;
    if (released < g_key_count) {
      draw_key(released, false);
    }
  }
  if (M5.BtnA.wasPressed()) {
    DBG("BtnA (backspace)");
    vibrate();
    send_char('\b');
  }
  if (M5.BtnB.wasPressed()) {
    DBG("BtnB (enter)");
    vibrate();
    send_char('\n');
  }
  delay(10);
}
