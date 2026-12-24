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
#include <esp_partition.h>
#include <nvs_flash.h>
#include <nvs.h>
#include <vector>
#include <Wire.h>
#include <algorithm>
#include <cmath>
#include <esp_random.h>
#include <mbedtls/gcm.h>
#include <mbedtls/pkcs5.h>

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


// ------------------------------------------------------------------ Vault
// Prototype vault (no phone yet): PIN (4-12 digits) -> PBKDF2 -> KEK wraps a
// random master key (MK); entries are AES-GCM encrypted with MK.
// Stored in NVS namespace "vsw-vault". Dummy entries only for now:
// a short PIN alone does not resist offline brute force after flash
// extraction, so do not store real passwords yet.
constexpr int kPbkdf2Iterations = 10000;  // ~0.6s on device; see notes
bool g_vault_unlocked = false;
uint8_t g_master_key[32] = {0};
struct VaultEntry { String name; String password; bool send_enter = true; };
VaultEntry g_entries[8];
int g_entry_count = 0;
uint32_t g_lockout_until_ms = 0;

bool aes_gcm_encrypt(const uint8_t key[32], const uint8_t* plain, size_t len,
                     uint8_t* out /* nonce12 + ct + tag16 */) {
  esp_fill_random(out, 12);
  mbedtls_gcm_context ctx;
  mbedtls_gcm_init(&ctx);
  bool ok = mbedtls_gcm_setkey(&ctx, MBEDTLS_CIPHER_ID_AES, key, 256) == 0 &&
            mbedtls_gcm_crypt_and_tag(&ctx, MBEDTLS_GCM_ENCRYPT, len, out, 12,
                                      nullptr, 0, plain, out + 12, 16,
                                      out + 12 + len) == 0;
  mbedtls_gcm_free(&ctx);
  return ok;
}

bool aes_gcm_decrypt(const uint8_t key[32], const uint8_t* in, size_t in_len,
                     uint8_t* plain) {
  if (in_len < 28) return false;
  const size_t len = in_len - 28;
  mbedtls_gcm_context ctx;
  mbedtls_gcm_init(&ctx);
  bool ok = mbedtls_gcm_setkey(&ctx, MBEDTLS_CIPHER_ID_AES, key, 256) == 0 &&
            mbedtls_gcm_auth_decrypt(&ctx, len, in, 12, nullptr, 0,
                                     in + 12 + len, 16, in + 12, plain) == 0;
  mbedtls_gcm_free(&ctx);
  return ok;
}

void derive_kek(const String& pin, const uint8_t salt[16], uint8_t kek[32],
                int iterations = kPbkdf2Iterations) {
  // PBKDF2 blocks the loop, so stop any key-press vibration first;
  // otherwise it would keep running until derivation finishes.
  M5.Power.setVibration(0);
  const uint32_t start = millis();
  mbedtls_pkcs5_pbkdf2_hmac_ext(MBEDTLS_MD_SHA256,
                                reinterpret_cast<const uint8_t*>(pin.c_str()),
                                pin.length(), salt, 16, iterations,
                                32, kek);
  DBG("PBKDF2 %d iterations took %lu ms", iterations,
      millis() - start);
}

bool vault_exists() {
  Preferences prefs;
  prefs.begin("vsw-vault", true);
  const bool exists = prefs.isKey("wrapped_mk");
  prefs.end();
  return exists;
}

bool vault_create(const String& pin) {
  uint8_t salt[16];
  esp_fill_random(salt, sizeof(salt));
  esp_fill_random(g_master_key, sizeof(g_master_key));
  uint8_t kek[32];
  derive_kek(pin, salt, kek);
  uint8_t wrapped[12 + 32 + 16];
  if (!aes_gcm_encrypt(kek, g_master_key, 32, wrapped)) return false;
  // Dummy entries, one "name<TAB>password" per line.
  const char* dummy =
      "Example Mail\tdummy-mail-pass\n"
      "Example Bank\tdummy-bank-pass\n"
      "Example Shop\tdummy-shop-pass\n";
  const size_t dummy_len = strlen(dummy);
  uint8_t entries_blob[12 + 1024 + 16];
  if (!aes_gcm_encrypt(g_master_key,
                       reinterpret_cast<const uint8_t*>(dummy), dummy_len,
                       entries_blob)) {
    return false;
  }
  Preferences prefs;
  prefs.begin("vsw-vault", false);
  prefs.putBytes("salt", salt, sizeof(salt));
  prefs.putBytes("wrapped_mk", wrapped, sizeof(wrapped));
  prefs.putBytes("entries", entries_blob, 12 + dummy_len + 16);
  prefs.putInt("fails", 0);
  prefs.putInt("iter", kPbkdf2Iterations);
  prefs.end();
  DBG("vault created with dummy entries");
  return true;
}

bool vault_unlock(const String& pin) {
  Preferences prefs;
  prefs.begin("vsw-vault", false);
  uint8_t salt[16];
  uint8_t wrapped[12 + 32 + 16];
  uint8_t entries_blob[12 + 1024 + 16];
  const size_t entries_len =
      prefs.getBytes("entries", entries_blob, sizeof(entries_blob));
  prefs.getBytes("salt", salt, sizeof(salt));
  prefs.getBytes("wrapped_mk", wrapped, sizeof(wrapped));
  const int iterations = prefs.getInt("iter", 50000);
  uint8_t kek[32];
  derive_kek(pin, salt, kek, iterations);
  uint8_t mk[32];
  if (!aes_gcm_decrypt(kek, wrapped, sizeof(wrapped), mk)) {
    const int fails = prefs.getInt("fails", 0) + 1;
    prefs.putInt("fails", fails);
    prefs.end();
    DBG("vault unlock failed (fails=%d)", fails);
    if (fails >= 5) {
      g_lockout_until_ms = millis() + 30000;
      DBG("lockout 30s after %d failures", fails);
    }
    return false;
  }
  if (prefs.getInt("fails", 0) != 0) prefs.putInt("fails", 0);
  prefs.end();
  memcpy(g_master_key, mk, 32);
  uint8_t plain[1024] = {0};
  if (!aes_gcm_decrypt(g_master_key, entries_blob, entries_len, plain)) {
    DBG("entries decrypt failed");
    return false;
  }
  g_entry_count = 0;
  String text = reinterpret_cast<const char*>(plain);
  int start = 0;
  while (start < static_cast<int>(text.length()) && g_entry_count < 8) {
    const int nl = text.indexOf('\n', start);
    const String line = text.substring(start, nl < 0 ? text.length() : nl);
    const int tab = line.indexOf('\t');
    if (tab > 0) {
      const String rest = line.substring(tab + 1);
      const int tab2 = rest.indexOf('\t');
      g_entries[g_entry_count].name = line.substring(0, tab);
      if (tab2 >= 0) {
        g_entries[g_entry_count].password = rest.substring(0, tab2);
        g_entries[g_entry_count].send_enter = rest.substring(tab2 + 1) != "0";
      } else {
        g_entries[g_entry_count].password = rest;
        g_entries[g_entry_count].send_enter = true;
      }
      ++g_entry_count;
    }
    if (nl < 0) break;
    start = nl + 1;
  }
  g_vault_unlocked = true;
  DBG("vault unlocked, %d entries", g_entry_count);
  return true;
}

void vault_lock() {
  memset(g_master_key, 0, sizeof(g_master_key));
  for (int i = 0; i < g_entry_count; ++i) {
    g_entries[i].name = "";
    g_entries[i].password = "";
  }
  g_entry_count = 0;
  g_vault_unlocked = false;
  DBG("vault locked");
}

// Defined later in the file; needed here for settings restore.
extern Preferences g_prefs;
extern bool g_vibration_enabled;
extern bool g_repeat_enabled;
extern float g_cal[6];

struct NvsBlobBackup {
  char key[16];
  std::vector<uint8_t> value;
};

// Back up all blob entries of an NVS namespace (used for the NimBLE
// bond store, which has no export API but keeps plain blobs in the
// "nimble_bond" namespace).
std::vector<NvsBlobBackup> backup_nvs_namespace(const char* ns) {
  std::vector<NvsBlobBackup> out;
  nvs_handle_t handle;
  if (nvs_open(ns, NVS_READONLY, &handle) != ESP_OK) return out;
  nvs_iterator_t it = nullptr;
  esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, ns, NVS_TYPE_BLOB, &it);
  while (err == ESP_OK && it != nullptr) {
    nvs_entry_info_t info;
    nvs_entry_info(it, &info);
    size_t len = 0;
    if (nvs_get_blob(handle, info.key, nullptr, &len) == ESP_OK && len > 0) {
      NvsBlobBackup entry;
      strncpy(entry.key, info.key, sizeof(entry.key) - 1);
      entry.key[sizeof(entry.key) - 1] = '\0';
      entry.value.resize(len);
      if (nvs_get_blob(handle, info.key, entry.value.data(), &len) ==
          ESP_OK) {
        out.push_back(std::move(entry));
      }
    }
    err = nvs_entry_next(&it);
  }
  nvs_close(handle);
  return out;
}

void restore_nvs_namespace(const char* ns,
                           const std::vector<NvsBlobBackup>& backup) {
  nvs_handle_t handle;
  if (nvs_open(ns, NVS_READWRITE, &handle) != ESP_OK) return;
  for (const auto& entry : backup) {
    nvs_set_blob(handle, entry.key, entry.value.data(), entry.value.size());
  }
  nvs_commit(handle);
  nvs_close(handle);
}

void vault_erase() {
  vault_lock();
  // Preferences::clear() only marks entries erased in the NVS log;
  // the old ciphertext stays in flash pages until garbage collection.
  // Erase the whole NVS partition, then restore settings and BLE
  // bonds from RAM backups.
  const auto bonds = backup_nvs_namespace("nimble_bond");
  DBG("backed up %u bond records", static_cast<unsigned>(bonds.size()));
  const esp_partition_t* nvs = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, nullptr);
  if (nvs == nullptr ||
      esp_partition_erase_range(nvs, 0, nvs->size) != ESP_OK) {
    Preferences prefs;
    prefs.begin("vsw-vault", false);
    prefs.clear();
    prefs.end();
    DBG("vault erased (fallback: namespace clear only)");
    return;
  }
  nvs_flash_init();
  restore_nvs_namespace("nimble_bond", bonds);
  g_prefs.end();
  g_prefs.begin("vsw-kb", false);
  g_prefs.putBool("vibration", g_vibration_enabled);
  g_prefs.putBool("repeat", g_repeat_enabled);
  for (int i = 0; i < 6; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "cal%d", i);
    g_prefs.putFloat(key, g_cal[i]);
  }
  DBG("vault erased (NVS partition erased, settings and bonds restored)");
}

bool vault_save_entries() {
  if (!g_vault_unlocked) return false;
  String text;
  for (int i = 0; i < g_entry_count; ++i) {
    text += g_entries[i].name;
    text += "\t";
    text += g_entries[i].password;
    text += "\t";
    text += g_entries[i].send_enter ? "1" : "0";
    text += "\n";
  }
  if (text.length() > 1024) {
    DBG("entries too large (%u bytes)", text.length());
    return false;
  }
  uint8_t blob[12 + 1024 + 16];
  if (!aes_gcm_encrypt(g_master_key,
                       reinterpret_cast<const uint8_t*>(text.c_str()),
                       text.length(), blob)) {
    return false;
  }
  Preferences prefs;
  prefs.begin("vsw-vault", false);
  prefs.putBytes("entries", blob, 12 + text.length() + 16);
  prefs.end();
  DBG("entries saved (%d)", g_entry_count);
  return true;
}

// Re-wrap the master key with a new PIN. Requires the vault to be
// unlocked (master key in RAM).
bool vault_change_pin(const String& new_pin) {
  if (!g_vault_unlocked) return false;
  uint8_t salt[16];
  esp_fill_random(salt, sizeof(salt));
  uint8_t kek[32];
  derive_kek(new_pin, salt, kek);
  uint8_t wrapped[12 + 32 + 16];
  if (!aes_gcm_encrypt(kek, g_master_key, 32, wrapped)) return false;
  Preferences prefs;
  prefs.begin("vsw-vault", false);
  prefs.putBytes("salt", salt, sizeof(salt));
  prefs.putBytes("wrapped_mk", wrapped, sizeof(wrapped));
  prefs.putInt("iter", kPbkdf2Iterations);
  prefs.end();
  DBG("PIN changed");
  return true;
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
String g_pin;  // PIN entry buffer
uint32_t g_pin_last_digit_ms = 0;  // for briefly showing the last digit
enum class PinChange { kNone, kCurrent, kNew };
PinChange g_pin_change = PinChange::kNone;
enum class EntryEdit { kNone, kName, kPassword };
EntryEdit g_entry_edit = EntryEdit::kNone;
String g_edit_name;
String g_edit_password;
bool g_delete_mode = false;
bool g_enter_toggle_mode = false;
bool g_edit_send_enter = true;
bool g_erase_vault_armed = false;

// Touch calibration: display = [a b; d e] * raw + [c; f]
float g_cal[6] = {1, 0, 0, 0, 1, 0};
bool g_calibrating = false;
int g_cal_step = 0;
int16_t g_cal_raw[4][2] = {};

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
  if (g_mode == Mode::kPassword && g_vault_unlocked &&
      g_entry_edit == EntryEdit::kNone) {
    int y = 110;
    for (int i = 0; i < g_entry_count; ++i) {
      add_key(g_entries[i].name.c_str(), 0, 83, y, 300, 52);
      y += 58;
    }
    add_key("+ Add", 0, 83, y, 72, 52);
    add_key(g_delete_mode ? "Del:ON" : "Del", 0, 159, y, 72, 52);
    add_key(g_enter_toggle_mode ? "Ent:ON" : "Ent", 0, 235, y, 72, 52);
    add_key("Lock", 0, 311, y, 72, 52);
    return;
  }
  if (g_mode == Mode::kPassword && g_entry_edit == EntryEdit::kNone) {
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
  if (g_mode == Mode::kSettings && g_pin_change != PinChange::kNone) {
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
    add_key(vib_label, 0, 83, 118, 300, 48);
    add_key(rep_label, 0, 83, 172, 300, 48);
    add_key("Change PIN", 0, 83, 226, 300, 48);
    add_key("Touch calibration", 0, 83, 280, 300, 48);
    add_key("Erase BLE bond", 0, 83, 334, 300, 48);
    add_key(g_erase_vault_armed ? "Erase vault? Tap again" : "Erase vault",
            0, 83, 388, 300, 48);
    return;
  }
  const int key_h = 62;
  int y = g_entry_edit != EntryEdit::kNone ? 140 : 92;
  if (g_entry_edit == EntryEdit::kPassword) {
    static char enter_label[24];
    snprintf(enter_label, sizeof(enter_label), "Send Enter: %s",
             g_edit_send_enter ? "ON" : "OFF");
    add_key(enter_label, 0, 133, 92, 200, 40);
  }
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
int16_t g_touch_marker_x = -1;
int16_t g_touch_marker_y = -1;
uint32_t g_touch_marker_until_ms = 0;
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

// Solve least-squares affine transform from 4 raw->target points.
bool solve_calibration(const int16_t targets[4][2]) {
  // Normal equations for [a b c] and [d e f] share the same matrix.
  double m[3][3] = {};
  double vx[3] = {};
  double vy[3] = {};
  for (int i = 0; i < 4; ++i) {
    const double r[3] = {static_cast<double>(g_cal_raw[i][0]),
                         static_cast<double>(g_cal_raw[i][1]), 1.0};
    for (int a = 0; a < 3; ++a) {
      for (int b = 0; b < 3; ++b) m[a][b] += r[a] * r[b];
      vx[a] += r[a] * targets[i][0];
      vy[a] += r[a] * targets[i][1];
    }
  }
  // Gaussian elimination with partial pivoting (augmented with vx, vy).
  double aug[3][5];
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) aug[i][j] = m[i][j];
    aug[i][3] = vx[i];
    aug[i][4] = vy[i];
  }
  for (int col = 0; col < 3; ++col) {
    int pivot = col;
    for (int row = col + 1; row < 3; ++row) {
      if (fabs(aug[row][col]) > fabs(aug[pivot][col])) pivot = row;
    }
    if (fabs(aug[pivot][col]) < 1e-9) return false;
    if (pivot != col) {
      for (int j = 0; j < 5; ++j) std::swap(aug[col][j], aug[pivot][j]);
    }
    for (int row = col + 1; row < 3; ++row) {
      const double factor = aug[row][col] / aug[col][col];
      for (int j = col; j < 5; ++j) aug[row][j] -= factor * aug[col][j];
    }
  }
  double sol[3][2];
  for (int i = 2; i >= 0; --i) {
    for (int k = 0; k < 2; ++k) {
      double sum = aug[i][3 + k];
      for (int j = i + 1; j < 3; ++j) sum -= aug[i][j] * sol[j][k];
      sol[i][k] = sum / aug[i][i];
    }
  }
  g_cal[0] = sol[0][0];
  g_cal[1] = sol[1][0];
  g_cal[2] = sol[2][0];
  g_cal[3] = sol[0][1];
  g_cal[4] = sol[1][1];
  g_cal[5] = sol[2][1];
  return true;
}

void cal_targets(int16_t targets[4][2]) {
  const int cx = M5.Display.width() / 2;
  const int cy = M5.Display.height() / 2;
  targets[0][0] = cx;      targets[0][1] = 70;        // top
  targets[1][0] = cx;      targets[1][1] = 2 * cy - 70;  // bottom
  targets[2][0] = 70;      targets[2][1] = cy;        // left
  targets[3][0] = 2 * cx - 70; targets[3][1] = cy;    // right
}

void draw_calibration() {
  int16_t targets[4][2];
  cal_targets(targets);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.drawString("Tap the target", M5.Display.width() / 2,
                        M5.Display.height() / 2 - 30);
  char buf[16];
  snprintf(buf, sizeof(buf), "%d / 4", g_cal_step + 1);
  M5.Display.drawString(buf, M5.Display.width() / 2,
                        M5.Display.height() / 2 + 10);
  const int x = targets[g_cal_step][0];
  const int y = targets[g_cal_step][1];
  M5.Display.drawCircle(x, y, 18, TFT_RED);
  M5.Display.drawLine(x - 28, y, x + 28, y, TFT_RED);
  M5.Display.drawLine(x, y - 28, x, y + 28, TFT_RED);
  M5.Display.fillCircle(x, y, 3, TFT_RED);
}

void draw() {
  if (g_calibrating) {
    draw_calibration();
    return;
  }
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
  if (g_mode == Mode::kPassword || g_pin_change != PinChange::kNone) {
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setTextSize(2);
    String text;
    if (millis() < g_lockout_until_ms) {
      char buf[32];
      snprintf(buf, sizeof(buf), "Locked out %lus",
               (g_lockout_until_ms - millis() + 999) / 1000);
      text = buf;
      M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    } else if (g_entry_edit == EntryEdit::kName) {
      text = "Name: " + g_edit_name;
    } else if (g_entry_edit == EntryEdit::kPassword) {
      text = "Password: ";
      for (size_t i = 0; i < g_edit_password.length(); ++i) text += "*";
    } else if (g_vault_unlocked && g_pin_change == PinChange::kNone) {
      text = g_delete_mode ? "Tap entry to delete"
             : g_enter_toggle_mode ? "Tap entry to toggle Enter"
                                   : "Tap entry to send";
      if (g_delete_mode) M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    } else if (g_pin.isEmpty()) {
      if (g_pin_change == PinChange::kCurrent) {
        text = "Current PIN";
      } else if (g_pin_change == PinChange::kNew) {
        text = "New PIN";
      } else {
        text = vault_exists() ? "Enter PIN" : "Set PIN (4-12)";
      }
    } else {
      // Dots, with the last digit shown briefly after entry.
      for (size_t i = 0; i + 1 < g_pin.length(); ++i) text += "*";
      if (millis() - g_pin_last_digit_ms < 800) {
        text += g_pin[g_pin.length() - 1];
      } else {
        text += "*";
      }
    }
    M5.Display.drawString(text.c_str(), M5.Display.width() / 2, 118);
  }
  for (int i = 0; i < g_key_count; ++i) {
    draw_key(i, i == g_pressed_key);
  }
  // Touch position marker (for checking touch/display alignment)
  if (g_touch_marker_x >= 0 && millis() < g_touch_marker_until_ms) {
    M5.Display.drawCircle(g_touch_marker_x, g_touch_marker_y, 14, TFT_RED);
    M5.Display.drawLine(g_touch_marker_x - 20, g_touch_marker_y,
                        g_touch_marker_x + 20, g_touch_marker_y, TFT_RED);
    M5.Display.drawLine(g_touch_marker_x, g_touch_marker_y - 20,
                        g_touch_marker_x, g_touch_marker_y + 20, TFT_RED);
    char buf[24];
    snprintf(buf, sizeof(buf), "%d,%d", g_touch_marker_x, g_touch_marker_y);
    M5.Display.setTextColor(TFT_RED, TFT_BLACK);
    M5.Display.setTextSize(2);
    M5.Display.drawString(buf, M5.Display.width() / 2, 100);
  }
}

void handle_tap(int16_t x, int16_t y) {
  // Mode tabs
  if (y >= 24 && y < 68 && x >= 83 && x < 383) {
    const Mode next = static_cast<Mode>((x - 83) / 100);
    if (next != g_mode) {
      g_mode = next;
      g_pin = "";
      if (g_vault_unlocked) vault_lock();
      g_pin_change = PinChange::kNone;
      g_entry_edit = EntryEdit::kNone;
      g_delete_mode = false;
      g_enter_toggle_mode = false;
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
      if (g_mode == Mode::kPassword && g_entry_edit != EntryEdit::kNone) {
        String& buf =
            g_entry_edit == EntryEdit::kName ? g_edit_name : g_edit_password;
        if (strncmp(k.label, "Send Enter", 10) == 0) {
          g_edit_send_enter = !g_edit_send_enter;
          DBG("send_enter=%d", g_edit_send_enter);
        } else if (strcmp(k.label, "SH") == 0) {
          g_shift = !g_shift;
        } else if (strcmp(k.label, "123") == 0 ||
                   strcmp(k.label, "abc") == 0) {
          g_layer = g_layer == Layer::kAlpha ? Layer::kSymbol : Layer::kAlpha;
        } else if (k.output == '\b') {
          if (!buf.isEmpty()) buf.remove(buf.length() - 1);
        } else if (k.output == '\n') {
          if (g_entry_edit == EntryEdit::kName) {
            if (!g_edit_name.isEmpty()) {
              g_entry_edit = EntryEdit::kPassword;
              DBG("entry name set, entering password");
            }
          } else {
            if (!g_edit_password.isEmpty() && g_entry_count < 8) {
              g_entries[g_entry_count].name = g_edit_name;
              g_entries[g_entry_count].password = g_edit_password;
              g_entries[g_entry_count].send_enter = g_edit_send_enter;
              ++g_entry_count;
              if (!vault_save_entries()) --g_entry_count;
              DBG("entry added");
            }
            g_entry_edit = EntryEdit::kNone;
            g_edit_name = "";
            g_edit_password = "";
          }
        } else if (k.output != 0) {
          if (buf.length() < 64) buf += k.output;
          if (g_shift && g_layer == Layer::kAlpha) g_shift = false;
        }
        draw();
      } else if (g_mode == Mode::kPassword) {
        if (g_vault_unlocked) {
          if (strcmp(k.label, "Lock") == 0) {
            g_delete_mode = false;
      g_enter_toggle_mode = false;
            vault_lock();
          } else if (strcmp(k.label, "+ Add") == 0) {
            if (g_entry_count < 8) {
              g_delete_mode = false;
      g_enter_toggle_mode = false;
              g_entry_edit = EntryEdit::kName;
              g_edit_name = "";
              g_edit_password = "";
              g_edit_send_enter = true;
              DBG("adding entry");
            } else {
              DBG("entry limit reached");
            }
          } else if (strncmp(k.label, "Del", 3) == 0) {
            g_delete_mode = !g_delete_mode;
            g_enter_toggle_mode = false;
            DBG("delete mode=%d", g_delete_mode);
          } else if (strncmp(k.label, "Ent", 3) == 0) {
            g_enter_toggle_mode = !g_enter_toggle_mode;
            g_delete_mode = false;
      g_enter_toggle_mode = false;
            DBG("enter toggle mode=%d", g_enter_toggle_mode);
          } else if (g_enter_toggle_mode) {
            for (int e = 0; e < g_entry_count; ++e) {
              if (g_entries[e].name == k.label) {
                g_entries[e].send_enter = !g_entries[e].send_enter;
                DBG("entry '%s' send_enter=%d", k.label,
                    g_entries[e].send_enter);
                vault_save_entries();
                break;
              }
            }
            g_enter_toggle_mode = false;
          } else if (g_delete_mode) {
            for (int e = 0; e < g_entry_count; ++e) {
              if (g_entries[e].name == k.label) {
                DBG("deleting entry '%s'", k.label);
                for (int j = e; j + 1 < g_entry_count; ++j) {
                  g_entries[j] = g_entries[j + 1];
                }
                --g_entry_count;
                vault_save_entries();
                break;
              }
            }
            g_delete_mode = false;
      g_enter_toggle_mode = false;
          } else {
            for (int e = 0; e < g_entry_count; ++e) {
              if (g_entries[e].name == k.label) {
                DBG("sending entry '%s'", k.label);
                for (size_t c = 0; c < g_entries[e].password.length(); ++c) {
                  send_char(g_entries[e].password[c]);
                  delay(30);
                }
                if (g_entries[e].send_enter) send_char('\n');
              }
            }
          }
        } else if (strlen(k.label) == 1 && k.label[0] >= '0' &&
                   k.label[0] <= '9') {
          if (g_pin.length() < 12) {
            g_pin += k.label[0];
            g_pin_last_digit_ms = millis();
          }
        } else if (strcmp(k.label, "CLR") == 0) {
          g_pin = "";
        } else if (strcmp(k.label, "BS") == 0) {
          if (!g_pin.isEmpty()) g_pin.remove(g_pin.length() - 1);
        } else if (strcmp(k.label, "ENT") == 0) {
          if (millis() < g_lockout_until_ms) {
            DBG("locked out, %lu ms left", g_lockout_until_ms - millis());
          } else if (!vault_exists() && g_pin.length() < 4) {
            // Setting a new PIN requires 4+ digits; unlock attempts
            // accept any length so the length itself is not leaked.
            DBG("PIN must be at least 4 digits (got %u)", g_pin.length());
          } else if (!vault_exists()) {
            if (vault_create(g_pin)) {
              vault_unlock(g_pin);
            }
          } else {
            vault_unlock(g_pin);
          }
          g_pin = "";
        }
        draw();
      } else if (g_mode == Mode::kSettings &&
                 g_pin_change != PinChange::kNone) {
        if (strlen(k.label) == 1 && k.label[0] >= '0' && k.label[0] <= '9') {
          if (g_pin.length() < 12) {
            g_pin += k.label[0];
            g_pin_last_digit_ms = millis();
          }
        } else if (strcmp(k.label, "CLR") == 0) {
          g_pin = "";
        } else if (strcmp(k.label, "BS") == 0) {
          if (!g_pin.isEmpty()) g_pin.remove(g_pin.length() - 1);
        } else if (strcmp(k.label, "ENT") == 0) {
          if (g_pin.length() < 4) {
            DBG("PIN must be at least 4 digits (got %u)", g_pin.length());
          } else if (g_pin_change == PinChange::kCurrent) {
            if (vault_unlock(g_pin)) {
              g_pin_change = PinChange::kNew;
              DBG("current PIN verified, enter new PIN");
            } else {
              g_pin_change = PinChange::kNone;
      g_entry_edit = EntryEdit::kNone;
      g_delete_mode = false;
      g_enter_toggle_mode = false;
            }
          } else {
            if (vault_change_pin(g_pin)) {
              DBG("PIN change complete");
            }
            vault_lock();
            g_pin_change = PinChange::kNone;
      g_entry_edit = EntryEdit::kNone;
      g_delete_mode = false;
      g_enter_toggle_mode = false;
          }
          g_pin = "";
        }
        draw();
      } else if (g_mode == Mode::kSettings) {
        if (strcmp(k.label, "Change PIN") == 0) {
          if (vault_exists()) {
            g_pin_change = PinChange::kCurrent;
            g_pin = "";
            DBG("PIN change started");
          } else {
            DBG("no vault yet, set PIN in PW mode first");
          }
        } else if (strncmp(k.label, "Vibration", 9) == 0) {
          g_vibration_enabled = !g_vibration_enabled;
          g_prefs.putBool("vibration", g_vibration_enabled);
          DBG("vibration=%d", g_vibration_enabled);
        } else if (strncmp(k.label, "Key repeat", 10) == 0) {
          g_repeat_enabled = !g_repeat_enabled;
          g_prefs.putBool("repeat", g_repeat_enabled);
          DBG("repeat=%d", g_repeat_enabled);
        } else if (strcmp(k.label, "Touch calibration") == 0) {
          g_calibrating = true;
          g_cal_step = 0;
          DBG("touch calibration started");
        } else if (strcmp(k.label, "Erase BLE bond") == 0) {
          NimBLEDevice::deleteAllBonds();
          DBG("BLE bonds erased");
        } else if (strncmp(k.label, "Erase vault", 11) == 0) {
          if (g_erase_vault_armed) {
            g_erase_vault_armed = false;
            vault_erase();
          } else {
            g_erase_vault_armed = true;
            DBG("erase vault armed; tap again to confirm");
          }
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
  for (int i = 0; i < 6; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "cal%d", i);
    g_cal[i] = g_prefs.getFloat(key, g_cal[i]);
  }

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
  DBG("display %dx%d", M5.Display.width(), M5.Display.height());
  DBG("ready: advertising as VaultStopWatch");
}

void loop() {
  M5.update();
  // Redraw once a second while locked out (countdown), and when the
  // briefly-shown last PIN digit expires.
  static uint32_t last_redraw_second = 0;
  static bool pin_digit_shown = false;
  const bool digit_shown =
      !g_pin.isEmpty() && millis() - g_pin_last_digit_ms < 800;
  if (millis() < g_lockout_until_ms &&
      millis() / 1000 != last_redraw_second) {
    last_redraw_second = millis() / 1000;
    draw();
  } else if (pin_digit_shown && !digit_shown) {
    draw();
  }
  pin_digit_shown = digit_shown;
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
    g_touch_marker_x = touch.x;
    g_touch_marker_y = touch.y;
    g_touch_marker_until_ms = millis() + 800;
    DBG("touch raw (%d,%d)", touch.x, touch.y);
    if (g_calibrating) {
      g_cal_raw[g_cal_step][0] = touch.x;
      g_cal_raw[g_cal_step][1] = touch.y;
      DBG("calibration point %d: raw (%d,%d)", g_cal_step, touch.x, touch.y);
      vibrate();
      ++g_cal_step;
      if (g_cal_step >= 4) {
        int16_t targets[4][2];
        cal_targets(targets);
        if (solve_calibration(targets)) {
          for (int i = 0; i < 6; ++i) {
            char key[8];
            snprintf(key, sizeof(key), "cal%d", i);
            g_prefs.putFloat(key, g_cal[i]);
          }
          DBG("calibration saved: a=%.4f b=%.4f c=%.1f d=%.4f e=%.4f f=%.1f",
              g_cal[0], g_cal[1], g_cal[2], g_cal[3], g_cal[4], g_cal[5]);
        } else {
          DBG("calibration failed");
        }
        g_calibrating = false;
        g_cal_step = 0;
      }
      draw();
    } else {
      // Apply calibration, then clamp to the display bounds.
      const int16_t tx = constrain(
          static_cast<int>(g_cal[0] * touch.x + g_cal[1] * touch.y + g_cal[2]),
          0, M5.Display.width() - 1);
      const int16_t ty = constrain(
          static_cast<int>(g_cal[3] * touch.x + g_cal[4] * touch.y + g_cal[5]),
          0, M5.Display.height() - 1);
      handle_tap(tx, ty);
    }
    draw();
  }
  static bool marker_shown = false;
  const bool marker_active =
      g_touch_marker_x >= 0 && millis() < g_touch_marker_until_ms;
  if (marker_shown && !marker_active) {
    g_touch_marker_x = -1;
    draw();
  }
  marker_shown = marker_active;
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
