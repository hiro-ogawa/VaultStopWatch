// VaultStopWatch adapter prototype (AtomS3R / ESP32-S3)
//
// BLE HID keyboard (central) -> USB HID keyboard (device) bridge.
// The peer is the VaultStopWatch StopWatch sending fixed 8-byte boot
// keyboard reports. Platform-independent policy lives in
// bridge_logic.h so it can be reused on the
// Raytac MDBT50Q-CX-40 (nRF52840 / Zephyr) port.
//
// Pairing policy (see docs/design.md):
// - LE Secure Connections required, legacy pairing rejected.
// - Just Works (no display on the dongle side); a new bond is accepted
//   only during a time-boxed pairing window opened by a long button press.
// - Once bonded, non-bondable: reconnect only to the bonded peer.
// - Very long button press erases the bond.

#include <Arduino.h>
#include <M5Unified.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <USB.h>
#include <USBHIDKeyboard.h>

#include "bridge_logic.h"

// Optional local test config (gitignored). Copy test_config.example.h to
// test_config.h to enable typing a test password on a double click,
// so the AtomS3R can be tested alone without a BLE peer.
#if __has_include("test_config.h")
#include "test_config.h"
#endif
#ifndef VSW_TEST_PASSWORD
#define VSW_TEST_PASSWORD ""
#endif
#ifndef VSW_TEST_SEND_ENTER
#define VSW_TEST_SEND_ENTER 0
#endif

namespace {

constexpr uint32_t kPairingWindowMs = 30 * 1000;
constexpr uint32_t kLongPressMs = 2000;       // open pairing window
constexpr uint32_t kVeryLongPressMs = 8000;   // erase bond
const NimBLEUUID kHidServiceUuid(static_cast<uint16_t>(0x1812));
const NimBLEUUID kReportCharUuid(static_cast<uint16_t>(0x2A4D));
const NimBLEUUID kReportRefDescUuid(static_cast<uint16_t>(0x2908));
constexpr uint8_t kReportTypeInput = 1;

USBHIDKeyboard g_keyboard;
Preferences g_prefs;

vsw::AdapterState g_state = vsw::AdapterState::kIdle;
String g_bonded_addr;          // empty when no bond stored
NimBLEAddress g_target_addr;
bool g_have_target = false;
uint32_t g_pairing_deadline_ms = 0;
NimBLEClient* g_client = nullptr;
bool g_need_rescan = false;  // set on disconnect, handled in loop()

void set_state(vsw::AdapterState state) {
  g_state = state;
  const char* status = "";
  uint32_t status_color = TFT_WHITE;
  switch (state) {
    case vsw::AdapterState::kIdle:
      status = "Not Connected";
      status_color = TFT_LIGHTGREY;
      break;
    case vsw::AdapterState::kPairing:
      status = "Pairing...";
      status_color = TFT_SKYBLUE;
      break;
    case vsw::AdapterState::kConnecting:
      status = "Connecting";
      status_color = TFT_ORANGE;
      break;
    case vsw::AdapterState::kConnected:
      status = "Connected";
      status_color = TFT_GREEN;
      break;
  }
  const int w = M5.Display.width();
  const int h = M5.Display.height();
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextDatum(middle_center);

  // Title
  M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.drawString("BLE KB", w / 2, 16);

  // Status (drawn line by line; drawString does not handle "\n")
  M5.Display.setTextColor(status_color, TFT_BLACK);
  if (state == vsw::AdapterState::kIdle) {
    M5.Display.setTextSize(2);
    M5.Display.drawString("Not", w / 2, h / 2 - 16);
    M5.Display.drawString("Connected", w / 2, h / 2 + 8);
  } else {
    M5.Display.setTextSize(2);
    M5.Display.drawString(status, w / 2, h / 2 - 4);
  }

  // Hint
  M5.Display.setTextColor(TFT_DARKGREY, TFT_BLACK);
  M5.Display.setTextSize(1);
  M5.Display.drawString("long press to pair", w / 2, h - 16);

  Serial.printf("[adapter] state=%d\n", static_cast<int>(state));
}

void on_report(NimBLERemoteCharacteristic* /*chr*/, uint8_t* data, size_t len,
               bool /*is_notify*/) {
  vsw::KeyboardReport report;
  if (!vsw::parse_keyboard_report(data, len, &report)) {
    Serial.printf("[adapter] ignoring report len=%u\n",
                  static_cast<unsigned>(len));
    return;
  }
  KeyReport key_report;
  key_report.modifiers = report.modifier;
  key_report.reserved = report.reserved;
  memcpy(key_report.keys, report.keycode, sizeof(key_report.keys));
  g_keyboard.sendReport(&key_report);
}

bool subscribe_input_reports(NimBLEClient* client) {
  NimBLERemoteService* hid = client->getService(kHidServiceUuid);
  if (hid == nullptr) {
    Serial.println("[adapter] HID service not found");
    return false;
  }
  bool subscribed = false;
  for (auto* chr : hid->getCharacteristics(true)) {
    if (!chr->getUUID().equals(kReportCharUuid) || !chr->canNotify()) {
      continue;
    }
    // Report Reference descriptor: [report_id, report_type].
    NimBLERemoteDescriptor* desc = chr->getDescriptor(kReportRefDescUuid);
    if (desc != nullptr) {
      std::string value = desc->readValue();
      if (value.size() >= 2 &&
          static_cast<uint8_t>(value[1]) != kReportTypeInput) {
        continue;  // output/feature report, not key input
      }
    }
    if (chr->subscribe(true, on_report)) {
      subscribed = true;
    }
  }
  return subscribed;
}

class ClientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* /*client*/) override {
    Serial.println("[adapter] BLE connected, securing link");
  }

  void onDisconnect(NimBLEClient* /*client*/, int reason) override {
    Serial.printf("[adapter] BLE disconnected reason=%d\n", reason);
    // Release any keys the PC may still think are held.
    KeyReport empty{};
    g_keyboard.sendReport(&empty);
    set_state(g_bonded_addr.isEmpty() ? vsw::AdapterState::kIdle
                                      : vsw::AdapterState::kConnecting);
    // Restart scanning for the bonded peer from loop(), not from this
    // callback, so erase_bond() can still cancel the rescan.
    g_need_rescan = !g_bonded_addr.isEmpty();
  }

  void onAuthenticationComplete(NimBLEConnInfo& info) override {
    Serial.printf("[adapter] auth complete encrypted=%d bonded=%d\n",
                  info.isEncrypted(), info.isBonded());
    if (!info.isEncrypted() || !info.isBonded()) {
      Serial.println("[adapter] rejecting unencrypted/unbonded link");
      if (g_client != nullptr) {
        g_client->disconnect();
      }
      return;
    }
    if (g_bonded_addr.isEmpty()) {
      g_bonded_addr = info.getAddress().toString().c_str();
      g_prefs.putString("bonded", g_bonded_addr);
      Serial.printf("[adapter] bonded peer stored: %s\n",
                    g_bonded_addr.c_str());
    }
  }
};

class ScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* device) override {
    if (!device->isAdvertisingService(kHidServiceUuid)) {
      return;
    }
    const String addr = device->getAddress().toString().c_str();
    const bool is_bonded_peer = !g_bonded_addr.isEmpty() &&
                                addr.equalsIgnoreCase(g_bonded_addr);
    const bool may_pair =
        vsw::may_accept_new_bond(g_state, !g_bonded_addr.isEmpty());
    if (!is_bonded_peer && !may_pair) {
      return;  // non-bondable outside the pairing window
    }
    Serial.printf("[adapter] target found: %s (%s)\n", addr.c_str(),
                  device->getName().c_str());
    g_target_addr = device->getAddress();
    g_have_target = true;
    NimBLEDevice::getScan()->stop();
  }
};

ClientCallbacks g_client_callbacks;
ScanCallbacks g_scan_callbacks;

void start_scan() {
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&g_scan_callbacks, false);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);
  scan->start(0, false);  // continuous until stopped
}

bool connect_target() {
  if (g_client == nullptr) {
    g_client = NimBLEDevice::createClient();
    g_client->setClientCallbacks(&g_client_callbacks, false);
    g_client->setConnectionParams(12, 12, 0, 400);
  }
  if (!g_client->connect(g_target_addr)) {
    Serial.println("[adapter] connect failed");
    return false;
  }
  if (!g_client->secureConnection()) {
    Serial.println("[adapter] secureConnection failed");
    g_client->disconnect();
    return false;
  }
  if (!subscribe_input_reports(g_client)) {
    Serial.println("[adapter] no input report subscribed");
    g_client->disconnect();
    return false;
  }
  set_state(vsw::AdapterState::kConnected);
  return true;
}

void type_test_password() {
  const char* password = VSW_TEST_PASSWORD;
  if (password[0] == '\0') {
    Serial.println("[adapter] test password not configured");
    return;
  }
  Serial.println("[adapter] typing test password");
  for (const char* p = password; *p != '\0'; ++p) {
    g_keyboard.write(static_cast<uint8_t>(*p));
    delay(10);
  }
#if VSW_TEST_SEND_ENTER
  g_keyboard.write('\n');
#endif
}

void erase_bond() {
  Serial.println("[adapter] erasing bond");
  if (g_client != nullptr && g_client->isConnected()) {
    g_client->disconnect();
  }
  NimBLEDevice::deleteAllBonds();
  g_need_rescan = false;
  g_bonded_addr = "";
  g_prefs.remove("bonded");
  set_state(vsw::AdapterState::kIdle);
}

}  // namespace

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);

  g_keyboard.begin();
  USB.begin();

  g_prefs.begin("vsw-adapter", false);
  g_bonded_addr = g_prefs.getString("bonded", "");

  NimBLEDevice::init("VaultStopWatch Adapter");
  // Bonding + LE Secure Connections, no MITM (Just Works: no display).
  // SC=true makes legacy pairing unacceptable to this device.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  if (g_bonded_addr.isEmpty()) {
    set_state(vsw::AdapterState::kIdle);
  } else {
    Serial.printf("[adapter] bonded peer: %s\n", g_bonded_addr.c_str());
    set_state(vsw::AdapterState::kConnecting);
    start_scan();
  }
}

void loop() {
  M5.update();

  if (g_need_rescan) {
    g_need_rescan = false;
    if (!g_bonded_addr.isEmpty() &&
        g_state == vsw::AdapterState::kConnecting &&
        !NimBLEDevice::getScan()->isScanning()) {
      start_scan();  // auto-reconnect to the bonded peer
    }
  }

  // Double click: type the test password (standalone USB HID test).
  // A single short press does nothing; long press opens pairing.
  static uint32_t press_start_ms = 0;
  static uint32_t last_click_ms = 0;
  constexpr uint32_t kDoubleClickMs = 400;
  if (M5.BtnA.wasPressed()) {
    press_start_ms = millis();
  }
  if (M5.BtnA.wasReleased() && press_start_ms != 0 &&
      millis() - press_start_ms < kLongPressMs) {
    const uint32_t now = millis();
    if (last_click_ms != 0 && now - last_click_ms <= kDoubleClickMs) {
      last_click_ms = 0;
      type_test_password();
    } else {
      last_click_ms = now;
    }
  }
  if (!M5.BtnA.isPressed()) {
    press_start_ms = 0;
  }

  if (M5.BtnA.pressedFor(kVeryLongPressMs)) {
    erase_bond();
    while (M5.BtnA.isPressed()) {
      M5.update();
      delay(10);
    }
  } else if (M5.BtnA.pressedFor(kLongPressMs) &&
             g_state == vsw::AdapterState::kIdle) {
    g_pairing_deadline_ms = millis() + kPairingWindowMs;
    set_state(vsw::AdapterState::kPairing);
    start_scan();
  }

  if (g_state == vsw::AdapterState::kPairing &&
      static_cast<int32_t>(millis() - g_pairing_deadline_ms) > 0) {
    NimBLEDevice::getScan()->stop();
    set_state(vsw::AdapterState::kIdle);
  }

  if (g_have_target) {
    g_have_target = false;
    if (g_state == vsw::AdapterState::kPairing) {
      set_state(vsw::AdapterState::kConnecting);
    }
    if (!connect_target() && !g_bonded_addr.isEmpty()) {
      set_state(vsw::AdapterState::kConnecting);
      start_scan();  // keep retrying the bonded peer
    } else if (!g_client->isConnected() && g_bonded_addr.isEmpty()) {
      set_state(vsw::AdapterState::kIdle);
    }
  }

  delay(10);
}
