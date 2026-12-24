// VaultStopWatch StopWatch BLE HID test sender
//
// Minimal BLE HID keyboard peripheral for testing the AtomS3R adapter.
// Tap the screen to send "a", press a side button to send "b".
// Reports are the fixed 8-byte boot keyboard format the adapter expects.

#include <Arduino.h>
#include <M5Unified.h>
#include <NimBLEDevice.h>
#include <Wire.h>

namespace {

// Standard HID boot keyboard report map (modifier + reserved + 6 keycodes,
// plus LED output report).
const uint8_t kReportMap[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x06,        // Usage (Keyboard)
    0xA1, 0x01,        // Collection (Application)
    0x85, 0x01,        //   Report ID (1)
    0x05, 0x07,        //   Usage Page (Key Codes)
    0x19, 0xE0,        //   Usage Minimum (224)
    0x29, 0xE7,        //   Usage Maximum (231)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x01,        //   Logical Maximum (1)
    0x75, 0x01,        //   Report Size (1)
    0x95, 0x08,        //   Report Count (8)
    0x81, 0x02,        //   Input (Data, Variable, Absolute) ; modifier byte
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x08,        //   Report Size (8)
    0x81, 0x03,        //   Input (Constant) ; reserved byte
    0x95, 0x05,        //   Report Count (5)
    0x75, 0x01,        //   Report Size (1)
    0x05, 0x08,        //   Usage Page (LEDs)
    0x19, 0x01,        //   Usage Minimum (1)
    0x29, 0x05,        //   Usage Maximum (5)
    0x91, 0x02,        //   Output (Data, Variable, Absolute) ; LED report
    0x95, 0x01,        //   Report Count (1)
    0x75, 0x03,        //   Report Size (3)
    0x91, 0x03,        //   Output (Constant) ; LED padding
    0x95, 0x06,        //   Report Count (6)
    0x75, 0x08,        //   Report Size (8)
    0x15, 0x00,        //   Logical Minimum (0)
    0x25, 0x65,        //   Logical Maximum (101)
    0x05, 0x07,        //   Usage Page (Key Codes)
    0x19, 0x00,        //   Usage Minimum (0)
    0x29, 0x65,        //   Usage Maximum (101)
    0x81, 0x00,        //   Input (Data, Array) ; keycodes
    0xC0,              // End Collection
};

NimBLECharacteristic* g_input_report = nullptr;
bool g_connected = false;

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* /*server*/, NimBLEConnInfo& info) override {
    Serial.printf("[test] connected: %s\n",
                  info.getAddress().toString().c_str());
  }
  void onDisconnect(NimBLEServer* /*server*/, NimBLEConnInfo& /*info*/,
                    int reason) override {
    Serial.printf("[test] disconnected reason=%d\n", reason);
    g_connected = false;
    NimBLEDevice::startAdvertising();
  }
  void onAuthenticationComplete(NimBLEConnInfo& info) override {
    Serial.printf("[test] auth encrypted=%d bonded=%d\n", info.isEncrypted(),
                  info.isBonded());
    g_connected = info.isEncrypted() && info.isBonded();
  }
};

void send_key(uint8_t keycode) {
  if (!g_connected || g_input_report == nullptr) {
    Serial.println("[test] not connected/bonded yet");
    return;
  }
  uint8_t press[8] = {0, 0, keycode, 0, 0, 0, 0, 0};
  uint8_t release[8] = {0};
  g_input_report->setValue(press, sizeof(press));
  g_input_report->notify();
  delay(30);
  g_input_report->setValue(release, sizeof(release));
  g_input_report->notify();
  Serial.printf("[test] sent keycode 0x%02X\n", keycode);
}

void draw_screen() {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextSize(2);
  M5.Display.drawString("BLE HID Test", M5.Display.width() / 2,
                        M5.Display.height() / 2 - 40);
  M5.Display.setTextSize(1);
  M5.Display.drawString("tap: a / button: b", M5.Display.width() / 2,
                        M5.Display.height() / 2);
  M5.Display.drawString(g_connected ? "Connected" : "Advertising",
                        M5.Display.width() / 2, M5.Display.height() / 2 + 40);
}

}  // namespace

void setup() {
  // Workaround for a known StopWatch cold-start issue: the M5IOE1 IO
  // expander (which controls display power/reset) can respond later than
  // M5GFX's 500 ms detection window after a power-button reset, leaving
  // the AMOLED black while everything else works. Wait for it on the
  // internal I2C bus (SDA=47, SCL=48, addr 0x4F) before M5.begin().
  Wire.begin(47, 48);
  const uint32_t deadline = millis() + 2000;
  while (millis() < deadline) {
    Wire.beginTransmission(0x4F);
    if (Wire.endTransmission() == 0) {
      break;
    }
    delay(10);
  }
  Wire.end();

  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
  draw_screen();

  NimBLEDevice::init("VaultStopWatch");
  // Bonding + LE Secure Connections, Just Works (matches the adapter).
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  NimBLEServer* server = NimBLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  NimBLEService* hid = server->createService(NimBLEUUID((uint16_t)0x1812));

  // HID Information: bcdHID 1.11, country 0, flags 0x02 (normally connectable)
  auto* hid_info = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4A), NIMBLE_PROPERTY::READ);
  const uint8_t hid_info_value[] = {0x11, 0x01, 0x00, 0x02};
  hid_info->setValue(hid_info_value, sizeof(hid_info_value));

  // Report Map
  auto* report_map = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4B), NIMBLE_PROPERTY::READ);
  report_map->setValue(kReportMap, sizeof(kReportMap));

  // Protocol Mode: 1 = Report Protocol
  auto* protocol_mode = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4E),
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE_NR);
  const uint8_t protocol = 1;
  protocol_mode->setValue(&protocol, 1);

  // Input Report (report ID 1, type input)
  g_input_report = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4D),
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  const uint8_t input_ref[] = {0x01, 0x01};
  g_input_report->createDescriptor(NimBLEUUID((uint16_t)0x2908))
      ->setValue(input_ref, sizeof(input_ref));
  const uint8_t empty_report[8] = {0};
  g_input_report->setValue(empty_report, sizeof(empty_report));

  // Output Report (LEDs, report ID 1, type output)
  auto* output_report = hid->createCharacteristic(
      NimBLEUUID((uint16_t)0x2A4D),
      NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE |
          NIMBLE_PROPERTY::WRITE_NR);
  const uint8_t output_ref[] = {0x01, 0x02};
  output_report->createDescriptor(NimBLEUUID((uint16_t)0x2908))
      ->setValue(output_ref, sizeof(output_ref));

  // HID Control Point
  hid->createCharacteristic(NimBLEUUID((uint16_t)0x2A4C),
                            NIMBLE_PROPERTY::WRITE_NR);

  hid->start();

  NimBLEAdvertising* advertising = NimBLEDevice::getAdvertising();
  advertising->setName("VaultStopWatch");
  advertising->addServiceUUID(NimBLEUUID((uint16_t)0x1812));
  advertising->setAppearance(0x03C1);  // HID keyboard
  advertising->start();
  Serial.println("[test] advertising");
}

void loop() {
  M5.update();
  static bool was_connected = false;
  if (g_connected != was_connected) {
    was_connected = g_connected;
    draw_screen();
  }
  auto touch = M5.Touch.getDetail();
  if (touch.wasPressed()) {
    send_key(0x04);  // 'a'
  }
  if (M5.BtnA.wasPressed() || M5.BtnB.wasPressed()) {
    send_key(0x05);  // 'b'
  }
  delay(10);
}
