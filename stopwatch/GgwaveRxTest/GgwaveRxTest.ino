// GgwaveRxTest: receive ggwave ultrasound on the M5Stack StopWatch.
//
// Test sender: https://waver.ggerganov.com (or the Waver app)
//   - Protocol: [U] Normal / [U] Fast / [U] Fastest
//   - Fixed-length payload: 16 bytes
//   - Phone volume max, within a few tens of cm of the StopWatch mic
//
// Requires the "ggwave" library (Arduino Library Manager).
// Received payload is shown on screen and printed to serial.

#include <M5Unified.h>
#include <Wire.h>

#include <ggwave.h>

namespace {

constexpr int kSampleRate = 48000;
constexpr int kSamplesPerFrame = 1024;
constexpr int kPayloadLength = 16;

GGWave g_ggwave;
int16_t g_buffers[2][kSamplesPerFrame];
int g_record_index = 0;
String g_last_received = "(none)";
int g_peak = 0;

void wait_for_io_expander() {
  Wire1.begin(47, 48);
  for (int i = 0; i < 40; ++i) {
    Wire1.beginTransmission(0x4F);
    if (Wire1.endTransmission() == 0) break;
    delay(50);
  }
}

void draw_status() {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.drawString("ggwave RX test", M5.Display.width() / 2, 120);
  M5.Display.setTextSize(1);
  M5.Display.drawString("Ultrasound, fixed 16 bytes", M5.Display.width() / 2,
                        155);
  M5.Display.setTextSize(2);
  M5.Display.drawString("Last received:", M5.Display.width() / 2, 210);
  M5.Display.setTextColor(TFT_GREEN, TFT_BLACK);
  M5.Display.drawString(g_last_received.c_str(), M5.Display.width() / 2, 245);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  char buf[32];
  snprintf(buf, sizeof(buf), "mic peak: %d", g_peak);
  M5.Display.drawString(buf, M5.Display.width() / 2, 300);
}

}  // namespace

void setup() {
  wait_for_io_expander();
  auto cfg = M5.config();
  cfg.serial_baudrate = 115200;
  M5.begin(cfg);
  M5.Display.setBrightness(128);
  draw_status();

  // ggwave receiver: ultrasound protocols, fixed-length payload.
  g_ggwave.setLogFile(nullptr);
  auto p = GGWave::getDefaultParameters();
  p.payloadLength = kPayloadLength;
  p.sampleRateInp = kSampleRate;
  p.sampleRateOut = kSampleRate;
  p.sampleRate = kSampleRate;
  p.samplesPerFrame = kSamplesPerFrame;
  p.sampleFormatInp = GGWAVE_SAMPLE_FORMAT_I16;
  p.sampleFormatOut = GGWAVE_SAMPLE_FORMAT_I16;
  p.operatingMode = GGWAVE_OPERATING_MODE_RX | GGWAVE_OPERATING_MODE_USE_DSS;

  GGWave::Protocols::rx().disableAll();
  GGWave::Protocols::rx().toggle(GGWAVE_PROTOCOL_ULTRASOUND_NORMAL, true);
  GGWave::Protocols::rx().toggle(GGWAVE_PROTOCOL_ULTRASOUND_FAST, true);
  GGWave::Protocols::rx().toggle(GGWAVE_PROTOCOL_ULTRASOUND_FASTEST, true);
  // Audible too, as a sanity check that the mic path works at all.
  GGWave::Protocols::rx().toggle(GGWAVE_PROTOCOL_AUDIBLE_NORMAL, true);

  g_ggwave.prepare(p, false);
  Serial.printf("ggwave heap: %u bytes\n",
                static_cast<unsigned>(g_ggwave.heapSize()));
  g_ggwave.prepare(p, true);

  // Microphone at 48 kHz (required for the 15-19.5 kHz ultrasound band).
  M5.Speaker.end();
  auto mic_cfg = M5.Mic.config();
  mic_cfg.sample_rate = kSampleRate;
  mic_cfg.over_sampling = 1;
  mic_cfg.noise_filter_level = 0;
  M5.Mic.config(mic_cfg);
  if (!M5.Mic.begin()) {
    Serial.println("Mic.begin() failed");
    g_last_received = "MIC FAIL";
    draw_status();
    return;
  }
  // Warm-up: the first capture after codec power-on can be silence.
  int16_t warmup[1024];
  M5.Mic.record(warmup, 1024, kSampleRate);
  while (M5.Mic.isRecording()) delay(1);

  Serial.println("listening (ultrasound, fixed 16 bytes)");
}

void loop() {
  // Queue the next buffer, then decode the previous one.
  int16_t* current = g_buffers[g_record_index];
  if (!M5.Mic.record(current, kSamplesPerFrame, kSampleRate)) {
    delay(1);
    return;
  }
  g_record_index ^= 1;
  while (M5.Mic.isRecording() > 1) delay(1);

  int peak = 0;
  for (int i = 0; i < kSamplesPerFrame; ++i) {
    const int v = abs(current[i]);
    if (v > peak) peak = v;
  }
  if (peak != g_peak) {
    g_peak = peak;
    static uint32_t last_draw = 0;
    if (millis() - last_draw > 500) {
      last_draw = millis();
      draw_status();
    }
  }

  if (!g_ggwave.decode(current, kSamplesPerFrame * sizeof(int16_t))) {
    Serial.println("decode failed");
    return;
  }
  GGWave::TxRxData result;
  const int nr = g_ggwave.rxTakeData(result);
  if (nr > 0) {
    String text;
    for (int i = 0; i < nr; ++i) {
      const char c = static_cast<char>(result.data()[i]);
      text += (c >= 32 && c < 127) ? c : '.';
    }
    g_last_received = text;
    Serial.printf("received %d bytes (protocol %d): %s\n", nr,
                  static_cast<int>(g_ggwave.rxProtocolId()), text.c_str());
    Serial.print("hex:");
    for (int i = 0; i < nr; ++i) {
      Serial.printf(" %02x", result.data()[i]);
    }
    Serial.println();
    M5.Power.setVibration(160);
    delay(60);
    M5.Power.setVibration(0);
    draw_status();
  }
}
