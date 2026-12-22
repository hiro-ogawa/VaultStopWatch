// Test configuration example.
//
// Copy this file to test_config.h (same folder) and set your test values.
// test_config.h is gitignored, so the test password never enters the repo.
// Without test_config.h the sketch still builds, with the test typing
// feature disabled.
#pragma once

// Password typed over USB HID on a short button press (AtomS3R alone,
// no BLE peer needed). US keyboard layout is assumed for symbols.
#define VSW_TEST_PASSWORD "test-password"

// Set to 1 to press Enter after typing the test password.
#define VSW_TEST_SEND_ENTER 0
