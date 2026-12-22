# BLE HID → USB HID アダプタ

StopWatch（BLE HID キーボード）→ アダプタ → PC（USB HID）のブリッジ。

## 構成

- `atoms3r/VaultStopWatchAdapter/` — AtomS3R（ESP32-S3）試作の Arduino スケッチ。Arduino-ESP32 + NimBLE-Arduino + M5Unified + TinyUSB HID。
- `atoms3r/VaultStopWatchAdapter/bridge_logic.h` — プラットフォーム非依存のロジック（レポート検証、ペアリングポリシー）。CX-40 載せ替え時に流用する。

## 試作仕様（AtomS3R）

- レポートは標準キーボード 8 バイト固定（相手は StopWatch 前提）。
- LE Secure Connections 必須、Legacy Pairing 拒否。ペアリングは Just Works（ドングル側に画面なし）。
- 新規ボンドはボタン長押し（2 秒）で開く 30 秒のペアリングウィンドウ内のみ受け付け。ボンド後は non-bondable で、ボンド済み相手にのみ自動再接続する。
- ボタン超長押し（8 秒）でボンド消去。
- 画面表示: Idle（灰）/ Pairing（青）/ Connecting（橙）/ Connected（緑）。

## ビルド（AtomS3R / Arduino IDE）

1. Arduino IDE に M5Stack ボードパッケージを入れ、ライブラリマネージャで `M5Unified` と `NimBLE-Arduino` をインストールする。
2. `adapter/atoms3r/VaultStopWatchAdapter/VaultStopWatchAdapter.ino` を開く。
3. ボードは `M5AtomS3R` を選択し、USB Mode は `USB-OTG (TinyUSB)`、USB CDC On Boot は試作中は `Enabled`（Serial ログ確認用。最終形では Disabled）にする。
4. AtomS3R を USB-C で接続して書き込む。

書き込みで詰まる場合は、リセットボタンを約 2 秒押して内部 LED が緑に点灯したら離し、ダウンロードモードに入れてから書き込む。

Arduino CLI なら同梱の `sketch.yaml` プロファイルでビルドできる（2026-12-22 コンパイル確認済み）:

```sh
cd adapter/atoms3r/VaultStopWatchAdapter
arduino-cli compile --profile atoms3r
```

## 載せ替え予定

Raytac MDBT50Q-CX-40（nRF52840 / Zephyr）。先行事例
[hirosatosou/roba-ble-hid-bridge](https://github.com/hirosatosou/roba-ble-hid-bridge)
を参照。罠として settings パーティションと Open Bootloader の重なり
（`bt_enable()` デッドロック）、REGOUT0=3.0V に注意。

## AtomS3R 単体テスト（BLE 相手なし）

`test_config.example.h` を同じフォルダに `test_config.h` としてコピーし、
`VSW_TEST_PASSWORD` にテスト用パスワードを設定すると、ボタンダブルクリックで
USB HID 経由でその文字列を入力できる。`test_config.h` は gitignore 済みで、
無くてもビルドは通る（テスト入力が無効になるだけ）。
