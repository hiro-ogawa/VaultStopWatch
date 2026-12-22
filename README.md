# VaultStopWatch

M5Stack StopWatch を使ったパスワード入力デバイス。

- 保管庫は AES-GCM で暗号化し、マスターキーは PIN とスマホ側の秘密 S の両方が無いと復元できない構成
- S は 1 日 1 回、iPhone の Safari ページから超音波（ggwave）で StopWatch に渡す。セッション中は PIN のみで解錠
- 入力は USB HID キーボード。将来的に BLE HID → USB HID アダプタ（AtomS3R 試作 → Raytac MDBT50Q-CX-40）経由の無線化を検討

詳細は [docs/design.md](docs/design.md) を参照。
