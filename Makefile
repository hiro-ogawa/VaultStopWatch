# Incremental builds with arduino-cli.
# The persistent --build-path keeps object files between runs, so only
# changed files are recompiled (much faster than a cold Arduino IDE build).
#
#   make keyboard            # build StopWatch keyboard
#   make adapter             # build AtomS3R adapter
#   make upload-keyboard PORT=/dev/cu.usbmodemXXXX
#   make upload-adapter  PORT=/dev/cu.usbmodemXXXX

KEYBOARD_DIR := stopwatch/VaultStopWatchKeyboard
ADAPTER_DIR  := adapter/atoms3r/VaultStopWatchAdapter

.PHONY: keyboard adapter upload-keyboard upload-adapter clean

keyboard:
	arduino-cli compile --profile stopwatch --build-path .build/keyboard $(KEYBOARD_DIR)

adapter:
	arduino-cli compile --profile atoms3r --build-path .build/adapter $(ADAPTER_DIR)

upload-keyboard: keyboard
	arduino-cli upload --profile stopwatch --build-path .build/keyboard -p $(PORT) $(KEYBOARD_DIR)

upload-adapter: adapter
	arduino-cli upload --profile atoms3r --build-path .build/adapter -p $(PORT) $(ADAPTER_DIR)

clean:
	rm -rf .build
