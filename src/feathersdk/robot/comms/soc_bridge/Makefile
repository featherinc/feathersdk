# Build/flash automation for the Waveshare RP2040-Zero SOC CAN bridge.
#
#   make install-cli       Install Arduino-Pico 4.5.2 + RP2040PIO_CAN 0.0.6
#   make qdefs             Build quill C headers into ./src/qdefs
#   make compile           Link the application at the Active slot
#   make bl-compile        Link the bootloader
#   make flash             compile, then flash that image into Active through the Teensy
#   make flash-backup      Link the application at Backup, then flash it through the Teensy
#   make bl-build          bl-compile, then USB-flash the bootloader only
#   make build             flash
#   make build-backup      flash-backup
#   make bl-buildmon       bl-build, then the serial console
#   make buildmon          build, then the serial console
#   make buildmon-backup   build-backup, then the serial console
#   make clean             Remove ./bin
#   make test              Host checks for the boot record and image rules
#   make test-bootloader   Build the CAN bootloader scenario and run it on the board
#
# bl-* never writes an application image. build / buildmon* flash through the Teensy.
# USB-flashing an application linked at 0x10000000 erases the bootloader.
# The Teensy is feather-teensy.local. EMULATED_TEENSY=true starts the emulated
# Teensy and flashes through that instead. CAN_BUS=N forces one CAN bus.
# Override the serial port with PORT=/dev/ttyACM1.
#
# Board: Waveshare RP2040-Zero (Earle Philhower Arduino-Pico)
# Sketch requires Arduino-Pico 4.5.2+ and RP2040PIO_CAN 0.0.6.

# Anchor paths to this Makefile's directory so the targets work from any cwd.
MAKEFILE_DIR := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
FEATHEROS_ROOT := $(abspath $(MAKEFILE_DIR)/../../../../../..)
QUILL_DIR := $(FEATHEROS_ROOT)/dev_tools/quill
QUILL_SRC := $(QUILL_DIR)/src
QUILL_DEF := $(abspath $(MAKEFILE_DIR)/../../../quill_defs/defs/soc_bridge.py)
QUILL_BOOT := $(abspath $(MAKEFILE_DIR)/../../../quill_defs/defs/socboot.py)
QDEFS_DIR := $(MAKEFILE_DIR)/src/qdefs
# Quill needs Python 3.8+ (typing.Literal). Prefer 3.10 when `python3` is older.
PYTHON ?= $(shell command -v python3.10 >/dev/null && echo python3.10 || echo python3)

# flash=2097152_0 keeps the filesystem empty so the image's OTA stub does not mount one.
FQBN         := rp2040:rp2040:waveshare_rp2040_zero:flash=2097152_0,uploadmethod=default
CORE_VERSION := 4.5.2
LIB_VERSION  := 0.0.6
RP2040_URL   := https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json

BIN_DIR      := $(MAKEFILE_DIR)/bin
# Arduino requires the sketch folder name to match the .ino basename.
APP_SKETCH   := $(BIN_DIR)/soc_bridge
BACKUP_SKETCH := $(BIN_DIR)/backup/soc_bridge
BOOT_SKETCH  := $(BIN_DIR)/bootloader
APP_OUT      := $(BIN_DIR)/active
BACKUP_OUT   := $(BIN_DIR)/backup-out
BOOT_OUT     := $(BIN_DIR)/boot-out
USB_OUT      := $(BIN_DIR)/usb

# Must match shared/flash_layout.hpp. compile_image.sh rejects a map that disagrees.
BOOT_ORIGIN   := 0x10000000
BOOT_LENGTH   := 131072
ACTIVE_ORIGIN := 0x100C1000
BACKUP_ORIGIN := 0x10022000
SLOT_LENGTH   := 651264
EEPROM_START  := 270528512
CAN_BUS       ?=
# true, yes, or 1 flashes through the emulated Teensy. Anything else uses the real board.
EMULATED_TEENSY ?=
TEENSY_DIR    := $(abspath $(MAKEFILE_DIR)/../teensy)
EMULATOR_BIN  := $(TEENSY_DIR)/bin/emulated_teensy

ifeq ($(filter true TRUE yes YES 1,$(EMULATED_TEENSY)),)
FLASH_SETUP :=
FLASH_ARGS  :=
else
FLASH_SETUP = $(MAKE) -C "$(TEENSY_DIR)" emulated
FLASH_ARGS  := --emulated --emulator "$(EMULATOR_BIN)"
endif

export FQBN EEPROM_START PYTHON

# Optional override. Otherwise bl-build resolves a live /dev/ttyACM* at upload time.
# Note: arduino-cli rejects /dev/serial/by-id paths ("port not found").
PORT ?=
BAUD := 115200

.PHONY: install-cli qdefs stage-app stage-backup stage-boot compile bl-compile \
	flash flash-backup bl-build build build-backup bl-buildmon buildmon buildmon-backup \
	monitor clean test test-bootloader
.DEFAULT_GOAL := compile

# Generate C headers from both quill definitions into ./src/qdefs/.
qdefs:
	@rm -rf "$(QDEFS_DIR)"
	@mkdir -p "$(QDEFS_DIR)"
	@echo "Building quill definitions into $(QDEFS_DIR)"
	PYTHONPATH="$(QUILL_SRC)" $(PYTHON) -m quill "$(QUILL_DEF)" "$(QDEFS_DIR)" -l c
	PYTHONPATH="$(QUILL_SRC)" $(PYTHON) -m quill "$(QUILL_BOOT)" "$(QDEFS_DIR)" -l c

# The application and the bootloader share sources that live outside either sketch.
# Arduino only compiles files inside the sketch folder, so stage a copy.
stage-app: qdefs
	$(PYTHON) "$(MAKEFILE_DIR)/tools/stage_sketch.py" \
		--dest "$(APP_SKETCH)" \
		--ino "$(MAKEFILE_DIR)/src/soc_bridge.ino" \
		--ino-include '#include "soc_helper.h"=#include "src/soc_helper.h"' \
		--src "$(MAKEFILE_DIR)/src" \
		--shared "$(MAKEFILE_DIR)/shared"

stage-backup: qdefs
	$(PYTHON) "$(MAKEFILE_DIR)/tools/stage_sketch.py" \
		--dest "$(BACKUP_SKETCH)" \
		--ino "$(MAKEFILE_DIR)/src/soc_bridge.ino" \
		--ino-include '#include "soc_helper.h"=#include "src/soc_helper.h"' \
		--src "$(MAKEFILE_DIR)/src" \
		--shared "$(MAKEFILE_DIR)/shared"

stage-boot: qdefs
	$(PYTHON) "$(MAKEFILE_DIR)/tools/stage_sketch.py" \
		--dest "$(BOOT_SKETCH)" \
		--ino "$(MAKEFILE_DIR)/bootloader/bootloader.ino" \
		--src "$(MAKEFILE_DIR)/bootloader/src" \
		--flat-src \
		--shared "$(MAKEFILE_DIR)/shared" \
		--qdefs "$(QDEFS_DIR)"

compile: stage-app
	bash "$(MAKEFILE_DIR)/tools/compile_image.sh" "$(ACTIVE_ORIGIN)" "$(SLOT_LENGTH)" "$(APP_SKETCH)" "$(APP_OUT)"
	PYTHONPATH="$(MAKEFILE_DIR)/host" $(PYTHON) "$(MAKEFILE_DIR)/host/flash_can.py" --check --slot active "$(APP_OUT)"/*.bin
	$(PYTHON) "$(MAKEFILE_DIR)/tools/update_compile_commands.py"

bl-compile: stage-boot
	bash "$(MAKEFILE_DIR)/tools/compile_image.sh" "$(BOOT_ORIGIN)" "$(BOOT_LENGTH)" "$(BOOT_SKETCH)" "$(BOOT_OUT)"
	$(PYTHON) "$(MAKEFILE_DIR)/tools/update_compile_commands.py"

test:
	PYTHONPATH="$(MAKEFILE_DIR)/host" $(PYTHON) "$(MAKEFILE_DIR)/host/test_soc_image.py"

# On-board bootloader scenario. The images share one sketch, so the bins are
# chained and make will not compile two of them at once.
TEST_IMAGE_DIR := $(BIN_DIR)/test-images
TEST_SKETCH := $(BIN_DIR)/test-image/image
TEST_STAMP := $(TEST_SKETCH)/.staged
TEST_IMAGE_SRC := $(MAKEFILE_DIR)/tests/bootloader/image/image.ino \
	$(MAKEFILE_DIR)/src/boot_service.cpp $(MAKEFILE_DIR)/src/boot_service.hpp \
	$(MAKEFILE_DIR)/src/soc_helper.c $(MAKEFILE_DIR)/src/soc_helper.h \
	$(wildcard $(MAKEFILE_DIR)/shared/*) \
	$(MAKEFILE_DIR)/src/qdefs/socboot_qdef.h

define COMPILE_TEST_IMAGE
	rm -rf "$(TEST_IMAGE_DIR)/$(1)"
	mkdir -p "$(TEST_IMAGE_DIR)/$(1)"
	EXTRA_DEFS="$(2)" bash "$(MAKEFILE_DIR)/tools/compile_image.sh" "$(3)" "$(SLOT_LENGTH)" "$(TEST_SKETCH)" "$(TEST_IMAGE_DIR)/$(1)"
	PYTHONPATH="$(MAKEFILE_DIR)/host" $(PYTHON) "$(MAKEFILE_DIR)/host/flash_can.py" --check --slot "$(4)" "$(TEST_IMAGE_DIR)/$(1)"/*.bin
	cp "$(TEST_IMAGE_DIR)/$(1)"/*.bin "$(TEST_IMAGE_DIR)/$(1).bin"
endef

$(TEST_STAMP): $(TEST_IMAGE_SRC)
	$(PYTHON) "$(MAKEFILE_DIR)/tools/stage_sketch.py" \
		--dest "$(TEST_SKETCH)" \
		--ino "$(MAKEFILE_DIR)/tests/bootloader/image/image.ino" \
		--src "$(MAKEFILE_DIR)/src" \
		--shared "$(MAKEFILE_DIR)/shared" \
		--qdefs "$(QDEFS_DIR)"
	touch "$@"

$(TEST_IMAGE_DIR)/active_good.bin: $(TEST_STAMP)
	$(call COMPILE_TEST_IMAGE,active_good,-DIMAGE_HELLO=1 -DIMAGE_PET=1 -DIMAGE_ARM=1 -DIMAGE_POLL=1,$(ACTIVE_ORIGIN),active)

$(TEST_IMAGE_DIR)/active_bad.bin: $(TEST_IMAGE_DIR)/active_good.bin
	$(call COMPILE_TEST_IMAGE,active_bad,-DIMAGE_HELLO=1 -DIMAGE_PET=0 -DIMAGE_ARM=0 -DIMAGE_POLL=0,$(ACTIVE_ORIGIN),active)

$(TEST_IMAGE_DIR)/active_nocan.bin: $(TEST_IMAGE_DIR)/active_bad.bin
	$(call COMPILE_TEST_IMAGE,active_nocan,-DIMAGE_HELLO=1 -DIMAGE_PET=1 -DIMAGE_ARM=1 -DIMAGE_POLL=0,$(ACTIVE_ORIGIN),active)

$(TEST_IMAGE_DIR)/active_dropcan.bin: $(TEST_IMAGE_DIR)/active_nocan.bin
	$(call COMPILE_TEST_IMAGE,active_dropcan,-DIMAGE_HELLO=1 -DIMAGE_PET=1 -DIMAGE_ARM=1 -DIMAGE_POLL=2,$(ACTIVE_ORIGIN),active)

$(TEST_IMAGE_DIR)/backup_good.bin: $(TEST_IMAGE_DIR)/active_dropcan.bin
	$(call COMPILE_TEST_IMAGE,backup_good,-DIMAGE_HELLO=0 -DIMAGE_PET=1 -DIMAGE_ARM=1 -DIMAGE_POLL=1,$(BACKUP_ORIGIN),backup)

$(TEST_IMAGE_DIR)/backup_bad.bin: $(TEST_IMAGE_DIR)/backup_good.bin
	$(call COMPILE_TEST_IMAGE,backup_bad,-DIMAGE_HELLO=0 -DIMAGE_PET=0 -DIMAGE_ARM=0 -DIMAGE_POLL=0,$(BACKUP_ORIGIN),backup)

test-bootloader: $(TEST_IMAGE_DIR)/backup_bad.bin
	PYTHONPATH="$(MAKEFILE_DIR)/host" $(PYTHON) "$(MAKEFILE_DIR)/host/test_bootloader.py"

install-cli:
	@command -v arduino-cli >/dev/null || { \
		echo "arduino-cli not found; install it first (see teensy/Makefile install-cli)"; \
		exit 1; \
	}
	arduino-cli config add board_manager.additional_urls $(RP2040_URL) || true
	arduino-cli core update-index
	arduino-cli core install rp2040:rp2040@$(CORE_VERSION)
	arduino-cli lib install RP2040PIO_CAN@$(LIB_VERSION)
	@command -v picocom >/dev/null || echo "Optional: sudo apt install -y picocom  (for make buildmon)"

# Copy a compiled UF2 over the filename arduino-cli upload looks up, then upload it.
define USB_UPLOAD
	rm -rf "$(USB_OUT)" && mkdir -p "$(USB_OUT)" && cp "$(BOOT_OUT)"/* "$(USB_OUT)/" && \
	uf2=$$(echo "$(USB_OUT)"/*.uf2) && payload=$(1) && cp $$payload "$$uf2" && \
	PORT_RESOLVED=$$($(RESOLVE_SERIAL_PORT)); \
	if [ -n "$$PORT_RESOLVED" ] && [ -e "$$PORT_RESOLVED" ]; then \
		echo "Uploading via serial $$PORT_RESOLVED ..."; \
		arduino-cli upload --fqbn $(FQBN) -p "$$PORT_RESOLVED" -l serial \
			--input-dir "$(USB_OUT)" "$(BOOT_SKETCH)"; \
	elif [ -d "/media/$$USER/RPI-RP2" ] || [ -d "/run/media/$$USER/RPI-RP2" ] || \
	     arduino-cli board list 2>/dev/null | grep -q 'UF2_Board[[:space:]]\+uf2conv'; then \
		echo "Uploading via UF2 bootloader (BOOTSEL / RPI-RP2) ..."; \
		arduino-cli upload --fqbn $(FQBN) -p UF2_Board -l uf2conv \
			--input-dir "$(USB_OUT)" "$(BOOT_SKETCH)"; \
	else \
		echo "No RP2040 found (no serial CDC and no RPI-RP2 UF2 volume)."; \
		echo "Plug in the board, or hold BOOT while plugging in, then retry."; \
		arduino-cli board list || true; \
		exit 1; \
	fi
endef

# Resolve a Waveshare RP2040 serial node to a real /dev/tty* path.
# arduino-cli does not accept /dev/serial/by-id symlinks.
define RESOLVE_SERIAL_PORT
	if [ -n "$(PORT)" ]; then \
		readlink -f "$(PORT)" 2>/dev/null || echo "$(PORT)"; \
	else \
		for link in /dev/serial/by-id/usb-Waveshare* \
		            /dev/serial/by-id/usb-*RP2040* \
		            /dev/serial/by-id/usb-Raspberry_Pi_Pico*; do \
			[ -e "$$link" ] || continue; \
			readlink -f "$$link"; \
			exit 0; \
		done; \
		arduino-cli board list 2>/dev/null | awk \
			'/waveshare_rp2040_zero/ { print $$1; exit }'; \
	fi
endef

# Flash the Active image through the Teensy. Does not write the bootloader.
flash: compile
	$(FLASH_SETUP)
	PYTHONPATH="$(MAKEFILE_DIR)/host" $(PYTHON) \
		"$(MAKEFILE_DIR)/host/flash_over_teensy.py" \
		--slot active $(FLASH_ARGS) $(if $(CAN_BUS),--bus "$(CAN_BUS)") "$(APP_OUT)"/*.bin

# Link a Backup image and flash that through the Teensy. The Active binary is linked for a different address.
flash-backup: stage-backup
	bash "$(MAKEFILE_DIR)/tools/compile_image.sh" "$(BACKUP_ORIGIN)" "$(SLOT_LENGTH)" "$(BACKUP_SKETCH)" "$(BACKUP_OUT)"
	$(FLASH_SETUP)
	PYTHONPATH="$(MAKEFILE_DIR)/host" $(PYTHON) \
		"$(MAKEFILE_DIR)/host/flash_over_teensy.py" \
		--slot backup $(FLASH_ARGS) $(if $(CAN_BUS),--bus "$(CAN_BUS)") "$(BACKUP_OUT)"/*.bin

# USB-flash the bootloader binary only. The application slots and metadata stay as they are.
bl-build: bl-compile
	@$(call USB_UPLOAD,$(BOOT_OUT)/*.uf2)

build:
	@$(MAKE) --no-print-directory flash

build-backup:
	@$(MAKE) --no-print-directory flash-backup

bl-buildmon:
	@$(MAKE) --no-print-directory bl-build
	@$(MAKE) --no-print-directory monitor

buildmon:
	@$(MAKE) --no-print-directory build
	@$(MAKE) --no-print-directory monitor

buildmon-backup:
	@$(MAKE) --no-print-directory build-backup
	@$(MAKE) --no-print-directory monitor

# --noreset: picocom drops DTR on exit, and that pulse reboots the RP2040.
# The bootloader's jump restarts USB, so this loop reconnects to the application.
monitor:
	@trap 'exit 0' INT TERM; \
	while true; do \
		PORT_RESOLVED=$$($(RESOLVE_SERIAL_PORT)); \
		if [ -z "$$PORT_RESOLVED" ] || [ ! -e "$$PORT_RESOLVED" ]; then \
			for d in /dev/ttyACM*; do \
				[ -e "$$d" ] || continue; \
				if udevadm info -q property -n "$$d" 2>/dev/null | grep -qiE 'ID_MODEL=.*(RP2040|Pico|Waveshare)|ID_VENDOR_ID=2e8a'; then \
					PORT_RESOLVED=$$d; \
					break; \
				fi; \
			done; \
		fi; \
		if [ -n "$$PORT_RESOLVED" ] && [ -e "$$PORT_RESOLVED" ]; then \
			echo "Connecting to $$PORT_RESOLVED..."; \
			picocom --nolock --noreset -b $(BAUD) "$$PORT_RESOLVED"; \
			echo "Disconnected."; \
		fi; \
		sleep 2; \
	done

clean:
	rm -rf "$(BIN_DIR)"
