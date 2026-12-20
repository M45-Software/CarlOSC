# SPDX-License-Identifier: MPL-2.0
ARM_PREFIX ?= arm-none-eabi-
CXX ?= c++
HOST_FLAGS = -std=c++17 -O2 -Wall -Wextra -Werror -Isrc -Ivendor/fatfs
ZLIB_FLAGS = -Ivendor/zlib/src -DZ_SOLO -DNO_GZIP
ARM_FLAGS = -mcpu=cortex-m7 -mthumb -mfloat-abi=soft -Os -ffunction-sections -fdata-sections
ARM_CXX_FLAGS = $(ARM_FLAGS) -std=c++17 -Wall -Wextra -Werror -fno-exceptions -fno-rtti -fno-unwind-tables -fno-asynchronous-unwind-tables -fno-threadsafe-statics -fno-tree-loop-distribute-patterns -MMD -MP -Isrc -Ivendor/fatfs -isystem vendor/cmsis
FAT_HEADERS = vendor/fatfs/ff.h vendor/fatfs/ffconf.h vendor/fatfs/diskio.h
# The release builds omit runtime USB. Host tests also cover the retired SCPI protocol.
HOST_TEST_PROTOCOL = src/scpi_instrument.cpp src/usb_tmc.cpp src/usb_cdc.cpp
COMMON = src/awg_storage.cpp src/nor_write_batch.cpp src/meter.cpp src/meter_session.cpp src/meter_log.cpp src/meter_log_view.cpp src/type_k.cpp src/calibration.cpp src/scope_trigger.cpp src/scope_measurements.cpp src/scope_disk_export.cpp src/spectrum.cpp src/trace_interpolation.cpp src/serial_decode.cpp src/frequency_counter.cpp src/generator.cpp src/scope.cpp src/screen.cpp
HEADERS = src/awg_storage.hpp src/timing.hpp $(FAT_HEADERS) src/meter.hpp src/type_k.hpp src/calibration.hpp src/adc_record.hpp src/scope_trigger.hpp src/scope_measurements.hpp src/spectrum.hpp src/trace_interpolation.hpp src/serial_decode.hpp src/frequency_counter.hpp src/generator.hpp src/scope.hpp src/screen.hpp src/text_rom.inc
HEADERS += src/power.hpp src/battery.hpp src/preferences.hpp src/nor_preferences.hpp
HEADERS += src/meter_session.hpp src/meter_log.hpp src/meter_log_settings.hpp src/meter_log_view.hpp src/meter_preferences.hpp src/nor_write_batch.hpp
COMMON += src/capture_browser.cpp src/scope_navigation.cpp
HEADERS += src/scope_disk_export.hpp src/scope_raw_export.hpp src/capture_browser.hpp src/scope_preferences.hpp
COMMON += src/screenshot.cpp src/screenshot_viewer.cpp
HEADERS += src/screenshot.hpp src/screenshot_viewer.hpp src/crc32.hpp src/zlib_workspace.hpp
HEADERS += src/instrument_navigation.hpp src/arrow_pad.hpp src/help.hpp
HEADERS += src/storage_recovery.hpp src/version.hpp
HOST_TEST_PROTOCOL_HEADERS = src/scpi_instrument.hpp src/usb_tmc.hpp src/usb_cdc.hpp src/usb_controller.hpp
ZLIB_SOURCES = adler32 inflate inffast inftrees deflate trees zutil
ZLIB_HEADERS = $(wildcard vendor/zlib/src/*.h)
HOST_ZLIB = $(addprefix build/host/zlib/,$(addsuffix .o,$(ZLIB_SOURCES)))
ARM_ZLIB = $(addprefix build/arm/vendor/zlib/,$(addsuffix .o,$(ZLIB_SOURCES)))
FIRMWARE_OBJECTS = $(patsubst %.cpp,build/arm/%.o,$(COMMON) board/zt703s.cpp board/startup.cpp) build/arm/board/vectors.o build/arm/vendor/fatfs/ff.o build/arm/vendor/fatfs/ffunicode.o $(ARM_ZLIB)

FIRMWARE_200_OBJECTS = $(filter-out build/arm/board/zt703s.o,$(FIRMWARE_OBJECTS)) build/arm/board/zt703s-200.o

FIRMWARE_280_OBJECTS = $(filter-out build/arm/board/zt703s.o,$(FIRMWARE_OBJECTS)) build/arm/board/zt703s-280.o
FIRMWARE_280_FAST_OBJECTS = $(filter-out build/arm/board/zt703s.o,$(FIRMWARE_OBJECTS)) build/arm/board/zt703s-280-fast.o
FIRMWARE_360_OBJECTS = $(filter-out build/arm/board/zt703s.o,$(FIRMWARE_OBJECTS)) build/arm/board/zt703s-360.o
STANDALONE_OBJECTS = $(filter-out build/arm/board/zt703s.o,$(FIRMWARE_OBJECTS))
RECOVERY_OBJECTS = $(STANDALONE_OBJECTS)
DEBUG_USB_FLAGS = -DCARLOSC_USB_BENCH -DCARLOSC_USB_CDC -DCARLOSC_USB_DEBUG
DEBUG_ELF = build/CarlOSC-ZT703S-debug.elf
DEBUG_OBJECTS = $(filter-out build/arm/board/vectors.o,$(STANDALONE_OBJECTS)) \
    build/arm/board/vectors-debug.o build/arm/src/scpi_instrument.o build/arm/src/usb_cdc-debug.o \
    $(patsubst %.c,build/arm/%.o,$(wildcard vendor/st_usb/*.c))
STANDALONE_ELFS = build/CarlOSC-ZT703S-standalone.elf
STANDALONE_ELFS += build/CarlOSC-ZT703S-clock-bench.elf
STANDALONE_BINS = $(STANDALONE_ELFS:.elf=.bin)
STANDALONE_BOARD_FLAGS = -DCARLOSC_STANDALONE -DCARLOSC_SCOPE_BURST
RECOVERY_ELFS = build/CarlOSC-ZT703S-recovery.elf
RECOVERY_BINS = $(RECOVERY_ELFS:.elf=.bin)
RECOVERY_BOARD_FLAGS = -DCARLOSC_STANDALONE -DCARLOSC_RECOVERY_ONLY
FIRMWARE_NAMES = CarlOSC-ZT703S CarlOSC-ZT703S-200 CarlOSC-ZT703S-280 CarlOSC-ZT703S-280-fast CarlOSC-ZT703S-360

.PHONY: all firmware firmware-standalone firmware-200 firmware-280 firmware-280-fast firmware-360 test preview screenshots check-screenshots clean
all: test firmware
.PHONY: check-firmware check-boot firmware-ztk firmware-recovery
.PHONY: firmware-clock-bench check-clock-bench firmware-debug
check-boot: $(STANDALONE_BINS) $(RECOVERY_BINS)
	python3 tools/check_boot.py --nm "$(ARM_PREFIX)nm" $<
	python3 tools/check_boot.py --nm "$(ARM_PREFIX)nm" --recovery standalone build/CarlOSC-ZT703S-recovery.bin
check-firmware: $(STANDALONE_BINS) $(RECOVERY_BINS) $(addprefix build/,$(addsuffix .OSC,$(FIRMWARE_NAMES)))
	python3 tools/check_firmware.py --nm "$(ARM_PREFIX)nm" $(if $(FLASH_KIB),--flash-kib "$(FLASH_KIB)") $^
firmware: build/CarlOSC-ZT703S.OSC
firmware-standalone: build/CarlOSC-ZT703S-standalone.bin
firmware-ztk: build/ZOYI-703S-FW-V143.ZTK
firmware-clock-bench: build/clock-bench/ZOYI-703S-FW-V143.ZTK
firmware-debug: build/debug/ZOYI-703S-FW-V143.ZTK
build/debug/ZOYI-703S-FW-V143.ZTK: build/CarlOSC-ZT703S-debug.bin tools/ztk.py tools/ztk_codec.py tools/check_firmware.py
	@mkdir -p $(@D)
	python3 tools/check_firmware.py --debug-usb --nm "$(ARM_PREFIX)nm" $(if $(FLASH_KIB),--flash-kib "$(FLASH_KIB)") $<
	python3 tools/ztk.py $< --pack $@
check-clock-bench: build/CarlOSC-ZT703S-clock-bench.bin
	python3 tools/check_boot.py --nm "$(ARM_PREFIX)nm" --clock-bench $<
build/clock-bench/ZOYI-703S-FW-V143.ZTK: build/CarlOSC-ZT703S-clock-bench.bin tools/ztk.py tools/ztk_codec.py tools/check_firmware.py
	@mkdir -p $(@D)
	python3 tools/check_firmware.py --nm "$(ARM_PREFIX)nm" $<
	python3 tools/ztk.py $< --pack $@
build/ZOYI-703S-FW-V143.ZTK: build/CarlOSC-ZT703S-standalone.bin tools/ztk.py tools/ztk_codec.py tools/check_firmware.py
	python3 tools/check_firmware.py --nm "$(ARM_PREFIX)nm" $<
	python3 tools/ztk.py $< --pack $@
firmware-recovery: build/CarlOSC-Recovery-ZT703S.ZTK
build/CarlOSC-Recovery-ZT703S.ZTK: build/CarlOSC-ZT703S-recovery.bin tools/ztk.py tools/ztk_codec.py tools/check_firmware.py
	python3 tools/check_firmware.py --nm "$(ARM_PREFIX)nm" $<
	python3 tools/ztk.py $< --pack $@
	# Fit the factory RAM drive with room for the filesystem and update folder.
	test "$$(wc -c < $@)" -le $$((512 * 1024))
firmware-200: build/CarlOSC-ZT703S-200.OSC
firmware-280: build/CarlOSC-ZT703S-280.OSC
firmware-280-fast: build/CarlOSC-ZT703S-280-fast.OSC
firmware-360: build/CarlOSC-ZT703S-360.OSC
test: build/test
	./build/test
	python3 -m unittest discover -s tests -p test_ztk.py
	python3 tools/generate_type_k_table.py
.PHONY: simulator
simulator: build/carlosc-simulator
	./build/carlosc-simulator

build/carlosc-simulator: desktop/simulator.cpp desktop/signals.hpp $(COMMON) $(HEADERS) build/host/fatfs/ff.o build/host/fatfs/ffunicode.o $(HOST_ZLIB)
	$(CXX) $(HOST_FLAGS) $(ZLIB_FLAGS) $$(pkg-config --cflags gtk+-3.0) $(filter %.cpp %.o,$^) $$(pkg-config --libs gtk+-3.0) -o $@

preview: build/preview
	./build/preview build
screenshots: build/preview
	python3 tools/update_ui_screenshots.py
check-screenshots: build/preview
	python3 tools/update_ui_screenshots.py --check
build/test: tests/test.cpp tests/fixtures.hpp $(COMMON) $(HOST_TEST_PROTOCOL) $(HEADERS) $(HOST_TEST_PROTOCOL_HEADERS) build/host/fatfs/ff.o build/host/fatfs/ffunicode.o $(HOST_ZLIB)
	@mkdir -p $(@D)
	$(CXX) $(HOST_FLAGS) $(ZLIB_FLAGS) $(filter %.cpp %.o,$^) -o $@
build/preview: tests/preview.cpp tests/fixtures.hpp $(COMMON) $(HEADERS) build/host/fatfs/ff.o build/host/fatfs/ffunicode.o $(HOST_ZLIB)
	@mkdir -p $(@D)
	$(CXX) $(HOST_FLAGS) $(ZLIB_FLAGS) $(filter %.cpp %.o,$^) -o $@
build/host/zlib/%.o: vendor/zlib/src/%.c $(ZLIB_HEADERS)
	@mkdir -p $(@D)
	$(CC) -std=c11 -O2 $(ZLIB_FLAGS) -c $< -o $@
build/arm/vendor/zlib/%.o: vendor/zlib/src/%.c $(ZLIB_HEADERS)
	@mkdir -p $(@D)
	$(ARM_PREFIX)gcc $(ARM_FLAGS) -std=c11 $(ZLIB_FLAGS) -c $< -o $@
build/host/fatfs/%.o: vendor/fatfs/%.c $(FAT_HEADERS)
	@mkdir -p $(@D)
	$(CC) -std=c11 -O2 -c $< -o $@
build/arm/vendor/fatfs/%.o: vendor/fatfs/%.c $(FAT_HEADERS)
	@mkdir -p $(@D)
	$(ARM_PREFIX)gcc $(ARM_FLAGS) -std=c11 -c $< -o $@
.PHONY: FORCE
build/firmware-revision.hpp: FORCE
	@mkdir -p $(@D)
	@revision=$$(git rev-parse --short=8 HEAD 2>/dev/null || true); \
	if [ -n "$$revision" ] && ! git diff --no-ext-diff --quiet HEAD --; then revision="$$revision+"; fi; \
	printf '#define CARLOSC_REVISION "%s"\n' "$$revision" > $@.tmp; \
	if cmp -s $@.tmp $@; then rm -f $@.tmp; else mv -f $@.tmp $@; fi

build/arm/src/screen.o: ARM_SOURCE_FLAGS = -include build/firmware-revision.hpp
build/arm/src/screen.o: build/firmware-revision.hpp
build/arm/%.o: %.cpp
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) $(ARM_SOURCE_FLAGS) -c $< -o $@
build/arm/board/zt703s-clock-bench.o: MODEL_FLAGS = -DCARLOSC_CLOCK_BENCH
build/arm/board/zt703s-standalone.o build/arm/board/zt703s-clock-bench.o: board/zt703s.cpp Makefile
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) $(STANDALONE_BOARD_FLAGS) $(MODEL_FLAGS) -c $< -o $@
build/arm/board/zt703s-recovery.o: board/zt703s.cpp Makefile
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) $(RECOVERY_BOARD_FLAGS) $(MODEL_FLAGS) -c $< -o $@
build/arm/board/zt703s-debug.o: board/zt703s.cpp Makefile
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) $(STANDALONE_BOARD_FLAGS) $(DEBUG_USB_FLAGS) -c $< -o $@
build/arm/src/usb_cdc-debug.o: src/usb_cdc.cpp Makefile
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) -DCARLOSC_USB_DEBUG -c $< -o $@
build/arm/board/usb-703s-debug.o: board/usb_transport.cpp Makefile
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(DEBUG_USB_FLAGS) -DSTM32H7B0xx -isystem vendor/st_usb -c $< -o $@
build/arm/vendor/st_usb/%.o: vendor/st_usb/%.c Makefile
	@mkdir -p $(@D)
	$(ARM_PREFIX)gcc $(ARM_FLAGS) -std=c11 -MMD -MP -DSTM32H7B0xx -isystem vendor/cmsis -Ivendor/st_usb -c $< -o $@
build/arm/board/vectors-debug.o: board/vectors.S Makefile
	@mkdir -p $(@D)
	$(ARM_PREFIX)gcc $(ARM_FLAGS) $(DEBUG_USB_FLAGS) -c $< -o $@
build/arm/board/zt703s-200.o: board/zt703s.cpp
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) -DCARLOSC_KEEP_RECOVERY_CLOCK -DCARLOSC_SCOPE_BURST -c $< -o $@
build/arm/board/zt703s-280.o: board/zt703s.cpp
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) -DCARLOSC_KEEP_RECOVERY_CLOCK -DCARLOSC_SCOPE_BURST -DCARLOSC_BENCH_CLOCK_280 -c $< -o $@
build/arm/board/zt703s-280-fast.o: board/zt703s.cpp
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) -DCARLOSC_KEEP_RECOVERY_CLOCK -DCARLOSC_SCOPE_BURST -DCARLOSC_BENCH_CLOCK_280 -DCARLOSC_FAST_ADC_280 -c $< -o $@
build/arm/board/zt703s-360.o: board/zt703s.cpp
	@mkdir -p $(@D)
	$(ARM_PREFIX)g++ $(ARM_CXX_FLAGS) $(ZLIB_FLAGS) -DCARLOSC_KEEP_RECOVERY_CLOCK -DCARLOSC_SCOPE_BURST -DCARLOSC_BENCH_CLOCK_360 -c $< -o $@
build/arm/%.o: %.S
	@mkdir -p $(@D)
	$(ARM_PREFIX)gcc $(ARM_FLAGS) -c $< -o $@
build/CarlOSC-ZT703S.elf: $(FIRMWARE_OBJECTS)
build/CarlOSC-ZT703S-standalone.elf: build/arm/board/zt703s-standalone.o
build/CarlOSC-ZT703S-clock-bench.elf: build/arm/board/zt703s-clock-bench.o
$(STANDALONE_ELFS): $(STANDALONE_OBJECTS)
build/CarlOSC-ZT703S-recovery.elf: build/arm/board/zt703s-recovery.o
$(RECOVERY_ELFS): $(RECOVERY_OBJECTS)
$(DEBUG_ELF): build/arm/board/zt703s-debug.o build/arm/board/usb-703s-debug.o \
    $(DEBUG_OBJECTS)
$(STANDALONE_ELFS) $(RECOVERY_ELFS) $(DEBUG_ELF): LINK_FLAGS = -Wl,--defsym,application_start=0x08020000
build/CarlOSC-ZT703S-200.elf: $(FIRMWARE_200_OBJECTS)
build/CarlOSC-ZT703S-280.elf: $(FIRMWARE_280_OBJECTS)
build/CarlOSC-ZT703S-280-fast.elf: $(FIRMWARE_280_FAST_OBJECTS)
build/CarlOSC-ZT703S-360.elf: $(FIRMWARE_360_OBJECTS)
$(addprefix build/,$(addsuffix .elf,$(FIRMWARE_NAMES))) $(STANDALONE_ELFS) $(RECOVERY_ELFS) $(DEBUG_ELF): board/zt703s.ld
	$(ARM_PREFIX)g++ $(ARM_FLAGS) -nostartfiles --specs=nosys.specs -Wl,--gc-sections,-Map=$(@:.elf=.map) $(LINK_FLAGS) -Tboard/zt703s.ld $(filter %.o,$^) -o $@
	$(ARM_PREFIX)size $@
$(addprefix build/,$(addsuffix .bin,$(FIRMWARE_NAMES))) $(STANDALONE_BINS) $(RECOVERY_BINS) $(DEBUG_ELF:.elf=.bin): %.bin: %.elf
	$(ARM_PREFIX)objcopy -O binary $< $@
build/CarlOSC-ZT703S-200.OSC: PACKAGE_FLAGS = --variant "200 MHz bench"
build/CarlOSC-ZT703S-280.OSC: PACKAGE_FLAGS = --variant "280 MHz bench"
build/CarlOSC-ZT703S-280-fast.OSC: PACKAGE_FLAGS = --variant "280 MHz fast"
build/CarlOSC-ZT703S-360.OSC: PACKAGE_FLAGS = --variant "360 MHz bench"
$(addprefix build/,$(addsuffix .OSC,$(FIRMWARE_NAMES))): %.OSC: %.bin tools/package.py src/version.hpp
	python3 tools/package.py $< $@ $(PACKAGE_FLAGS)
clean:
	rm -rf build
-include $(sort $(FIRMWARE_OBJECTS:.o=.d) build/arm/board/zt703s-standalone.d build/arm/board/zt703s-clock-bench.d build/arm/board/zt703s-recovery.d $(FIRMWARE_200_OBJECTS:.o=.d) $(FIRMWARE_280_OBJECTS:.o=.d) $(FIRMWARE_280_FAST_OBJECTS:.o=.d) $(FIRMWARE_360_OBJECTS:.o=.d))
-include $(filter-out $(STANDALONE_OBJECTS:.o=.d),$(DEBUG_OBJECTS:.o=.d)) \
    build/arm/board/zt703s-debug.d build/arm/board/usb-703s-debug.d
