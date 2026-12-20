# CarlOSC technical reference

[User manual](manual.md) · [Safety and installation](../README.md) · [Hardware checks](#first-power-on-checks)

| Topic | Contents |
| --- | --- |
| [Meter and front panel](meter.md) | Inputs, ranging, calibration, logging and button cycles |
| [Oscilloscope](scope.md) | Acquisition, triggering, analysis and decoding |
| [Signal generator](generator.md) | Waveforms, output control and sweeps |
| [Serial Debug](#carlosc-debug) | Optional ZT703S build, browser app and protocol |
| [Build and verify](#build-and-verify) | Toolchain, package format, recovery and diagnostics |
| [Engineering notes](bench.md) | Historical performance tests and clock experiments |
| [References](#references) | Hardware references and upstream sources |

Standard firmware builds exclude runtime USB. The ZT703S Debug build provides the binary Serial Debug protocol. The former SCPI bench builds have been retired. SCPI procedures in this reference require OpenOSC or a compatible historical bench image. Factory updates still use the ZOYI bootloader.

## CarlOSC Debug

Build the ZT703S Debug package with `make firmware-debug`. The output is `build/debug/ZOYI-703S-FW-V143.ZTK`. After the firmware boots, open **MENU → Misc → Serial Debug**. Serial Debug starts **Off** at each boot. Review the on-device safety warning and press **F1 ENABLE** to start the connection. Use Serial Debug only with separated extra-low voltage DC circuits. The circuit under test must stay at extra-low voltage in normal use and under a single fault, and must be electrically separated from mains and higher-voltage circuits. The connection can tie the instrument ground to the computer, and improper connections can cause shock, fire, or equipment damage. Galvanic isolation of the debug connection is recommended. These restrictions apply even when an isolator is used. Turn Serial Debug off with **MENU** again or restart the meter.

Open [CarlOSC Debug](../web/carlosc-debug.html) in desktop Chrome or Edge, choose **Connect Serial Debug**, confirm the safety notice, and select the meter's CDC port. **Demo** exercises the same browser protocol with simulated readings, captures, files, and diagnostics. The experimental firmware reserves USB workspace in AXI SRAM and caps scope records at 65,536 samples. If the browser stops sending requests for two seconds, the firmware switches off generator output started by the browser.

In Scope, press **Hold** or complete a **Single** capture, then choose **View full capture** to zoom and pan in the Scope chart or **Download full capture** to save the record. The .RAW file includes every captured ADC sample from the enabled channels, the sample interval, trigger position and per-channel calibration. The Debug build supports up to 65,536 points per channel, depending on acquisition mode. The browser downloads the held record in chunks using the same OSCRAW1 format as the device's RAW export. The transfer stops if the record changes or acquisition resumes. **Download visible CSV** exports the 256-point-per-channel live preview, including while the scope is running.

Open **Protocol decode** below the full capture to run the meter’s I²C, SPI, or UART decoder with browser-selected inputs and framing. The meter must still be holding the same raw record. Filter the event table, select a timestamp to jump to its sample on the waveform, or export the full event list as CSV. Event times are relative to the first sample.

Full-capture analysis also runs in the browser. Enable **CH1 − CH2** for a calibrated voltage difference or export both input channels and their difference as CSV. Time view has time and level cursors. **X–Y** plots CH1 horizontally and CH2 vertically. **FFT** uses a Hann window across the full capture or the last visible time window. Select a channel or the difference trace, set the frequency range, and use the peak marker and two frequency cursors. FFT amplitude is RMS dBV for calibrated voltage traces or dBFS for ADC codes. The current capture, its analysis controls and any decoder results remain available after disconnecting.

On the ZT703S, open **Impedance** in Serial Debug for a sweep or a **Single frequency** reading. Enter the fixture resistance, choose DAC sine or PWM, and set the number of averages. The meter uses its configured source-input and drive settings and applies matching probe calibration. Completed points appear as they arrive, with quality messages for skipped points. Keep a run as a reference to compare traces, or export the current and reference points to CSV. The firmware stops browser-started excitation on cancellation or after two seconds without requests.

**Diagnostics** shows an on-demand snapshot of uptime, first display timing, CPU and ADC clocks, scope record depth, meter packet counts, scope records, LCD frames, DMA faults and dropped blocks, and generator faults. The snapshot can be downloaded as JSON. The Device Files catalog lists up to 48 completed files across logs, screenshots, and captures.

In **Device Files**, **Download Calibration** requests a read-only snapshot of the scope gain and software-zero profiles and saves it as JSON. The schema-1 export uses the bench tool's `profiles.gain` and `profiles.zero` entries, each with an `active` flag and the corresponding schema-1 profile. A missing profile is represented by `active: false` and `profile: null`. Firmware supplies the device identity and factory calibration fingerprint. The `0x0F` request creates a single immutable snapshot and returns a file ID for the existing `0x0E` chunked read operation. Demo exports are marked as simulated.

### USB identity

| Field | Planned value |
| --- | --- |
| USB interface | CDC-ACM virtual serial port |
| Candidate VID/PID | `16C0:27DD` for bench evaluation |
| USB serial string | `m45software.com:CarlOSC-<device-id>`, where `<device-id>` is the MCU UID as 24 uppercase hexadecimal digits |
| Application protocol | CarlOSC Debug binary protocol with an identity and version handshake |

Objective Development lists `16C0:27DD` as a shared CDC-ACM pair and calls for host applications to match the USB serial prefix as well as the VID/PID. The Web Serial API exposes the VID/PID but omits the USB serial string. The browser prototype checks the instrument identity after opening the selected port. Confirm whether Objective Development accepts this handshake under its sharing rules before using the candidate pair in a release. [V-USB sharing rules](https://github.com/obdev/v-usb/blob/master/usbdrv/USB-IDs-for-free.txt) · [Web Serial port identity](https://developer.mozilla.org/en-US/docs/Web/API/SerialPort/getInfo)

The [board USB transport](../board/usb_transport.cpp) implements the prefixed serial string for CDC. The ZT703S Debug build uses the existing CDC bench VID/PID `0483:5740`. Serial Debug uses the [binary protocol documented in the app](../web/carlosc-debug.html#protocol-format).

### Protocol compatibility

The [Serial Debug v1 wire reference](../web/carlosc-debug.html#protocol-format) lists the frame format, opcodes, capture records, and decoder event flags. The full-capture commands (`0x11–0x12`) were added in 0.8.0-7, impedance (`0x13–0x15`) in 0.8.0-8, and held-capture decoding (`0x16`) in 0.8.0-9. Channel math, X–Y and FFT use the downloaded record in the browser.

## Build and verify

Requires GNU Make, a C++17 host compiler, Python 3, and Arm GNU Toolchain.

```sh
make test
make preview
make firmware
make firmware-200
make firmware-ztk
```

Use `ARM_PREFIX=/path/to/arm-none-eabi-` if the ARM toolchain is outside PATH. `make preview` writes PPM images in `build/` by running the firmware's renderer on synthetic meter packets.

To regenerate the text masks after changing a font or text size, install Pillow and freetype-py, then run `python3 tools/generate_text_rom.py`. The checked-in masks were generated with FreeType 2.13.2. Regular firmware builds use those masks directly.

`build/CarlOSC-ZT703S.OSC` is the experimental ZT703S application package. It uses the OpenOSC Recovery handoff at `0x08040400`, including Recovery's configured LCD clock. `build/CarlOSC-ZT703S.elf` retains symbols for bench debugging. The project has its own startup, keypad, packet stream, meter controller and RGB565 renderer.

### Standalone bench build

`make firmware-standalone` builds `build/CarlOSC-ZT703S-standalone.elf` and `build/CarlOSC-ZT703S-standalone.bin` from this checkout. The raw bench image places its vector table at `0x08020000`, above the factory bootloader and calibration sector. At boot it selects a 200 MHz core clock from the 25 MHz crystal and falls back to the 64 MHz internal oscillator if the transition fails. Both profiles give the panel a 20 MHz pixel clock. The in-application Recovery shortcut is disabled. [STM32H7B0 reference manual](https://www.st.com/resource/en/reference_manual/rm0455-stm32h7a37b3-and-stm32h7b0-value-line-_advanced-armbased-32bit-mcus-stmicroelectronics.pdf)

`make firmware-clock-bench` builds a fixed-clock ZT703S installer in `build/clock-bench`. Power on while holding **Left** for 64 MHz or **Right** for 100 MHz. A normal boot uses 200 MHz. The display shows MHz and FPS. The 100 MHz profile divides the same PLL used by the 200 MHz profile and keeps its voltage and flash timing. This allows a current comparison at the same brightness and with the same input signals.

`make check-clock-bench` verifies generator timer programming and startup and stop sequences in Cortex-M7 emulation. The 64, 100, and 200 MHz builds all programmed 100 Hz, 1 kHz, and 10 kHz DAC sine outputs and a 1 kHz 50% PWM output at their nominal frequencies. Each used 1,000 points per cycle for the 1 kHz sine. At 10 kHz the builds used 200, 250, and 625 points per cycle, respectively. The tests exercise timer and DMA setup. Output accuracy, waveform quality, and power draw require physical measurements.

The raw image supports debugger-assisted bring-up. Its flash range overlaps the installed Recovery bootloader on units that have one. The stock USB updater expects a model-specific `.ZTK` container. The manufacturer documents installing completed packages. `make firmware-ztk` checks the standalone image against its ELF and packages it for that updater. Boot, display operation and measurement behavior require hardware validation. [ZOYI USB update guide](https://zoyi.co.uk/smartblog/zoyi-zt-703s-firmware-update-insufficient-mem.html)

CarlOSC creates missing data directories on first save on a supported, writable FAT volume.

### Copying saved files from the factory FLASH drive

1. Save the screenshot or finish the meter session in CarlOSC, then turn off the meter.
2. Connect a USB data cable. Hold **F1** while powering on to enter the ZOYI factory updater.
3. When the meter shows **FLASH**, open the **FLASH** drive on the computer. Copy PNGs from `openosc/SCREENSHOTS/` and finished CSV logs from `openosc/LOGS/`.
4. Eject the drive, then restart the meter normally.

This path was verified on a ZT703S by opening a copied 320×240 PNG and parsing a completed meter CSV on Linux. If the updater shows **RAM**, its temporary drive cannot provide files saved in external flash.

### Screenshots

Hold **HOLD** for about 0.7 seconds to save a lossless PNG of the displayed screen to `/openosc/SCREENSHOTS/SHOTnnnn.PNG` on a writable Recovery disk. A short press performs the current screen's HOLD action on release. The file becomes visible after the save completes. Copy it from the [factory FLASH drive](technical-reference.md#copying-saved-files-from-the-factory-flash-drive). Screen saves share the disk writer with meter logs and scope exports. On standalone builds with split-bank bursts, the screenshot tail borrows the part of the split-burst buffer that streaming leaves free. A packed screenshot permits streaming and ordinary bursts. Split-bank bursts wait until the packed snapshot is consumed. A screenshot that needs the full uncompressed buffer pauses all burst acquisition until its pixels are staged for the disk writer.

To view a saved image on the ZT703S, open **MENU → Files & Logs → Screen Caps**. Use Up/Down to select an image and Left/Right to page through the list. Press **F1** or **MENU** to open it. The preview adds a red border and an exit hint over the image. Press **MODE** to close the viewer or **F4** to return to the list. The viewer supports 320×240 RGB PNGs and earlier 16-bit RGB565 or 24-bit BMP screenshots. Opening an image borrows the burst capture buffer until you leave the preview.

On a writable Recovery disk, press **F3 Delete** to remove the selected screenshot or **F2 Clear All** to remove the PNG and BMP files in the screenshot folder. Both require **F1** confirmation. Press **F4** during Clear All to stop after the current file.

### Downloading saved files from older USB bench firmware

Older standalone and CDC builds exposed a USB serial port while CarlOSC is running. A cyan **USB** beside the battery readout shows an active USB data connection, including with a data-only cable. The lightning bolt inside the battery shows charging. Plug in a USB data cable, finish any active save or recording, and close the on-device file browser. The following commands list files and copy one screenshot. Substitute the device port on your computer and a filename from the listing.

```sh
python -m pip install pyserial
python -m serial.tools.list_ports -v
python tools/device_files.py /dev/ttyACM0 list
python tools/device_files.py /dev/ttyACM0 get SCREENSHOTS/SHOT0000.PNG scope.png
```

On Windows use the listed port, such as `COM4`. On macOS use the listed `/dev/cu.usbmodem…` port. You can limit the listing to `SCREENSHOTS`, `LOGS`, `CAPTURES`, `DECODE`, or `FRA`. A successful download replaces the named local file. If the instrument reports a read error or the cable disconnects, the previous local file is preserved.

### Factory ZTK format

The seven ZT703S update files examined (1.3.8, 1.3.9, 1.4.2, 1.4.9 RU, 1.5.7, 1.6.12 and 1.6.27) have the following outer header. The length covers the encoded bytes immediately after the header. [Manufacturer download directory](https://zoyi.co.uk/content/4-manuals-downloads) · [Earlier stock packages](https://github.com/nvarona/ZT-703S)

| Offset | Bytes | Observed value |
| --- | --- | --- |
| 0 | 4 | Little-endian encoded payload length, divisible by eight in every sample |
| 4 | 4 | Factory CRC-16 stored as a little-endian 32-bit word |
| 8 | 8 | ASCII `OSC7EF91` |

The model tag supplies the block key. The payload uses independent eight-byte blocks with erased-flash (`FF`) padding. Its DES variant reads bits LSB-first within each wire byte and substitution output, changes one entry in PC-2 and two substitution values, and omits the final half exchange. OpenOSC’s packager served as a behavioral reference. CarlOSC implements the transform locally using Python’s standard library. The standard substitution values come from FIPS 46-3. The variant tables and CRC lookup were checked against a public factory block (SHA-256 `f5ca6110025493630f9337b96c9518f6d522f430dcb0bf00249031aa2debcc9d`, CRC lookup at file offset `0x10A94`, PC-2 at `0x10C8C`, substitutions at `0x10CBC`). Neither source is needed at build or installation time. [NIST FIPS 46-3](https://csrc.nist.gov/pubs/fips/46-3/final) · [Factory backup](https://github.com/shpegun60/zt-703s-backups) · [OpenOSC format reference](https://github.com/bve/OpenOSC/blob/main/scripts/bin_to_ztk.py)

The loader checksum starts at `0xF00F` and uses reflected polynomial `0x8408`. It covers offsets 1 up to the low 16 bits of the padded length (exclusive), then one lookup byte indexed by application byte 5. This leaves most of a large image outside the factory check. The CarlOSC build decodes its package and compares every byte against the linked application plus padding before publishing the file.

All seven stock files listed above reproduced byte for byte after decoding and repacking. For the manufacturer’s v1.6.27 file the decoded application, including padding, has SHA-256 `8bc48c8f3fc2a65648b212161449090520ed3638922bbb91d8c1eb0ddd96825c`. These commands repeat the stock comparison and check a new CarlOSC package against its binary. [ZOYI v1.6.27 download](https://drive.google.com/file/d/1-rQS6WvBGIkUePWttbxsTHmDmD6qNtW9/view)

```sh
python3 tools/ztk.py ZOYI-703S-FW-V1.6.27.ZTK --verify-stock-v1627
python3 tools/ztk.py ZOYI-703S-FW-V1.6.27.ZTK --unpack stock-padded.bin
python3 tools/ztk.py stock-padded.bin --pack repacked.ZTK
cmp ZOYI-703S-FW-V1.6.27.ZTK repacked.ZTK
make firmware-ztk
python3 tools/ztk.py build/ZOYI-703S-FW-V143.ZTK --compare-bin build/CarlOSC-ZT703S-standalone.bin
```

### ZT703S hardware revisions

CarlOSC uses one ZT703S board layout for the LCD, keys, power latch and analog front end. The firmware can identify the factory calibration record (Compact, Long, MKR or ambiguous) and query external serial flash. Neither identifies a PCB revision or proves a different pinout compatible. A replacement external flash part with a new manufacturer or device type can be used when its JEDEC density and SFDP tables agree and advertise the commands CarlOSC uses. Known legacy parts retain their existing read path. Writes require confirmed geometry.

For a unit with independently established internal flash capacity, run `make check-firmware FLASH_KIB=<capacity-in-KiB>`. The check includes space occupied below the linked image. It prints the minimum contiguous extent for each image and fails on the first one that exceeds the supplied capacity. To check just the standalone image after building, run `python3 tools/check_firmware.py --flash-kib 1024 build/CarlOSC-ZT703S-standalone.bin` (example for a confirmed 1 MiB unit). The option checks local files. It cannot identify a connected unit or establish that its flash is programmable.

### First power-on checks

**Confirm the flash capacity of the individual instrument before programming it.** ST specifies 128 KiB of internal program flash for the STM32H7B0VB. Starting at `0x08000000`, that capacity ends at `0x0801FFFF`. The standalone image **starts at the next byte**, `0x08020000`. A teardown of PCB revision 2.2 reports 2 MiB available. The board revision and populated MCU therefore matter. [STM32H7B0VB device specification](https://www.st.com/en/microcontrollers-microprocessors/stm32h7b0vb.html) · [PCB v2.2 teardown notes](https://github.com/kmikl/open-zt703/blob/main/Notes/PCB_v2.2.md)

Record the board revision and MCU marking. Use a read-only SWD connection to identify the stock vectors and compare readbacks across the full proposed application range with the known stock contents where available. Blank or mirrored memory is inconclusive. Establish the actual programmable extent and a working way back to stock before writing. Keep a copy of the original internal flash, including the first 128 KiB and factory calibration, and back up user files before the bench session.

Run `make check-firmware` with the Arm toolchain. It checks the reset entry and every interrupt vector against the ELF and device header, checks startup memory ranges and stack reservation, and compares each Recovery package payload with its linked binary. For the standalone build it prints the raw image length and start address. Actual stack usage and peripheral timing require a running board.

With the Unicorn 2.1 Python package installed in your build environment, `make check-boot` runs the standalone binary on an emulated Cortex-M7. It starts from the reset vector on a cold reset and three simulated loader handoffs. Each must reach a populated frame at the LCD controller’s programmed address and accept a sample meter packet through the linked UART interrupt vector. The test also injects crystal, voltage-scaling, PLL-lock and clock-switch failures and checks that the display and meter UART start on the 64 MHz fallback. The model supplies clock-ready flags and synthetic ticks. A physical board is needed to observe the panel and measure timing and accuracy.

| Bench check | What to look for |
| --- | --- |
| Cold power-on, then restart | With the inputs disconnected and generator output off, the power latch holds after releasing the button. The 320 × 240 meter screen appears on both starts. MENU opens Meter Setup and F4 returns to the reading. |
| Factory updater | With the instrument off, hold **F1** at power-on to enter the factory bootloader. Check that its update drive appears. |
| Meter | Apply a known low DC voltage to the voltage input. Verify sign, decimal position and settled value against the reference. Remove the source, select resistance, and check a known loose resistor and then open leads. HOLD should freeze the displayed value and release it on the next press in Manual hold mode. |
| Scope | Apply a known low-voltage 1 kHz reference to CH1 and then CH2. Verify triggering, period near 1 ms, amplitude against the reference and response to HOLD and timebase changes. |
| Saved files | Save a screenshot. Open it in **MENU → Files & Logs → Screen Caps**, then power cycle and verify the saved image still opens. |

### Reset diagnostics and crash log

When the display is available after an unexpected restart, **F1 Confirm** dismisses the startup notice. Acknowledging the notice keeps the diagnostic record available. During the first external flash probe, CarlOSC polls a busy chip every 5 ms for up to 3 seconds. A chip that becomes ready within the deadline follows normal startup. A timeout or an unreadable or unsupported chip produces a storage notice. Later mount attempts return promptly.

CarlOSC records the most recent CPU fault, core or display clock failure, or watchdog reset in a 64-byte reserved area at the top of SRAM4. With an SWD debugger attached, use `x/16wx 0x38007fc0` in GDB. The words are signature (`0x43525231`), current entry RCC reset flags, current stage, issue, failed stage, failure reset flags, exception number, CFSR, HFSR, MMFAR, BFAR, confirmation pending, awaiting next reset, crash log offset, stacked PC, and stacked LR. PC and LR are zero when a valid hardware fault frame could not be read. Resolve a captured PC against the ELF from that exact build with `arm-none-eabi-addr2line -fC -e build/CarlOSC-ZT703S-standalone.elf 0xADDRESS`. Issue values 1–4 denote CPU exception, core clock, display clock, and watchdog. Stage values 0–7 denote startup, core clock, board setup, display clock, storage, meter, display, and running. For an exception, interpret MMFAR and BFAR only when their valid bits are set in CFSR. A watchdog report contains the last recorded stage and reset flags. Reset flags reflect what the loader left in RCC when CarlOSC entered. For bench validation, compare a deliberate software reset with a watchdog reset. The emulator uses the RSR offset from the ST device header (0x130), while the RM0455 Rev 13 register description lists 0x0D0. Power loss, brownout, or a loader overwriting this RAM can clear a pending report. Failures before CarlOSC installs its fault vector can escape capture.

After the first frame, a boot with supported writable FAT storage appends the retained crash to `/openosc/LOGS/CRASH.LOG`. Each line contains the reason, stage, and hexadecimal register values. The offset retained in RAM lets the next working boot resume the same entry after an interrupted write. With unavailable storage the latest crash remains available over SWD until that RAM is lost or a newer crash replaces it.

### Install, update, or return to stock

For the standalone build, follow the [single-file factory USB procedure](../README.md#install-or-update). The following steps use the alternate Recovery-based builds.

1. From stock firmware, power on while holding **F1**. In factory USB update mode, copy the ZT703S OpenOSC Recovery `.ZTK` to the drive's `firmware` folder. Once Recovery is installed, use its updater for subsequent CarlOSC application changes. [OpenOSC v0.22.7 release](https://github.com/bve/OpenOSC/releases/tag/v0.22.7)
2. In Recovery, copy the CarlOSC `.OSC` to `/openosc/UPDATE/`. Select **Update Firmware**, choose the file, and confirm with **F3**. Recovery validates the image before installing it.
3. To enter the installed Recovery loader for another update, hold **F2** while powering on.

To return to stock, use factory USB update mode and the manufacturer's official `.ZTK` for the ZT703S. That updater replaces the installed Recovery and application. First install, on-device Recovery entry, and rollback still need physical verification.

To check an application package before installing it, run `python3 tools/package.py --check build/CarlOSC-ZT703S.OSC`. For a physical update check, capture an SWD readback starting at `0x08040000` with at least as many bytes as the `.OSC` file. Add `--readback application.bin` to compare the committed header and payload against the package. For the same instrument, add `--factory-before factory-before.bin --factory-after factory-after.bin` to compare the full 128 KiB factory blocks before and after the update, including the factory calibration. The tool uses local files and reports the first differing application address if the readback fails.

`make firmware-200` also builds `build/CarlOSC-ZT703S-200.OSC`. This bench image keeps the existing 200 MHz clock when the OpenOSC Recovery handoff matches the supported PLL1, voltage and bus settings. Otherwise it boots on HSI like the standard image. The LCD keeps Recovery's independent 20 MHz clock, and the meter UART and internal temperature ADC keep their HSI clocks. On the 200 MHz profile, Scope adds **5 µs/div** and **2 µs/div**, which plan **7.41 MS/s** and **18.18 MS/s per channel**. At 2 µs/div the DMA queue holds about 1.8 ms of completed data. When the front end is already ready, fast timebase changes can rearm after the ADC pipeline settles within the same service pass. Use the ELF's `carlosc_timing.coreHz` and ADC counters to confirm the active profile and capture plan. The clock handoff and faster acquisition still need physical verification.

## References

- [ZT703S user manual](https://www.bulcomp-eng.com/datasheet/ZOYI%20ZT-703S%20-%20User%20Manual.pdf), especially the physical panel and key descriptions on printed pages 3 and 7.
- [OpenOSC](https://github.com/bve/OpenOSC/tree/aced1490eb6757959a54a812f844139559851413) for ZT703S pin assignments, DTM0660 protocol behavior, a captured overload test packet, LCD timings, and Recovery compatibility.
- Original CarlOSC source is covered by [MPL 2.0](../LICENSE). See [third-party notices](../THIRD_PARTY_NOTICES.md). Arm CMSIS-Core and ST device headers in `vendor/cmsis` retain their notices and licenses.
- [IBM Plex](https://github.com/IBM/plex) is distributed under the SIL Open Font License in `vendor/fonts/OFL.txt`.
- [FatFs R0.16 with patch 2](https://github.com/bve/OpenOSC/tree/36d80f2/vendor/fatfs) for the read-only FAT reader. Its license notice is included in the vendor source.
- The retained USB serial and USBTMC sources use [ST USB Device middleware v2.11.7](https://github.com/STMicroelectronics/stm32-mw-usb-device/tree/49f3818f31f5f227e5956a21f42bd87ffc28698f) under SLA0044 and [ST STM32H7 HAL v1.11.5](https://github.com/STMicroelectronics/stm32h7xx-hal-driver/tree/57ed86b4c358e2333a71fd895b17f1ccdb68739e) under BSD-3-Clause. The USB Device core files match ST upstream. The HAL has CarlOSC changes for nonblocking device-mode startup and bounded reset and FIFO waits. For the original terms, see [USB Device license](../vendor/st_usb/LICENSE-USBD.md) and [HAL license](../vendor/st_usb/LICENSE-HAL.md).
