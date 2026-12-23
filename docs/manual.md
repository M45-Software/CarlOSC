# CarlOSC user manual

> [!WARNING]
> **Experimental firmware.** Read the [warnings and installation checks](../README.md) before connecting equipment or programming a meter. Use only on isolated, current-limited, extra-low-voltage bench circuits. Never use this firmware on mains or to verify absence of voltage.

[Front panel](#front-panel) · [Multimeter](#multimeter) · [Oscilloscope](#oscilloscope) · [Signal generator](#signal-generator) · [Impedance](#impedance-bench) · [Files and settings](#files-and-settings)

[Install or update](#install-or-update) · [Recovery](#carlosc-recovery-for-zt703s) · [Desktop simulator](#desktop-simulator) · [Build and maintain](#build-and-maintain)

## Install or update

Follow the [ZT703S installation steps](../README.md#install-or-update). The factory updater handles installation. With the meter disconnected from the circuit, you can also use its **FLASH** drive to [copy saved files](technical-reference.md#copying-saved-files-from-the-factory-flash-drive).

### CarlOSC Recovery for ZT703S

**Formatting is destructive.** Back up any readable files and calibration before proceeding. Recovery replaces the application temporarily. It cannot restore erased user data or repair a damaged bootloader.

Build with `make firmware-recovery`. Rename `build/CarlOSC-Recovery-ZT703S.ZTK` to `ZOYI-703S-FW-V143.ZTK`. Disconnect all leads and open the factory updater by holding **F1** at power-on. Copy the renamed file to the drive’s `firmware` folder. Recovery fits on the updater’s **RAM** drive.

Press **F1** to open the format confirmation, then hold **F1** until formatting begins. This erases saved files, user calibration, and sessions from external storage. Factory calibration stays intact. Wait for **FORMAT COMPLETE**, power off with **F4**, then hold **F1** at startup. When the updater shows **FLASH**, copy the regular CarlOSC installer to its `firmware` folder.

Press **F2 Flash Info** on the Recovery home screen for the MCU ID and flash-size register, external flash capacity and JEDEC ID, and any formatting blocker. This page reads hardware identification only. The MCU register alone cannot establish the unit's programmable capacity.

A ZT703S bench test confirmed that formatting recreated the 14 MiB **FLASH** volume and its `firmware` folder. The regular CarlOSC installer matched the source file on readback. After reinstalling, CarlOSC booted and saved and reopened a screenshot.

### Optional OpenOSC Recovery loader

1. Build the standard application with `make firmware`. The output is `build/CarlOSC-ZT703S.OSC`. Use the Arm GNU Toolchain and set `ARM_PREFIX` if it is outside your PATH.
2. If the unit is running stock firmware, hold **F1** while powering on to enter factory USB update mode. Copy the **ZT703S** OpenOSC Recovery `.ZTK` to the drive’s `firmware` folder. This step is needed once. [OpenOSC v0.22.7 release](https://github.com/bve/OpenOSC/releases/tag/v0.22.7)
3. Enter the installed Recovery loader by holding **F2** while powering on. Copy the CarlOSC `.OSC` to `/openosc/UPDATE/`. In Recovery, open **Update Firmware**, select the file, and confirm with **F3**.

To return to stock, use the factory updater and model-matched official firmware. Check the [hardware and rollback notes](technical-reference.md#build-and-verify) first.

### Startup diagnostics

CarlOSC displays a splash as soon as the LCD is ready. After a crash, clock failure, or watchdog restart, a startup dialog reports the issue. If the first flash probe fails, the screen shows **Detecting Flash Memory** and CarlOSC retries for up to three seconds. If detection still fails, the startup dialog shows the failed read or the flash ID. Press **F1 Confirm** to continue. When writable storage is available, the next working boot records the retained crash in `/openosc/LOGS/CRASH.LOG`.

| Boot splash | Startup notice |
| --- | --- |
| ![CarlOSC Starting on a black background](screenshots/boot-splash.png) | ![Startup notice with restart and storage messages and an F1 Confirm action](screenshots/startup-notice.png) |

## Desktop simulator

On Linux, run `make simulator` from the checkout to open the interactive front panel. The build needs GNU Make, a C++17 compiler, pkg-config, and the GTK 3 development package (`libgtk-3-dev` on Debian/Ubuntu). To build just the executable, use `make build/carlosc-simulator`.

Click the buttons or use **F1–F4**, the **arrow keys**, **Enter** for MENU, **M** for MODE, **Space** for HOLD, **A** for AUTO/RANGE, and **R** for Relative / Power. Change the simulated reading below the panel and press **Enter** to return keyboard control to the instrument. For a first scope trace, tap **M** and adjust frequency, peak amplitude, and DC offset independently for the CH1 sine and CH2 square inputs. Hold **M** until the instrument picker opens. Hold **Space** for 0.7 seconds and release to save a native 320 × 240 PNG.

The window uses the firmware’s renderer, meter logic, and scope trigger with synthetic inputs. Settings last for the session. Physical acquisition rates, electrical behavior, and on-device file storage require hardware testing.

## Screenshots

The screens below use the default **Graphite** theme. The firmware renderer captures each at the ZT703S LCD’s native 320 × 240 resolution with example readings and signals.

| [Multimeter](#multimeter) | [Oscilloscope](#oscilloscope) | [Signal generator](#signal-generator) |
| --- | --- | --- |
| ![DC voltage in Large Readout mode](screenshots/readme-meter.png) | ![Two scope traces showing a 1 kHz sine and square wave](screenshots/readme-scope.png) | ![1 kHz sine wave with generator output on](screenshots/readme-generator.png) |

### Meter functions

| DC V | AC V | DC mV | AC mV |
| --- | --- | --- | --- |
| ![DC volts readout](screenshots/readme-meter.png) | ![AC volts readout](screenshots/readme-meter-ac-v.png) | ![DC millivolts readout](screenshots/readme-meter-dc-mv.png) | ![AC millivolts readout](screenshots/readme-meter-ac-mv.png) |

| Resistance | Continuity | Diode | Capacitance |
| --- | --- | --- | --- |
| ![Resistance readout](screenshots/readme-meter-ohms.png) | ![Continuity readout](screenshots/readme-meter-continuity.png) | ![Diode forward voltage readout](screenshots/readme-meter-diode.png) | ![Capacitance readout](screenshots/readme-meter-farad.png) |

| DC A | AC A | DC mA | AC mA |
| --- | --- | --- | --- |
| ![DC amps readout](screenshots/readme-meter-dc-a.png) | ![AC amps readout](screenshots/readme-meter-ac-a.png) | ![DC milliamps readout](screenshots/readme-meter-dc-ma.png) | ![AC milliamps readout](screenshots/readme-meter-ac-ma.png) |

| Type K temperature |
| --- |
| ![Type K temperature readout](screenshots/readme-meter-type-k.png) |

In Digits view, resistance and capacitance show **NEAR** with the closest supported nominal value and the signed percentage difference. The meter checks E24 values within 5% and also checks E96 resistor values within 1%. Resistor hints show example four-band, five-band, and numeric SMD markings where the nominal value fits. Both band examples use the smallest of 1%, 2%, and 5% that covers the displayed deviation. Use the part's markings or documentation to confirm its value and rated tolerance. [Vishay resistor color and marking reference](https://www.vishay.com/docs/49617/_color_code_card_draloric_resistors_vmn_ms6212_1501.pdf)

Diode mode in Digits view shows a likely junction type beneath readings that fit a common forward-voltage band. A drop outside those bands flags a possible fault or an in-circuit path. Overlapping types and variations in test current or temperature can produce similar readings. [Fluke diode testing guide](https://www.fluke.com/en-sg/learn/blog/digital-multimeters/how-to-test-diodes)

Hold **MODE** and open **Component Codes** to translate manually. Choose a resistor, capacitor, or inductor and select the input format. Up/Down selects an entry and Left/Right edits it. The panel displays the equivalent value and markings. Set Tolerance to include it in the result and in any corresponding color bands. Alternatively, measure in **Ohms**, **Farads**, or **Impedance** to see the codes for a nearby nominal value automatically. Capacitor codes use pF, and the inductor examples use µH. [KEMET capacitor code reference](https://www.mouser.com/pdfdocs/HowtoOrderKEMETFilmCaps.pdf#page=1) · [Bourns inductor bands](https://www.bourns.com/docs/technical-documents/technical-library/inductive-components/publications/ColorCodeMarkings.pdf) · [Bourns inductor SMD markings](https://www.bourns.com/docs/product-datasheets/srr0603.pdf)

![Component Codes translating four resistor bands to a nominal value and SMD codes](screenshots/readme-meter-component-codes.png)

**Battery Estimate** uses rested, unloaded pack voltage. Choose 4.2 V Li-ion, flooded lead-acid, alkaline AA/AAA, NiMH AA/AAA, 9 V alkaline, or CR2032. Set the series count when you know it (six for 12 V flooded lead-acid). Flooded readings above the rested range show the live voltage and withhold the charge percentage, including typical float, absorption, and equalization voltages. Auto shows both alkaline and NiMH estimates when both fit. Choose the known chemistry and cell count if several other profiles fit. The new alkaline, NiMH, and coin-cell profiles show rough ranges because the voltage depends on the cell, its load history, and temperature. [Analog Devices Li-ion curve](https://www.analog.com/en/resources/technical-articles/2022/07/16/09/54/interpreting-the-opencircuitvoltage-ocv-fuel-gauge-of-the-ds2786.html) · [Trojan flooded lead-acid table](https://www.trojanbattery.com/resources/battery-maintenance) · [Energizer alkaline AA](https://data.energizer.com/pdfs/E91_Max_EU.pdf) · [Energizer NiMH handbook](https://data.energizer.com/wp-content/uploads/2020/11/nimhhandbook_ver2-2.pdf#page=6) · [Energizer 9 V alkaline](https://data.energizer.com/pdfs/522.pdf) · [Energizer CR2032](https://www.data.energizer.com/pdfs/ultimatecr2032EU0920.pdf)

**Voltage Reference** compares a live AC or DC voltage with a common nominal value. Auto suggests a nearby reference, or you can select one directly. The panel displays signed deviation and checks it against an adjustable 1–20% margin. [IEC AC reference voltages](https://cdn.standards.iteh.ai/sist-preview/14766/0ef9a2c3878e40cca23313e947f90bb6/IEC-60038-2009-ED7.pdf#page=13)

| Battery Estimate | Voltage Reference |
| --- | --- |
| ![Alkaline and NiMH charge estimates at 1.3 V](screenshots/readme-meter-battery-estimate.png) | ![AC voltage compared with a 120 V nominal](screenshots/readme-meter-voltage-reference.png) |

### Setup and instrument menus

Look just above the settings list for shortcuts that apply to the selected item. **F1 Default** resets the selected setting where supported. **F2 Preview** opens a sample readout in the current theme. **F3 Test** previews the selected dim level briefly on **Dim By**.

| Main Setup | Meter Setup | Scope Setup |
| --- | --- | --- |
| ![Main Setup with Meter selected](screenshots/readme-setup.png) | ![Meter settings including Large Readout and Digits](screenshots/readme-meter-setup.png) | ![Scope Setup with Capture, Display, and Controls](screenshots/readme-scope-setup.png) |

| Scope Analyze | Waveform picker | Generator Tools |
| --- | --- | --- |
| ![Scope Analyze with measurement, cursor, and decoder options](screenshots/readme-scope-analyze.png) | ![Triangle highlighted while sine remains selected](screenshots/readme-generator-waveforms.png) | ![Generator Setup with scope reference, sweep, and square drive](screenshots/readme-generator-tools.png) |

| Display | Theme | Help |
| --- | --- | --- |
| ![Display settings with brightness and idle controls](screenshots/readme-display.png) | ![Graphite theme with Alternating Rows enabled and palette swatches](screenshots/readme-theme.png) | ![Scrollable on-device help showing general controls](screenshots/readme-help.png) |

[Try it on desktop](#desktop-simulator) · [Install or update](#install-or-update) · [Front panel](#front-panel) · [Multimeter](#multimeter) · [Oscilloscope](#oscilloscope) · [Signal generator](#signal-generator) · [Impedance bench](#impedance-bench) · [Files and settings](#files-and-settings) · [Build and maintain](#build-and-maintain)

## Front panel

The labels along the bottom of the screen show the current functions of **F1–F4**. Arrow keys act on the selected control. On a two-line key, tap for the top action or hold for the shaded lower action. The progress prompt names the key and what it does when the bar fills. Releasing early performs the tap action. Each tap of **MODE** advances one instrument through **Meter → Scope → Signal Gen → Impedance → Meter**. Hold **MODE** until the bar fills, then release to open the instrument picker.

Open **MENU → Help** from any instrument for a quick reference. **Up/Down** scrolls through shortcuts, **Left/Right** switches between General, Meter, Scope, and Generator, and **F4 Back** returns to Setup.

![On-device Help with scrollable shortcuts](screenshots/setup-help.png)

![Instrument picker on a MODE hold](screenshots/instrument-picker.png)

| Key | What it does |
| --- | --- |
| **MODE** | Tap to advance to the next instrument. Hold until the instrument picker opens. Use Up/Down to select and MENU to open. |
| **↑ + ↓** | Hold both arrows together for one second to toggle Outdoor Mode. It uses the Light theme at full working brightness until toggled off or restarted. Idle dimming and the low-battery brightness cap still apply. |
| **MENU** | Open the current control’s setup or act on the selected item. The screen shows the available action. |
| **HOLD / SAVE** | Tap to freeze or resume a reading or trace. In Single trigger it can rearm acquisition. Hold about **0.7 s** to save a screenshot. |
| **AUTO / RANGE** | Change meter ranging or run scope Auto Setup. In Generator, load the 1 kHz reference preset. |
| **REL / Power** | Tap for meter relative zero or the shortcut shown on the current screen. Hold to power off. The default hold is **0.5 s**. |

Hold **MODE**, release, select **Mode Order**, and press **MENU**. In the cycle editor, use **Up/Down** to select and **Left/Right** to move an entry. **F1 Skip/Include** changes whether it is in the cycle. **F2 Modes/Functions** switches lists. **F3 Reset** restores the current list’s defaults, **F4 Done** closes the editor, and **MENU** opens the highlighted entry directly. Mode Order is the first row of the picker. The other rows show instruments skipped in the tap cycle, including Component Codes, Battery Estimate, and Voltage Reference by default. Include an instrument in Mode Order to reach it with a tap of MODE.

| Meter function cycle | Instrument cycle |
| --- | --- |
| ![Editor for ordering and skipping meter functions](screenshots/meter-function-cycle.png) | ![Editor for the Meter, Scope and Generator cycle](screenshots/instrument-mode-cycle.png) |

## Multimeter

Hold **MENU** on a meter readout to clear min, max, average, and graph history. Tap **MENU** to open Setup. Graph view shows the full-resolution reading on the right and min, average, and max for the samples on screen below the plot. A varying trace uses a vertical span of at least 32 measurement counts.

The mode name and selected shortcut use a family color: green for volts, gold for ohms/continuity/diode, blue for current, pink for capacitance, and orange for temperature. Custom appearance colors take precedence.

![Assigning meter functions to a favorite key](screenshots/meter-favorite.png)

On the reading screen, the four keys default to **F1 Volts**, **F2 Ohms**, **F3 Amps**, and **F4 Farads**. The title identifies the current measurement. **NEXT** on the active key tells you what another tap selects. Volts cycles DC V, AC V, DC mV, and AC mV. **Large Readout** is enabled by default. **Digits** defaults to **Standard** when Large Readout is off. In **MENU → Meter**, turn Large Readout off to adjust **Digits**. **Standard** shows volts and amps to two decimal places, and **Full** shows all digits available on the current range. Digits is grayed out while Large Readout is enabled, which uses full range resolution. **Hide Zeros** is off by default and works in both readout sizes. The mV and mA modes always use their native resolution. Ohms cycles resistance, continuity, and diode. Amps cycles DC A, AC A, DC mA, and AC mA. Farads alternates between capacitance and Type K temperature. The temperature softkey shows **TEMP C**, **TEMP F**, or **TEMP K** for the selected unit. Hold a key for 0.5 seconds by default to edit its cycle of one to four functions. Browse with the arrows, then press **F1–F4** to place the highlighted function in position 1–4. The boxes above the keys show the order. Moving an assigned function swaps the two positions. A new function replaces the one in that position. Tap the same position to remove its function when at least one other remains. Empty positions are skipped. Press **MENU** to save and exit. The first function in the cycle determines the key label. Assignments are included in Recovery-disk preferences and USB backups. **Left/Right** cycles through the enabled functions. The default order follows the four shortcut groups: Volts, Ohms, Amps, then capacitance and Type K. The current functions identify the required 10 A or mA jack. Allow the meter to confirm a function change before using the new reading. Consult the instrument’s manufacturer documentation for input ratings and connections.

Tap **MENU** on a reading to open **Setup** with **Meter** selected. Use **Up/Down** to select a row and read its info box. **MENU** opens a submenu or selects an action. **Left/Right** changes setting values and **MENU** also toggles on/off choices. **F4 Back** returns to the parent menu. Hold **MENU** to return directly to the reading. Unapplied editor changes are canceled.

In continuity mode, **LOW R <10 OHM** highlights resistance below 10 Ω, including on frozen readings. This is a visual guide. The beeper may use a different threshold. Relative and estimated readings omit the badge.

The meter explains **OL** beside the reading in every view. For example, voltage shows **OVER RANGE**, continuity shows **NO CONTINUITY**, and autoranging resistance shows **OPEN CIRCUIT**. Resistance beyond the meter’s range can produce the same indication. Diode OL also reads **OPEN CIRCUIT**, including when the diode is reverse-biased. Diode drops below 10 mV and resistance readings below 1 Ω in magnitude show **SHORTED?** next to the measured value on ranges that resolve the threshold. Relative and estimated readings omit this hint. Capacitance and temperature OL read **OUT OF RANGE**.

### Range, HOLD, and relative zero

The top of the Meter readout lists the ranges for the selected function as whole-number upper bounds and highlights the range currently in use.

- Tap **AUTO/RANGE** to enter or step manual range. When **MANUAL** is shown, **HOLD RANGE FOR AUTO** reminds you to hold **AUTO/RANGE** for two seconds to request auto range.
- The default lead offset in **Ohms** is **0.05 Ω**. To temporarily zero the probes, touch the tips together, wait for a steady reading, and tap the red **REL / Power** key. Tap **REL** again to clear the temporary zero. To save a measured offset, open **MENU → Meter → Ohms Lead Zero**. If you’re in another function, disconnect the probes from the circuit and press **F2 Enter Ohms**. Hold the tips together for about 15 seconds and press **F1 Save** once the reading is steady. **F3 Clear** turns the lead correction off.
- Tap **REL** on the reading screen to use the current value as relative zero. The voltage screen shows **RELATIVE** and the saved reference value while relative zero is active. Tap again to clear it.
- For **Manual**, **Delayed**, **Stable**, or **Auto HOLD**, open **MENU → Hold Setup**. The page explains what pressing HOLD will do. **↔ SELECT** highlights a setting. Its explanation appears in the cyan text of the **HELP** box below. **↕ EDIT** changes its value. Press **F4** twice and tap **HOLD** to start or cancel the operation.

| Chip autorange estimate | Meter controls | Hold Setup |
| --- | --- | --- |
| ![Estimated DC voltage shown in red](screenshots/voltage-estimate-aa.png) | ![Meter Controls with aligned settings, contextual help, and F4 Back](screenshots/controls-aa.png) | ![Hold mode and stability settings](screenshots/meter-hold-setup.png) |

![DC volts measured relative to a saved reference](screenshots/voltage-relative.png)

### Display views and input examples

On the reading screen, **Down** cycles through **Digits → Trend → Dial → Bar**, and **Up** cycles back. Enable **MENU → Meter → Large Readout** for larger digits with any meter function. Both digit sizes use the same framed layout with the unit on the right. Resistance and capacitance show a vertical unit list with the current unit highlighted. The arrow and MENU hints stay above the reading. Minimum, maximum, and average line up above the softkeys in Digits, Large Readout, and Dial. **AVG** shows a dash until the reading has been steady for at least 0.6 seconds. A large change or an overload clears the average so the next steady reading starts fresh. In Bar view, **Meter → Bar Scale Unit** toggles the unit beside the bar scale. To clear statistics and trend history, press **MENU → Meter → Clear History**, then confirm with **F1** to start fresh statistics and a new trend. The meter briefly shows **HISTORY CLEARED**. Press **F4 Back** in the prompt to keep the history. Trend retains the most recent 260 valid samples.

![Large Readout with arrow and MENU hints](screenshots/meter-large-readout.png)

![Confirmation before clearing statistics and trend](screenshots/meter-clear-history.png)

| Digits | Digits with statistics | Trend |
| --- | --- | --- |
| ![DC voltage reading](screenshots/voltage-aa.png) | ![Statistics with minimum, maximum and average](screenshots/meter-statistics.png) | ![Live meter trend with its minimum and maximum](screenshots/meter-trend.png) |

| Analog dial | Bar graph | Auto HOLD |
| --- | --- | --- |
| ![Analog dial and statistics under a compact reading](screenshots/meter-dial.png) | ![Range-aware bar graph under the reading](screenshots/meter-bar.png) | ![Automatic HOLD snapshot](screenshots/meter-auto-hold.png) |

| Resistance | Capacitance | AC milliamps |
| --- | --- | --- |
| ![Resistance reading with its engineering unit](screenshots/resistance-aa.png) | ![Capacitance with a range label and converted reading unit](screenshots/capacitance.png) | ![AC current and the secondary frequency reading](screenshots/ac-milliamps.png) |

| DC charge | Type K temperature | Type K setup |
| --- | --- | --- |
| ![DC current with accumulated charge](screenshots/meter-charge.png) | ![Thermocouple temperature reading](screenshots/temperature.png) | ![Thermocouple junction source and temperature settings](screenshots/temperature-setup.png) |

In Type K Setup, use **Up/Down** to select a row and **Left/Right** to edit it. **Junction Source** offers Manual, MCU at Startup, and MCU Live. With Manual selected, set **Junction Temp** to the measured jack temperature. **Display Unit** cycles through Celsius, Fahrenheit, and Kelvin. The MCU sources estimate junction temperature from the die sensor.

### Session logging

1. Open **MENU → Files & Logs → Session Log**. Select Interval or Event mode, set the interval or event band and duration, and press **F1 Start**.
2. Press **F4** twice to return to the meter with **REC** visible. Return to Session Log and use **F1 Stop** to finish. A duration limit or leaving the meter also ends the session.
3. Tap **F2 Saved** in Session Log. Choose a file and press **F1 Open**. In the plot use **Left/Right** for the cursor, **F1/F2** to zoom, and **F3 Whole** to see the full session. **F4** returns to the list.

| Session setup | Recording | Saved sessions |
| --- | --- | --- |
| ![Session log mode, trigger and duration settings](screenshots/meter-session-setup.png) | ![Session log while recording](screenshots/meter-session-recording.png) | ![Saved session list on the Recovery disk](screenshots/meter-saved-sessions.png) |

![Saved meter session trend with cursor and min/max/average values](screenshots/meter-saved-session-plot.png)

Finished logs are CSV files under `/openosc/LOGS/`. **Setup → Files & Logs → Gen Jack Serial** sends meter readings as logic-level UART through the generator output jack. [Meter and logging reference](meter.md)

## Oscilloscope

### Capture, scale, and trigger

On the time plot, **F1** selects the active trace for Scale and Position. The trigger keeps its own source, so you can adjust CH2 while triggering on CH1. The header tells you what the arrows do and shows the contextual hold shortcut. Voltage and time scales are per division.

![Position selected for CH2, with the trigger on CH1](screenshots/scope-channel-select.png)

![Scope header showing the selected channel and scale during an adjustment](screenshots/scope-adjustment.png)

| Scope control | Arrows and shortcuts |
| --- | --- |
| **F1 Channel** | Tap to cycle through available traces. To bring back a disabled input, hold F1, choose **Switch Channel**, then turn it on. While adjusting cursors, tap for the next line or hold to dismiss them. If the lines are visible after scaling or panning, hold F1 to resume moving them. |
| **F2 Trace** | Tap to select the last-used trace control. Tap again to switch between Scale and Position. In Scale, Up/Down changes volts per division and Left/Right changes time per division. In Position, Up/Down moves the trace and Left/Right pans the record. Hold F2 to rehome the view. Choose **Reset Zoom** under **Scope Setup → Controls** to restore the original held timebase, zoom and pan while keeping vertical positions. |
| **F3 Trigger** | Up/Down changes the level and Left/Right changes pretrigger. Tap F3 again to switch the trigger source. Hold F3 to open Trigger Settings. |
| **F4 Analyze** | Tap for Analyze. Hold for Scope Setup. |
| **MENU** | Open the same Setup screen as Meter and Generator from the plot or Analyze. Hold F1 for channel settings or F3 for trigger settings on the time plot. |
| **AUTO / RANGE** | In the default Quick profile, tap for Auto Setup and hold for two seconds for Zoom / Pan. In Classic, tap resets pan and hold starts Auto Setup. |
| **HOLD** | Freeze or resume a record. While held, you can zoom, pan and inspect it. After a Single capture, press **HOLD** to rearm. |

On the scope grid, each vertical division represents the channel voltage shown above the trace. Each horizontal division represents the displayed time. Look for **/DIV** as you adjust either scale. **Vpp** is the voltage difference between the highest and lowest points of the waveform.

The channel label shows the selected probe ratio when it differs from 1×. Match it to the physical probe switch. If you edit the trigger during HOLD, **NEXT** marks the settings for the next capture. The diamond still marks the original event. Tap **HOLD** to rearm. With the generator running, the top strip shows **GEN ON** with the waveform and set frequency when space allows.

The badge under the battery shows **WAIT**, **TRIG**, **AUTO** (free-running), **HOLD**, or **ROLL**. WAIT and HOLD also lightly tint the waveform plot by default. Turn this off under **Setup → Theme → Scope Status Tint**. To change their colors, choose **Custom** in **Setup → Theme**, then scroll down past **Alternate Row** to **Scope Status Colors**. In Normal mode, **WAIT** also shows the age of any previous capture still on screen. Single freezes the first qualifying capture. Roll is available at slow timebases with Auto and Edge. A downward triangle marks the captured trigger time and a hollow diamond marks the event on its trace. A dashed guide appears while adjusting the trigger or inspecting a held capture. **CAL EST** marks a nominal voltage scale, **CT/DIV** indicates raw counts, and **ADC ERR** indicates an acquisition fault.

| Channels and coupling | Trigger settings | Qualified trigger |
| --- | --- | --- |
| ![Channel menu for input enable and coupling](screenshots/scope-coupling.png) | ![Trigger type, source, slope and mode settings](screenshots/scope-trigger-settings.png) | ![Qualified trigger settings with additional thresholds](screenshots/scope-qualified-settings.png) |

| Single capture | Roll | Auto Setup |
| --- | --- | --- |
| ![Frozen single-trigger capture](screenshots/scope-single-demo.png) | ![Slow Roll trace](screenshots/scope-roll-demo.png) | ![Scope view during Auto Setup](screenshots/scope-auto-setup.png) |

| Probe ratio | Zoom and pan | Record overview |
| --- | --- | --- |
| ![Probe ratio picker](screenshots/scope-probe-ratio.png) | ![Zoom and Pan control active on a held trace](screenshots/scope-zoom-pan.png) | ![Overview showing the selected interval of a deep record](screenshots/scope-record-overview.png) |

When you zoom in far enough to see individual samples, dots on the waveform mark recorded values. The line between dots is an estimate. On a magnified vector trace, the trigger diamond follows the estimated edge crossing. Waveform AA smooths the line without changing the selected interpolation. Try switching between Sinc and Linear on a held edge to see how interpolation changes the curve.

| Trigger edited during HOLD | Recorded points on a magnified trace |
| --- | --- |
| ![NEXT marks the trigger for the next acquisition](screenshots/scope-trigger-next.png) | ![Sample dots along the interpolated curve](screenshots/scope-zoom-aa.png) |

### Analyze, measure, and change the view

Tap **F4 Analyze**, use **↑/↓** to select a row, and press **→** to open it. The help box describes the selected item. **F4** goes back.

| Analyze | Measurements | Reading choices |
| --- | --- | --- |
| ![Scope Analyze menu](screenshots/scope-analyze.png) | ![Channel measurement slots and display options](screenshots/scope-info-display.png) | ![Duty highlighted while peak-to-peak remains selected](screenshots/scope-reading-list.png) |

**Measurements** assigns up to four readings per channel. Select a reading and press **MENU** to browse the list. **MENU** applies the highlighted choice and **F4** cancels. **Left/Right** on the reading row still cycles choices directly. With two channels, editing a reading opens the page containing it when you return to the plot. Tap **REL** to switch between readings 1–2 and 3–4. Turn on **Measurements → Two Rows** to see all eight together, with CH1 above CH2.

| Two rows | 10× on CH2 with the generator running |
| --- | --- |
| ![Four measurements per trace below the grid](screenshots/scope-eight-readings.png) | ![Scope showing generator frequency, trigger configuration and probe ratio](screenshots/scope-source.png) |

To compare readings with the trace, press **HOLD** and open **Analyze → Measurements**. With a reading selected, press **REL** to switch between **FULL REC** and **VISIBLE**. The default includes the entire capture, so a peak outside the grid can affect Vpp. The visible setting uses samples from the displayed window. An interpolated curve can extend beyond the recorded peaks.

Under **Scope Setup → Display**, **Stats Averaging** smooths live readings over **2 s** by default. **Stats Update** refreshes them every **250 ms** by default. HOLD shows the frozen capture’s statistics. **Cursors** places markers on the trace or spectrum. **Math** selects the plot view, channel arithmetic and FFT options. **Decoders** opens the protocol events. **Load/Save** handles saved captures and the reference overlay.

The **CH1 DV** or **CH2 DV** label identifies which input supplies the voltage scale. Change it with **F1** in the cursor dialog. Time cursors stay on the same instants when you pan or zoom a held capture. If a line moves offscreen, select it and tap a horizontal arrow to bring it to the nearest edge.

Tap an arrow to move a cursor by one pixel. On the time plot, one division spans 27 pixels horizontally and 18 vertically. At 1 V/div a one-pixel vertical step is about 56 mV. The voltage cursors measure the distance between lines, so a small difference from the sample-based Vpp reading is normal. Hold the arrow to move faster. **DT** is the time between lines. **1/DT** gives the frequency only when the lines span one period.

| Time and level cursors | Channel Math |
| --- | --- |
| ![Time and voltage cursors on a held record](screenshots/scope-cursors-demo.png) | ![Math trace drawn with both input channels](screenshots/scope-math-demo.png) |

Use **Analyze → Math → FFT Source** to choose the input for both FFT views. In **Time + FFT**, tapping F1 changes the trace you adjust while the spectrum stays on the selected input.

| Saved reference | Time + FFT | X–Y |
| --- | --- | --- |
| ![Reference trace overlaid on a live waveform](screenshots/scope-reference-demo.png) | ![Time-domain trace and spectrum overlay](screenshots/scope-fft-overlay.png) | ![X–Y plot of the two inputs](screenshots/scope-xy-demo.png) |

| Standalone FFT | FFT level cursors | Hardware counter |
| --- | --- | --- |
| ![Standalone FFT with adjustable start and stop frequencies](screenshots/scope-fft-demo.png) | ![Standalone FFT with level cursors](screenshots/scope-fft-level-cursors.png) | ![Hardware frequency counter shown with the scope trace](screenshots/scope-counter-demo.png) |

### Acquisition and display settings

From the scope plot, hold **F4** to open **Scope Setup**. **Capture** controls record depth, averaging, roll and stream rate. **Record Depth** defaults to **Auto**. Use **Extra History** to keep up to 0%, 25%, 50% (default), 100%, or 200% beyond the visible ten divisions. Auto chooses a supported depth that covers the screen first, subject to capture memory, and displays the planned sample count. Fixed depths remain available and hide Extra History. Existing saved fixed depths are preserved. Burst and ADC options appear under **Advanced** on supported builds. **Display** controls the grid, waveform brightness, smoothing, persistence and peak hold. **Controls** contains the AUTO key behavior, pan direction and hold shortcuts.

![Scope display options](screenshots/scope-analyze-display.png)

| Capture | Controls | Waveform Files |
| --- | --- | --- |
| ![Acquisition capture settings](screenshots/scope-acquisition.png) | ![Scope control and layout settings](screenshots/scope-acquisition-controls.png) | ![Waveform Files showing the HOLD instruction](screenshots/scope-acquisition-files.png) |

| Interleave | Counter settings |
| --- | --- |
| ![Interleave CH1 and burst rate settings](screenshots/scope-interleave-settings.png) | ![Counter setup and timing method](screenshots/scope-counter-method.png) |

| Waveform smoothing | Math | Load/Save |
| --- | --- | --- |
| ![Waveform smoothing setting](screenshots/scope-waveform-aa-setting.png) | ![Scope math settings](screenshots/scope-analysis-math.png) | ![Waveform files and reference trace controls](screenshots/scope-load-save.png) |

### Protocol decoding

Open **Analyze → Decoders**. **F1** cycles UART, I²C, SPI, RS-232, RS-485, DMX512, LIN, and CAN. **F2** opens protocol settings, including CAN FD under CAN. Use **Up/Down** to scroll events and **Left/Right** to page. **MENU** changes the table layout, and holding MENU opens event detail where available. For a full-record CSV, hold the capture and use the decoder’s save action.

| UART annotations | Split decoder view | Event detail |
| --- | --- | --- |
| ![UART bytes annotated along the signal](screenshots/scope-uart-annotations.png) | ![Waveform and decoded events in split view](screenshots/scope-decoder-split.png) | ![Detailed view of a decoded event](screenshots/scope-decoder-event-detail.png) |

| I²C | SPI | RS-485 |
| --- | --- | --- |
| ![I²C decoder table](screenshots/scope-i2c-demo.png) | ![SPI decoder table](screenshots/scope-spi-demo.png) | ![RS-485 decoder table](screenshots/scope-rs485-demo.png) |

| DMX512 | LIN | CAN FD |
| --- | --- | --- |
| ![DMX512 decoder table](screenshots/scope-dmx-demo.png) | ![LIN decoder table](screenshots/scope-lin-demo.png) | ![CAN FD decoder table](screenshots/scope-can-fd-demo.png) |

If **Detect Baud** reports **Too Short**, capture more characters and try again. For **Multiple Rates**, try a message with more varied bytes. The configured baud rate stays in effect until you press **Apply**.

| UART baud detection | Classical CAN | CAN timing |
| --- | --- | --- |
| ![UART baud detection in the decoder settings](screenshots/scope-uart-detect.png) | ![Classical CAN decoder table](screenshots/scope-can-demo.png) | ![CAN timing setup](screenshots/scope-can-timing.png) |

### Transfer measurement and Bode sweep

Hold a calibrated two-channel capture with CH1 on the circuit input and CH2 on its output. Open **Analyze → Math → Gain & Phase**. It measures the gain and phase of the held tone. For a sweep, turn off the regular generator output, connect the generator jack to the circuit input, and tap **REL** on the generator face to open **Sweep**. Use **F3 Edit** to set the band and sweep grid, then **F1 Start**.

After a sweep, **MENU** cycles the graph and table views. Tap **HOLD** to switch cursors A/B and **Left/Right** to move a cursor. Open **F2 Results** for cutoff frequencies, bandwidth, and margins when available. Tap **AUTO/RANGE** to export the sweep CSV to the Recovery disk.

### Impedance bench

| PWM sweep results | Wiring How-To |
| --- | --- |
| ![Simulated PWM sweep showing ESR, inductance, and the selected frequency on the graph](screenshots/readme-impedance-sweep.png) | ![Wiring How-To showing probe connections and reference resistor guidance](screenshots/readme-impedance-wiring.png) |

| Advanced settings | Probe calibration |
| --- | --- |
| ![Impedance Advanced with PWM excitation selected](screenshots/readme-impedance-advanced.png) | ![Probe calibration completion screen with the number of calibrated points](screenshots/readme-impedance-calibration.png) |

Tap **MODE** to reach **Impedance** on the ZT703S, or open it from the hold-MODE picker. Open **Wiring How-To** for the hookup. Wire **GEN OUT → reference resistor → component → GEN GND**. Put the CH1 tip at GEN OUT, the CH2 tip at the resistor/component junction, and both probe grounds at GEN GND. Match both probe attenuation settings. **Advanced → Source Input** sets which channel measures GEN OUT. Auto chooses the larger tone and keeps that direction for the run. Choose CH1 or CH2 explicitly if the amplitudes are close.

Set **Ref Resistor** to the measured value of the series resistor and press **MENU** on **Measure**. The default 1–2–5 sweep runs from **1 kHz to 100 kHz**. Set **Sweep To** to **Off** to use one tone. After measuring, use Left/Right on **Reading At** to browse usable points. The panel counts skipped frequencies and leaves gaps in the graph where their readings would have been. The dotted line marks the selected frequency. The graph labels its scale maxima separately from the readings at that frequency. **Advanced** contains Sine Drive, Averages, Source Input, and the graph metric. The graph defaults to **Both**, with a separate vertical scale for inductance and ESR. Select **L** or **ESR** under **Advanced → Graph** for a single trace. Sine Drive starts at 75% in Auto and retries weak tones at 90% and 100%. The test output stops after the last point or when you stop the run.

**ESR** is the resistive part of the impedance at the test frequency. **Inductance** is derived from the positive reactance at that frequency. Start with two known resistors as a check. For the reference, start at 10 kΩ with the built-in generator. In **Ref Resistor**, press **MENU** to open four numbered profiles and the standard presets. Select an empty slot to enter a measured value, or press **F2** on a saved slot to edit it. In the editor, Left/Right selects a digit, Up/Down changes it, and MENU saves and selects the profile. The device remembers your profiles across restarts.

![Numbered impedance reference resistor profiles](screenshots/readme-impedance-references.png)

Aim for a resistor near the part's impedance at the test frequency, within what the source can drive. A weak coil tone can improve at a higher frequency. If the drop across the reference is too small, try a larger resistor. Lower the drive if either input clips. The held-capture version is also available in **Scope → Analyze → Impedance** for an external source.

For probe gain and phase calibration, first measure the part so CarlOSC can reuse the input ranges for that excitation. Disconnect the fixture, put both tips on GEN OUT, and put both grounds on GEN GND. Open **Advanced → Calibrate Probes** and press **MENU** to calibrate DAC sine and PWM in one run using the current sweep settings. The completion screen gives a separate point count for each. Reconnect the fixture and measure again with the same probes and attenuation. The correction applies to captures with matching frequency, input ranges, and probe attenuation. The calibration lasts until power-off. Press Right in **Wiring How-To** for the on-device steps.

**Advanced → Excitation** defaults to **DAC Sine**. DAC measurements prefer the calibrated input ranges while both signals remain usable. The experimental **PWM** option uses a fixed 50% square wave. During a sweep it measures usable odd harmonics through the ninth from each capture, then steps the fundamental up a decade or to the sweep endpoint. For example, a 10–100 kHz sweep can report 10, 30, 50, 70, 90, and 100 kHz. With **Sweep To** off, PWM measures the fundamental only.

| Single-tone transfer | Bode setup | Gain and phase |
| --- | --- | --- |
| ![Gain and phase for one held tone](screenshots/scope-transfer.png) | ![Sweep start, stop and grid setup](screenshots/scope-bode-setup.png) | ![Bode gain and phase response graphs](screenshots/scope-bode-plot.png) |

| Bode point table | Sweep results |
| --- | --- |
| ![Page of measured Bode frequencies, gain and phase](screenshots/scope-bode-table.png) | ![Computed cutoff, bandwidth and margin results](screenshots/scope-bode-results.png) |

[Scope controls, export formats, calibration, and sample-rate profiles](scope.md)

## Signal generator

1. From a meter reading, tap **MODE** twice to reach Signal Gen with the default cycle. From Scope, one MODE tap opens Signal Gen in the default cycle.
2. Tap **F1 Next Wave** to cycle immediately, or hold **F1 Pick Wave** to browse with Up/Down. **F1 Apply** or **MENU** selects the highlighted shape. **F4 Back** leaves the generator as it was. **Left/Right** changes frequency in steps. **F2 Edit Freq** lets you select a digit with Left/Right and set it with Up/Down.
3. **Up/Down** adjusts the boxed value in 5-point steps. With DAC, High is selected first. Each adjustment preserves the other endpoint. Changing sine frequency from the panel keeps both levels fixed. Tap **F3 Edit Low / Edit High** to switch endpoints. Hold **F3 Levels** for fine adjustments with Left/Right. PWM uses Up/Down for duty and opens fine duty adjustment with an F3 tap.
4. **F4** turns output on or off. A short **HOLD** can stop output and leaves it off on subsequent taps. **GEN ON** stays visible across instruments while the generator drives its output. Tap **AUTO/RANGE** for a 1 kHz, 50% PWM square reference.

Tap **MENU** on the generator face to open shared Setup. **Setup → Generator** contains Scope Ref, Sweep, and Square Drive. Select DAC for adjustable square-wave levels or PWM for fixed levels with adjustable duty. Hold **F2 Sweep** to open Sweep directly from a built-in waveform.

**EST** shows approximate Low, High, and peak-to-peak voltage for built-in waveforms on the ZT703S. The estimate assumes a 0.10 V baseline at DAC 0% and a nominal 0.10–3.0 V for PWM. The actual levels depend on the unit, output load, and frequency.

Hold an arrow to repeat adjustments. In **Levels**, the DAC endpoints step by about 0.4% and duty steps by 1%.

Select **Arbitrary** after Sawtooth. Press **Up** to create the editable example, or hold **F3** to open the waveform file picker. Put CSV files under `/openosc/AWG/` on the Recovery disk. Use 2–1,024 decimal codes from 0 to 4095, one per line. **F2 Edit Rate** edits the sample rate. **F3** cycles Point, DAC Code, and Length. Tap **REL** from any generator waveform for **Sweep**.

| Built-in waveform | Arbitrary waveform | CSV file picker |
| --- | --- | --- |
| ![Built-in sine generator controls and waveform preview](screenshots/generator-demo.png) | ![Arbitrary sample table editor](screenshots/generator-arbitrary.png) | ![Arbitrary waveform CSV file picker](screenshots/generator-awg-files.png) |

With the output off, the preview waveform is gray and a centered box reads **OUTPUT OFF**. Press **F4 Turn On** to enable the output. When the hardware confirms it is running, the box clears and the trace returns to its normal color.

The Generator always anti-aliases its waveform preview, including arbitrary waveforms loaded from a file. Scope smoothing applies only to the Scope trace.

| Output on | Browsing waveforms |
| --- | --- |
| ![Generator with its output on](screenshots/generator-output-on.png) | ![Waveform picker with Triangle highlighted while Sine remains selected](screenshots/generator-wave-picker.png) |

[Signal generator reference](generator.md)

## Files and settings

### Waveforms and screenshots

- **Waveform data.** Open **F4 Analyze → Load/Save → Waveform Files**. Press **HOLD** when prompted to freeze the waveform. Use **F2 Save CSV** or tap **REL** to save RAW for an ADC capture. The **Disk Compression** option enables gzip. Files are stored under `/openosc/CAPTURES/`. Select **Browse → F1 Open** to inspect CSV rows or a RAW trace, then use **←/→** to page through it. Gzip exports can be opened on a computer.
- **Browse waveform files.** In **Waveform Files**, press **F3 Browse**. Select files with **Up/Down**. **Left/Right** changes pages. Deletion actions require a writable disk and a confirmation.
- **Screenshot.** Hold **HOLD / SAVE** for roughly **0.7 s**. On supported writable media the firmware saves a PNG under `/openosc/SCREENSHOTS/`. The save notice shows the filename. Browse from **MENU → Files & Logs → Screen Caps** in any instrument. Press **F1 Open** or **MENU** to view a PNG or BMP. The preview has a red border and an exit hint. Press **MODE** to close the viewer or **F4** to return to the list.
- **Format storage.** Open **MENU → Files & Logs → Format Storage**. The confirmation explains what it erases. Hold **F1** to format or press **F4** to cancel. Formatting removes saved files, sessions, and file-based settings and user calibration. It keeps the installed firmware and factory calibration. When it finishes, press **F4** to restart CarlOSC.

![Confirmation before formatting file storage](screenshots/readme-format-storage.png)

| Saved waveforms | Screenshot browser |
| --- | --- |
| ![Saved waveform names and sizes](screenshots/scope-saved-waveforms.png) | ![PNG and BMP files in the screenshot browser](screenshots/screenshot-browser.png) |

### Power and appearance

**MENU → Misc → Reset Settings → F1 Reset** restores defaults and restarts the meter. **F4 Cancel** returns to Misc. Calibration and saved files are kept.

MENU opens Setup with the active instrument first. **Meter** combines readout options and measurement controls, **Scope** opens capture, display and scope controls, and **Generator** opens its tools.

With no saved session, the meter starts in DC volts. **Setup → Power → Restore Last Session** has four options, all On by default. **Mode** reopens the last instrument. Under **Restore Settings**, **Meter**, **Scope**, and **Generator** save each instrument’s settings at normal shutdown. Generator output starts Off.

| Setup in Meter mode | Meter controls and readout |
| --- | --- |
| ![Meter Setup](screenshots/meter-setup.png) | ![Readout settings with Digits selected](screenshots/meter-readout-setup.png) |

Open **MENU → Theme**. Use **←/→** to preview each preset directly on the meter. The same theme applies in Meter, Scope, and Generator. Settings lists use the theme’s alternate row color by default. Turn it off in **Setup → Theme → Alternating Rows**.

| Preset | Appearance |
| --- | --- |
| Dark / Light | Black or cool white with blue and amber channels. |
| Slate | Muted blue-gray with soft blue and gold traces. |
| Graphite (default) | Deep navy receiver glass with aqua lettering, a champagne second trace, and an orange tuning-needle highlight. |
| Teal CRT | Blue-green glass with a dark graticule, an ice-cyan trace, and a pale yellow second channel. |
| Pocket LCD | Pale sage with navy and rust traces. |
| Amber CRT Dark / Light | Golden amber and cream on near-black, or deep amber and charcoal on silver-white. |
| VFD | Blue-black glass with luminous aqua digits and an amber second channel. |
| Blue LCD | Cobalt blue with white characters and a yellow second channel. |
| Red LED | Vermilion digits on smoked red glass, with a white second channel and pale yellow alerts. |
| Nixie | Orange-red digits on near-black glass with a blue-gray grid and a pale orange second trace. |

| Slate | Nixie |
| --- | --- |
| ![Slate meter theme](screenshots/theme-slate.png) | ![Nixie meter theme](screenshots/theme-nixie.png) |

Choose **Custom** on the Theme row and press **MENU** to open **Custom Colors**. Choose a color and press **MENU** to edit its RGB value. The list includes Background, Alternate Row, CH1, CH2, Borders, Secondary Text, and Hold Action Fill. Use **↑/↓** to select red, green, or blue and **←/→** to adjust it. Hold an arrow to step faster. The swatch previews the exact LCD color. **MENU** applies the color, **F3** restores the theme color, and **F4** cancels.

Custom also has seven color assignments. Use **←/→** to change CH1, CH2, help text, default text, highlights, important messages, or Back. **Theme** uses the default for that role. Channel colors apply to traces and labels, including when channels are swapped. An explicit channel color takes priority over the scope plot palette. Choosing a quick swatch replaces that channel’s RGB override. Back also applies to Exit and Cancel. Your custom colors are saved when you switch presets.

| Custom theme | Custom colors | RGB editor |
| --- | --- | --- |
| ![Custom theme editor](screenshots/ui-colors.png) | ![Custom RGB color list](screenshots/custom-colors.png) | ![Background RGB controls and live swatch](screenshots/custom-background.png) |

Open **MENU → Power** and choose **Display**, **Battery**, or **Restore Last Session**. Select rows with **Up/Down** and edit with **Left/Right**. Each row shows help at the bottom. Press **MENU** or **Right** on Battery Trim to open it. Press **F4 Back** to return. **Dim After** defaults to **2 minutes** and offers Off, 30 seconds, or 1–5 minutes in half-minute steps. **Dim By** defaults to **80%**, leaving one fifth of the working brightness while idle. At 0% idle dimming leaves working brightness in place, and at 100% it turns off the backlight. **Display Sleep** defaults to **10 minutes** and offers Off, 1, 2, 5, 10, 15, 30, or 60 minutes. It blanks the screen while measurements continue. A key press or an enabled **Wake on Input** event restores working brightness from dim or sleep. Wake on Input defaults to **Both**. Idle power-off defaults to **30 minutes**.

In **MENU → Buttons**, **F-Key Hold Time** sets the hold duration for F1–F4, MENU, and MODE, from 0.25 to 2 seconds in 0.25-second steps. Both **F-Key Hold Time** and **Power Button Hold** default to **0.50 seconds**. **Power Button Hold** offers **0.25**, **0.50**, or **2.00 seconds**. Release before 200 ms for a REL tap. At 200 ms the shutdown progress bar appears and fills until the selected total hold time. Release during the progress bar to cancel shutdown. The first press on a dark screen wakes the display. **Setup → Power → Battery → Show Battery** selects **Percent** (default) or **Voltage** beside the battery icon.

**Setup → Power → Battery → CPU Power Saver** is on by default in the standalone firmware. It lowers the CPU clock during lighter workloads.

**Battery Color → By Percent** makes the icon green at 50% and above, amber from 21% to 49%, and red at 20% or below. It works with either battery readout format and is off by default.

**Low Battery Mode** defaults to **Auto**. After five seconds at 20% or below on battery power, it shows a red **LOW** label, temporarily uses the Light theme, caps the backlight at 15%, and refreshes live readings up to five times per second. Buttons and alerts still update promptly. Connecting external power or reaching 25% restores the normal display.

**Battery Overvolt** defaults to **4.20 V**. Choose **Off** or **4.10–4.24 V** in 0.01 V steps. After 30 seconds of filtered readings above the setting, **Battery Voltage Alert** shows the selected threshold. The alert clears when the reading returns to or below the threshold. Hold **HOLD/SAVE** for three seconds to dismiss it early.

**Low Volt Shutdown** offers **2.50–3.50 V** in 0.01 V steps. It defaults to **3.10 V**. A shutdown notice appears after 30 continuous seconds beyond the selected threshold. Shutdown follows 10 seconds later if the condition persists. At or below 2.50 V on battery power, shutdown starts as soon as the two-second voltage average reaches that floor. Plugging in external power cancels a low-voltage countdown. **Unplug USB to stop charging.** The charger can keep operating after the meter shuts down.

| Power Setup | Power-off progress |
| --- | --- |
| ![Power Setup with Display, Battery, and Restore Last Session](screenshots/power-setup.png) | ![Hold-to-power-off screen with the progress bar partially filled](screenshots/power-off-hold.png) |

![Battery settings with CPU Power Saver enabled](screenshots/readme-battery.png)

### Light theme

In Light mode, the default scope plot uses the Daylight colors. The scope shows **PROBE OUT** when the probe compensation signal is driving the generator jack.

| Meter | Scope | Generator |
| --- | --- | --- |
| ![Light theme meter reading](screenshots/meter-light.png) | ![Light scope with probe output indicated](screenshots/scope-light.png) | ![Light theme generator](screenshots/generator-light.png) |

## Build and maintain

```sh
make firmware-ztk        # Build the standalone single-file ZT703S factory USB package
make firmware-recovery   # Build the small ZT703S recovery installer for the factory RAM drive
make firmware            # Build the standard ZT703S application with the Arm toolchain
make check-firmware      # Verify all linked ZT703S images and Recovery packages
make check-boot          # Exercise standalone boot on a modeled Cortex-M7 (Python Unicorn 2.1)
make test                # Run the host firmware tests
make screenshots         # Rebuild the renderer and refresh the PNGs in this manual
make check-screenshots   # Check the committed PNGs against a fresh render
```

The Setup menu shows the CarlOSC version and build from `src/version.hpp`. Firmware built from a Git checkout also shows the short commit ID. A trailing `+` marks a build with tracked changes.

The [release guide](releases/README.md) explains version tags. For screenshots, add a fixture in [the preview renderer](../tests/preview.cpp), reference the PNG in this manual and run `make screenshots`. Verify with `make check-screenshots`.

[Technical reference](technical-reference.md) · [Serial Debug app](../web/carlosc-debug.html) · [Serial identity](technical-reference.md#usb-identity)
