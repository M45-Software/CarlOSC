// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "arrow_pad.hpp"
#include "generator.hpp"
#include "scope.hpp"

namespace carl {
inline InstrumentScreen currentInstrument(const Scope &scope, const Generator *generator) {
    if (scope.impedanceMode()) return InstrumentScreen::Impedance;
    if (scope.generatorSweep() || (generator && generator->active())) return InstrumentScreen::Generator;
    return scope.active() ? InstrumentScreen::Scope : InstrumentScreen::Meter;
}

inline InstrumentScreen currentInstrument(const Scope &scope, const Generator &generator) {
    return currentInstrument(scope, &generator);
}

inline InstrumentScreen currentInstrument(const Meter &meter, const Scope &scope, const Generator &generator) {
    const auto screen = currentInstrument(scope, generator);
    return screen == InstrumentScreen::Meter ? meter.instrumentTool() : screen;
}

inline bool sharedSetupVisible(const Meter &meter, const Scope &scope, const Generator *generator) {
    const auto instrument = currentInstrument(scope, generator);
    return !scope.generatorSweep() && !(generator && generator->active() && generator->setupMenu()) &&
           instrument != InstrumentScreen::Meter && meter.setupInstrument() == instrument &&
           (meter.info() || meter.clearHistoryPending());
}

inline unsigned generatorRepeatingArrows(const Meter &meter, const Scope &scope, const Generator &generator) {
    if (scope.generatorSweep() || meter.instrumentPicker() || meter.rotationMenu() ||
        sharedSetupVisible(meter, scope, &generator)) return 0;
    if (generator.levelsMenu()) return ArrowPad::Horizontal;
    return generator.onFace() && !generator.arbitrary() ? ArrowPad::Mask : 0;
}

inline bool scopeSetupShortcutAvailable(const Scope &scope) {
    return scope.active() && !scope.captureBrowser().active() &&
           (scope.measurementMenu() || (scope.panelPage() == Scope::PanelPage::Analyze && !scope.panelChild()) || (scope.plotView() && !scope.decoderView()));
}

inline bool panelMenuVisible(const Meter &meter, const Scope &scope, const Generator &generator) {
    return meter.info() || meter.rotationMenu() || meter.clearHistoryPending() || scope.generatorSweep() ||
           (generator.active() ? (generator.setupMenu() || generator.levelsMenu() || generator.layoutEditor() ||
                                  generator.awgBrowser() || generator.wavePicker()) :
            scope.active() && (!scope.plotView() || scope.decoderView() || scope.recordOverview() || scope.captureBrowser().active()));
}

inline bool meterHistoryShortcutAvailable(const Meter &meter, const Scope &scope, const Generator &generator) {
    return !scope.active() && !generator.active() && meter.favoriteKey() == Key::Count &&
           !panelMenuVisible(meter, scope, generator);
}

inline const char *panelHoldAction(Key key, const Meter &meter, const Scope &scope, const Generator &generator) {
    if (meter.storageFormatOpen() && key == Key::F1)
        return meter.storageFormatRequested() ? nullptr : "FORMAT STORAGE";
    if (key == Key::Mode && meter.instrumentTool() != InstrumentScreen::Meter) return "OPEN INSTRUMENTS";
    if (key == Key::Menu && panelMenuVisible(meter, scope, generator) &&
        meter.setupPage() != Meter::SetupPage::Restarting) return "EXIT TO READING";
    if (meter.rotationMenu() || meter.favoriteKey() != Key::Count || meter.info() || meter.clearHistoryPending())
        return nullptr;
    if (key == Key::Mode) return "OPEN INSTRUMENTS";
    if (key == Key::Menu && meterHistoryShortcutAvailable(meter, scope, generator))
        return meter.view() == MeterView::Trend ? "CLEAR GRAPH" : "CLEAR STATISTICS";
    if (generator.active()) {
        if (generator.hasSoftkeyHold(key)) {
            if (key == Key::F1) return "PICK WAVEFORM";
            if (key == Key::F2) return "OPEN SWEEP";
            return generator.arbitrary() ? "OPEN WAVEFORM FILES" : "OPEN LEVELS";
        }
        return nullptr;
    }
    if (!scope.active()) return meter.favoriteHoldAvailable(key) ? "ASSIGN SHORTCUT" : nullptr;
    if (!scope.softkeyHoldAvailable(key)) return nullptr;
    if (key == Key::F1) {
        if (scope.timeView() && scope.control() == Scope::Control::Cursor) return "CURSORS OFF";
        if (scope.canResumeCursors()) return "MOVE LINES";
        if (scope.selectedChannel() == Scope::MathTrace) return "OPEN MATH SETTINGS";
        return scope.timeView() ? "OPEN CHANNEL SETUP" : "SET PROBE RATIO";
    }
    if (key == Key::F2) {
        if (scope.spectrum()) return scope.spectrumRangeEditing() ? "RESET FFT RANGE" : "ADJUST FFT RANGE";
        return scope.resetZoomOnly() ? "RESET ZOOM AND PAN" : "REHOME VIEW";
    }
    if (key == Key::F3) return "OPEN TRIGGER SETTINGS";
    if (scope.spectrum()) return "RETURN TO TIME PLOT";
    return "OPEN SCOPE SETUP";
}

inline bool settingsResetKey(Key key, bool held, Meter &meter, Scope &scope, Generator &generator, uint32_t now) {
    if (!meter.info() || meter.setupInstrument() != currentInstrument(scope, generator)) return false;
    if (meter.setupPage() == Meter::SetupPage::Restarting) return true;
    if (meter.setupPage() != Meter::SetupPage::SettingsReset) return false;
    if (held) return true;
    if (key == Key::F1) {
        const auto instrument = currentInstrument(scope, generator);
        if (generator.remoteBusy() || !generator.maximumSampleRate() || !scope.resetSettings()) {
            meter.blockSettingsReset("FINISH THE ACTIVE OPERATION AND RETRY");
            return true;
        }
        generator.configureOutput(false);
        generator.show(false);
        generator.restorePreferences({});
        generator.show(instrument == InstrumentScreen::Generator);
        if (instrument == InstrumentScreen::Scope) scope.selectScreen(true);
        meter.resetSettings(instrument);
    } else meter.key(key == Key::Mode ? Key::F4 : key, now);
    return true;
}

inline bool instrumentPanelKey(Key key, bool held, Meter &meter, Scope &scope, Generator &generator,
                               uint32_t now, unsigned repeats = 0) {
    if (meter.storageFormatOpen()) {
        if (held && key == Key::F1) meter.confirmStorageFormat();
        else if (!held && (key == Key::F4 || key == Key::Mode)) meter.key(Key::F4, now);
        return true;
    }
    if (key == Key::Menu && held && meterHistoryShortcutAvailable(meter, scope, generator)) {
        meter.clearHistory(now);
        return true;
    }
    if (meter.instrumentTool() != InstrumentScreen::Meter) {
        if (key == Key::Mode) return false;
        if (!held) meter.key(key, now, repeats);
        return true;
    }
    using Page = Scope::PanelPage;
    const auto page = scope.panelPage();
    if (scope.generatorSweep()) {
        const bool impedance = scope.impedanceMode();
        if (impedance && key == Key::Mode) return false;
        if (held) return true;
        const bool showGenerator = !impedance || scope.impedanceReturnToGenerator();
        scope.key(key, repeats, now);
        if (!scope.transferPanel()) {
            scope.serviceSweep(generator, now);
            scope.leaveGeneratorSweep();
            generator.show(showGenerator);
            if (meter.info() && meter.setupInstrument() == InstrumentScreen::Generator) generator.openSetup();
        }
        return true;
    }
    if (page >= Page::Setup && meter.info() && scope.active() && !generator.active()) {
        if (!held) scope.panelKey(key, repeats, now);
        return true;
    }
    if ((generator.levelsMenu() || (generator.setupMenu() && meter.info())) && key == Key::Mode) {
        if (!held) generator.key(Key::F4);
        return true;
    }
    if (sharedSetupVisible(meter, scope, &generator)) {
        if (meter.setupPage() == Meter::SetupPage::Menu && meter.setupRow() == unsigned(Meter::SetupItem::Controls) &&
            key == Key::Menu) {
            if (generator.active()) generator.openSetup();
            else scope.openPanel(Page::Setup);
            return true;
        }
        meter.key(key == Key::Mode ? Key::F4 : key, now, repeats);
        return true;
    }
    if (key == Key::Menu && scope.active() && !generator.active() && scope.cursorMenu()) {
        scope.key(Key::F4, 0, now); // Apply the cursor selection just like DONE.
        scope.openPanel(Page::None);
        return true;
    }
    if (page != Page::None && !generator.active() && !meter.info()) {
        if (held && key == Key::Menu && scope.decoderDetailAvailable()) scope.openDecoderDetail();
        else if (!held) scope.panelKey(key, repeats, now);
        return true;
    }
    if ((generator.onFace() && key == Key::Power && !held) || (held && key == Key::F2 && generator.hasSoftkeyHold(key)) ||
        (generator.setupMenu() && generator.setupLayoutSelected() && key == Key::Menu)) {
        if (scope.openGeneratorSweep()) generator.show(false);
        return true;
    }
    if (generator.setupMenu() && generator.setupLayoutSelected() && key == Key::Left) return true;
    const bool scopeFace = !generator.active() && scopeSetupShortcutAvailable(scope);
    if (key == Key::Menu && (scopeFace || (generator.onFace() && !held))) {
        meter.showReading();
        meter.openSetup(currentInstrument(scope, generator));
        return true;
    }
    if (scopeFace && !meter.info() && scope.plotView() && !scope.recordOverview() &&
        scope.autoSetup() != Scope::AutoSetup::Searching) {
        if (!held && key == Key::F4 && scope.control() != Scope::Control::Zoom) {
            scope.openPanel(Page::Analyze, scope.control() == Scope::Control::Cursor ? 1 : 0);
            return true;
        }
        if (held && key == Key::F1 && !scope.canResumeCursors() &&
            scope.control() != Scope::Control::Cursor && scope.selectedChannel() == Scope::MathTrace) {
            scope.openPanel(Page::Math);
            return true;
        }
        if (held && key == Key::F4 && scope.softkeyHoldAvailable(key)) {
            scope.softkeyHold(key);
            return true;
        }
    }
    if (held && generator.hasSoftkeyHold(key)) {
        if (key == Key::F1) generator.openWavePicker();
        else if (generator.arbitrary()) generator.openTools();
        else generator.openLevels();
        return true;
    }
    return false;
}

// Use each editor's existing back/cancel path so in-progress storage operations can finish safely.
inline bool exitMenusOnHold(Key key, bool held, Meter &meter, Scope &scope, Generator &generator, uint32_t now) {
    if (key != Key::Menu || !held || meterHistoryShortcutAvailable(meter, scope, generator)) return false;
    if (meter.setupPage() == Meter::SetupPage::Restarting) return true;
    for (unsigned level = 0; level < 12 && panelMenuVisible(meter, scope, generator); ++level) {
        if (scope.generatorSweep()) {
            instrumentPanelKey(Key::F4, false, meter, scope, generator, now);
        } else if (generator.active() && (generator.setupMenu() || generator.levelsMenu() || generator.layoutEditor() ||
                                         generator.awgBrowser() || generator.wavePicker())) {
            generator.key(Key::F4);
        } else if (scope.active() && !generator.active() &&
                   (scope.panelPage() != Scope::PanelPage::None || !scope.plotView() ||
                    scope.decoderView() || scope.recordOverview() || scope.captureBrowser().active())) {
            if (scope.panelPage() != Scope::PanelPage::None) scope.panelKey(Key::F4, 0, now);
            else scope.key(Key::F4, 0, now);
        } else meter.showReading();
    }
    return true;
}

inline bool selectInstrument(InstrumentScreen target, Scope &scope, Generator &generator, uint32_t now = 0) {
    if (unsigned(target) >= BenchInstrumentCount) return false;
    if (target == InstrumentScreen::Impedance) {
        if (scope.impedanceMode()) return true;
        if (!generator.available() || !scope.openImpedanceMode(generator.active())) return false;
        generator.show(false);
        return true;
    }
    if (scope.impedanceMode()) {
        scope.key(Key::Mode);
        scope.serviceSweep(generator, now);
        scope.leaveGeneratorSweep();
    }
    if (target == InstrumentScreen::Generator) {
        if (!generator.available()) return false;
        generator.show(true);
        return true;
    }
    if (!scope.selectScreen(target == InstrumentScreen::Scope)) return false;
    generator.show(false);
    return true;
}

inline bool selectInstrument(InstrumentScreen target, Meter &meter, Scope &scope, Generator &generator,
                             uint32_t now = 0) {
    if (!meter.instrumentAvailable(target)) return false;
    if (unsigned(target) >= BenchInstrumentCount) {
        if (!selectInstrument(InstrumentScreen::Meter, scope, generator, now)) return false;
        meter.openInstrumentTool(target);
    } else {
        if (!selectInstrument(target, scope, generator, now)) return false;
        meter.showReading();
    }
    return true;
}

inline void instrumentPickerKey(Key key, Meter &meter, Scope &scope, Generator &generator, uint32_t now = 0) {
    const auto target = meter.instrumentChoice();
    if (key != Key::Menu || target == InstrumentScreen::Count) {
        meter.rotationKey(key);
        return;
    }
    selectInstrument(target, meter, scope, generator, now);
}

inline bool cycleInstrument(const InstrumentRotations &rotations, Scope &scope, Generator &generator, uint32_t now = 0) {
    const auto current = currentInstrument(scope, generator);
    return selectInstrument(InstrumentScreen(rotations.screens.next(unsigned(current))), scope, generator, now);
}

inline bool cycleInstrument(Meter &meter, Scope &scope, Generator &generator, uint32_t now = 0) {
    const auto current = currentInstrument(meter, scope, generator);
    return selectInstrument(InstrumentScreen(meter.rotations().screens.next(unsigned(current))), meter, scope, generator, now);
}
}
