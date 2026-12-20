// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "generator.hpp"
#include "meter_log_settings.hpp"
#include "meter_preferences.hpp"
#include "power.hpp"
#include "scope_preferences.hpp"
#include "trace_interpolation.hpp"

namespace carl {
struct Preferences {
    PowerSettings power;
    TraceInterpolation interpolation = DefaultTraceInterpolation;
    uint8_t traceStyle = 0;
    bool waveformAa = ScopePreferences::DefaultWaveformAa, measureWindow = false;
    MeterLogSettings log{};
    MeterPreferences meter{};
    MeterHoldTiming holdTiming{};
    MeterSelection meterSelection{};
    ScopePreferences scope = ScopePreferences::factoryDefaults();
    GeneratorPreferences generator{};
    InstrumentRotations rotations{};
    ImpedanceReferenceProfiles impedanceReferences{};
};

class PreferenceJournal {
public:
    using Read = uint32_t (*)(unsigned);
    using Write = bool (*)(unsigned, uint32_t);
    static constexpr unsigned SchemaVersion = 2;
    static constexpr unsigned WordsPerSlot = 5, Words = 2 * WordsPerSlot;
    static constexpr unsigned FileBytes = WordsPerSlot * 4;
    static constexpr unsigned HoldFileBytes = 32, JunctionFileBytes = 36, SelectionFileBytes = 40;
    static constexpr unsigned ScopeFileBytes = 64, GeneratorFileBytes = 80, RotationsFileBytes = 92;
    static constexpr unsigned InterleaveOffsetFileBytes = 96, InterleaveMatchFileBytes = 148, BodeFileBytes = 156;
    static constexpr unsigned InterleaveFirFileBytes = 192, InterleaveFirProfilesFileBytes = 300;
    static constexpr unsigned CursorBytes = 8, ReadoutBytes = 8, TriggerLevelBytes = 28;
    static constexpr unsigned MathBytes = 4, MarkerBytes = 4, ViewportBytes = 8, ReductionBytes = 4, Interleave360Bytes = 4;
    static constexpr unsigned PlotColorBytes = 20, ScopeUiColorBytes = 16;
    static constexpr unsigned MeterAppearanceBytes = 52, FavoriteCycleBytes = 8, ProbeZeroBytes = 4;
    // The spare final halfword stores theme IDs, or the RGB565 background when the mask carries the IDs.
    static_assert(MeterAppearance::Count % 2 == 1);
    static_assert(MeterAppearanceBytes == ((8 + 2 * MeterAppearance::Count + 3) & ~3u));
    static_assert(PlotColorBytes == 2 * (1 + ScopePreferences::PlotOverrides::PlotCount));
    static_assert(ScopeUiColorBytes == ((2 * (1 + ScopePreferences::PlotOverrides::Count -
                                               ScopePreferences::PlotOverrides::PlotCount) + 3u) & ~3u));
    static constexpr unsigned TypeKBytes = 8, TypeKPointBytes = 24, AlternateColorBytes = 4;
    static constexpr unsigned RgbDetailBytes = sizeof(UiColors{}.rgbDetails);
    static constexpr unsigned ImpedanceReferenceBytes = (ImpedanceReferenceProfiles::Count + 1) * 4;
    static constexpr unsigned DiskFileBytes = InterleaveFirProfilesFileBytes + CursorBytes + ReadoutBytes +
                                              TriggerLevelBytes + MathBytes + MarkerBytes + ViewportBytes + ReductionBytes +
                                              Interleave360Bytes + PlotColorBytes + ScopeUiColorBytes + MeterAppearanceBytes + FavoriteCycleBytes + ProbeZeroBytes + TypeKBytes + TypeKPointBytes + AlternateColorBytes + RgbDetailBytes + ImpedanceReferenceBytes;
    PreferenceJournal(Read read, Write write) : read_(read), write_(write) {}

    bool load(Preferences &preferences) {
        sequence_ = next_ = 0;
        power_ = encodePower(preferences);
        display_ = encodeDisplay(preferences);
        powerHold_ = preferences.power.powerHold;
        settingsFlags_ = settingsFlags(preferences);
        probeZero_ = preferences.meter.probeZero;
        sleepDelay_ = preferences.power.sleepDelay;
        scopeStatusTint_ = preferences.power.scopeStatusTint;
        uint32_t a[WordsPerSlot], b[WordsPerSlot];
        for (unsigned i = 0; i < WordsPerSlot; ++i) {
            a[i] = read_(i);
            b[i] = read_(WordsPerSlot + i);
        }
        writable_ = ownedOrEmpty(a) && ownedOrEmpty(b);
        Preferences first, second;
        const bool goodA = decodeRtc(a, first), goodB = decodeRtc(b, second);
        if (!goodA && !goodB) return false;
        const bool useB = goodB && (!goodA || int16_t(uint16_t(b[1] - a[1])) > 0);
        const auto *slot = useB ? b : a;
        preferences = useB ? second : first;
        remember(slot, useB ? 0 : WordsPerSlot, preferences);
        return true;
    }

    bool writable() const { return writable_; }

    bool save(const Preferences &preferences) {
        if (!preferences.log.valid() || !preferences.meter.valid() ||
            preferences.power.sleepDelay >= std::size(PowerSettings::SleepMinutes) ||
            preferences.power.powerHold >= PowerHold::Duration::Count) return false;
        const auto power = encodePower(preferences), display = encodeDisplay(preferences);
        if (!writable_) return false;
        const auto hold = preferences.power.powerHold;
        if (power == power_ && display == display_ && hold == powerHold_ &&
            preferences.meter.probeZero == probeZero_ && preferences.power.sleepDelay == sleepDelay_ &&
            preferences.power.scopeStatusTint == scopeStatusTint_ &&
            settingsFlags(preferences) == settingsFlags_)
            return true;
        const auto sleep = encodeSleepDelay(preferences.power);
        uint32_t slot[] = {withSettings(baseOwner(preferences.power), settingsFlags(preferences)),
                           uint32_t(uint16_t(sequence_ + 1)) | (sleep << RtcSleepShift), power, display, 0};
        // Keep the 16-bit RTC generation, with lead resistance and sleep in
        // the upper half. The original all-ones disabled lead value still loads.
        if (preferences.meter.probeZero != MeterPreferences::DefaultProbeZero) {
            slot[0] |= ProbeZeroOwnerFlag;
            const auto probe = encodeProbeZero(preferences.meter.probeZero);
            slot[1] |= (probe == ProbeZeroDisabled && sleep ? RtcProbeZeroDisabled : probe) << 16;
        }
        slot[4] = checksum(slot);
        Preferences checked;
        if (!decodeRtc(slot, checked)) return false;
        if (!write_(next_ + 4, 0)) return false;
        for (unsigned i = 0; i < WordsPerSlot; ++i)
            if (!write_(next_ + i, slot[i])) return false;
        remember(slot, WordsPerSlot - next_, checked);
        return true;
    }

    static void exportFile(const Preferences &preferences, uint8_t (&bytes)[FileBytes], uint32_t sequence = 0) {
        uint32_t words[] = {withSettings(baseOwner(preferences.power), settingsFlags(preferences)), sequence,
                            encodePower(preferences), encodeDisplay(preferences), 0};
        words[4] = checksum(words);
        for (unsigned i = 0; i < FileBytes; ++i) bytes[i] = uint8_t(words[i / 4] >> (8 * (i % 4)));
    }

    static bool importFile(const uint8_t (&bytes)[FileBytes], Preferences &preferences) {
        Preferences candidate;
        uint32_t sequence;
        if (!decodeFile(bytes, candidate, sequence) || sequence) return false;
        preferences = candidate;
        return true;
    }

    static bool decodeFile(const uint8_t (&bytes)[FileBytes], Preferences &preferences, uint32_t &sequence) {
        uint32_t words[WordsPerSlot]{};
        for (unsigned i = 0; i < FileBytes; ++i) words[i / 4] |= uint32_t(bytes[i]) << (8 * (i % 4));
        Preferences candidate;
        if (!decode(words, candidate)) return false;
        preferences = candidate;
        sequence = words[1];
        return true;
    }

    // Voltage selections are relative to their defaults. The warning enable flag is also in the RTC.
    static constexpr unsigned batteryLimitBits(const BatteryLimits &limits) {
        return (limits.warning ? limits.warning ^ BatteryLimits::DefaultWarning : 0u) |
               (unsigned(limits.lowOff ^ BatteryLimits::DefaultLow) << 4);
    }

    // Omit default sections from the current schema.
    static unsigned exportDisk(const Preferences &preferences, uint8_t (&bytes)[DiskFileBytes], uint32_t sequence = 0) {
        const bool resistorProfiles = !(preferences.impedanceReferences == ImpedanceReferenceProfiles{});
        const bool junction = preferences.meter.manualJunctionDeciC != MeterPreferences::DefaultJunction;
        const bool customFavorites = preferences.meter.favorites != MeterPreferences::DefaultFavorites;
        const bool selection = customFavorites || preferences.meterSelection.function != Function::Other;
        const bool meterAppearance = preferences.meter.uiColors.extended() || preferences.meter.hybrid || preferences.meter.appearance.mask || preferences.meter.appearance.bold;
        const bool customCycles = preferences.meter.cycles != MeterPreferences::Cycles{};
        const bool customProbeZero = preferences.meter.probeZero != MeterPreferences::DefaultProbeZero;
        const bool typeK = !(preferences.meter.typeK == TypeKProfiles{});
        const bool scope = typeK || customProbeZero || customCycles || meterAppearance || !(preferences.scope == ScopePreferences::factoryDefaults());
        const uint32_t extensions = (preferences.scope.cursors == ScopePreferences::Cursors{} ? 0 : CursorOwnerFlag) |
                                    (preferences.scope.readouts == ScopePreferences::Readouts{} ? 0 : ReadoutOwnerFlag) |
                                    (preferences.scope.triggerLevels[0] == ScopePreferences::TriggerLevels{} &&
                                     preferences.scope.triggerLevels[1] == ScopePreferences::TriggerLevels{} ? 0 : TriggerLevelOwnerFlag) |
                                    (preferences.scope.math == ScopePreferences::MathOptions{} ? 0 : MathOwnerFlag) |
                                    (preferences.scope.hiddenPlotLabels ? MarkerOwnerFlag : 0) |
                                    (preferences.scope.viewport == ScopePreferences::Viewport{} ? 0 : ViewportOwnerFlag) |
                                    (preferences.scope.reduction == ScopePreferences::Reduction::Peak ? 0 : ReductionOwnerFlag) |
                                    (preferences.scope.interleave.shift360 == InterleaveOffsets::Missing &&
                                     preferences.scope.interleave.shift360Loaded == InterleaveOffsets::Missing ? 0 : Interleave360OwnerFlag) |
                                    (preferences.scope.plotOverrides.mask & ScopePreferences::PlotOverrides::PlotMask ? PlotColorOwnerFlag : 0) |
                                    (preferences.scope.plotOverrides.mask >> ScopePreferences::PlotOverrides::PlotCount ? ScopeUiColorOwnerFlag : 0) |
                                    (meterAppearance ? MeterAppearanceOwnerFlag : 0) | (customCycles ? FavoriteCycleOwnerFlag : 0) |
                                    (customProbeZero ? ProbeZeroOwnerFlag : 0);
        const bool generator = preferences.power.compatibleUsbIdentity ||
                               preferences.scope.plotColors != ScopePreferences::PlotColors::Current ||
                               preferences.scope.gridStyle != ScopePreferences::GridStyle::Major ||
                               preferences.scope.view != ScopePreferences::View::Time ||
                               !(preferences.scope.fft == ScopePreferences::FftOptions{}) ||
                               !(preferences.generator == GeneratorPreferences{});
        const bool interleave = preferences.scope.interleave.any();
        const bool matching = preferences.scope.interleaveMatch.any();
        const bool counter = !(preferences.scope.counter == ScopePreferences::Counter{});
        const auto &sweep = preferences.scope.sweep;
        const auto &offsets280 = preferences.scope.interleave;
        const bool fast280 = offsets280.shift280Fast != InterleaveOffsets::Missing;
        const bool interleave280 = offsets280.shift280 != InterleaveOffsets::Missing || fast280;
        const bool bode = !(sweep == ScopePreferences::Sweep{});
        const auto firCount = preferences.scope.interleaveFir.count();
        const bool fir = firCount != 0;
        const bool longRecord = bode || interleave280 || fir;
        const bool extended = interleave || matching || counter || bode || fir ||
                              !(preferences.rotations == InstrumentRotations{}) || !preferences.meter.largeReadout || preferences.meter.hideTrailingZeros ||
                              preferences.scope.layout || preferences.scope.swapChannels ||
                              preferences.scope.persistence != ScopePreferences::Persistence::Off ||
                              preferences.scope.channel[0].traceBrightness != 100 ||
                              preferences.scope.channel[1].traceBrightness != 100 ||
                              preferences.scope.channel[0].density != ScopePreferences::Density::Off ||
                              preferences.scope.channel[1].density != ScopePreferences::Density::Off ||
                              preferences.scope.channel[0].densityColor || preferences.scope.channel[1].densityColor;
        const unsigned batteryLimits = batteryLimitBits(preferences.power.batteryLimits);
        if (!extended && !generator && !scope && !selection && !resistorProfiles && !junction && !batteryLimits &&
            preferences.power.fkeyHold == PowerSettings::DefaultFkeyHold && !encodeSleepDelay(preferences.power) &&
            preferences.holdTiming == MeterHoldTiming{}) {
            uint8_t compact[FileBytes];
            exportFile(preferences, compact, sequence);
            for (unsigned i = 0; i < DiskFileBytes; ++i) bytes[i] = i < FileBytes ? compact[i] : 255;
            return FileBytes;
        }
        static_assert(MeterHoldTiming::Count == 6);
        const unsigned baseSize = firCount > 1 ? InterleaveFirProfilesFileBytes : fir ? InterleaveFirFileBytes :
                              longRecord ? BodeFileBytes : matching || counter ? InterleaveMatchFileBytes : interleave ? InterleaveOffsetFileBytes : extended ? RotationsFileBytes :
                              generator ? GeneratorFileBytes : scope ? ScopeFileBytes : selection ? SelectionFileBytes :
                              junction ? JunctionFileBytes : HoldFileBytes;
        const auto owner = firCount > 1 ? InterleaveFirProfilesOwner : fir ? InterleaveFirOwner :
                           interleave280 ? Interleave280Owner : bode ? BodeOwner : counter ? CounterOwner : matching ? InterleaveMatchOwner : interleave ? InterleaveOwner : extended ? RotationsOwner :
                           generator ? GeneratorOwner : scope ? ScopeOwner : selection ? SelectionOwner :
                           junction ? JunctionOwner : HoldOwner;
        const bool points = typeK;
        const auto &uiColors = preferences.meter.uiColors;
        const bool alternateColor = uiColors.alternateRow != UiColors::InheritedBackground || uiColors.scopeBadges;
        const bool rgbDetails = uiColors.hasRgbDetails();
        const unsigned size = baseSize + extensionBytes(extensions) + (typeK ? TypeKBytes : 0) + (points ? TypeKPointBytes : 0) +
                              (alternateColor ? AlternateColorBytes : 0) + (rgbDetails ? RgbDetailBytes : 0) +
                              (resistorProfiles ? ImpedanceReferenceBytes : 0);
        uint32_t words[DiskFileBytes / 4]{withSettings(owner | extensions, settingsFlags(preferences)), sequence,
                                        encodePower(preferences), encodeDisplay(preferences)};
        for (unsigned i = 0; i < MeterHoldTiming::Count; ++i)
            words[4 + i / 2] |= uint32_t(preferences.holdTiming.values[i]) << (16 * (i % 2));
        static_assert(MeterHoldTiming::DelaySeconds == 0 && MeterHoldTiming::Limits[0].maximum < (1 << 6));
        // The zero-band field reserves three bits for the F-key hold duration.
        static_assert(MeterHoldTiming::ZeroDigits == 5 && MeterHoldTiming::Limits[5].maximum < (1 << 10));
        static_assert(PowerSettings::FkeyHoldChoices == 8);
        words[6] |= uint32_t(preferences.power.fkeyHold ^ DiskFkeyHoldBase) << 29;
        if (!preferences.power.scopeStatusTint) words[6] |= DiskScopeTintOff;
        if (rgbDetails) words[6] |= DiskThemeRgbDetails;
        if (resistorProfiles) words[6] |= DiskImpedanceReferences;
        static_assert(MeterHoldTiming::RearmDigits == 3 && MeterHoldTiming::Limits[3].maximum < (1 << 10));
        words[5] |= encodeSleepDelay(preferences.power) << DiskSleepShift;
        words[4] |= uint32_t(preferences.power.powerHold) << 14;
        static_assert(MeterHoldTiming::BandDigits == 2 && MeterHoldTiming::Limits[2].maximum < 128);
        if (batteryLimits) {
            words[4] |= ExtendedBatteryLimitsFlag | (batteryLimits >> 4) << 6;
            words[5] |= (batteryLimits & 15u) << 7;
        }
        if (baseSize >= JunctionFileBytes) words[7] = unsigned(int(preferences.meter.manualJunctionDeciC) + 32768);
        if (baseSize >= SelectionFileBytes)
            words[8] = unsigned(preferences.meterSelection.function) | (unsigned(preferences.meterSelection.range + 2) << 8);
        // Each shortcut nibble is relative to its factory assignment.
        if (customFavorites) {
            for (unsigned i = 0; i < preferences.meter.favorites.size(); ++i)
                words[8] |= (unsigned(preferences.meter.favorites[i]) ^ unsigned(MeterPreferences::DefaultFavorites[i])) << (16 + 4 * i);
        }
        if (baseSize >= ScopeFileBytes) encodeScope(words + 9, preferences.scope);
        if (baseSize >= GeneratorFileBytes) {
            const auto &settings = preferences.generator;
            const auto &fft = preferences.scope.fft;
            // The previously unused high byte stays zero for the original view and FFT defaults.
            static_assert(unsigned(ScopePreferences::View::Count) == 4 && unsigned(SpectrumWindow::Blackman) == 3);
            const uint32_t plot = uint32_t(preferences.scope.view) | (uint32_t(fft.window) ^ uint32_t(SpectrumWindow::Hann)) << 2 |
                                  uint32_t(fft.channel) << 4 | uint32_t(fft.linear) << 5 | uint32_t(fft.fullRate) << 6 |
                                  uint32_t(!fft.removeDc) << 7;
            words[15] = settings.milliHz;
            words[16] = settings.arbitraryRate;
            words[17] = (uint32_t(settings.low) & 4095u) | (uint32_t(settings.high) & 4095u) << 12 | plot << 24;
            words[18] = uint32_t(settings.duty) | uint32_t(settings.wave) << 10 |
                        uint32_t(settings.level) << 13 | uint32_t(settings.drive) << 15 |
                        uint32_t(settings.restoreOutput) << 17 | uint32_t(settings.lastOutputOn) << 18 |
                        uint32_t(settings.arbitrarySelected) << 19 | uint32_t(settings.layout) << 20 |
                        uint32_t(preferences.power.compatibleUsbIdentity) << 23 |
                        uint32_t(preferences.power.usbController) << 24 |
                        uint32_t(preferences.scope.plotColors) << 26 |
                        uint32_t(settings.low > 4095 || settings.high > 4095) << 28 |
                        uint32_t(preferences.scope.gridStyle) << 29;
        }
        if (extended) {
            const bool expanded = extendedInstrumentOrder(preferences.rotations);
            encodeRotations(words + 19, preferences.rotations, expanded);
            if (expanded) {
                const uint32_t mode = encodeInstrumentOrder(preferences.rotations);
                words[8] |= 0x80u;
                words[7] |= (mode & 255u) << 16;
                words[20] |= ((mode >> 8) & 2047u) << 20;
                words[18] |= (mode >> 19) << 31;
            }
            words[7] |= uint32_t(preferences.scope.layout) << 24 |
                        uint32_t(preferences.scope.swapChannels) << 27 | uint32_t(preferences.scope.persistence) << 28;
            words[20] |= uint32_t(!preferences.meter.largeReadout) << 31;
            words[21] |= uint32_t(preferences.meter.hideTrailingZeros) << 21;
            for (unsigned ch = 0; ch < 2; ++ch) {
                words[21] |= uint32_t((100 - preferences.scope.channel[ch].traceBrightness) / 10) << (13 + ch * 4);
                const auto &input = preferences.scope.channel[ch];
                words[21] |= (uint32_t(input.density) | uint32_t(input.densityColor) << 2) << (22 + ch * 5);
            }
        }
        if (baseSize >= InterleaveOffsetFileBytes) {
            const auto &offsets = preferences.scope.interleave;
            words[22] = uint8_t(offsets.shift[0]) | (uint32_t(uint8_t(offsets.shift[1])) << 8) |
                        (uint32_t(offsets.factoryIdentity) << 16);
        }
        if (baseSize >= InterleaveMatchFileBytes) {
            encodeInterleaveMatch(words + 23, preferences.scope.interleaveMatch);
            if (counter) {
                words[30] |= encodeCounter(preferences.scope.counter) << 16;
                words[25] |= uint32_t(uint8_t(preferences.scope.counter.fastPpm / 10)) << 8;
            }
        }
        if (longRecord) {
            const auto start = encodeSweepFrequency(sweep.start), stop = encodeSweepFrequency(sweep.stop);
            words[36] = (start & 15u) | (stop & 15u) << 4 | (start & 16u) << 16 | (stop & 16u) << 17 |
                        uint32_t(sweep.averages) << 8 |
                        uint32_t(sweep.settle) << 10 | uint32_t(sweep.drive) << 14 | uint32_t(sweep.density) << 17;
            words[37] = uint32_t(sweep.low) | uint32_t(sweep.high) << 12;
            if (interleave280 || fir) words[37] |= uint32_t(uint8_t(preferences.scope.interleave.shift280)) << 24;
            // Zero marks an absent fast offset. Present signed offsets are biased by 17.
            if (fast280) words[36] |= uint32_t(int(offsets280.shift280Fast) + 17) << 22;
        }
        unsigned profileAt = 38;
        for (const auto &profile : preferences.scope.interleaveFir.entries) {
            if (!profile.any()) continue;
            encodeInterleaveFir(words + profileAt, profile);
            profileAt += 9;
        }
        unsigned at = baseSize / 4 - 1;
        if (extensions & CursorOwnerFlag) {
            const auto &settings = preferences.scope.cursors;
            words[at] = uint32_t(settings.position[0]) | uint32_t(settings.position[1]) << 16;
            words[at + 1] = uint32_t(settings.position[2]) | uint32_t(settings.position[3]) << 8 |
                            uint32_t(settings.valid() ? unsigned(settings.mode) : 255u) << 16 |
                            uint32_t(settings.channel) << 24;
            at += CursorBytes / 4;
        }
        if (extensions & ReadoutOwnerFlag) {
            const auto &settings = preferences.scope.readouts;
            static_assert(unsigned(Measurement::Count) <= 16 && ScopePreferences::Readouts::Slots == 4);
            for (unsigned ch = 0; ch < 2; ++ch)
                for (unsigned slot = 0; slot < ScopePreferences::Readouts::Slots; ++slot)
                    words[at] |= (uint32_t(settings.slots[ch][slot]) & 15u) << (16 * ch + 4 * slot);
            words[at + 1] = uint32_t(!settings.visible) | uint32_t(settings.secondPage) << 1 |
                            uint32_t(!settings.valid()) << 2 |
                            uint32_t(settings.averaging ^ ScopePreferences::Readouts::AveragingCodeBias) << 3 |
                            uint32_t(settings.refresh ^ ScopePreferences::Readouts::RefreshCodeBias) << 7 |
                            uint32_t(settings.twoRows) << 11;
            at += ReadoutBytes / 4;
        }
        if (extensions & TriggerLevelOwnerFlag) {
            for (unsigned ch = 0; ch < 2; ++ch) {
                const auto &levels = preferences.scope.triggerLevels[ch];
                words[at] |= uint32_t(levels.units) << (8 * ch);
                words[at + 1 + 3 * ch] = uint32_t(levels.edge);
                words[at + 2 + 3 * ch] = uint32_t(levels.low);
                words[at + 3 + 3 * ch] = uint32_t(levels.high);
            }
            at += TriggerLevelBytes / 4;
        }
        if (extensions & MathOwnerFlag) {
            const auto &math = preferences.scope.math;
            static_assert(ScopePreferences::MathOptions::CountScaleCount <= 16 &&
                          ScopePreferences::MathOptions::VoltageScaleCount <= 16);
            words[at] = math.valid() ? uint32_t(math.mode) | uint32_t(math.removeDc) << 2 |
                        uint32_t(math.gain[0]) << 3 | uint32_t(math.gain[1]) << 7 |
                        uint32_t(math.offset + 12) << 11 : UINT32_MAX;
            at += MathBytes / 4;
        }
        if (extensions & MarkerOwnerFlag) {
            words[at] = preferences.scope.hiddenPlotLabels;
            at += MarkerBytes / 4;
        }
        if (extensions & ViewportOwnerFlag) {
            const auto &viewport = preferences.scope.viewport;
            // Pan fits in signed 31 bits. The old sign extension means trigger lock is on.
            words[at] = viewport.valid() ? uint32_t(viewport.zoom) : 0;
            words[at + 1] = uint32_t(viewport.pan) ^ (viewport.lockTrigger ? 0 : ViewportUnlocked);
            at += ViewportBytes / 4;
        }
        if (extensions & ReductionOwnerFlag) {
            words[at] = uint32_t(preferences.scope.reduction);
            at += ReductionBytes / 4;
        }
        if (extensions & Interleave360OwnerFlag) {
            words[at] = uint8_t(preferences.scope.interleave.shift360) |
                        uint32_t(uint8_t(preferences.scope.interleave.shift360Loaded)) << 8;
            at += Interleave360Bytes / 4;
        }
        if (extensions & PlotColorOwnerFlag) {
            const auto &colors = preferences.scope.plotOverrides;
            words[at] = colors.mask & colors.PlotMask;
            for (unsigned i = 0; i < colors.PlotCount; ++i)
                words[at + (i + 1) / 2] |= uint32_t(colors.values[i]) << (16 * ((i + 1) & 1));
            at += PlotColorBytes / 4;
        }
        if (extensions & ScopeUiColorOwnerFlag) {
            const auto &colors = preferences.scope.plotOverrides;
            words[at] = colors.mask >> colors.PlotCount;
            for (unsigned i = 0; i < colors.Count - colors.PlotCount; ++i)
                words[at + (i + 1) / 2] |= uint32_t(colors.values[colors.PlotCount + i]) << (16 * ((i + 1) & 1));
            at += ScopeUiColorBytes / 4;
        }
        if (extensions & MeterAppearanceOwnerFlag) {
            const auto &appearance = preferences.meter.appearance;
            words[at] = appearance.mask;
            words[at + 1] = uint32_t(preferences.meter.hybrid) | (uint32_t(appearance.bold) << 1) |
                            (preferences.meter.uiColors.packed << 4);
            for (unsigned i = 0; i < appearance.Count; ++i)
                words[at + 2 + i / 2] |= uint32_t(appearance.colors[i]) << (16 * (i & 1));
            const auto &ui = preferences.meter.uiColors;
            static_assert(unsigned(UiTheme::Count) <= 16);
            unsigned themeWord;
            if (ui.background != UiColors::InheritedBackground) {
                // The tagged mask carries both theme IDs, leaving the full last halfword for RGB565.
                static_assert(MeterAppearance::Count == 21);
                words[at] |= RgbBackgroundFlag | (unsigned(ui.theme) << 21) | (unsigned(ui.base) << 25);
                themeWord = ui.background;
            } else {
                themeWord = 0x100u | unsigned(ui.theme) | (unsigned(ui.base) << 4);
            }
            words[at + MeterAppearanceBytes / 4 - 1] |= themeWord << 16;
            at += MeterAppearanceBytes / 4;
        }
        if (extensions & FavoriteCycleOwnerFlag) {
            for (unsigned slot = 0; slot < preferences.meter.cycles.size(); ++slot) {
                const auto &cycle = preferences.meter.cycles[slot];
                for (unsigned i = 0; i < FavoriteCycle::Limit; ++i)
                    if (cycle.modes[i] != Function::Other)
                        words[at + slot / 2] |= (uint32_t(cycle.modes[i]) + 1) << ((slot % 2) * 16 + i * 4);
            }
            at += FavoriteCycleBytes / 4;
        }
        if (alternateColor) {
            words[0] &= ~NoAlternateColorFlag;
            // The lower 17 bits store the RGB565 alternate row or its inherited sentinel.
            words[at++] = uiColors.alternateRow | (uint32_t(uiColors.scopeBadges) << 17);
        }
        if (customProbeZero) words[at++] = encodeProbeZero(preferences.meter.probeZero);
        if (typeK) {
            words[0] &= ~NoTypeKProfilesFlag;
            const auto &profiles = preferences.meter.typeK;
            words[at] = uint16_t(profiles.probes[0].offset) | uint32_t(uint16_t(profiles.probes[1].offset)) << 16;
            words[at + 1] = uint16_t(profiles.probes[2].offset) | uint32_t(profiles.active) << 16;
            if (points) {
                words[at + 1] |= 1u << 24; // Reference point block present.
                for (const auto &probe : profiles.probes) {
                    at += 2;
                    words[at] = uint16_t(probe.firstRaw) | uint32_t(uint16_t(probe.secondRaw)) << 16;
                    words[at + 1] = uint16_t(probe.secondReference);
                }
            }
        }
        auto *tail = words + size / 4 - 1;
        if (resistorProfiles) {
            const auto &refs = preferences.impedanceReferences;
            tail -= ImpedanceReferenceBytes / 4;
            tail[0] = refs.selected | uint32_t(refs.preset) << 8;
            std::copy(refs.milliohms.begin(), refs.milliohms.end(), tail + 1);
        }
        if (rgbDetails)
            std::copy(uiColors.rgbDetails.begin(), uiColors.rgbDetails.end(), tail - RgbDetailBytes / 4);
        words[size / 4 - 1] = crc(words, size / 4 - 1);
        for (unsigned i = 0; i < DiskFileBytes; ++i) bytes[i] = i < size ? uint8_t(words[i / 4] >> (8 * (i % 4))) : 255;
        return size;
    }

    static bool decodeDisk(const uint8_t (&bytes)[DiskFileBytes], unsigned size, Preferences &preferences, uint32_t &sequence) {
        if (size < FileBytes || diskRecordSize(bytes, size) != size) return false;
        if (size == FileBytes) {
            uint8_t compact[FileBytes];
            for (unsigned i = 0; i < FileBytes; ++i) compact[i] = bytes[i];
            return decodeFile(compact, preferences, sequence);
        }
        uint32_t words[DiskFileBytes / 4]{};
        for (unsigned i = 0; i < size; ++i) words[i / 4] |= uint32_t(bytes[i]) << (8 * (i % 4));
        if (words[size / 4 - 1] != crc(words, size / 4 - 1)) return false;
        const bool typeK = !(words[0] & NoTypeKProfilesFlag);
        const bool alternateColor = !(words[0] & NoAlternateColorFlag);
        words[0] |= NoTypeKProfilesFlag | NoAlternateColorFlag;
        const uint32_t extensions = words[0] & ExtensionMask;
        const bool rgbDetails = words[6] & DiskThemeRgbDetails;
        const bool resistorProfiles = words[6] & DiskImpedanceReferences;
        const unsigned referenceWord = size / 4 - 1 - (resistorProfiles ? ImpedanceReferenceBytes / 4 : 0);
        const unsigned rgbDetailsWord = rgbDetails ? referenceWord - RgbDetailBytes / 4 : 0;
        const auto flags = words[0] & SettingsMask;
        words[0] = withSettings(words[0] & ~ExtensionMask, CanonicalSettings);
        size = baseDiskRecordSize(words[0]);
        uint32_t base[]{withSettings(Owner, flags), words[1], words[2], words[3], 0};
        base[4] = checksum(base);
        Preferences candidate;
        if (!decode(base, candidate)) return false;
        candidate.power.powerHold = PowerHold::Duration((words[4] >> 14) & 3u);
        if (candidate.power.powerHold >= PowerHold::Duration::Count) return false;
        words[4] &= ~(3u << 14);
        const unsigned limits = (words[5] >> 7) & 511;
        auto &battery = candidate.power.batteryLimits;
        if (words[4] & ExtendedBatteryLimitsFlag) {
            if (limits > 15 || (!battery.warning && limits)) return false;
            if (battery.warning) {
                battery.warning = uint8_t(limits ^ BatteryLimits::DefaultWarning);
                if (!battery.warning) return false;
            }
            battery.lowOff = uint8_t(((words[4] >> 6) & 127u) ^ BatteryLimits::DefaultLow);
            words[4] &= ~(255u << 6);
        } else if (limits) return false;
        if (!battery.valid()) return false;
        words[5] &= ~(511u << 7);
        candidate.power.fkeyHold = uint8_t((words[6] >> 29) ^ DiskFkeyHoldBase);
        candidate.power.scopeStatusTint = !(words[6] & DiskScopeTintOff);
        words[6] &= ~((7u << 29) | DiskScopeTintOff | DiskThemeRgbDetails | DiskImpedanceReferences);
        candidate.power.sleepDelay = uint8_t(((words[5] >> DiskSleepShift) & SleepMask) ^ PowerSettings::DefaultSleepDelay);
        words[5] &= ~(SleepMask << DiskSleepShift);
        for (unsigned i = 0; i < MeterHoldTiming::Count; ++i)
            candidate.holdTiming.values[i] = uint16_t(words[4 + i / 2] >> (16 * (i % 2)));
        if (!candidate.holdTiming.valid()) return false;
        if (size >= JunctionFileBytes) {
            if ((size < RotationsFileBytes && (words[7] >> 16)) ||
                !MeterPreferences::validJunction(int(words[7] & 65535u) - 32768)) return false;
            candidate.meter.manualJunctionDeciC = int16_t(int(words[7] & 65535u) - 32768);
        }
        if (size >= SelectionFileBytes) {
            if ((words[8] & 0x80u) && size < RotationsFileBytes) return false;
            for (unsigned i = 0; i < candidate.meter.favorites.size(); ++i)
                candidate.meter.favorites[i] = Function(((words[8] >> (16 + 4 * i)) & 15u) ^
                                                       unsigned(MeterPreferences::DefaultFavorites[i]));
            const unsigned range = (words[8] >> 8) & 255u;
            if (range > 127) return false;
            candidate.meterSelection = {Function(words[8] & 127), int8_t(int(range) - 2)};
            if (!candidate.meterSelection.valid() ||
                (size == SelectionFileBytes && candidate.meterSelection.function == Function::Other && words[8] >> 16 == 0)) return false;
        }
        if (size >= ScopeFileBytes && !decodeScope(words + 9, candidate.scope)) return false;
        if (size >= GeneratorFileBytes) {
            const bool expanded = size >= RotationsFileBytes && (words[8] & 0x80u);
            if (words[18] & (expanded ? 0x10000000u : 0x90000000u)) return false;
            const auto plot = words[17] >> 24;
            candidate.scope.view = ScopePreferences::View(plot & 3u);
            candidate.scope.fft = {SpectrumWindow(((plot >> 2) & 3u) ^ uint32_t(SpectrumWindow::Hann)),
                                   uint8_t((plot >> 4) & 1u), bool(plot & 32u), bool(plot & 64u), !(plot & 128u),
                                   candidate.scope.fft.averaging};
            candidate.power.compatibleUsbIdentity = words[18] & (1u << 23);
            if ((flags & UsbModeMask) == UsbModeMask)
                candidate.power.usbController = PowerSettings::UsbController((words[18] >> 24) & 3u);
            candidate.scope.plotColors = ScopePreferences::PlotColors((words[18] >> 26) & 3u);
            candidate.scope.gridStyle = ScopePreferences::GridStyle((words[18] >> 29) & 3u);
            if (candidate.power.usbController >= PowerSettings::UsbController::Count) return false;
            candidate.generator = {words[15], words[16], uint16_t(words[17] & 4095), uint16_t((words[17] >> 12) & 4095),
                                   uint16_t(words[18] & 1023), GeneratorWave((words[18] >> 10) & 7),
                                   GeneratorLevel((words[18] >> 13) & 3), GeneratorSquareDrive((words[18] >> 15) & 3),
                                   bool(words[18] & (1u << 17)), bool(words[18] & (1u << 18)),
                                   bool(words[18] & (1u << 19)), uint8_t((words[18] >> 20) & 7u)};
            if (!candidate.generator.valid()) return false;
        }
        if (size >= RotationsFileBytes) {
            const bool expanded = words[8] & 0x80u;
            if (!decodeRotations(words + 19, candidate.rotations, expanded)) return false;
            if (expanded && !decodeInstrumentOrder(((words[7] >> 16) & 255u) |
                    (((words[20] >> 20) & 2047u) << 8) | ((words[18] >> 31) << 19), candidate.rotations)) return false;
            candidate.scope.layout = uint8_t((words[7] >> 24) & 7);
            candidate.scope.swapChannels = words[7] & (1u << 27);
            candidate.scope.persistence = ScopePreferences::Persistence((words[7] >> 28) & 7);
            // Word 7 bit 31 was Trace Glow. Ignore it in older profiles.
            if (candidate.scope.layout >= ScopePreferences::FaceOrderCount ||
                candidate.scope.persistence >= ScopePreferences::Persistence::Count) return false;
            // Word 7 still carries the retired meter block order in older backups.
            candidate.meter.largeReadout = !(words[20] >> 31);
            candidate.meter.hideTrailingZeros = words[21] & (1u << 21);
            for (unsigned ch = 0; ch < 2; ++ch) {
                const auto dim = (words[21] >> (13 + ch * 4)) & 15u;
                if (dim > 9) return false;
                candidate.scope.channel[ch].traceBrightness = uint8_t(100 - dim * 10);
                const auto density = words[21] >> (22 + ch * 5);
                candidate.scope.channel[ch].density = ScopePreferences::Density(density & 3u);
                candidate.scope.channel[ch].densityColor = uint8_t((density >> 2) & 7u);
                if (candidate.scope.channel[ch].density >= ScopePreferences::Density::Count ||
                    candidate.scope.channel[ch].densityColor >= ScopePreferences::DensityColors) return false;
            }
        }
        const bool interleave280 = words[0] == Interleave280Owner;
        const bool multipleFir = words[0] == InterleaveFirProfilesOwner;
        const bool fir = words[0] == InterleaveFirOwner || multipleFir;
        const bool longRecord = words[0] == BodeOwner || interleave280 || fir;
        if (size >= InterleaveOffsetFileBytes) {
            auto &offsets = candidate.scope.interleave;
            if (interleave280 || fir) {
                offsets.shift280 = int8_t(words[37] >> 24);
                const auto encoded = (words[36] >> 22) & 63u;
                if (encoded) offsets.shift280Fast = int8_t(int(encoded) - 17);
                if (interleave280 && offsets.shift280 == InterleaveOffsets::Missing && !encoded) return false;
            }
            offsets.shift[0] = int8_t(words[22]);
            offsets.shift[1] = int8_t(words[22] >> 8);
            offsets.factoryIdentity = uint16_t(words[22] >> 16);
        }
        if (size >= InterleaveMatchFileBytes) {
            const bool counter = words[0] == CounterOwner || (longRecord && ((words[30] >> 16) || (words[25] & 0xff00u)));
            if (counter) {
                if (!decodeCounter(words[30] >> 16, uint8_t(words[25] >> 8), candidate.scope.counter)) return false;
                words[30] &= 0xffffu;
                words[25] &= ~0xff00u;
            }
            if (!decodeInterleaveMatch(words + 23, candidate.scope.interleaveMatch) ||
                (!longRecord && !counter && !candidate.scope.interleaveMatch.any())) return false;
        }
        if (longRecord) {
            if (words[36] >> 28 || (!interleave280 && !fir && ((words[36] >> 22) || (words[37] >> 24)))) return false;
            auto &sweep = candidate.scope.sweep;
            sweep = {decodeSweepFrequency((words[36] & 15u) | ((words[36] >> 16) & 16u)),
                     decodeSweepFrequency(((words[36] >> 4) & 15u) | ((words[36] >> 17) & 16u)),
                     uint8_t((words[36] >> 8) & 3u),
                     uint8_t((words[36] >> 10) & 15u), ScopePreferences::Sweep::Drive((words[36] >> 14) & 7u),
                     uint16_t(words[37] & 4095u), uint16_t((words[37] >> 12) & 4095u), uint8_t((words[36] >> 17) & 7u)};
            if (!sweep.valid() || (!interleave280 && !fir && sweep == ScopePreferences::Sweep{})) return false;
        }
        if (fir) {
            const unsigned slots = multipleFir ? InterleaveFirProfiles::Capacity : 1;
            for (unsigned i = 0; i < slots; ++i) {
                const auto *entry = words + 38 + i * 9;
                bool blank = true;
                for (unsigned word = 0; word < 9; ++word) blank &= !entry[word];
                if (!blank && !decodeInterleaveFir(entry, candidate.scope.interleaveFir.entries[i])) return false;
            }
            if (candidate.scope.interleaveFir.count() < (multipleFir ? 2u : 1u) || !candidate.scope.interleaveFir.valid()) return false;
        }
        unsigned at = size / 4 - 1;
        if (extensions & CursorOwnerFlag) {
            const auto x = words[at], y = words[at + 1];
            candidate.scope.cursors = {ScopePreferences::CursorMode(uint8_t(y >> 16)), uint8_t(y >> 24),
                                       {uint16_t(x), uint16_t(x >> 16), uint8_t(y), uint8_t(y >> 8)}};
            if (!candidate.scope.cursors.valid()) return false;
            at += CursorBytes / 4;
        }
        if (extensions & ReadoutOwnerFlag) {
            const auto flags = words[at + 1];
            if (flags >> 12 || (flags & 4u)) return false;
            auto &settings = candidate.scope.readouts;
            settings.visible = !(flags & 1u);
            settings.secondPage = flags & 2u;
            settings.twoRows = flags & (1u << 11);
            settings.averaging = uint8_t(((flags >> 3) & 15u) ^ ScopePreferences::Readouts::AveragingCodeBias);
            settings.refresh = uint8_t(((flags >> 7) & 15u) ^ ScopePreferences::Readouts::RefreshCodeBias);
            for (unsigned ch = 0; ch < 2; ++ch)
                for (unsigned slot = 0; slot < ScopePreferences::Readouts::Slots; ++slot)
                    settings.slots[ch][slot] = Measurement((words[at] >> (16 * ch + 4 * slot)) & 15u);
            if (!settings.valid()) return false;
            at += ReadoutBytes / 4;
        }
        if (extensions & TriggerLevelOwnerFlag) {
            if (words[at] >> 16) return false;
            for (unsigned ch = 0; ch < 2; ++ch) {
                using Units = ScopePreferences::TriggerLevels::Units;
                auto &levels = candidate.scope.triggerLevels[ch];
                levels = {int32_t(words[at + 1 + 3 * ch]), int32_t(words[at + 2 + 3 * ch]),
                          int32_t(words[at + 3 + 3 * ch]), Units(uint8_t(words[at] >> (8 * ch)))};
                if (!levels.valid()) return false;
            }
            at += TriggerLevelBytes / 4;
        }
        if (extensions & MathOwnerFlag) {
            const auto value = words[at];
            if (value >> 16) return false;
            candidate.scope.math = {{int((value >> 3) & 15u), int((value >> 7) & 15u)},
                                    int((value >> 11) & 31u) - 12, ScopePreferences::MathMode(value & 3u),
                                    bool(value & 4u)};
            if (!candidate.scope.math.valid()) return false;
            at += MathBytes / 4;
        }
        if (extensions & MarkerOwnerFlag) {
            if (words[at] & ~uint32_t(ScopePreferences::HiddenPlotLabels)) return false;
            candidate.scope.hiddenPlotLabels = uint8_t(words[at]);
            at += MarkerBytes / 4;
        }
        if (extensions & ViewportOwnerFlag) {
            const uint32_t encodedPan = words[at + 1];
            const uint32_t sign = (encodedPan << 1) & ViewportUnlocked;
            candidate.scope.viewport = {int32_t(words[at]), int32_t((encodedPan & ~ViewportUnlocked) | sign),
                                        (encodedPan & ViewportUnlocked) == sign};
            if (!candidate.scope.viewport.valid()) return false;
            at += ViewportBytes / 4;
        }
        if (extensions & ReductionOwnerFlag) {
            if (words[at] >= unsigned(ScopePreferences::Reduction::Count)) return false;
            candidate.scope.reduction = ScopePreferences::Reduction(words[at]);
            at += ReductionBytes / 4;
        }
        auto &offsets = candidate.scope.interleave;
        if (extensions & Interleave360OwnerFlag) {
            if (size < InterleaveOffsetFileBytes || words[at] > UINT16_MAX) return false;
            offsets.shift360 = int8_t(words[at]);
            offsets.shift360Loaded = int8_t(words[at] >> 8);
            if (offsets.shift360 == InterleaveOffsets::Missing && offsets.shift360Loaded == InterleaveOffsets::Missing) return false;
            at += Interleave360Bytes / 4;
        }
        if (!offsets.valid() || (size == InterleaveOffsetFileBytes && !offsets.any())) return false;
        auto &colors = candidate.scope.plotOverrides;
        if (extensions & PlotColorOwnerFlag) {
            colors.mask = uint16_t(words[at]);
            for (unsigned i = 0; i < colors.PlotCount; ++i)
                colors.values[i] = uint16_t(words[at + (i + 1) / 2] >> (16 * ((i + 1) & 1)));
            if (!colors.mask || (colors.mask & ~colors.PlotMask)) return false;
            at += PlotColorBytes / 4;
        }
        if (extensions & ScopeUiColorOwnerFlag) {
            const auto mask = uint16_t(words[at]);
            if (!mask || mask >> (colors.Count - colors.PlotCount) || words[at + ScopeUiColorBytes / 4 - 1] >> 16) return false;
            colors.mask |= uint16_t(mask << colors.PlotCount);
            for (unsigned i = 0; i < colors.Count - colors.PlotCount; ++i)
                colors.values[colors.PlotCount + i] = uint16_t(words[at + (i + 1) / 2] >> (16 * ((i + 1) & 1)));
            at += ScopeUiColorBytes / 4;
        }
        if (extensions & MeterAppearanceOwnerFlag) {
            const auto flags = words[at + 1];
            const unsigned themeCode = words[at + MeterAppearanceBytes / 4 - 1] >> 16;
            if (!themeCode && !flags && !words[at]) return false;
            auto &appearance = candidate.meter.appearance;
            candidate.meter.hybrid = flags & 1u;
            appearance.bold = uint8_t((flags >> 1) & 7);
            candidate.meter.uiColors.packed = flags >> 4;
            auto &ui = candidate.meter.uiColors;
            appearance.mask = words[at];
            if (words[at] & RgbBackgroundFlag) {
                if (words[at] & 0x60000000u) return false;
                appearance.mask &= MeterAppearance::AllColors;
                ui.theme = UiTheme((words[at] >> 21) & 15);
                ui.base = UiTheme((words[at] >> 25) & 15);
                ui.background = themeCode;
            } else if ((themeCode >> 8) == 1) {
                ui.theme = UiTheme(themeCode & 15);
                ui.base = UiTheme((themeCode >> 4) & 15);
            } else return false;
            for (unsigned i = 0; i < appearance.Count; ++i)
                appearance.colors[i] = uint16_t(words[at + 2 + i / 2] >> (16 * (i & 1)));
            at += MeterAppearanceBytes / 4;
        }
        if (extensions & FavoriteCycleOwnerFlag) {
            for (unsigned slot = 0; slot < candidate.meter.cycles.size(); ++slot) {
                auto &cycle = candidate.meter.cycles[slot];
                for (unsigned i = 0; i < FavoriteCycle::Limit; ++i) {
                    const unsigned code = (words[at + slot / 2] >> ((slot % 2) * 16 + i * 4)) & 15u;
                    if (code > unsigned(Function::Other)) return false;
                    cycle.modes[i] = code ? Function(code - 1) : Function::Other;
                }
            }
            at += FavoriteCycleBytes / 4;
        }
        if (alternateColor) {
            if (!(extensions & MeterAppearanceOwnerFlag)) return false;
            const auto colors = words[at++];
            auto &ui = candidate.meter.uiColors;
            ui.alternateRow = colors & 0x1ffffu;
            ui.scopeBadges = uint16_t(colors >> 17);
            if (ui.alternateRow > UiColors::InheritedBackground ||
                (ui.alternateRow == UiColors::InheritedBackground && !ui.scopeBadges)) return false;
        }
        if (extensions & ProbeZeroOwnerFlag) {
            if (!validProbeZero(words[at])) return false;
            candidate.meter.probeZero = decodeProbeZero(words[at++]);
        }
        if (typeK) {
            auto &profiles = candidate.meter.typeK;
            profiles.probes[0].offset = int16_t(words[at]);
            profiles.probes[1].offset = int16_t(words[at] >> 16);
            profiles.probes[2].offset = int16_t(words[at + 1]);
            profiles.active = uint8_t(words[at + 1] >> 16);
            if (words[at + 1] >> 24) {
                for (auto &probe : profiles.probes) {
                    at += 2;
                    probe.firstRaw = int16_t(words[at]);
                    probe.secondRaw = int16_t(words[at] >> 16);
                    if (words[at + 1] >> 16) return false;
                    probe.secondReference = int16_t(words[at + 1]);
                }
            }
        }
        if (rgbDetails) {
            auto &ui = candidate.meter.uiColors;
            std::copy_n(words + rgbDetailsWord, ui.rgbDetails.size(), ui.rgbDetails.begin());
            if (!ui.hasRgbDetails()) return false;
        }
        if (resistorProfiles) {
            const auto active = words[referenceWord];
            if (active >> 16) return false;
            auto &refs = candidate.impedanceReferences;
            refs.selected = uint8_t(active);
            refs.preset = uint8_t(active >> 8);
            std::copy_n(words + referenceWord + 1, refs.milliohms.size(), refs.milliohms.begin());
            if (!refs.valid() || refs == ImpedanceReferenceProfiles{}) return false;
        }
        if (!colors.valid() || !candidate.meter.valid()) return false;
        preferences = candidate;
        sequence = words[1];
        return true;
    }

    static unsigned diskRecordSize(const uint8_t (&bytes)[DiskFileBytes], unsigned available = DiskFileBytes) {
        const uint32_t tagged = uint32_t(bytes[0]) | uint32_t(bytes[1]) << 8 | uint32_t(bytes[2]) << 16 |
                                uint32_t(bytes[3]) << 24;
        const auto baseSize = baseDiskRecordSize(withSettings((tagged | NoTypeKProfilesFlag | NoAlternateColorFlag) & ~ExtensionMask, CanonicalSettings));
        const auto extensions = tagged & ExtensionMask;
        const auto extra = extensionBytes(extensions) + ((tagged & NoTypeKProfilesFlag) ? 0 : TypeKBytes) +
                           ((tagged & NoAlternateColorFlag) ? 0 : AlternateColorBytes);
        if (extra && baseSize < ScopeFileBytes) return 0;
        const unsigned size = baseSize + extra;
        if (baseSize >= HoldFileBytes && available < HoldFileBytes) return 0;
        const bool rgbDetails = baseSize >= HoldFileBytes && (bytes[27] & (DiskThemeRgbDetails >> 24));
        if (rgbDetails && !(extensions & MeterAppearanceOwnerFlag)) return 0;
        const bool resistorProfiles = baseSize >= HoldFileBytes && (bytes[27] & (DiskImpedanceReferences >> 24));
        const unsigned tailBytes = (rgbDetails ? RgbDetailBytes : 0) + (resistorProfiles ? ImpedanceReferenceBytes : 0);
        if (tagged & NoTypeKProfilesFlag) return size + tailBytes;
        // The final byte before the reference points identifies their representation.
        if (available < size) return 0;
        const auto version = bytes[size - 5];
        return version == 1 ? size + TypeKPointBytes + tailBytes : 0;
    }

    static bool sameValues(const Preferences &a, const Preferences &b) {
        return encodePower(a) == encodePower(b) && encodeDisplay(a) == encodeDisplay(b) && a.holdTiming == b.holdTiming &&
               a.power.powerHold == b.power.powerHold && a.power.compatibleUsbIdentity == b.power.compatibleUsbIdentity &&
               a.power.fkeyHold == b.power.fkeyHold && a.power.sleepDelay == b.power.sleepDelay &&
               a.power.usbController == b.power.usbController &&
               batteryLimitBits(a.power.batteryLimits) == batteryLimitBits(b.power.batteryLimits) &&
               a.meter.manualJunctionDeciC == b.meter.manualJunctionDeciC && a.meter.typeK == b.meter.typeK &&
               a.meter.uiColors == b.meter.uiColors && a.meter.hideTrailingZeros == b.meter.hideTrailingZeros && a.meter.largeReadout == b.meter.largeReadout && a.meter.probeZero == b.meter.probeZero &&
               a.meter.favorites == b.meter.favorites && a.meter.cycles == b.meter.cycles && a.meter.hybrid == b.meter.hybrid && a.meter.appearance == b.meter.appearance &&
               settingsFlags(a) == settingsFlags(b) && a.power.scopeStatusTint == b.power.scopeStatusTint &&
               a.meterSelection == b.meterSelection &&
               a.scope == b.scope && a.generator == b.generator && a.rotations == b.rotations &&
               a.impedanceReferences == b.impedanceReferences;
    }

private:
    static constexpr unsigned RtcSleepShift = 29, DiskSleepShift = 26;
    // The disk format uses the original 1 second setting as its zero code.
    static constexpr unsigned DiskFkeyHoldBase = 3;
    static constexpr uint32_t SleepMask = 7, RtcProbeZeroDisabled = 0x1000, RtcProbeMask = 0x1fff;
    static_assert(std::size(PowerSettings::SleepMinutes) == SleepMask + 1 && MeterPreferences::MaxProbeZero < RtcProbeZeroDisabled);
    static constexpr uint32_t encodeSleepDelay(const PowerSettings &settings) {
        return (uint32_t(settings.sleepDelay) ^ PowerSettings::DefaultSleepDelay) & SleepMask;
    }
    static constexpr uint32_t ExtendedBatteryLimitsFlag = 1u << 13; // Disk format flag in the hold-delay word.
    static_assert(BatteryLimits::HighCount <= 16 && BatteryLimits::LowCount <= 128);
    static constexpr uint32_t Owner = 0x43525051; // CarlOSC settings schema 2. Compact section IDs share this schema.
    static constexpr uint32_t HoldOwner = 0x43525052, JunctionOwner = 0x43525053, SelectionOwner = 0x43525054;
    static constexpr uint32_t ScopeOwner = 0x43525055, GeneratorOwner = 0x43525056, RotationsOwner = 0x43525057;
    static constexpr uint32_t InterleaveOwner = 0x43525058;
    static constexpr uint32_t InterleaveMatchOwner = 0x43525059;
    static constexpr uint32_t CounterOwner = 0x4352505a;
    // The base record has no spare data bits. The owner stores short holds under the existing CRC.
    static constexpr uint32_t HalfHoldOwner = 0x4352505b, QuarterHoldOwner = 0x4352505c;
    static constexpr uint32_t CompactScopeTintOff = 0x20u; // Unused in all three compact owners.
    static constexpr uint32_t DiskImpedanceReferences = 1u << 26; // Numbered reference resistor profiles.
    static constexpr uint32_t DiskThemeRgbDetails = 1u << 27; // RGB565 details follow the existing extensions.
    static constexpr uint32_t DiskScopeTintOff = 1u << 28; // Extended records use a spare bit in the zero-band field.
    static constexpr uint32_t SolidSettingsRowsFlag = 0x00000400u;
    static constexpr uint32_t LightOwnerFlag = 0x00002000u;
    static constexpr uint32_t RgbBackgroundFlag = 0x80000000u; // In the meter appearance mask word.
    static constexpr uint32_t WarningOffFlag = 0x00000200u;
    static constexpr uint32_t HighDetailFlag = 0x00000080u;
    // Clear to enable battery colors by charge level.
    static constexpr uint32_t DefaultBatteryColorFlag = 0x00004000u;
    // Automatic low battery mode enable flag.
    static constexpr uint32_t AutoLowBatteryFlag = 0x00100000u;
    // Every existing owner has this bit set. Clear it to disable Power Saver.
    static constexpr uint32_t PowerSaverFlag = 0x00001000u;
    // Battery percentage display enable flag.
    static constexpr uint32_t PercentFlag = 0x40000000u;
    // The original owner pattern has both USB bits set and keeps USB mode in the extended profile.
    static constexpr uint32_t UsbEnabledFlag = 0x02000000u;
    static constexpr uint32_t UsbAutoFlag = 0x00400000u;
    static constexpr uint32_t UsbModeMask = UsbEnabledFlag | UsbAutoFlag;
    // All established owner IDs have bit 6 set. Clear it for Kelvin.
    static constexpr uint32_t NonKelvinFlag = 0x00000040u;
    static constexpr uint32_t CanonicalSettings = NonKelvinFlag | PercentFlag | UsbModeMask |
                                                  DefaultBatteryColorFlag | AutoLowBatteryFlag | PowerSaverFlag;
    static constexpr uint32_t SettingsMask = CanonicalSettings | LightOwnerFlag | WarningOffFlag |
                                             HighDetailFlag | SolidSettingsRowsFlag;
    static constexpr uint32_t withSettings(uint32_t owner, uint32_t flags) {
        return (owner & ~SettingsMask) | flags;
    }
    static constexpr uint32_t settingsFlags(const Preferences &preferences) {
        using Usb = PowerSettings::UsbController;
        return (preferences.meter.temperatureUnit == TemperatureUnit::Kelvin ? 0 : NonKelvinFlag) |
               (preferences.power.batteryPercent ? PercentFlag : 0) |
               (preferences.power.batteryColorByPercent ? 0 : DefaultBatteryColorFlag) |
               (preferences.power.lowBatteryMode ? AutoLowBatteryFlag : 0) |
               (preferences.power.powerSaver ? PowerSaverFlag : 0) |
               (preferences.power.alternatingRows ? 0 : SolidSettingsRowsFlag) |
               (preferences.power.usbController == Usb::Enabled ? UsbEnabledFlag :
                preferences.power.usbController == Usb::Auto ? UsbAutoFlag : 0) |
               (preferences.meter.uiColors.palette() == UiTheme::Light ? LightOwnerFlag : 0) |
               (preferences.meter.highDetail ? HighDetailFlag : 0) |
               (preferences.power.batteryLimits.warning ? 0 : WarningOffFlag);
    }

    // Keep the original 10 Hz–50 kHz codes and assign the new low steps to unused codes.
    static constexpr unsigned encodeSweepFrequency(unsigned index) {
        return index < 3 ? index + 12 : index < 15 ? index - 3 : index;
    }
    static constexpr uint8_t decodeSweepFrequency(unsigned code) {
        return uint8_t(code < 12 ? code + 3 : code < 15 ? code - 12 : code);
    }
    static constexpr uint32_t BodeOwner = 0x4352505d;
    static constexpr uint32_t Interleave280Owner = 0x4352505e;
    static constexpr uint32_t InterleaveFirOwner = 0x4352505f;
    static constexpr uint32_t InterleaveFirProfilesOwner = 0x43525060;
    // Optional data follows the base record in flag order, immediately before the CRC.
    // Set in every original owner. Clear to append the numbered temperature profiles before the CRC.
    // Clear when the RGB565 alternate row color follows the appearance block.
    static constexpr uint32_t NoAlternateColorFlag = 0x01000000u;
    static constexpr uint32_t NoTypeKProfilesFlag = 0x00020000u;
    static constexpr uint32_t CursorOwnerFlag = 0x80000000u;
    static constexpr uint32_t ReadoutOwnerFlag = 0x20000000u;
    static constexpr uint32_t TriggerLevelOwnerFlag = 0x10000000u;
    static constexpr uint32_t MathOwnerFlag = 0x08000000u;
    static constexpr uint32_t MarkerOwnerFlag = 0x04000000u;
    static constexpr uint32_t ViewportOwnerFlag = 0x00800000u;
    static constexpr uint32_t ReductionOwnerFlag = 0x00200000u;
    static constexpr uint32_t Interleave360OwnerFlag = 0x00080000u;
    static constexpr uint32_t PlotColorOwnerFlag = 0x00040000u;
    static constexpr uint32_t ScopeUiColorOwnerFlag = 0x00010000u;
    static constexpr uint32_t MeterAppearanceOwnerFlag = 0x00008000u;
    static constexpr uint32_t ProbeZeroOwnerFlag = 0x00000100u;
    static constexpr uint32_t ProbeZeroDisabled = 0xffffu;
    static constexpr uint32_t encodeProbeZero(int16_t value) {
        return value == MeterPreferences::NoProbeZero ? ProbeZeroDisabled : uint32_t(value);
    }
    static constexpr bool validProbeZero(uint32_t value) {
        return value <= MeterPreferences::MaxProbeZero || value == ProbeZeroDisabled;
    }
    static constexpr int16_t decodeProbeZero(uint32_t value) {
        return value == ProbeZeroDisabled ? MeterPreferences::NoProbeZero : int16_t(value);
    }
    static constexpr uint32_t FavoriteCycleOwnerFlag = 0x00000800u;
    static constexpr uint32_t ViewportUnlocked = 0x80000000u;
    static constexpr uint32_t ExtensionMask = CursorOwnerFlag | ReadoutOwnerFlag | TriggerLevelOwnerFlag | MathOwnerFlag |
                                              MarkerOwnerFlag | ViewportOwnerFlag | ReductionOwnerFlag | Interleave360OwnerFlag |
                                              PlotColorOwnerFlag | ScopeUiColorOwnerFlag | MeterAppearanceOwnerFlag | FavoriteCycleOwnerFlag | ProbeZeroOwnerFlag;
    static_assert(!(InterleaveFirProfilesOwner & ExtensionMask));

    static constexpr unsigned extensionBytes(uint32_t flags) {
        return (flags & CursorOwnerFlag ? CursorBytes : 0) + (flags & ReadoutOwnerFlag ? ReadoutBytes : 0) +
               (flags & TriggerLevelOwnerFlag ? TriggerLevelBytes : 0) + (flags & MathOwnerFlag ? MathBytes : 0) +
               (flags & MarkerOwnerFlag ? MarkerBytes : 0) + (flags & ViewportOwnerFlag ? ViewportBytes : 0) +
               (flags & ReductionOwnerFlag ? ReductionBytes : 0) + (flags & Interleave360OwnerFlag ? Interleave360Bytes : 0) +
               (flags & PlotColorOwnerFlag ? PlotColorBytes : 0) + (flags & ScopeUiColorOwnerFlag ? ScopeUiColorBytes : 0) +
               (flags & MeterAppearanceOwnerFlag ? MeterAppearanceBytes : 0) + (flags & FavoriteCycleOwnerFlag ? FavoriteCycleBytes : 0) +
               (flags & ProbeZeroOwnerFlag ? ProbeZeroBytes : 0);
    }

    static unsigned baseDiskRecordSize(uint32_t owner) {
        return baseHold(owner) < PowerHold::Duration::Count ? FileBytes : owner == HoldOwner ? HoldFileBytes :
               owner == JunctionOwner ? JunctionFileBytes : owner == SelectionOwner ? SelectionFileBytes :
               owner == ScopeOwner ? ScopeFileBytes : owner == GeneratorOwner ? GeneratorFileBytes :
               owner == RotationsOwner ? RotationsFileBytes : owner == InterleaveOwner ? InterleaveOffsetFileBytes :
               owner == InterleaveMatchOwner || owner == CounterOwner ? InterleaveMatchFileBytes :
               owner == BodeOwner || owner == Interleave280Owner ? BodeFileBytes :
               owner == InterleaveFirOwner ? InterleaveFirFileBytes :
               owner == InterleaveFirProfilesOwner ? InterleaveFirProfilesFileBytes : 0;
    }

    static void encodeInterleaveFir(uint32_t *words, const InterleaveFirProfile &profile) {
        words[0] = profile.setup.period.ticks;
        words[1] = profile.setup.period.hz;
        words[2] = profile.setup.frontEnd | (uint32_t(uint8_t(profile.setup.offset)) << 16) |
                   (uint32_t(profile.burst) << 24);
        words[3] = uint32_t(profile.factoryIdentity) | (uint32_t(uint16_t(profile.filter.zeroQ8)) << 16);
        for (unsigned i = 0; i < InterleaveFir::Taps; ++i)
            words[4 + i / 2] |= uint32_t(uint16_t(profile.filter.taps[i])) << (16 * (i % 2));
    }

    static bool decodeInterleaveFir(const uint32_t *words, InterleaveFirProfile &profile) {
        if (words[2] >> 25 || words[8] >> 16) return false;
        profile.setup = {{words[0], words[1]}, words[2] & 0xffffu, int8_t(words[2] >> 16)};
        profile.burst = words[2] & (1u << 24);
        profile.factoryIdentity = uint16_t(words[3]);
        profile.filter.zeroQ8 = int16_t(words[3] >> 16);
        for (unsigned i = 0; i < InterleaveFir::Taps; ++i)
            profile.filter.taps[i] = int16_t(words[4 + i / 2] >> (16 * (i % 2)));
        return profile.any() && profile.valid();
    }
    static constexpr uint32_t baseOwner(const PowerSettings &power) {
        const auto owner = power.powerHold == PowerHold::Duration::QuarterSecond ? QuarterHoldOwner :
                           power.powerHold == PowerHold::Duration::HalfSecond ? HalfHoldOwner : Owner;
        return owner | (power.scopeStatusTint ? 0 : CompactScopeTintOff);
    }
    static constexpr PowerHold::Duration baseHold(uint32_t owner) {
        using Duration = PowerHold::Duration;
        owner = withSettings(owner & ~CompactScopeTintOff, CanonicalSettings);
        return owner == Owner ? Duration::TwoSeconds : owner == HalfHoldOwner ? Duration::HalfSecond :
               owner == QuarterHoldOwner ? Duration::QuarterSecond : Duration::Count;
    }

    // The counter format uses the reserved bits above the interleave gain zero and stream offset.
    static uint32_t encodeCounter(const ScopePreferences::Counter &counter) {
        return uint8_t(counter.ppm / 10) | (uint32_t(counter.source) << 8) | (uint32_t(counter.average) << 10) |
               (uint32_t(counter.timed) << 12) | (uint32_t(counter.fallback) << 13) | (uint32_t(counter.readout) << 14);
    }

    static bool decodeCounter(uint32_t value, uint8_t fastTrim, ScopePreferences::Counter &counter) {
        if (!(value || fastTrim)) return false;
        counter = {int16_t(int8_t(value) * 10), int16_t(int8_t(fastTrim) * 10),
                   uint8_t((value >> 8) & 3), uint8_t((value >> 10) & 3),
                   bool(value & (1u << 12)), bool(value & (1u << 13)), ScopePreferences::Counter::Readout(value >> 14)};
        return counter.valid();
    }

    static void encodeInterleaveSetup(uint32_t *words, const InterleaveSetup &setup) {
        words[0] = setup.period.ticks;
        words[1] = setup.period.hz;
        words[2] = setup.frontEnd | (uint32_t(uint8_t(setup.offset)) << 24);
    }

    static InterleaveSetup decodeInterleaveSetup(const uint32_t *words) {
        return {{words[0], words[1]}, words[2] & 0xffffffu, int8_t(words[2] >> 24)};
    }

    static void encodeInterleaveMatch(uint32_t *words, const InterleaveMatchPreferences &match) {
        words[0] = match.streamPeriod.ticks;
        words[1] = match.streamPeriod.hz;
        words[2] = uint8_t(match.streamShift) | (uint32_t(match.factoryIdentity) << 16);
        encodeInterleaveSetup(words + 3, match.gainSetup);
        words[6] = match.gainPpm;
        words[7] = uint16_t(match.gainZeroQ8);
        encodeInterleaveSetup(words + 8, match.skewSetup);
        words[11] = match.skewGainPpm;
        words[12] = uint32_t(match.skewPs);
    }

    static bool decodeInterleaveMatch(const uint32_t *words, InterleaveMatchPreferences &match) {
        if ((words[2] & 0xff00) || (words[7] >> 16)) return false;
        match.streamPeriod = {words[0], words[1]};
        match.streamShift = int8_t(words[2]);
        match.factoryIdentity = uint16_t(words[2] >> 16);
        match.gainSetup = decodeInterleaveSetup(words + 3);
        match.gainPpm = words[6];
        match.gainZeroQ8 = int16_t(words[7]);
        match.skewSetup = decodeInterleaveSetup(words + 8);
        match.skewGainPpm = words[11];
        match.skewPs = int32_t(words[12]);
        return match.valid();
    }

    // This retired display-layout bit distinguishes an explicit choice of the old factory order
    // from older backups that included the default rotation alongside unrelated settings.
    static constexpr uint32_t ExplicitLegacyFunctionOrder = 1u << 29;
    // Previous records encode the first three IDs and leave this bit clear.
    // The remaining ID is implicit, and old records include Impedance on upgrade.
    static constexpr uint32_t SkipImpedanceInCycle = 1u << 30;

    static bool extendedInstrumentOrder(const InstrumentRotations &settings) {
        if (settings.screens.mask & ~BenchInstrumentMask) return true;
        for (unsigned i = BenchInstrumentCount; i < unsigned(InstrumentScreen::Count); ++i)
            if (settings.screens.order[i] != i) return true;
        return false;
    }

    // The permutation ordinal takes 13 bits. The expanded-order flag in word 8
    // marks its reuse of the retired layout byte and the legacy rotation bits.
    static uint32_t encodeInstrumentOrder(const InstrumentRotations &settings) {
        unsigned available = decltype(settings.screens)::All, rank = 0;
        for (unsigned i = 0; i < unsigned(InstrumentScreen::Count); ++i) {
            const unsigned bit = 1u << settings.screens.order[i];
            rank = rank * (unsigned(InstrumentScreen::Count) - i) + __builtin_popcount(available & (bit - 1));
            available &= ~bit;
        }
        return (rank << 7) | settings.screens.mask;
    }

    static bool decodeInstrumentOrder(uint32_t code, InstrumentRotations &settings) {
        static_assert(unsigned(InstrumentScreen::Count) == 7);
        static_assert(unsigned(ScopePreferences::GridStyle::Count) == 4);
        unsigned rank = code >> 7;
        if (rank >= 5040 || !(code & 127u)) return false;
        unsigned index[7];
        for (unsigned i = 7; i; --i) {
            const unsigned remaining = 8 - i;
            index[i - 1] = rank % remaining;
            rank /= remaining;
        }
        unsigned available = decltype(settings.screens)::All;
        for (unsigned i = 0; i < 7; ++i) {
            unsigned choices = available;
            for (unsigned j = 0; j < index[i]; ++j) choices &= choices - 1;
            const unsigned selected = __builtin_ctz(choices);
            settings.screens.order[i] = uint8_t(selected);
            available &= ~(1u << selected);
        }
        settings.screens.mask = uint16_t(code & 127u);
        return settings.valid();
    }

    static void encodeRotations(uint32_t *words, const InstrumentRotations &settings, bool expanded) {
        static_assert(unsigned(Function::Other) == 13 && BenchInstrumentCount == 4);
        for (unsigned i = 0; i < unsigned(Function::Other); ++i)
            words[i / 8] |= uint32_t(settings.functions.order[i]) << (4 * (i % 8));
        if (!expanded) {
            for (unsigned i = 0; i < 3; ++i)
                words[1] |= uint32_t(settings.screens.order[i]) << (20 + 2 * i);
            words[1] |= uint32_t(settings.screens.mask & 7u) << 26;
            if (!settings.screens.enabled(unsigned(InstrumentScreen::Impedance))) words[1] |= SkipImpedanceInCycle;
            if (settings.functions == InstrumentRotations::Functions{}) words[1] |= ExplicitLegacyFunctionOrder;
        }
        words[2] = settings.functions.mask;
    }

    static bool decodeRotations(const uint32_t *words, InstrumentRotations &settings, bool expanded) {
        for (unsigned i = 0; i < unsigned(Function::Other); ++i)
            settings.functions.order[i] = uint8_t((words[i / 8] >> (4 * (i % 8))) & 15u);
        if (!expanded) {
            unsigned remaining = BenchInstrumentMask;
            for (unsigned i = 0; i < 3; ++i) {
                settings.screens.order[i] = uint8_t((words[1] >> (20 + 2 * i)) & 3u);
                const unsigned bit = 1u << settings.screens.order[i];
                if (!(remaining & bit)) return false;
                remaining &= ~bit;
            }
            settings.screens.order[3] = uint8_t(__builtin_ctz(remaining));
            settings.screens.mask = uint16_t(((words[1] >> 26) & 7u) |
                ((words[1] & SkipImpedanceInCycle) ? 0u : 1u << unsigned(InstrumentScreen::Impedance)));
        }
        settings.functions.mask = uint16_t(words[2] & InstrumentRotations::Functions::All);
        if (!expanded && !(words[1] & ExplicitLegacyFunctionOrder) && settings.functions == InstrumentRotations::Functions{})
            settings.functions = InstrumentRotations{}.functions;
        return settings.valid();
    }

    static void encodeScope(uint32_t *words, const ScopePreferences &scope) {
        words[0] = uint32_t(scope.timebaseNs);
        // Bits 4–19 hold the two positions, encoded so a centered channel leaves the old record intact.
        // The upper nibble holds the fractional pretrigger percent.
        words[1] = uint32_t(scope.timebaseNs >> 32) | uint32_t(scope.resetZoomOnly) << 20 |
                   uint32_t(scope.fft.averaging) << 21 |
                   uint32_t((100 - scope.gridBrightness) / 10) << 23 |
                   uint32_t(scope.peakHold) << 27 | uint32_t(scope.pretriggerPermille % 10) << 28;
        for (unsigned ch = 0; ch < 2; ++ch) {
            const auto &input = scope.channel[ch];
            words[1] |= uint32_t(input.analogPosition ^ FactoryCalibration::CenterPosition) << (4 + 8 * ch);
            const auto packed = uint32_t(input.range) | uint32_t(input.probe) << 4 | uint32_t(input.offset + 12) << 8 |
                                uint32_t(input.enabled) << 13 | uint32_t(input.ac) << 14 | uint32_t(input.inverted) << 15;
            words[2] |= packed << (16 * ch);
        }
        const auto &trigger = scope.trigger;
        words[3] = uint32_t(scope.depth == ScopePreferences::AutoDepth ? 2 : scope.depth) | uint32_t(scope.mode) << 4 | uint32_t(scope.source) << 6 |
                   uint32_t(scope.pretriggerPermille / 10) << 7 | uint32_t(scope.burst) << 14 | uint32_t(scope.averaging) << 16 |
                   uint32_t(scope.roll) << 18 | uint32_t(scope.classicAuto) << 19 | uint32_t(trigger.type) << 20 |
                   uint32_t(trigger.condition) << 22 | uint32_t(trigger.rising) << 25 | uint32_t(trigger.reject) << 26 |
                   uint32_t(scope.factoryPolicy) << 27 | uint32_t(scope.counterEstimate) << 29 |
                   uint32_t(scope.recordRate) << 30 | uint32_t(scope.reversePan) << 31;
        // Both trigger limits use at most 30 bits. Zero in the spare bits
        // keeps legacy captures at their saved fixed depth and default history.
        static_assert(TriggerQualification::MaximumTimeNs < (1u << 30));
        const unsigned depthOptions = (scope.extraHistory ^ ScopePreferences::DefaultExtraHistory) |
                                      (scope.depth == ScopePreferences::AutoDepth ? 8u : 0u);
        words[4] = trigger.minimumNs | (depthOptions & 3u) << 30;
        words[5] = trigger.maximumNs | (depthOptions >> 2) << 30;
    }

    static bool decodeScope(const uint32_t *words, ScopePreferences &scope) {
        const unsigned fraction = words[1] >> 28;
        const unsigned gridDimSteps = (words[1] >> 23) & 15u;
        if (fraction > 9 || gridDimSteps > 10) return false;
        scope.timebaseNs = uint64_t(words[1] & 15u) << 32 | words[0];
        scope.resetZoomOnly = words[1] & (1u << 20);
        scope.fft.averaging = uint8_t((words[1] >> 21) & 3u);
        scope.gridBrightness = uint8_t(100 - gridDimSteps * 10);
        scope.peakHold = words[1] & (1u << 27);
        for (unsigned ch = 0; ch < 2; ++ch) {
            const auto packed = words[2] >> (16 * ch);
            scope.channel[ch] = {uint8_t(packed & 15), uint8_t((packed >> 4) & 15), int8_t(int((packed >> 8) & 31) - 12),
                                 bool(packed & (1u << 13)), bool(packed & (1u << 14)), bool(packed & (1u << 15))};
            scope.channel[ch].analogPosition = uint8_t(words[1] >> (4 + 8 * ch)) ^ FactoryCalibration::CenterPosition;
        }
        const auto flags = words[3];
        const unsigned depthOptions = (words[4] >> 30) | (words[5] >> 30) << 2;
        scope.depth = depthOptions & 8u ? ScopePreferences::AutoDepth : uint8_t(flags & 15);
        scope.extraHistory = uint8_t((depthOptions & 7u) ^ ScopePreferences::DefaultExtraHistory);
        scope.mode = uint8_t((flags >> 4) & 3);
        scope.source = uint8_t((flags >> 6) & 1);
        scope.pretriggerPermille = uint16_t(((flags >> 7) & 127) * 10 + fraction);
        scope.burst = uint8_t((flags >> 14) & 3);
        scope.averaging = uint8_t((flags >> 16) & 3);
        scope.roll = flags & (1u << 18);
        scope.classicAuto = flags & (1u << 19);
        scope.trigger = {TriggerType((flags >> 20) & 3), TriggerCondition((flags >> 22) & 7),
                         words[4] & 0x3fffffffu, words[5] & 0x3fffffffu, bool(flags & (1u << 25)), bool(flags & (1u << 26))};
        scope.factoryPolicy = FactoryCalibration::Policy((flags >> 27) & 3);
        scope.counterEstimate = flags & (1u << 29);
        scope.recordRate = flags & (1u << 30);
        scope.reversePan = flags & (1u << 31);
        return scope.valid();
    }
    static constexpr uint32_t encodeLog(const MeterLogSettings &log) {
        static_assert(MeterLogSettings::IntervalCount <= 16 && MeterLogSettings::DurationCount <= 16 &&
                      MeterLogSettings::BandCount <= 16);
        return uint32_t(log.event) | uint32_t(log.intervalIndex) << 1 |
               uint32_t(log.durationIndex) << 5 | uint32_t(log.bandIndex) << 9;
    }
    static constexpr unsigned DimPercentCount = PowerSettings::FullDim / PowerSettings::DimStep + 1;
    static_assert(DimPercentCount * PowerSettings::DimDelayCount <= 256);
    static unsigned encodeDim(const PowerSettings &p) {
        return p.dimDelay * DimPercentCount + p.idleDim / PowerSettings::DimStep;
    }
    static uint32_t encodePower(const Preferences &preferences) {
        const auto &p = preferences.power;
        // The logging field and the bar's hide-unit bit are zero at their defaults.
        const auto log = encodeLog(preferences.log) ^ encodeLog(MeterLogSettings{});
        // The high bit of the combined dim setting is stored in the former text-smoothing bit.
        return p.brightness | (uint32_t(encodeDim(p) & 127u) << 7) |
            (uint32_t(p.offDelay) << 14) | (uint32_t(p.wake) << 16) | (log << 18) |
            (uint32_t(!preferences.meter.barScaleUnit) << 31);
    }
    static uint32_t encodeDisplay(const Preferences &preferences) {
        const auto &p = preferences.power;
        const auto &meter = preferences.meter;
        // Code 1 belonged to the separate statistics page. Keep the other stored view codes.
        constexpr uint32_t ViewCodes[]{0, 2, 3, 0x80};
        static_assert(std::size(ViewCodes) == unsigned(MeterView::Count));
        const uint32_t view = meter.valid() ? ViewCodes[unsigned(meter.view)] : 0;
        const uint32_t meterBits = view | (uint32_t(meter.hold) << 2) |
                                   (uint32_t(meter.junction) << 4) | (uint32_t(meter.temperatureUnit == TemperatureUnit::Fahrenheit) << 6);
        return uint32_t(p.batteryGainPermille + 100) | (uint32_t(p.batteryOffsetMv + 250) << 8) |
            (uint32_t(encodeDim(p) >> 7) << 17) | (uint32_t(preferences.waveformAa) << 18) |
            (uint32_t(preferences.traceStyle) << 19) | (uint32_t(preferences.interpolation) << 21) |
            (uint32_t(preferences.measureWindow) << 23) | ((meter.valid() ? meterBits : 0x83u) << 24);
    }
    static bool ownedOrEmpty(const uint32_t *slot) {
        const auto owner = withSettings(slot[0] & ~ProbeZeroOwnerFlag, CanonicalSettings);
        if ((owner & ~0x7fu) == (Owner & ~0x7fu)) return true;
        if (slot[0] != 0 && slot[0] != UINT32_MAX) return false;
        for (unsigned i = 1; i < WordsPerSlot; ++i)
            if (slot[i] != 0 && slot[i] != UINT32_MAX) return false;
        return true;
    }
    static uint32_t crc(const uint32_t *slot, unsigned words) {
        uint32_t crc = UINT32_MAX;
        for (unsigned i = 0; i < words; ++i) {
            crc ^= slot[i];
            for (unsigned bit = 0; bit < 32; ++bit) crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
        return ~crc;
    }
    static uint32_t checksum(const uint32_t *slot) {
        return crc(slot, WordsPerSlot - 1) | 1u; // Zero is reserved for an interrupted write.
    }
    static bool decode(const uint32_t *slot, Preferences &preferences) {
        const auto power = slot[2], display = slot[3];
        const auto view = (display >> 24) & 3u;
        const bool bar = display >> 31;
        const auto hold = baseHold(slot[0]);
        if (hold >= PowerHold::Duration::Count || slot[4] != checksum(slot) || (bar && view)) return false;
        auto &p = preferences.power;
        p.powerHold = hold;
        p.batteryLimits.warning = slot[0] & WarningOffFlag ? 0 : BatteryLimits::DefaultWarning;
        p.batteryPercent = slot[0] & PercentFlag;
        p.batteryColorByPercent = !(slot[0] & DefaultBatteryColorFlag);
        p.lowBatteryMode = slot[0] & AutoLowBatteryFlag;
        p.powerSaver = slot[0] & PowerSaverFlag;
        p.alternatingRows = !(slot[0] & SolidSettingsRowsFlag);
        p.scopeStatusTint = !(slot[0] & CompactScopeTintOff);
        p.brightness = power & 127;
        if (p.brightness < 5 || p.brightness > 100) return false;
        const unsigned dim = ((power >> 7) & 127u) | ((display >> 10) & 128u);
        p.dimDelay = uint8_t(dim / DimPercentCount);
        if (p.dimDelay >= PowerSettings::DimDelayCount) return false;
        p.idleDim = uint8_t(dim % DimPercentCount * PowerSettings::DimStep);
        using Usb = PowerSettings::UsbController;
        const auto usb = slot[0] & UsbModeMask;
        if (usb == UsbModeMask) return false;
        p.usbController = usb == UsbEnabledFlag ? Usb::Enabled : usb == UsbAutoFlag ? Usb::Auto : Usb::Disabled;
        p.offDelay = (power >> 14) & 3;
        p.wake = PowerSettings::Wake((power >> 16) & 3);
        p.batteryGainPermille = int16_t(int(display & 255) - 100);
        p.batteryOffsetMv = int16_t(int((display >> 8) & 511) - 250);
        preferences.waveformAa = display & (1u << 18);
        preferences.traceStyle = (display >> 19) & 3;
        preferences.interpolation = TraceInterpolation((display >> 21) & 3);
        preferences.measureWindow = display & (1u << 23);
        constexpr MeterView Views[]{MeterView::Digits, MeterView::Digits, MeterView::Trend, MeterView::Analog};
        preferences.meter = {bar ? MeterView::Bar : Views[view], MeterHoldMode((display >> 26) & 3),
                             JunctionSource((display >> 28) & 3),
                             !(slot[0] & NonKelvinFlag) ? TemperatureUnit::Kelvin :
                             display & (1u << 30) ? TemperatureUnit::Fahrenheit : TemperatureUnit::Celsius};
        preferences.meter.barScaleUnit = !(power >> 31);
        preferences.meter.uiColors.theme = slot[0] & LightOwnerFlag ? UiTheme::Light :
                                           DefaultUiTheme;
        preferences.meter.highDetail = slot[0] & HighDetailFlag;
        const auto log = ((power >> 18) & 0x1fffu) ^ encodeLog(MeterLogSettings{});
        preferences.log = {uint8_t((log >> 1) & 15), uint8_t((log >> 5) & 15), uint8_t((log >> 9) & 15), bool(log & 1)};
        return p.batteryGainPermille <= 100 && p.batteryOffsetMv <= 250 && preferences.traceStyle < 3 &&
               preferences.interpolation < TraceInterpolation::Count && preferences.log.valid() && preferences.meter.valid();
    }
    static bool decodeRtc(const uint32_t *slot, Preferences &preferences) {
        const bool taggedProbe = slot[0] & ProbeZeroOwnerFlag;
        const bool legacyDisabled = taggedProbe && slot[1] >> 16 == ProbeZeroDisabled;
        if (taggedProbe) {
            const auto encoded = legacyDisabled ? ProbeZeroDisabled : (slot[1] >> 16) & RtcProbeMask;
            if (slot[4] != checksum(slot) || !(validProbeZero(encoded) || encoded == RtcProbeZeroDisabled)) return false;
            uint32_t base[]{slot[0] & ~ProbeZeroOwnerFlag, uint16_t(slot[1]), slot[2], slot[3], 0};
            base[4] = checksum(base);
            if (!decode(base, preferences)) return false;
            preferences.meter.probeZero = encoded == RtcProbeZeroDisabled ? MeterPreferences::NoProbeZero : decodeProbeZero(encoded);
        } else if (!decode(slot, preferences)) return false;
        if (!legacyDisabled)
            preferences.power.sleepDelay = uint8_t((slot[1] >> RtcSleepShift) ^ PowerSettings::DefaultSleepDelay);
        return true;
    }

    void remember(const uint32_t *slot, unsigned next, const Preferences &preferences) {
        sequence_ = uint16_t(slot[1]);
        probeZero_ = preferences.meter.probeZero;
        sleepDelay_ = preferences.power.sleepDelay;
        scopeStatusTint_ = preferences.power.scopeStatusTint;
        power_ = slot[2];
        display_ = slot[3];
        powerHold_ = baseHold(slot[0] & ~ProbeZeroOwnerFlag);
        settingsFlags_ = slot[0] & SettingsMask;
        next_ = next;
    }

    Read read_;
    Write write_;
    uint32_t sequence_ = 0, power_ = 0, display_ = 0;
    PowerHold::Duration powerHold_ = PowerHold::DefaultDuration;
    unsigned next_ = 0;
    bool writable_ = false, scopeStatusTint_ = true;
    uint32_t settingsFlags_ = 0;
    int16_t probeZero_ = MeterPreferences::DefaultProbeZero;
    uint8_t sleepDelay_ = PowerSettings::DefaultSleepDelay;
};
}
