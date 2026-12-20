// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter.hpp"

namespace carl {
enum class GeneratorWave : uint8_t { Sine, Square, Triangle, HalfSine, PositiveSine, Sawtooth, Arbitrary, Count };

enum class GeneratorLevel : uint8_t { Dedicated, Low, High, Custom };
enum class GeneratorSquareDrive : uint8_t { Dac, Pwm, Factory };
enum class GeneratorBlock : uint8_t { Frequency, Preview, Buttons, Count };

struct GeneratorPreferences {
    static constexpr unsigned LayoutCount = 6;
    static constexpr unsigned fixedFooterLayout(unsigned layout) {
        // Older settings also described the position of the buttons.
        return layout == 2 || layout == 3 || layout == 5 ? 2 : 0;
    }
    static constexpr uint32_t MaximumArbitraryRate = 10000000;
    uint32_t milliHz = 1000000, arbitraryRate = 4000;
    uint16_t low = 0, high = 4000, duty = 500;
    GeneratorWave wave = GeneratorWave::Sine;
    GeneratorLevel level = GeneratorLevel::Dedicated;
    GeneratorSquareDrive drive = GeneratorSquareDrive::Pwm;
    bool restoreOutput = false, lastOutputOn = false, arbitrarySelected = false;
    uint8_t layout = 0;

    bool valid() const {
        return milliHz && milliHz <= 1000000000 && arbitraryRate && arbitraryRate <= MaximumArbitraryRate &&
               low <= high && high <= 4095 && duty <= 1000 && wave < GeneratorWave::Arbitrary &&
               level <= GeneratorLevel::Custom && drive <= GeneratorSquareDrive::Factory &&
               !(arbitrarySelected && lastOutputOn) && layout < LayoutCount;
    }
    bool operator==(const GeneratorPreferences &other) const {
        return milliHz == other.milliHz && arbitraryRate == other.arbitraryRate && low == other.low &&
               high == other.high && duty == other.duty && wave == other.wave && level == other.level && drive == other.drive &&
               restoreOutput == other.restoreOutput && lastOutputOn == other.lastOutputOn &&
               arbitrarySelected == other.arbitrarySelected && layout == other.layout;
    }
};

struct GeneratorPlan {
    uint16_t prescaler = 0, reload = 0, points = 0, compare = 0;
    uint64_t actualMilliHz = 0;
    bool pwm() const { return !points; }
};

class Generator {
public:
    static constexpr unsigned MaxPoints = 1024;
    class DacTable {
    public:
        explicit DacTable(uint32_t (&words)[MaxPoints / 2]) : words_(words) {}
        bool matches(const Generator &generator, unsigned points) const;
        // The caller owns the packed buffer and prepares it only while DMA is stopped.
        uint16_t prepare(const Generator &generator, unsigned points);
    private:
        uint32_t *const words_;
        const Generator *source_ = nullptr;
        GeneratorWave wave_ = GeneratorWave::Count;
        unsigned points_ = 0, low_ = 0, high_ = 0, duty_ = 0;
        uint32_t arbitraryRevision_ = 0;
        uint16_t last_ = 0;
    };
    static constexpr unsigned AwgPageSize = 6, AwgLabelBytes = 46;
    enum class AwgFile : uint8_t {
        Idle, Requested, PageRequested, Listing, Browse, OpenRequested, Reading, Loaded, Empty, NoStorage, Invalid, ReadError,
        CreatingFolder, FolderError
    };
    enum class AwgCsvError : uint8_t { None, FileSize, NotText, LineLength, Syntax, Range, TooMany, TooFew };
    enum class ArbitrarySource : uint8_t { None, Local, File, Remote };
    enum class ArbitraryParameter : uint8_t { Point, Code, Length };
    enum class Parameter : uint8_t { QuickHigh, LowCode, Duty };
    explicit Generator(uint32_t timerHz, bool available = true) : timerHz_(timerHz), available_(available) {}
    bool available() const { return available_; }
    void key(Key key);
    void show(bool active);
    void fault();
    uint32_t sweepMaximumMilliHz(bool pwmSquare = false) const;
    bool sweepTone(uint32_t milliHz, GeneratorLevel level = GeneratorLevel::Custom,
                   unsigned low = 1600, unsigned high = 2400, bool pwmSquare = false);
    void stopSweepTone();
    bool active() const { return active_; }
    bool sweepToneActive() const { return sweepTone_; }
    bool enabled() const { return enabled_; }
    bool failed() const { return failed_; }
    bool onFace() const { return active_ && !sweepTone_ && !setupMenu_ && !levelsMenu_ && !layoutEditor_ && !awgBrowser_ && !wavePicker(); }
    bool wavePicker() const { return waveChoice_ != GeneratorWave::Count; }
    GeneratorWave waveChoice() const { return waveChoice_; }
    void openWavePicker();
    bool hasSoftkeyHold(Key key) const {
        return onFace() && (key == Key::F1 || (key == Key::F2 && !arbitrary() && !editingFrequency_) ||
                           (key == Key::F3 && (arbitrary() || !pwm())));
    }
    void openLevels();
    bool levelsMenu() const { return levelsMenu_; }
    unsigned levelsRow() const { return levelsRow_; }
    unsigned levelsCount() const { return pwm() ? 1 : wave_ == GeneratorWave::Square ? 3 : 2; }
    void openTools();
    void openSetup();
    bool setupMenu() const { return setupMenu_; }
    unsigned setupRow() const { return setupRow_; }
    bool setupLayoutSelected() const { return setupRow_ == 1; }
    bool layoutEditor() const { return layoutEditor_; }
    unsigned layoutRow() const { return layoutRow_; }
    GeneratorBlock layoutBlock(unsigned row) const;
    unsigned revision() const { return revision_; }
    unsigned outputRevision() const { return outputRevision_; }
    unsigned outputFaultCount() const { return outputFaultCount_; }
    void trackHardwareOutput() { hardwareOutputTracked_ = true; }
    bool outputApplying() const {
        return hardwareOutputTracked_ && !failed_ && appliedOutputRevision_ != outputRevision_;
    }
    bool outputRunning() const { return hardwareOutputTracked_ ? confirmedOutputRunning_ : enabled_; }
    enum class OutputState : uint8_t { Off, Starting, On, Stopping, Fault };
    OutputState outputState() const {
        if (failed_) return OutputState::Fault;
        if (enabled_) return outputRunning() ? OutputState::On : OutputState::Starting;
        return outputRunning() ? OutputState::Stopping : OutputState::Off;
    }
    GeneratorWave wave() const { return wave_; }
    bool arbitrary() const { return wave_ == GeneratorWave::Arbitrary; }
    ArbitraryParameter arbitraryParameter() const { return arbitraryParameter_; }
    unsigned arbitraryPoint() const { return arbitraryPoint_; }
    unsigned arbitraryPoints() const { return arbitraryPoints_; }
    uint32_t arbitraryRevision() const { return arbitraryRevision_; }
    ArbitrarySource arbitrarySource() const { return arbitrarySource_; }
    const uint16_t *arbitraryData() const { return arbitrarySamples_; }
    uint32_t maximumSampleRate() const;
    unsigned sampleRateDigits() const { return maximumSampleRate() >= 10000000 ? 8 : 7; }
    bool configureSampleRate(uint32_t rate);
    bool configureFrequency(uint32_t milliHz);
    bool configureWave(GeneratorWave wave);
    bool configureOutput(bool enabled);
    void confirmOutput(bool running);
    bool configureDuty(unsigned permille);
    bool configureLevel(GeneratorLevel level);
    bool configureSquareDrive(GeneratorSquareDrive drive);
    bool configureCodes(unsigned low, unsigned high);
    GeneratorPreferences preferences() const;
    bool restorePreferences(const GeneratorPreferences &settings);
    bool remoteBusy() const { return sweepTone_ || awgBrowser_; }
    bool loadRemoteAwg(const uint16_t *codes, unsigned count);
    unsigned arbitraryCode() const { return arbitrarySamples_[arbitraryPoint_]; }
    uint32_t sampleRate() const { return arbitraryRate_; }
    uint32_t actualSampleRate() const;
    AwgFile awgFile() const { return awgFile_; }
    bool awgBrowser() const { return awgBrowser_; }
    unsigned awgPage() const { return awgPage_; }
    unsigned awgFileCount() const { return awgCount_; }
    unsigned awgSelection() const { return awgSelection_; }
    bool awgNextPage() const { return awgMore_; }
    const char *awgLabel(unsigned row) const { return awgLabels_[row]; }
    AwgCsvError awgCsvError() const { return awgCsvError_; }
    unsigned awgErrorLine() const { return awgErrorLine_; }
    void setAwgStatus(AwgFile status, AwgCsvError error = AwgCsvError::None, unsigned line = 0);
    void setAwgLabel(unsigned row, const char *label);
    void showAwgPage(unsigned count, bool more);
    void loadAwgFile(const uint16_t *codes, unsigned count);
    uint32_t milliHz() const { return milliHz_; }
    unsigned low() const { return codes_.low; }
    unsigned high() const { return codes_.high; }
    unsigned duty() const { return sweepTone_ && sweepPwm_ ? 500 : duty_; }
    struct VoltageEstimate {
        unsigned lowMillivolts, highMillivolts;
        unsigned peakToPeakMillivolts() const { return highMillivolts - lowMillivolts; }
    };
    VoltageEstimate estimatedBuiltinVoltage() const;
    GeneratorLevel level() const { return level_; }
    GeneratorSquareDrive squareDrive() const { return drive_; }
    bool usesPwm() const { return pwm(); }
    Parameter parameter() const { return pwm() ? Parameter::Duty : parameter_; }
    bool editingFrequency() const { return editingFrequency_; }
    unsigned digit() const { return arbitrary() ? arbitraryDigit_ : digit_; }
    uint32_t minimumMilliHz() const;
    uint64_t maximumMilliHz() const;
    GeneratorPlan plan() const;
    GeneratorPlan referencePlan() const;
    bool scopeReference() const { return scopeReference_; }
    bool referenceActive(bool scope) const { return available_ && scope && scopeReference_ && !active_ && !enabled_ && !failed_; }
    uint16_t sample(unsigned index, unsigned points) const;
    void fillDacTable(uint32_t *words, unsigned points) const;
private:
    struct Codes { unsigned low, high; };
    bool pwmAvailable() const { return wave_ == GeneratorWave::Square && level_ == GeneratorLevel::Dedicated; }
    bool pwm() const;
    uint32_t minimumMilliHz(GeneratorLevel level, GeneratorSquareDrive drive) const;
    uint32_t maximumBuiltinMilliHz(GeneratorLevel level, GeneratorSquareDrive drive) const;
    bool configureLevels(GeneratorLevel level, GeneratorSquareDrive drive, Codes custom);
    Codes levelCodes() const;
    static Codes levelCodes(GeneratorWave wave, uint32_t frequency, GeneratorLevel level, Codes custom);

    void arbitraryKey(Key key);
    void awgKey(Key key);
    void layoutKey(Key key);
    bool replaceAwg(const uint16_t *codes, unsigned count, ArbitrarySource source);
    void selectWave(GeneratorWave wave);
    void selectPanelWave(GeneratorWave wave);
    GeneratorPlan calculatePlan() const;
    const uint32_t timerHz_;
    const bool available_;
    uint32_t milliHz_ = 1000000;
    unsigned revision_ = 0, outputRevision_ = 0;
    unsigned appliedOutputRevision_ = 0, outputFaultCount_ = 0;
    Codes custom_{0, 4000};
    unsigned duty_ = 500, digit_ = 3;
    Parameter parameter_ = Parameter::QuickHigh;
    GeneratorWave wave_ = GeneratorWave::Sine;
    GeneratorWave waveChoice_ = GeneratorWave::Count;
    GeneratorWave lastBuiltinWave_ = GeneratorWave::Sine;
    GeneratorLevel level_ = GeneratorLevel::Dedicated;
    GeneratorSquareDrive drive_ = GeneratorSquareDrive::Pwm;
    uint16_t arbitrarySamples_[MaxPoints]{};
    uint32_t arbitraryRevision_ = 0;
    unsigned arbitraryPoint_ = 0, arbitraryPoints_ = 0, arbitraryDigit_ = 0;
    uint32_t arbitraryRate_ = 4000;
    ArbitrarySource arbitrarySource_ = ArbitrarySource::None;
    AwgFile awgFile_ = AwgFile::Idle;
    AwgCsvError awgCsvError_ = AwgCsvError::None;
    unsigned awgErrorLine_ = 0;
    unsigned awgPage_ = 0, awgCount_ = 0, awgSelection_ = 0;
    bool awgBrowser_ = false, awgMore_ = false;
    char awgLabels_[AwgPageSize][AwgLabelBytes]{};
    ArbitraryParameter arbitraryParameter_ = ArbitraryParameter::Code;
    bool scopeReference_ = false;
    bool active_ = false, enabled_ = false, failed_ = false, editingFrequency_ = false;
    bool hardwareOutputTracked_ = false, confirmedOutputRunning_ = false;
    Codes codes_ = levelCodes();
    bool sweepTone_ = false, sweepPwm_ = false;
    bool layoutEditor_ = false, setupMenu_ = false, levelsMenu_ = false;
    uint8_t layout_ = 0, layoutRow_ = 0, setupRow_ = 0, levelsRow_ = 0;
    GeneratorWave savedWave_ = GeneratorWave::Sine;
    uint32_t savedMilliHz_ = 0;
    Codes savedCodes_{};
    mutable GeneratorPlan cachedPlan_{};
    mutable unsigned planRevision_ = ~0u;
};
}
