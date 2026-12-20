// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstddef>
#include <cstdint>

namespace carl {
inline constexpr int ScopeVoltageRanges[] = {20, 40, 50, 100, 200, 500, 1000, 2000, 2500, 5000, 10000};

class FactoryCalibration {
public:
    static constexpr size_t RecordBytes = 346;
    static constexpr unsigned Channels = 2, Ranges = 11, OffsetPoints = 7, CenterPoint = 3;
    static constexpr unsigned CenterPosition = 80, MaximumPosition = 160;
    static constexpr uint16_t NominalGain = 120;
    enum class Format : uint8_t { Missing, Long, Compact, Mkr, Ambiguous };
    enum class Policy : uint8_t { Auto, Long, Compact, Mkr };
    struct Scale {
        uint16_t offset = 5200; // Nominal zero-position PWM, in 1/10000 units.
        uint16_t gain = 0;      // Zero selects raw ADC counts.
    };

    explicit FactoryCalibration(Policy policy = Policy::Auto) : policy_(policy) {}
    bool load(const uint8_t *record, size_t size);
    Scale scale(unsigned channel, unsigned range) const;
    const uint16_t *offsetRow(unsigned channel, unsigned range) const {
        return channel < Channels && range < Ranges ? offset_[channel][range] : nullptr;
    }
    Format format() const { return format_; }
    Policy policy() const { return policy_; }
    uint16_t identity() const { return identity_; }
    uint16_t gainWord(unsigned channel) const { return channel < Channels ? gainWord_[channel] : 0; }
    bool hasScale(unsigned channel) const { return channel < Channels && gain_[channel] != 0; }
    bool usesNominalScale() const { return policy_ == Policy::Auto && format_ == Format::Missing; }
    uint16_t acquisitionGain(unsigned channel) const {
        if (channel >= Channels) return 0;
        return usesNominalScale() ? NominalGain : gain_[channel];
    }

private:
    uint16_t offset_[Channels][Ranges][OffsetPoints]{};
    uint16_t gain_[Channels]{};
    uint16_t gainWord_[Channels]{};
    uint16_t identity_ = 0;
    Format format_ = Format::Missing;
    Policy policy_;
};

class ScopeGainProfile {
public:
    static constexpr unsigned MaxFileBytes = 1024;
    bool load(const char *text, size_t size, const FactoryCalibration &factory);
    bool enabled() const { return enabled_; }
    int adjust(unsigned channel, unsigned range, int multiplier) const;
    unsigned factorPpm(unsigned channel, unsigned range) const;
    bool setCorrection(unsigned channel, unsigned range, unsigned ppm);

private:
    static constexpr unsigned Unity = 1000000;
    uint32_t factors_[FactoryCalibration::Channels][FactoryCalibration::Ranges]{};
    bool enabled_ = false;
};

class ScopePwmProfile {
public:
    static constexpr unsigned MaxFileBytes = 4096;
    bool load(const char *text, size_t size, const FactoryCalibration &factory);
    bool enabled() const { return enabled_; }
    uint16_t center(unsigned channel, unsigned range, const FactoryCalibration &factory) const;
    bool compareAt(unsigned channel, unsigned range, unsigned position, const FactoryCalibration &factory,
                   uint16_t &compare) const;

private:
    uint16_t nodes_[FactoryCalibration::Channels][FactoryCalibration::Ranges][FactoryCalibration::OffsetPoints]{};
    bool enabled_ = false;
};

class ScopeZeroProfile {
public:
    static constexpr unsigned MaxFileBytes = 4096;
    static constexpr int Fraction = 256, Maximum = 16 * Fraction;
    static constexpr unsigned FirstPosition = 20, PositionStep = 20;
    static bool calibrationPosition(unsigned position) {
        return position >= FirstPosition && position < FirstPosition + FactoryCalibration::OffsetPoints * PositionStep &&
               (position - FirstPosition) % PositionStep == 0;
    }
    static int factoryZero(unsigned position, int factoryGain);
    bool setCorrection(unsigned channel, unsigned range, unsigned position, int correction);
    bool load(const char *text, size_t size, const FactoryCalibration &factory);
    bool enabled() const { return enabled_; }
    int16_t center(unsigned channel, unsigned range) const {
        return enabled_ && channel < FactoryCalibration::Channels && range < FactoryCalibration::Ranges ?
               nodes_[channel][range][FactoryCalibration::CenterPoint] : 0;
    }
    int16_t correctionAt(unsigned channel, unsigned range, unsigned position) const;

private:
    int16_t nodes_[FactoryCalibration::Channels][FactoryCalibration::Ranges][FactoryCalibration::OffsetPoints]{};
    bool enabled_ = false;
};
}
