// SPDX-License-Identifier: MPL-2.0
#include "calibration.hpp"
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <iterator>

namespace carl {
namespace {
constexpr unsigned OffsetBytes = 336, MkrBytes = 340, LongBytes = 344;
constexpr unsigned PositionStep = 20, CenterPosition = FactoryCalibration::CenterPosition,
                   MaxPosition = FactoryCalibration::MaximumPosition;

unsigned offsetSegment(unsigned position) {
    position = std::clamp(position, PositionStep, MaxPosition - PositionStep);
    return std::min((position - PositionStep) / PositionStep, FactoryCalibration::OffsetPoints - 2);
}

int offsetFromNode(unsigned position, unsigned segment) {
    return int(position) - int(PositionStep * (segment + 1));
}

uint16_t word(const uint8_t *p) { return uint16_t(p[0] | (unsigned(p[1]) << 8)); }

uint16_t crc16(const uint8_t *p, size_t count) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < count; ++i) {
        crc ^= p[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = uint16_t((crc >> 1) ^ ((crc & 1) ? 0x8408 : 0));
    }
    return crc;
}

bool zeroTail(const uint8_t *p, size_t begin) {
    for (size_t i = begin; i < FactoryCalibration::RecordBytes; ++i)
        if (p[i]) return false;
    return true;
}

bool gainInRange(uint16_t gain) { return gain >= 100 && gain <= 199; }

bool plausibleNodes(const uint8_t *record) {
    for (unsigned i = 0; i < OffsetBytes; i += 2)
        if (word(record + i) > 9999) return false;
    return true;
}

class CalibrationProfileInput {
public:
    enum Field { Invalid = -1, Schema, Enabled, FactoryCrc, Ranges, Positions, Gain, Compare, Zero, FieldCount };
    CalibrationProfileInput(const char *text, size_t size) : at_(text), end_(text + size) {}

    bool take(char token) {
        space();
        if (at_ == end_ || *at_ != token) return false;
        ++at_;
        return true;
    }
    bool done() { space(); return at_ == end_; }
    Field key() {
        if (!take('"')) return Invalid;
        const char *start = at_;
        while (at_ != end_ && *at_ != '"') ++at_;
        if (at_ == end_) return Invalid;
        const auto length = size_t(at_++ - start);
        constexpr const char *Names[] = {"schema", "enabled", "factory_crc16", "millivolts_per_division",
                                         "positions", "gain", "compare", "zero_codes"};
        static_assert(std::size(Names) == FieldCount);
        for (int i = 0; i < FieldCount; ++i)
            if (length == std::strlen(Names[i]) && !std::memcmp(start, Names[i], length)) return Field(i);
        return Invalid;
    }
    bool boolean(bool &value) {
        space();
        if (word("true", 4)) value = true;
        else if (word("false", 5)) value = false;
        else return false;
        return true;
    }
    bool integer(unsigned &value) {
        double numberValue;
        if (!number(numberValue, false) || numberValue < 0 || numberValue > UINT16_MAX) return false;
        value = unsigned(numberValue);
        return true;
    }
    bool number(double &value, bool fractional = true) {
        space();
        const bool negative = next('-');
        if (!digit() || (!fractional && negative)) return false;
        value = unsigned(*at_++ - '0');
        // The factor and schema integers are small. Limit token work on damaged inputs.
        unsigned digits = 1;
        if (value != 0)
            while (digit() && digits++ < 20) value = value * 10 + (*at_++ - '0');
        if (digit()) return false;
        int exponent = 0;
        if (fractional && next('.')) {
            if (!digit()) return false;
            while (digit() && digits++ < 20) {
                value = value * 10 + (*at_++ - '0');
                --exponent;
            }
            if (digit()) return false;
        }
        if (fractional && (next('e') || next('E'))) {
            const bool minus = next('-');
            if (!minus) next('+');
            if (!digit()) return false;
            int power = 0;
            do {
                power = power * 10 + (*at_++ - '0');
                if (power > 64) return false;
            } while (digit());
            exponent += minus ? -power : power;
        }
        for (; exponent < 0; ++exponent) value /= 10;
        for (; exponent > 0; --exponent) value *= 10;
        if (negative) value = -value;
        return true;
    }
    template<unsigned Size> bool matchesList(const int (&values)[Size]) {
        if (!take('[')) return false;
        for (unsigned i = 0; i < Size; ++i) {
            unsigned value;
            if ((i && !take(',')) || !integer(value) || value != unsigned(values[i])) return false;
        }
        return take(']');
    }
    template<class ReadData> bool profile(uint16_t crc, Field data, bool &enabled, ReadData readData) {
        if (!take('{')) return false;
        constexpr int Nodes[] = {20, 40, 60, 80, 100, 120, 140};
        const bool positioned = data != Gain;
        const unsigned count = positioned ? 6 : 5;
        unsigned fields = 0;
        for (unsigned i = 0; i < count; ++i) {
            const auto field = key();
            if (field == Invalid || (fields & (1u << field)) || !take(':')) return false;
            fields |= 1u << field;
            unsigned value;
            switch (field) {
            case Schema: if (!integer(value) || value != 1) return false; break;
            case Enabled: if (!boolean(enabled)) return false; break;
            case FactoryCrc: if (!integer(value) || value != crc) return false; break;
            case Ranges: if (!matchesList(ScopeVoltageRanges)) return false; break;
            case Positions: if (!positioned || !matchesList(Nodes)) return false; break;
            default: if (field != data || !readData()) return false; break;
            }
            if (!take(i + 1 == count ? '}' : ',')) return false;
        }
        return done();
    }
    template<class ReadCell> bool grid(ReadCell read) {
        using Cal = FactoryCalibration;
        if (!take('[')) return false;
        for (unsigned ch = 0; ch < Cal::Channels; ++ch) {
            if ((ch && !take(',')) || !take('[')) return false;
            for (unsigned range = 0; range < Cal::Ranges; ++range) {
                if ((range && !take(',')) || !take('[')) return false;
                for (unsigned point = 0; point < Cal::OffsetPoints; ++point)
                    if ((point && !take(',')) || !read(ch, range, point)) return false;
                if (!take(']')) return false;
            }
            if (!take(']')) return false;
        }
        return take(']');
    }

private:
    void space() {
        while (at_ != end_ && (*at_ == ' ' || *at_ == '\t' || *at_ == '\r' || *at_ == '\n')) ++at_;
    }
    bool digit() const { return at_ != end_ && *at_ >= '0' && *at_ <= '9'; }
    bool next(char token) {
        if (at_ == end_ || *at_ != token) return false;
        ++at_;
        return true;
    }
    bool word(const char *token, size_t size) {
        if (size_t(end_ - at_) < size || std::memcmp(at_, token, size)) return false;
        at_ += size;
        return true;
    }
    const char *at_, *const end_;
};

int direction(const uint16_t *row) {
    const int sign = row[1] > row[0] ? 1 : row[1] < row[0] ? -1 : 0;
    if (!sign) return 0;
    for (unsigned p = 1; p < FactoryCalibration::OffsetPoints; ++p)
        if ((int(row[p]) - row[p - 1]) * sign <= 0) return 0;
    return sign;
}
}

bool FactoryCalibration::load(const uint8_t *record, size_t size) {
    if (!record || size != RecordBytes) return false;

    const uint16_t first = word(record + OffsetBytes), second = word(record + OffsetBytes + 2);
    const bool compact = crc16(record, OffsetBytes) == first;
    const bool mkr = crc16(record, MkrBytes) == word(record + MkrBytes);
    const bool full = crc16(record, LongBytes) == word(record + LongBytes);
    FactoryCalibration decoded(policy_);
    switch (policy_) {
    case Policy::Auto: {
        // A padded Compact or MKR record can also have a valid Long CRC.
        const bool plausibleMkr = mkr && gainInRange(first) && gainInRange(second) && plausibleNodes(record);
        if (compact && zeroTail(record, OffsetBytes + 2))
            decoded.format_ = gainInRange(first) ? Format::Ambiguous : Format::Compact;
        else if (full) decoded.format_ = plausibleMkr && zeroTail(record, MkrBytes + 2) ? Format::Ambiguous : Format::Long;
        else if (plausibleMkr) decoded.format_ = Format::Mkr;
        else if (compact && plausibleNodes(record)) decoded.format_ = Format::Compact;
        else return false;
        break;
    }
    case Policy::Long:
        if (!full) return false;
        decoded.format_ = Format::Long;
        break;
    case Policy::Compact:
        if (!compact) return false;
        decoded.format_ = Format::Compact;
        break;
    case Policy::Mkr:
        if (!mkr) return false;
        decoded.format_ = Format::Mkr;
        break;
    default: return false;
    }
    // The Long record stores an IEEE-754 interleave correction at +340.
    if ((decoded.format_ == Format::Long || decoded.format_ == Format::Ambiguous) &&
        (word(record + MkrBytes + 2) & 0x7f80) == 0x7f80) return false;

    if (decoded.format_ == Format::Compact) decoded.identity_ = first;
    else {
        decoded.identity_ = word(record + (decoded.format_ == Format::Mkr ? MkrBytes : LongBytes));
        decoded.gainWord_[0] = first;
        decoded.gainWord_[1] = second;
    }

    // An ambiguous record supplies an offset table. Keep counts until the gain format is known.
    if (decoded.format_ == Format::Compact) decoded.gain_[0] = decoded.gain_[1] = NominalGain;
    else if (decoded.format_ == Format::Long || decoded.format_ == Format::Mkr) {
        decoded.gain_[0] = first == 0 ? NominalGain : gainInRange(first) ? first : 0;
        decoded.gain_[1] = second == 0 ? NominalGain : gainInRange(second) ? second : 0;
    }
    for (unsigned ch = 0; ch < Channels; ++ch) {
        for (unsigned range = 0; range < Ranges; ++range) {
            constexpr unsigned RowsPerChannel = 12;
            const unsigned index = (ch * RowsPerChannel + range) * OffsetPoints * 2;
            for (unsigned point = 0; point < OffsetPoints; ++point)
                decoded.offset_[ch][range][point] = word(record + index + 2 * point);
            if (decoded.offset_[ch][range][CenterPoint] > 9999) decoded.gain_[ch] = 0;
        }
    }
    *this = decoded;
    return true;
}

FactoryCalibration::Scale FactoryCalibration::scale(unsigned channel, unsigned range) const {
    if (format_ == Format::Missing || channel >= Channels || range >= Ranges) return {};
    const auto center = offset_[channel][range][CenterPoint];
    return {center <= 9999 ? center : Scale{}.offset, gain_[channel]};
}

bool ScopeGainProfile::load(const char *text, size_t size, const FactoryCalibration &factory) {
    using Format = FactoryCalibration::Format;
    if (!text || !size || size > MaxFileBytes || factory.format() == Format::Missing ||
        factory.format() == Format::Ambiguous) return false;
    static_assert(std::size(ScopeVoltageRanges) == FactoryCalibration::Ranges);
    CalibrationProfileInput input(text, size);
    ScopeGainProfile candidate;
    const auto readGains = [&] {
        if (!input.take('[')) return false;
        for (unsigned ch = 0; ch < FactoryCalibration::Channels; ++ch) {
            if ((ch && !input.take(',')) || !input.take('[')) return false;
            for (unsigned range = 0; range < FactoryCalibration::Ranges; ++range) {
                double factor;
                if ((range && !input.take(',')) || !input.number(factor) ||
                    factor < 0.8 || factor > 1.25) return false;
                candidate.factors_[ch][range] = uint32_t(factor * Unity + 0.5);
            }
            if (!input.take(']')) return false;
        }
        return input.take(']');
    };
    if (!input.profile(factory.identity(), CalibrationProfileInput::Gain, candidate.enabled_, readGains)) return false;
    *this = candidate;
    return true;
}

unsigned ScopeGainProfile::factorPpm(unsigned channel, unsigned range) const {
    return enabled_ && channel < FactoryCalibration::Channels && range < FactoryCalibration::Ranges ?
           factors_[channel][range] : Unity;
}

bool ScopeGainProfile::setCorrection(unsigned channel, unsigned range, unsigned ppm) {
    if (channel >= FactoryCalibration::Channels || range >= FactoryCalibration::Ranges || ppm < 800000 || ppm > 1250000)
        return false;
    if (!enabled_) {
        for (auto &row : factors_) std::fill(std::begin(row), std::end(row), Unity);
        enabled_ = true;
    }
    factors_[channel][range] = ppm;
    return true;
}

int ScopeGainProfile::adjust(unsigned channel, unsigned range, int multiplier) const {
    const auto factor = factorPpm(channel, range);
    if (factor == Unity) return multiplier;
    return int((uint64_t(multiplier) * factor + Unity / 2) / Unity);
}

bool ScopePwmProfile::load(const char *text, size_t size, const FactoryCalibration &factory) {
    using Cal = FactoryCalibration;
    if (!text || !size || size > MaxFileBytes || factory.format() == Cal::Format::Missing ||
        factory.format() == Cal::Format::Ambiguous) return false;
    CalibrationProfileInput input(text, size);
    ScopePwmProfile candidate;
    bool nonempty = false;
    const auto read = [&](unsigned ch, unsigned range, unsigned point) {
        unsigned compare;
        if (!input.integer(compare) || compare > 9999) return false;
        candidate.nodes_[ch][range][point] = uint16_t(compare);
        nonempty |= compare != 0;
        return true;
    };
    if (!input.profile(factory.identity(), CalibrationProfileInput::Compare, candidate.enabled_,
                       [&] { return input.grid(read); })) return false;
    if (candidate.enabled_ || nonempty) {
        for (unsigned ch = 0; ch < Cal::Channels; ++ch) {
            for (unsigned range = 0; range < Cal::Ranges; ++range) {
                const auto *original = factory.offsetRow(ch, range);
                const auto &row = candidate.nodes_[ch][range];
                const int sign = direction(original);
                const unsigned gain = factory.scale(ch, range).gain;
                if (!gain || !sign || direction(row) != sign) return false;
                for (unsigned point = 0; point < Cal::OffsetPoints; ++point) {
                    const unsigned segment = point == Cal::OffsetPoints - 1 ? point - 1 : point;
                    if (original[point] > 9999) return false;
                    const unsigned span = unsigned((int(original[segment + 1]) - original[segment]) * sign);
                    const unsigned shift = row[point] > original[point] ?
                                           row[point] - original[point] : original[point] - row[point];
                    // The factory zero changes by 3200/gain codes between nodes. Limit a correction to 40 codes.
                    if (shift * 80 > gain * span) return false;
                }
            }
        }
    }
    *this = candidate;
    return true;
}

uint16_t ScopePwmProfile::center(unsigned channel, unsigned range, const FactoryCalibration &factory) const {
    uint16_t compare;
    if (compareAt(channel, range, CenterPosition, factory, compare)) return compare;
    return factory.scale(channel, range).offset;
}

bool ScopePwmProfile::compareAt(unsigned channel, unsigned range, unsigned position, const FactoryCalibration &factory,
                                uint16_t &compare) const {
    using Cal = FactoryCalibration;
    if (channel >= Cal::Channels || range >= Cal::Ranges || position > MaxPosition) return false;
    if (position == CenterPosition) {
        compare = enabled_ ? nodes_[channel][range][Cal::CenterPoint] : factory.scale(channel, range).offset;
        return true;
    }
    constexpr uint16_t NominalNodes[] = {6500, 6100, 5600, 5200, 4700, 4300, 3800};
    static_assert(std::size(NominalNodes) == Cal::OffsetPoints);
    if (factory.format() == Cal::Format::Missing && !factory.usesNominalScale()) return false;
    const auto *row = enabled_ ? nodes_[channel][range] : factory.usesNominalScale() ? NominalNodes :
                                                                           factory.offsetRow(channel, range);
    const unsigned segment = offsetSegment(position);
    const int first = row[segment], second = row[segment + 1];
    if (first > 9999 || second > 9999) return false;
    compare = uint16_t(std::clamp(first + (second - first) * offsetFromNode(position, segment) / int(PositionStep),
                                  0, 9999));
    return true;
}

namespace {
bool zeroEndpointsValid(const int16_t (&row)[FactoryCalibration::OffsetPoints]) {
    constexpr unsigned Last = FactoryCalibration::OffsetPoints - 1;
    return std::abs(2 * row[0] - row[1]) <= ScopeZeroProfile::Maximum &&
           std::abs(2 * row[Last] - row[Last - 1]) <= ScopeZeroProfile::Maximum;
}
}

int ScopeZeroProfile::factoryZero(unsigned position, int factoryGain) {
    if (!factoryGain) return 0;
    const int scaled = (int(FactoryCalibration::CenterPosition) - int(position)) * 160 * Fraction;
    return (scaled + (scaled < 0 ? -factoryGain / 2 : factoryGain / 2)) / factoryGain;
}

bool ScopeZeroProfile::setCorrection(unsigned channel, unsigned range, unsigned position, int correction) {
    if (channel >= FactoryCalibration::Channels || range >= FactoryCalibration::Ranges ||
        !calibrationPosition(position) || correction < -Maximum || correction > Maximum) return false;
    const auto point = (position - FirstPosition) / PositionStep;
    int16_t row[FactoryCalibration::OffsetPoints]{};
    auto &nodes = nodes_[channel][range];
    if (enabled_) std::copy(std::begin(nodes), std::end(nodes), row);
    row[point] = int16_t(correction);
    if (!zeroEndpointsValid(row)) return false;
    if (!enabled_) {
        std::memset(nodes_, 0, sizeof nodes_);
        enabled_ = true;
    }
    std::copy(std::begin(row), std::end(row), nodes);
    return true;
}

bool ScopeZeroProfile::load(const char *text, size_t size, const FactoryCalibration &factory) {
    using Format = FactoryCalibration::Format;
    if (!text || !size || size > MaxFileBytes || factory.format() == Format::Missing ||
        factory.format() == Format::Ambiguous) return false;
    CalibrationProfileInput input(text, size);
    ScopeZeroProfile candidate;
    const auto read = [&](unsigned ch, unsigned range, unsigned point) {
        double code;
        if (!input.number(code) || code < -16 || code > 16) return false;
        candidate.nodes_[ch][range][point] = int16_t(code * Fraction + (code < 0 ? -0.5 : 0.5));
        return true;
    };
    if (!input.profile(factory.identity(), CalibrationProfileInput::Zero, candidate.enabled_,
                       [&] { return input.grid(read); })) return false;
    for (const auto &channel : candidate.nodes_)
        for (const auto &row : channel) if (!zeroEndpointsValid(row)) return false;
    *this = candidate;
    return true;
}

int16_t ScopeZeroProfile::correctionAt(unsigned channel, unsigned range, unsigned position) const {
    if (!enabled_ || channel >= FactoryCalibration::Channels || range >= FactoryCalibration::Ranges || position > MaxPosition)
        return 0;
    const auto &row = nodes_[channel][range];
    const auto segment = offsetSegment(position);
    const int delta = (row[segment + 1] - row[segment]) * offsetFromNode(position, segment);
    const int step = int(PositionStep);
    return int16_t(row[segment] + (delta + (delta < 0 ? -step / 2 : step / 2)) / step);
}
}
