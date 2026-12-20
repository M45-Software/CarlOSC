// SPDX-License-Identifier: MPL-2.0
#include "generator.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <iterator>
#include <type_traits>

namespace carl {
namespace {
constexpr uint32_t TimerCounts = 65536, DacMinTicks = 32, DacRateLimit = 6250000, MinPoints = 28;
constexpr uint32_t DacMaximum[] = {344000000, 100000000, 100000000, 129000000, 294000000, 100000000};
static_assert(std::size(DacMaximum) == unsigned(GeneratorWave::Arbitrary));

constexpr uint32_t dacMinimumTicks(uint32_t timerHz) {
    // OpenOSC v0.22.7 measured 10 MS/s at 280 MHz on the ZT703S DAC2/BDMA2 path.
    if (timerHz == 280000000 || timerHz == 360000000)
        return timerHz / GeneratorPreferences::MaximumArbitraryRate;
    const auto ticks = timerHz / DacRateLimit + (timerHz % DacRateLimit != 0);
    return std::max(DacMinTicks, ticks);
}

uint32_t maximumDacMilliHz(GeneratorWave wave, uint32_t timerHz) {
    return uint32_t(std::min<uint64_t>(DacMaximum[unsigned(wave)], uint64_t(timerHz) * 1000 /
                                      (dacMinimumTicks(timerHz) * MinPoints)));
}
constexpr uint64_t MaxDivider = uint64_t(TimerCounts) * TimerCounts;
constexpr uint32_t MinMilliHz = 1, OneKilohertz = 1000000;
constexpr unsigned ReferenceDuty = 500;
constexpr uint32_t DigitSteps[] = {1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000};
constexpr int SineQuarter[] = {
    0, 101, 201, 301, 401, 501, 601, 700,
    799, 897, 995, 1092, 1189, 1285, 1380, 1474,
    1567, 1660, 1751, 1842, 1931, 2019, 2106, 2191,
    2276, 2359, 2440, 2520, 2598, 2675, 2751, 2824,
    2896, 2967, 3035, 3102, 3166, 3229, 3290, 3349,
    3406, 3461, 3513, 3564, 3612, 3659, 3703, 3745,
    3784, 3822, 3857, 3889, 3920, 3948, 3973, 3996,
    4017, 4036, 4052, 4065, 4076, 4085, 4091, 4095,
    4096,
};

// Expand the original quarter-wave interpolation in flash. Table generation
// and the generator preview share the same phase values.
constexpr auto SinePhases = [] {
    std::array<int16_t, 257> values{};
    for (unsigned phase = 0; phase < 256; ++phase) {
        const unsigned index = phase / 4;
        values[phase] = int16_t(SineQuarter[index] +
            (SineQuarter[index + 1] - SineQuarter[index]) * int(phase % 4) / 4);
    }
    values[256] = SineQuarter[64];
    return values;
}();

int sine(unsigned phase) {
    phase &= 1023;
    const bool negative = phase >= 512;
    phase &= 511;
    if (phase > 256) phase = 512 - phase;
    const int value = SinePhases[phase];
    return negative ? -value : value;
}

[[gnu::always_inline]] inline int phaseLevel(GeneratorWave wave, unsigned phase) {
    switch (wave) {
    case GeneratorWave::Sine: return (4096 + sine(phase)) / 2;
    case GeneratorWave::Triangle: return int(std::min(phase, 1024 - phase)) * 8;
    case GeneratorWave::HalfSine: return std::max(0, sine(phase));
    case GeneratorWave::PositiveSine: return sine(phase / 2);
    case GeneratorWave::Sawtooth: return int(phase) * 4;
    default: return 0;
    }
}

uint16_t scaleLevel(unsigned low, unsigned span, int level) {
    return uint16_t(low + (span * unsigned(level) + 2048) / 4096);
}

uint32_t samplePair(uint16_t first, uint16_t second) { return first | (uint32_t(second) << 16); }

uint32_t nearestTicks(uint64_t clock, uint64_t rate, uint32_t floor) {
    if (floor >= TimerCounts) return TimerCounts;
    const auto remainder = clock - floor * rate;
    // Compare errors in frequency space. At a tie keep the higher frequency.
    return uint32_t(floor + (remainder * (floor + 1) > (rate - remainder) * floor));
}

GeneratorPlan timerPlan(uint64_t clock, uint64_t rate, unsigned points, unsigned duty, uint32_t minimum = 2) {
    const unsigned length = std::max(1u, points);
    const uint64_t divider = clock / rate;
    const auto remainder = clock - divider * rate;
    if (divider < minimum || divider > MaxDivider || (divider == MaxDivider && remainder)) return {};
    const bool preferAbove = remainder * (divider + 1) > (rate - remainder) * divider;
    uint32_t prescale = 1, ticks;
    if (divider < TimerCounts || (divider == TimerCounts && !remainder)) {
        ticks = uint32_t(divider) + unsigned(preferAbove);
    } else if (divider == MaxDivider) {
        prescale = ticks = TimerCounts;
    } else {
        // On either side of the ideal divisor, frequency error is monotonic.
        // Once both timer factors fit, only their distance from the ideal matters.
        struct Choice { uint32_t gap, prescale, ticks; };
        const auto ideal = uint32_t(divider);
        const uint32_t first = ideal / TimerCounts;
        Choice below{ideal - first * TimerCounts, first, TimerCounts}, above{UINT32_MAX, 0, 0};
        if (below.gap || preferAbove) {
            static_assert(dacMinimumTicks(280000000) < 256);
            for (uint32_t p = first + 1; p <= TimerCounts; ++p) {
                const uint32_t reload = ideal / p;
                // Swapping the factors covers the rest. Include the first square
                // above ideal. The reload is below 65536 and at least 255 here.
                if (p > reload + 1) break;
                const uint32_t lowGap = ideal - p * reload;
                const uint32_t highGap = p - lowGap;
                if (lowGap < below.gap) below = {lowGap, p, reload};
                if (highGap < above.gap) above = {highGap, p, reload + 1};
                if (preferAbove ? above.gap == 1 : below.gap == 0) break;
            }
        }
        auto chosen = below;
        if (above.prescale) {
            const uint64_t lowDivisor = divider - below.gap, highDivisor = divider + above.gap;
            const auto lowerError = remainder + rate * below.gap;
            const auto upperError = rate * above.gap - remainder;
            // Compare error/divisor without rounding the actual frequency.
            // Divisors are at most 2^32, so each partial product fits.
            const auto product = [](uint64_t error, uint64_t divisor) {
                const auto low = uint64_t(uint32_t(error)) * divisor;
                return std::array<uint64_t, 2>{(error >> 32) * divisor + (low >> 32), uint32_t(low)};
            };
            if (product(upperError, lowDivisor) < product(lowerError, highDivisor)) chosen = above;
        }
        prescale = chosen.prescale;
        ticks = chosen.ticks;
    }
    const uint64_t period = uint64_t(prescale) * ticks * length;
    return {uint16_t(prescale - 1), uint16_t(ticks - 1), uint16_t(points),
        uint16_t(std::min(ticks - 1, (ticks * duty + 500) / 1000)),
        (clock + period / 2) / period};
}

uint32_t gridStep(uint32_t value, bool up) {
    uint32_t decade = MinMilliHz;
    while (value >= 10 * decade) decade *= 10;
    if (up) return (value / decade + 1) * decade;
    if (value == decade && decade > MinMilliHz) return 9 * (decade / 10);
    return ((value - 1) / decade) * decade;
}
}

bool Generator::pwm() const {
    if (sweepTone_) return sweepPwm_;
    return pwmAvailable() && (drive_ == GeneratorSquareDrive::Pwm ||
                              (drive_ == GeneratorSquareDrive::Factory && milliHz_ >= OneKilohertz));
}

Generator::VoltageEstimate Generator::estimatedBuiltinVoltage() const {
    constexpr unsigned BaselineMillivolts = 100;
    // ZT703S DAC square-wave measurements at 0%, 25%, 50%, 75%, and 100%,
    // relative to the 0% output. Subtract the two endpoint estimates.
    constexpr unsigned Millivolts[] = {0, 750, 1313, 2000, 2900};
    const auto estimate = [&](unsigned code) {
        constexpr unsigned FullScale = 4095;
        const unsigned position = code * 4;
        const unsigned segment = std::min(position / FullScale, 3u);
        const unsigned offset = position - segment * FullScale;
        const unsigned rise = Millivolts[segment + 1] - Millivolts[segment];
        return Millivolts[segment] + (offset * rise + FullScale / 2) / FullScale;
    };
    VoltageEstimate voltage = pwm() ? VoltageEstimate{BaselineMillivolts, 3000} :
        VoltageEstimate{BaselineMillivolts + estimate(codes_.low), BaselineMillivolts + estimate(codes_.high)};
    if (wave_ == GeneratorWave::Square) {
        if (duty_ == 0) voltage.highMillivolts = voltage.lowMillivolts;
        else if (duty_ == 1000) voltage.lowMillivolts = voltage.highMillivolts;
    }
    return voltage;
}

Generator::Codes Generator::levelCodes() const {
    return levelCodes(wave_, milliHz_, level_, custom_);
}

Generator::Codes Generator::levelCodes(GeneratorWave wave, uint32_t frequency, GeneratorLevel level, Codes custom) {
    if (level == GeneratorLevel::Custom) return custom;
    if (level == GeneratorLevel::Low) return {0, wave == GeneratorWave::Sine ? 1600u : 1500u};
    if (level == GeneratorLevel::Dedicated && wave == GeneratorWave::Sine && frequency >= OneKilohertz)
        return {600, 3600};
    return {0, 4000};
}


uint32_t Generator::minimumMilliHz() const {
    return minimumMilliHz(level_, drive_);
}

uint32_t Generator::minimumMilliHz(GeneratorLevel level, GeneratorSquareDrive drive) const {
    if (wave_ != GeneratorWave::Square || level != GeneratorLevel::Dedicated || drive != GeneratorSquareDrive::Pwm)
        return MinMilliHz;
    // The dedicated PWM timer can divide its clock by at most 65536 squared.
    const uint64_t clock = uint64_t(timerHz_) * 1000;
    return std::max(MinMilliHz, uint32_t((clock + MaxDivider - 1) / MaxDivider));
}

uint64_t Generator::maximumMilliHz() const {
    if (arbitrary()) return arbitraryPoints_ ? uint64_t(maximumSampleRate()) * 1000 / arbitraryPoints_ : 0;
    return maximumBuiltinMilliHz(level_, drive_);
}

uint32_t Generator::maximumBuiltinMilliHz(GeneratorLevel level, GeneratorSquareDrive drive) const {
    const uint64_t clock = uint64_t(timerHz_) * 1000;
    if (wave_ == GeneratorWave::Square && level == GeneratorLevel::Dedicated && drive != GeneratorSquareDrive::Dac)
        return uint32_t(std::min<uint64_t>(1000000000, clock / 2));
    return maximumDacMilliHz(wave_, timerHz_);
}

GeneratorPlan Generator::plan() const {
    if (planRevision_ != outputRevision_) {
        cachedPlan_ = calculatePlan();
        planRevision_ = outputRevision_;
    }
    return cachedPlan_;
}

GeneratorPlan Generator::calculatePlan() const {
    const uint64_t clock = uint64_t(timerHz_) * 1000;
    if (sweepTone_ && sweepPwm_) return timerPlan(clock, milliHz_, 0, ReferenceDuty);
    if (arbitrary()) {
        if (!arbitraryPoints_ || !arbitraryRate_ || arbitraryRate_ > maximumSampleRate()) return {};
        return timerPlan(clock, uint64_t(arbitraryRate_) * 1000, arbitraryPoints_, 0, dacMinimumTicks(timerHz_));
    }
    if (milliHz_ < minimumMilliHz() || milliHz_ > maximumMilliHz()) return {};
    if (pwm()) return timerPlan(clock, milliHz_, 0, duty_);
    const auto fullCycleTicks = clock / milliHz_;
    const auto minimum = dacMinimumTicks(timerHz_);
    unsigned available = unsigned(std::min<uint64_t>(MaxPoints, fullCycleTicks / minimum));
    const unsigned stride = wave_ == GeneratorWave::Triangle ? 2 : 1;
    if (stride == 2) available &= ~1u;
    if (available < MinPoints) return {};
    unsigned selected = available;
    if (fullCycleTicks <= available * TimerCounts) {
        // floor(clock / (frequency * points)) is floor(clock / frequency) / points.
        // Within the prescaler-free window the cycle period fits in 32 bits.
        const auto cycleTicks = uint32_t(fullCycleTicks);
        const bool fractional = clock != uint64_t(cycleTicks) * milliHz_;
        uint32_t bestPeriod = 0;
        uint64_t bestError = 0;
        for (unsigned points = available; points >= MinPoints; points -= stride) {
            const auto limit = points * TimerCounts;
            // At low rates use the largest table and let the prescaler extend the period.
            if (cycleTicks > limit || (cycleTicks == limit && fractional)) break;
            const auto rate = uint64_t(milliHz_) * points;
            const uint32_t period = points * nearestTicks(clock, rate, cycleTicks / points);
            const auto target = uint64_t(milliHz_) * period;
            const auto error = target > clock ? target - clock : clock - target;
            if (!bestPeriod || error * bestPeriod < bestError * period) {
                selected = points;
                bestPeriod = period;
                bestError = error;
                if (!error) break;
            }
        }
    }
    return timerPlan(clock, uint64_t(milliHz_) * selected, selected, duty_, minimum);
}

GeneratorPlan Generator::referencePlan() const {
    return timerPlan(uint64_t(timerHz_) * 1000, OneKilohertz, 0, ReferenceDuty);
}

uint16_t Generator::sample(unsigned index, unsigned points) const {
    if (!points || (arbitrary() && !arbitraryPoints_)) return uint16_t(codes_.low);
    if (arbitrary()) {
        if (index >= points) index %= points;
        return arbitrarySamples_[points == arbitraryPoints_ ? index : index * arbitraryPoints_ / points];
    }
    if (wave_ == GeneratorWave::Square)
        return uint16_t(index < (points * duty_ + 500) / 1000 ? codes_.high : codes_.low);
    return scaleLevel(codes_.low, codes_.high - codes_.low, phaseLevel(wave_, index * 1024 / points));
}

void Generator::fillDacTable(uint32_t *words, unsigned points) const {
    if (!points) return;
    const unsigned pairs = points / 2;
    if (arbitrary()) {
        if (points == arbitraryPoints_) {
            for (unsigned i = 0; i < pairs; ++i) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
                uint32_t pair;
                std::memcpy(&pair, arbitrarySamples_ + 2 * i, sizeof pair);
                words[i] = pair;
#else
                words[i] = samplePair(arbitrarySamples_[2 * i], arbitrarySamples_[2 * i + 1]);
#endif
            }
            if (points & 1) words[pairs] = arbitrarySamples_[points - 1];
        } else {
            for (unsigned i = 0; i < pairs; ++i) words[i] = samplePair(sample(2 * i, points), sample(2 * i + 1, points));
            if (points & 1) words[pairs] = sample(points - 1, points);
        }
        return;
    }
    const auto low = uint16_t(codes_.low), high = uint16_t(codes_.high);
    if (wave_ == GeneratorWave::Square || low == high) {
        const unsigned highSamples = low == high ? 0 : (points * duty_ + 500) / 1000;
        auto *at = words + highSamples / 2;
        std::fill(words, at, samplePair(high, high));
        if ((highSamples & 1) && at != words + pairs) *at++ = samplePair(high, low);
        std::fill(at, words + pairs, samplePair(low, low));
        if (points & 1) words[pairs] = highSamples == points ? high : low;
        return;
    }
    const auto generate = [&](auto shape) {
        constexpr auto wave = decltype(shape)::value;
        const unsigned span = high - low;
        const auto at = [&](unsigned i) __attribute__((always_inline)) {
            return scaleLevel(low, span, phaseLevel(wave, i * 1024 / points));
        };
        for (unsigned i = 0; i < pairs; ++i) words[i] = samplePair(at(2 * i), at(2 * i + 1));
        if (points & 1) words[pairs] = at(points - 1);
    };
    // Select the shape once for the table, outside the sample loop.
    switch (wave_) {
    case GeneratorWave::Sine: generate(std::integral_constant<GeneratorWave, GeneratorWave::Sine>{}); break;
    case GeneratorWave::Triangle: generate(std::integral_constant<GeneratorWave, GeneratorWave::Triangle>{}); break;
    case GeneratorWave::HalfSine: generate(std::integral_constant<GeneratorWave, GeneratorWave::HalfSine>{}); break;
    case GeneratorWave::PositiveSine: generate(std::integral_constant<GeneratorWave, GeneratorWave::PositiveSine>{}); break;
    case GeneratorWave::Sawtooth: generate(std::integral_constant<GeneratorWave, GeneratorWave::Sawtooth>{}); break;
    default: break;
    }
}

bool Generator::DacTable::matches(const Generator &generator, unsigned points) const {
    const auto wave = generator.wave();
    const bool arbitrary = generator.arbitrary();
    return source_ == &generator && points_ == points && wave_ == wave &&
           low_ == (arbitrary ? 0 : generator.low()) && high_ == (arbitrary ? 0 : generator.high()) &&
           duty_ == (wave == GeneratorWave::Square ? generator.duty() : 0) &&
           arbitraryRevision_ == (arbitrary ? generator.arbitraryRevision_ : 0);
}

uint16_t Generator::DacTable::prepare(const Generator &generator, unsigned points) {
    if (!points || points > MaxPoints) return 0;
    if (matches(generator, points)) return last_;
    generator.fillDacTable(words_, points);
    const unsigned last = points - 1;
    last_ = uint16_t(words_[last / 2] >> ((last & 1) * 16));
    source_ = &generator;
    points_ = points;
    wave_ = generator.wave();
    low_ = generator.arbitrary() ? 0 : generator.low();
    high_ = generator.arbitrary() ? 0 : generator.high();
    duty_ = wave_ == GeneratorWave::Square ? generator.duty() : 0;
    arbitraryRevision_ = generator.arbitrary() ? generator.arbitraryRevision_ : 0;
    return last_;
}

void Generator::show(bool active) {
    if (active_ == active || (active && !available())) return;
    active_ = active;
    waveChoice_ = GeneratorWave::Count;
    setupMenu_ = false;
    levelsMenu_ = false;
    editingFrequency_ = false;
    layoutEditor_ = false;
    if (arbitrary()) arbitraryDigit_ = 0;
    else if (active_) parameter_ = Parameter::QuickHigh;
    if (!active_ && awgBrowser_) {
        awgBrowser_ = false;
        awgFile_ = AwgFile::Idle;
    }
    ++revision_;
}

void Generator::fault() {
    enabled_ = false;
    confirmedOutputRunning_ = false;
    failed_ = true;
    ++outputFaultCount_;
    ++revision_;
    ++outputRevision_;
}

uint32_t Generator::sweepMaximumMilliHz(bool pwmSquare) const {
    if (pwmSquare) return uint32_t(std::min<uint64_t>(1000000000, uint64_t(timerHz_) * 500));
    return maximumDacMilliHz(GeneratorWave::Sine, timerHz_);
}

bool Generator::sweepTone(uint32_t milliHz, GeneratorLevel level, unsigned low, unsigned high, bool pwmSquare) {
    if (!available()) return false;
    if (active_ || failed_ || (enabled_ && !sweepTone_) ||
        (pwmSquare ? !milliHz || milliHz > sweepMaximumMilliHz(true) :
         level == GeneratorLevel::Custom && (low >= high || high > 4095))) return false;
    if (!sweepTone_) {
        savedWave_ = wave_;
        savedMilliHz_ = milliHz_;
        savedCodes_ = codes_;
        sweepTone_ = true;
    }
    sweepPwm_ = pwmSquare;
    wave_ = pwmSquare ? GeneratorWave::Square : GeneratorWave::Sine;
    milliHz_ = milliHz;
    codes_ = levelCodes(wave_, milliHz_, level, {low, high});
    enabled_ = true;
    ++revision_;
    ++outputRevision_;
    return plan().actualMilliHz != 0;
}

void Generator::stopSweepTone() {
    if (!sweepTone_) return;
    sweepTone_ = sweepPwm_ = false;
    enabled_ = false;
    wave_ = savedWave_;
    milliHz_ = savedMilliHz_;
    codes_ = savedCodes_;
    ++revision_;
    ++outputRevision_;
}

uint32_t Generator::maximumSampleRate() const {
    return timerHz_ / dacMinimumTicks(timerHz_);
}

uint32_t Generator::actualSampleRate() const {
    const auto output = plan();
    if (!arbitrary() || !output.points) return 0;
    const uint64_t divisor = (uint64_t(output.prescaler) + 1) * (unsigned(output.reload) + 1);
    return uint32_t((timerHz_ + divisor / 2) / divisor);
}

void Generator::setAwgStatus(AwgFile status, AwgCsvError error, unsigned line) {
    awgFile_ = status;
    awgCsvError_ = error;
    awgErrorLine_ = line;
    ++revision_;
}

void Generator::setAwgLabel(unsigned row, const char *label) {
    unsigned length = 0;
    for (; *label && length < AwgLabelBytes - 1; ++label) {
        auto c = uint8_t(*label);
        if ((c & 0xc0) == 0x80) continue;
        if (c >= 'a' && c <= 'z') c = uint8_t(c - 'a' + 'A');
        const bool shown = (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                           c == ' ' || c == '-' || c == '_' || c == '.' || c == '+';
        awgLabels_[row][length++] = shown ? char(c) : '?';
    }
    if (*label) {
        for (unsigned i = 0; i < 3; ++i) awgLabels_[row][length - 3 + i] = '.';
    }
    awgLabels_[row][length] = 0;
}

void Generator::showAwgPage(unsigned count, bool more) {
    awgCount_ = count;
    awgSelection_ = count ? std::min(awgSelection_, count - 1) : 0;
    awgMore_ = more;
    setAwgStatus(count ? AwgFile::Browse : AwgFile::Empty);
}

void Generator::awgKey(Key key) {
    if (key == Key::F4) {
        awgBrowser_ = false;
        setAwgStatus(AwgFile::Idle);
        return;
    }
    if (awgFile_ != AwgFile::Browse && awgFile_ != AwgFile::Invalid && awgFile_ != AwgFile::ReadError) return;
    if (!awgCount_) return;
    if (key == Key::Menu || key == Key::F1) {
        setAwgStatus(AwgFile::OpenRequested);
        return;
    }
    if (key == Key::Up && awgSelection_ > 0) --awgSelection_;
    else if (key == Key::Down && awgSelection_ + 1 < awgCount_) ++awgSelection_;
    else if ((key == Key::Left || key == Key::Up) && awgPage_) {
        --awgPage_;
        awgSelection_ = key == Key::Up ? AwgPageSize - 1 : 0;
        setAwgStatus(AwgFile::PageRequested);
        return;
    } else if ((key == Key::Right || key == Key::Down) && awgMore_) {
        ++awgPage_;
        awgSelection_ = 0;
        setAwgStatus(AwgFile::PageRequested);
        return;
    } else return;
    setAwgStatus(AwgFile::Browse);
}

bool Generator::replaceAwg(const uint16_t *codes, unsigned count, ArbitrarySource source) {
    if (!codes || count < 2 || count > MaxPoints ||
        std::any_of(codes, codes + count, [](uint16_t code) { return code > 4095; })) return false;
    std::copy_n(codes, count, arbitrarySamples_);
    ++arbitraryRevision_;
    arbitraryPoints_ = count;
    arbitraryPoint_ = 0;
    arbitrarySource_ = source;
    if (arbitrary()) ++outputRevision_;
    ++revision_;
    return true;
}

void Generator::loadAwgFile(const uint16_t *codes, unsigned count) {
    if (!replaceAwg(codes, count, ArbitrarySource::File)) {
        setAwgStatus(AwgFile::Invalid);
        return;
    }
    awgBrowser_ = false;
    setAwgStatus(AwgFile::Loaded);
}

bool Generator::loadRemoteAwg(const uint16_t *codes, unsigned count) {
    if (remoteBusy() || !replaceAwg(codes, count, ArbitrarySource::Remote)) return false;
    awgFile_ = AwgFile::Idle;
    return true;
}

bool Generator::configureSampleRate(uint32_t rate) {
    if (remoteBusy() || !rate || rate > maximumSampleRate()) return false;
    if (rate != arbitraryRate_) {
        arbitraryRate_ = rate;
        if (arbitrary()) ++outputRevision_;
        ++revision_;
    }
    return true;
}

bool Generator::configureFrequency(uint32_t milliHz) {
    if (remoteBusy() || arbitrary() || milliHz < minimumMilliHz() || milliHz > maximumMilliHz()) return false;
    if (milliHz != milliHz_) {
        milliHz_ = milliHz;
        codes_ = levelCodes();
        ++outputRevision_;
        ++revision_;
    }
    return true;
}

GeneratorPreferences Generator::preferences() const {
    const auto selected = sweepTone_ ? savedWave_ : wave_;
    return {sweepTone_ ? savedMilliHz_ : milliHz_, arbitraryRate_, uint16_t(custom_.low), uint16_t(custom_.high),
            uint16_t(duty_), lastBuiltinWave_, level_, drive_, false, false,
            selected == GeneratorWave::Arbitrary, layout_};
}

bool Generator::restorePreferences(const GeneratorPreferences &settings) {
    if (active_ || enabled_ || remoteBusy() || !settings.valid() || !maximumSampleRate()) return false;
    custom_ = {settings.low, settings.high};
    duty_ = settings.duty;
    level_ = settings.level;
    drive_ = settings.drive;
    if (drive_ == GeneratorSquareDrive::Factory) {
        const bool usedPwm = level_ == GeneratorLevel::Dedicated && settings.milliHz >= OneKilohertz;
        drive_ = usedPwm ? GeneratorSquareDrive::Pwm : GeneratorSquareDrive::Dac;
    }
    selectWave(settings.wave);
    const auto minimum = minimumMilliHz();
    milliHz_ = std::clamp(settings.milliHz, minimum, std::max(minimum, maximumBuiltinMilliHz(level_, drive_)));
    arbitraryRate_ = std::min(settings.arbitraryRate, maximumSampleRate());
    layout_ = uint8_t(GeneratorPreferences::fixedFooterLayout(settings.layout));
    codes_ = levelCodes();
    parameter_ = Parameter::QuickHigh;
    if (settings.arbitrarySelected) selectWave(GeneratorWave::Arbitrary);
    ++revision_;
    ++outputRevision_;
    return true;
}

void Generator::selectWave(GeneratorWave wave) {
    if (wave == wave_) return;
    const bool wasArbitrary = arbitrary();
    wave_ = wave;
    if (!arbitrary()) lastBuiltinWave_ = wave_;
    else if (!arbitraryPoints_) enabled_ = false;
    if (wasArbitrary) awgFile_ = AwgFile::Idle;
    if (wasArbitrary || arbitrary()) {
        editingFrequency_ = false;
        arbitraryDigit_ = 0;
    }
    parameter_ = Parameter::QuickHigh;
}

bool Generator::configureWave(GeneratorWave wave) {
    if (remoteBusy() || wave >= GeneratorWave::Count) return false;
    if (wave != wave_) {
        selectWave(wave);
        if (!arbitrary()) {
            const auto min = minimumMilliHz();
            milliHz_ = std::clamp(milliHz_, min, std::max(min, maximumBuiltinMilliHz(level_, drive_)));
        }
        codes_ = levelCodes();
        ++outputRevision_;
        ++revision_;
    }
    return true;
}

void Generator::selectPanelWave(GeneratorWave wave) {
    if (remoteBusy() || wave == wave_) return;
    if (wave == GeneratorWave::Square && drive_ == GeneratorSquareDrive::Pwm) level_ = GeneratorLevel::Dedicated;
    configureWave(wave);
}

bool Generator::configureOutput(bool enabled) {
    if (remoteBusy() || (enabled && (!available() || !plan().actualMilliHz))) return false;
    if (enabled_ != enabled || failed_) {
        enabled_ = enabled;
        failed_ = false;
        ++outputRevision_;
        ++revision_;
    }
    return true;
}

void Generator::confirmOutput(bool running) {
    if (failed_ || running != enabled_) return;
    if (outputApplying() || confirmedOutputRunning_ != running) ++revision_;
    confirmedOutputRunning_ = running;
    appliedOutputRevision_ = outputRevision_;
}

bool Generator::configureDuty(unsigned permille) {
    if (remoteBusy() || wave_ != GeneratorWave::Square || permille > 1000) return false;
    if (duty_ != permille) {
        duty_ = permille;
        ++outputRevision_;
        ++revision_;
    }
    return true;
}

bool Generator::configureLevel(GeneratorLevel level) { return configureLevels(level, drive_, custom_); }

bool Generator::configureSquareDrive(GeneratorSquareDrive drive) { return configureLevels(level_, drive, custom_); }

bool Generator::configureCodes(unsigned low, unsigned high) {
    return configureLevels(GeneratorLevel::Custom, drive_, {low, high});
}

bool Generator::configureLevels(GeneratorLevel level, GeneratorSquareDrive drive, Codes custom) {
    if (remoteBusy() || level > GeneratorLevel::Custom || drive > GeneratorSquareDrive::Factory ||
        custom.low > custom.high || custom.high > 4095) return false;
    if (!arbitrary() && (milliHz_ < minimumMilliHz(level, drive) || milliHz_ > maximumBuiltinMilliHz(level, drive))) return false;
    if (level_ == level && drive_ == drive && custom_.low == custom.low && custom_.high == custom.high) return true;
    const auto oldCodes = codes_;
    const bool oldPwm = pwm();
    custom_ = custom;
    level_ = level;
    drive_ = drive;
    codes_ = levelCodes();
    const bool newPwm = pwm();
    if (oldPwm != newPwm || (!newPwm && !arbitrary() && (oldCodes.low != codes_.low || oldCodes.high != codes_.high)))
        ++outputRevision_;
    ++revision_;
    return true;
}

void Generator::arbitraryKey(Key key) {
    const int step = int(DigitSteps[arbitraryDigit_]) * (key == Key::Up ? 1 : -1);
    const auto oldRate = arbitraryRate_;
    const auto oldLength = arbitraryPoints_;
    const auto oldCode = arbitraryCode();
    bool codeEdited = false;
    switch (key) {
    case Key::F2:
        editingFrequency_ = !editingFrequency_;
        arbitraryDigit_ = 0;
        break;
    case Key::F3:
        editingFrequency_ = false;
        arbitraryDigit_ = 0;
        if (arbitraryPoints_)
            arbitraryParameter_ = ArbitraryParameter((unsigned(arbitraryParameter_) + 1) % 3);
        break;
    case Key::Left:
    case Key::Right:
        arbitraryDigit_ = unsigned(std::clamp(int(arbitraryDigit_) + (key == Key::Left ? 1 : -1),
                                              0, editingFrequency_ ? int(sampleRateDigits()) - 1 : 3));
        break;
    case Key::Up:
    case Key::Down:
        if (editingFrequency_)
            arbitraryRate_ = uint32_t(std::clamp(int(arbitraryRate_) + step, 1, int(std::max<uint32_t>(1, maximumSampleRate()))));
        else if (!arbitraryPoints_) {
            if (key == Key::Down) return;
            constexpr uint16_t example[] = {2048, 3072, 2048, 1024};
            replaceAwg(example, std::size(example), ArbitrarySource::Local);
            return;
        }
        else if (arbitraryParameter_ == ArbitraryParameter::Point)
            arbitraryPoint_ = unsigned(std::clamp(int(arbitraryPoint_) + step, 0, int(arbitraryPoints_) - 1));
        else if (arbitraryParameter_ == ArbitraryParameter::Length) {
            arbitraryPoints_ = unsigned(std::clamp(int(arbitraryPoints_) + step, 2, int(MaxPoints)));
            if (arbitraryPoints_ > oldLength)
                std::fill(arbitrarySamples_ + oldLength, arbitrarySamples_ + arbitraryPoints_, uint16_t(2048));
            arbitraryPoint_ = std::min(arbitraryPoint_, arbitraryPoints_ - 1);
        } else {
            const auto code = uint16_t(std::clamp(int(oldCode) + step, 0, 4095));
            codeEdited = code != oldCode;
            arbitrarySamples_[arbitraryPoint_] = code;
        }
        break;
    default: return;
    }
    if (oldLength != arbitraryPoints_ || codeEdited) {
        ++arbitraryRevision_;
        arbitrarySource_ = ArbitrarySource::Local;
        awgFile_ = AwgFile::Idle;
    }
    if (oldRate != arbitraryRate_ || oldLength != arbitraryPoints_ || codeEdited) ++outputRevision_;
    ++revision_;
}

namespace {
using Block = GeneratorBlock;
constexpr Block GeneratorLayouts[][unsigned(Block::Count)] = {
    {Block::Frequency, Block::Preview, Block::Buttons},
    {Block::Frequency, Block::Buttons, Block::Preview},
    {Block::Preview, Block::Frequency, Block::Buttons},
    {Block::Preview, Block::Buttons, Block::Frequency},
    {Block::Buttons, Block::Frequency, Block::Preview},
    {Block::Buttons, Block::Preview, Block::Frequency},
};
static_assert(std::size(GeneratorLayouts) == GeneratorPreferences::LayoutCount);
}

GeneratorBlock Generator::layoutBlock(unsigned row) const { return GeneratorLayouts[layout_][row]; }

void Generator::layoutKey(Key key) {
    switch (key) {
    case Key::F4: case Key::Menu: case Key::Power:
        layoutEditor_ = false;
        break;
    case Key::F3:
        layout_ = layoutRow_ = 0;
        break;
    case Key::Up: case Key::Down: case Key::Left: case Key::Right: {
        const bool forward = key == Key::Down || key == Key::Right;
        const int next = int(layoutRow_) + (forward ? 1 : -1);
        if (next < 0 || next >= int(Block::Buttons)) return;
        if (key == Key::Left || key == Key::Right) layout_ = layout_ ? 0 : 2;
        layoutRow_ = uint8_t(next);
        break;
    }
    default: return;
    }
    ++revision_;
}

void Generator::openWavePicker() {
    if (!onFace()) return;
    waveChoice_ = wave_;
    ++revision_;
}

void Generator::openSetup() {
    if (!onFace()) return;
    editingFrequency_ = false;
    setupMenu_ = true;
    setupRow_ = 0;
    ++revision_;
}

void Generator::openLevels() {
    if (!onFace() || arbitrary()) return;
    levelsRow_ = parameter() == Parameter::QuickHigh ? 1 : 0;
    levelsMenu_ = true;
    editingFrequency_ = false;
    ++revision_;
}

void Generator::openTools() {
    if (!onFace()) return;
    editingFrequency_ = false;
    if (arbitrary()) {
        arbitraryDigit_ = 0;
        awgPage_ = awgCount_ = awgSelection_ = 0;
        awgMore_ = false;
        awgBrowser_ = true;
        awgFile_ = AwgFile::Requested;
    } else return openSetup();
    ++revision_;
}

void Generator::key(Key key) {
    if (!available()) return;
    if (!active_ || sweepTone_) return;
    if (wavePicker()) {
        constexpr int count = int(GeneratorWave::Count);
        switch (key) {
        case Key::Up: waveChoice_ = GeneratorWave((int(waveChoice_) + count - 1) % count); break;
        case Key::Down: waveChoice_ = GeneratorWave((int(waveChoice_) + 1) % count); break;
        case Key::Menu:
        case Key::F1:
            selectPanelWave(waveChoice_);
            [[fallthrough]];
        case Key::F4: waveChoice_ = GeneratorWave::Count; break;
        default: return;
        }
        ++revision_;
        return;
    }
    if (levelsMenu_ && key != Key::Hold) {
        if (key == Key::F4 || key == Key::Power) levelsMenu_ = false;
        else if (key == Key::Up || key == Key::Down) {
            const unsigned count = levelsCount();
            levelsRow_ = uint8_t((levelsRow_ + (key == Key::Up ? count - 1 : 1)) % count);
        } else if (key == Key::Left || key == Key::Right) {
            const int step = key == Key::Right ? 1 : -1;
            if (pwm() || levelsRow_ == 2)
                configureDuty(unsigned(std::clamp(int(duty_) + step * 10, 0, 1000)));
            else if (levelsRow_ == 0)
                configureCodes(unsigned(std::clamp(int(codes_.low) + step * 16, 0, int(codes_.high))), codes_.high);
            else
                configureCodes(codes_.low, unsigned(std::clamp(int(codes_.high) + step * 16, int(codes_.low), 4095)));
            return;
        } else return;
        ++revision_;
        return;
    }
    if (setupMenu_ && key != Key::Hold) {
        if (key == Key::F4 || key == Key::Power) setupMenu_ = false;
        else if (key == Key::Up || key == Key::Down)
            setupRow_ = uint8_t((setupRow_ + (key == Key::Up ? 2 : 1)) % 3);
        else if (key == Key::Menu || key == Key::Right || key == Key::Left) {
            if (setupRow_ == 2) {
                const bool usePwm = key == Key::Menu ? drive_ != GeneratorSquareDrive::Pwm : key == Key::Right;
                const auto drive = usePwm ? GeneratorSquareDrive::Pwm : GeneratorSquareDrive::Dac;
                const auto level = usePwm && wave_ == GeneratorWave::Square ? GeneratorLevel::Dedicated : level_;
                if (!arbitrary()) {
                    milliHz_ = std::clamp(milliHz_, minimumMilliHz(level, drive), maximumBuiltinMilliHz(level, drive));
                }
                configureLevels(level, drive, custom_);
                return;
            }
            if (setupLayoutSelected()) {
                if (key != Key::Menu) return;
                setupMenu_ = false;
                layoutEditor_ = true;
                layoutRow_ = 0;
            } else scopeReference_ = key == Key::Menu ? !scopeReference_ : key == Key::Right;
        } else return;
        ++revision_;
        return;
    }
    if (awgBrowser_ && key != Key::Hold) {
        awgKey(key);
        return;
    }
    if (layoutEditor_ && key != Key::Hold) { layoutKey(key); return; }
    if (key == Key::Power && !awgBrowser_) {
        layoutEditor_ = true;
        layoutRow_ = 0;
        editingFrequency_ = false;
        ++revision_;
        return;
    }
    if (arbitrary() && (key == Key::F2 || key == Key::F3 || key == Key::Left || key == Key::Right ||
                        key == Key::Up || key == Key::Down)) {
        arbitraryKey(key);
        return;
    }
    const auto oldWave = wave_;
    const auto oldFreq = milliHz_;
    const auto oldDuty = duty_;
    const auto oldCodes = codes_;
    const bool oldPwm = pwm(), oldEnabled = enabled_;
    switch (key) {
    case Key::F1:
        selectPanelWave(GeneratorWave((unsigned(wave_) + 1) % unsigned(GeneratorWave::Count)));
        return;
    case Key::F2: editingFrequency_ = !editingFrequency_; break;
    case Key::Range:
        awgFile_ = AwgFile::Idle;
        selectWave(GeneratorWave::Square);
        level_ = GeneratorLevel::Dedicated;
        drive_ = GeneratorSquareDrive::Pwm;
        milliHz_ = OneKilohertz;
        duty_ = ReferenceDuty;
        parameter_ = Parameter::QuickHigh;
        editingFrequency_ = false;
        break;
    case Key::F3:
        if (pwm()) { openLevels(); return; }
        parameter_ = parameter_ == Parameter::QuickHigh ? Parameter::LowCode : Parameter::QuickHigh;
        editingFrequency_ = false;
        break;
    case Key::Hold:
        // HOLD may stop a live output, but only the labeled F4 key may start it.
        if (!enabled_) return;
        [[fallthrough]];
    case Key::F4:
        if (!enabled_ && arbitrary() && !arbitraryPoints_) return;
        enabled_ = !enabled_;
        failed_ = false;
        break;
    case Key::Left:
    case Key::Right:
        if (editingFrequency_)
            digit_ = unsigned(std::clamp(int(digit_) + (key == Key::Left ? 1 : -1), 0, 9));
        else
            milliHz_ = gridStep(milliHz_, key == Key::Right);
        break;
    case Key::Up:
    case Key::Down: {
        const int direction = key == Key::Up ? 1 : -1;
        if (editingFrequency_)
            milliHz_ = uint32_t(std::clamp<int64_t>(int64_t(milliHz_) + direction * int(DigitSteps[digit_]),
                                                   minimumMilliHz(), std::max(minimumMilliHz(), maximumBuiltinMilliHz(level_, drive_))));
        else if (oldPwm) {
            duty_ = unsigned(std::clamp(int(duty_) + direction * 50, 0, 1000));
        } else {
            // Move the selected DAC endpoint to the next 5% mark.
            const bool low = parameter_ == Parameter::LowCode;
            const auto code = [](int step) { return (step * 4095 + 10) / 20; };
            const int endpoint = int(low ? codes_.low : codes_.high);
            int step = (endpoint * 20 + 2047) / 4095;
            if ((code(step) - endpoint) * direction <= 0) step += direction;
            const unsigned next = unsigned(code(std::clamp(step, 0, 20)));
            custom_ = low ? Codes{std::min(next, codes_.high), codes_.high}
                          : Codes{codes_.low, std::max(next, codes_.low)};
            level_ = GeneratorLevel::Custom;
        }
        break;
    }
    default: return;
    }
    if (arbitrary()) arbitraryRate_ = std::clamp<uint32_t>(arbitraryRate_, 1, std::max<uint32_t>(1, maximumSampleRate()));
    else {
        const auto minimum = minimumMilliHz();
        milliHz_ = std::clamp(milliHz_, minimum, std::max(minimum, maximumBuiltinMilliHz(level_, drive_)));
    }
    // A front-panel frequency edit must not switch the factory sine amplitude at 1 kHz.
    // Pin the displayed endpoints as custom so a saved session restores the same output.
    if (wave_ == GeneratorWave::Sine && level_ == GeneratorLevel::Dedicated &&
        (oldFreq < OneKilohertz) != (milliHz_ < OneKilohertz)) {
        custom_ = oldCodes;
        level_ = GeneratorLevel::Custom;
    }
    codes_ = levelCodes();
    const bool newPwm = pwm();
    if (oldEnabled != enabled_ || oldWave != wave_ || oldFreq != milliHz_ || oldPwm != newPwm ||
        (wave_ == GeneratorWave::Square && oldDuty != duty_) ||
        (!newPwm && (oldCodes.low != codes_.low || oldCodes.high != codes_.high))) ++outputRevision_;
    ++revision_;
}
}
