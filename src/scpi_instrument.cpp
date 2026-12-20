// SPDX-License-Identifier: MPL-2.0
#include "scpi_instrument.hpp"
#include "version.hpp"
#include "awg_storage.hpp"
#include "calibration.hpp"
#include "preferences.hpp"
#include "screen.hpp"
#include "scope_disk_export.hpp"
#include "instrument_navigation.hpp"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <iterator>

namespace carl {
namespace {
bool whitespace(uint8_t c) { return c == ' ' || c == '\t'; }
char upper(char c) { return c >= 'a' && c <= 'z' ? char(c - 'a' + 'A') : c; }

// Uppercase letters are the minimum abbreviation for each SCPI keyword.
bool matches(const char *input, const char *pattern) {
    while (*pattern) {
        while (*input && *input != ':' && *pattern && *pattern != ':' && upper(*input) == upper(*pattern)) {
            ++input;
            ++pattern;
        }
        while (*pattern >= 'a' && *pattern <= 'z') ++pattern;
        if (*input != *pattern) return false;
        if (!*pattern) return true;
        if (*pattern != ':') return false;
        ++input;
        ++pattern;
    }
    return !*input;
}

template<std::size_t Capacity>
bool argument(const uint8_t *bytes, unsigned size, char (&out)[Capacity]) {
    while (size && (whitespace(bytes[size - 1]) || bytes[size - 1] == '\n' || bytes[size - 1] == '\r')) --size;
    if (!size || size >= sizeof out) return false;
    for (unsigned i = 0; i < size; ++i) {
        if (bytes[i] < 32 || bytes[i] > 126) return false;
        out[i] = char(bytes[i]);
    }
    out[size] = 0;
    return true;
}

bool digit(char c) { return c >= '0' && c <= '9'; }

struct Decimal {
    uint64_t value = 0;
    int power = 0;
    bool negative = false;
};

enum class NumberUnit { None, Frequency, Time, Voltage, Percent };

bool numeric(const char *text, Decimal &out, NumberUnit unit) {
    if (*text == '-' || *text == '+') out.negative = *text++ == '-';
    bool any = false, fraction = false;
    while (digit(*text) || (*text == '.' && !fraction)) {
        if (*text == '.') {
            fraction = true;
            ++text;
            continue;
        }
        if (out.value >= 1000000000000000000ull) return false;
        out.value = out.value * 10 + unsigned(*text++ - '0');
        out.power -= fraction;
        any = true;
    }
    if (!any) return false;
    if (upper(*text) == 'E') {
        ++text;
        bool negative = false;
        if (*text == '-' || *text == '+') negative = *text++ == '-';
        if (!digit(*text)) return false;
        int exponent = 0;
        do { exponent = std::min(100, exponent * 10 + (*text++ - '0')); } while (digit(*text));
        out.power += negative ? -exponent : exponent;
    }
    while (*text == ' ') ++text;
    if (!*text) return true;
    if (unit == NumberUnit::Frequency) {
        if (matches(text, "HZ")) return true;
        if (matches(text, "KHZ")) out.power += 3;
        else if (matches(text, "MHZ")) out.power += 6;
        else return false;
    } else if (unit == NumberUnit::Time) {
        if (matches(text, "S") || matches(text, "SEC")) return true;
        if (matches(text, "MS")) out.power -= 3;
        else if (matches(text, "US")) out.power -= 6;
        else if (matches(text, "NS")) out.power -= 9;
        else return false;
    } else if (unit == NumberUnit::Voltage) {
        if (matches(text, "V")) return true;
        if (matches(text, "MV")) out.power -= 3;
        else if (matches(text, "UV")) out.power -= 6;
        else return false;
    } else if (unit == NumberUnit::Percent) {
        return matches(text, "%");
    } else return false;
    return true;
}

bool scaled(Decimal number, unsigned factor, int power, bool exact, uint64_t &result) {
    if ((number.negative && number.value) || number.value > UINT64_MAX / factor) return false;
    uint64_t value = number.value * factor;
    power += number.power;
    if (!value || power < -19) {
        result = 0;
        return !exact || !value;
    }
    while (power > 0) {
        if (value > UINT64_MAX / 10) return false;
        value *= 10;
        --power;
    }
    uint64_t divisor = 1;
    while (power++ < 0) divisor *= 10;
    const uint64_t remainder = value % divisor;
    result = value / divisor + (remainder && remainder >= divisor / 2);
    return !exact || !remainder;
}

char *writeNumber(char *out, uint64_t value, unsigned digits = 1) {
    char reversed[20];
    unsigned count = 0;
    do {
        reversed[count++] = char('0' + value % 10);
        value /= 10;
    } while (value || count < digits);
    while (count) *out++ = reversed[--count];
    return out;
}

char *writeFingerprint(char *out, uint32_t value) {
    *out++ = '0';
    *out++ = 'x';
    constexpr char Hex[] = "0123456789ABCDEF";
    for (unsigned shift = 32; shift; shift -= 4) *out++ = Hex[(value >> (shift - 4)) & 15];
    return out;
}

char *writeRatio(char *out, uint64_t value, uint64_t divisor, bool negative = false) {
    if (negative && value) *out++ = '-';
    out = writeNumber(out, value / divisor);
    uint64_t remainder = value % divisor;
    if (!remainder) return out;
    *out++ = '.';
    for (unsigned digit = 0; digit < 15 && remainder; ++digit) {
        remainder *= 10;
        *out++ = char('0' + remainder / divisor);
        remainder %= divisor;
    }
    return out;
}

int channelArgument(char *value) {
    const auto length = std::strlen(value);
    if (!length || (value[length - 1] != '1' && value[length - 1] != '2')) return -1;
    const int index = value[length - 1] - '1';
    value[length - 1] = 0;
    return matches(value, "CHANnel") ? index : -1;
}

struct MeterFunctionName { const char *command, *reply; };
constexpr MeterFunctionName MeterFunctions[] = {
    {"CONFigure:VOLTage:DC", "\"VOLT\"\n"}, {"CONFigure:VOLTage:AC", "\"VOLT AC\"\n"},
    {"CONFigure:RESistance", "\"RES\"\n"}, {"CONFigure:CONTinuity", "\"CONT\"\n"},
    {"CONFigure:DIODe", "\"DIOD\"\n"}, {"CONFigure:CAPacitance", "\"CAP\"\n"},
    {"CONFigure:MVOLtage:DC", "\"VOLT\"\n"}, {"CONFigure:MVOLtage:AC", "\"VOLT AC\"\n"},
    {"CONFigure:CURRent:DC", "\"CURR\"\n"}, {"CONFigure:CURRent:AC", "\"CURR AC\"\n"},
    {"CONFigure:MCURrent:DC", "\"CURR\"\n"}, {"CONFigure:MCURrent:AC", "\"CURR AC\"\n"},
    {"CONFigure:TEMPerature", "\"TEMP\"\n"}
};
static_assert(sizeof MeterFunctions / sizeof *MeterFunctions == unsigned(Function::Other));

constexpr const char *WaveNames[] = {"SINusoid", "SQUare", "TRIangle", "HALF", "POSitive", "RAMP", "ARBitrary"};
static_assert(sizeof WaveNames / sizeof *WaveNames == unsigned(GeneratorWave::Count));
constexpr unsigned MaximumKeyMs = 10000;
constexpr unsigned CatalogPrefixBytes = 22; // Two uint32_t fields and their commas.

bool dataFolder(const char *name, AwgStorage::DataFolder &folder) {
    using Folder = AwgStorage::DataFolder;
    for (unsigned i = 0; i <= unsigned(Folder::Sweep); ++i) {
        if (matches(name, AwgStorage::dataFolderName(Folder(i)))) {
            folder = Folder(i);
            return true;
        }
    }
    return false;
}
}

void ScpiInstrument::discardOutput() {
    if (waiting_ == Waiting::Catalog || fileBytes_) storage_->closeRemoteRead();
    if (preparingPreview()) refreshWave();
    if (screenBytes_ > 1) screen_->discard();
    fileBytes_ = 0;
    replyBytes_ = replyOffset_ = waveBytes_ = screenBytes_ = decodeBytes_ = 0;
    decodeSize_ = decodeAt_ = decodeEnd_ = 0;
    decodePending_ = decodeStageAt_ = decodeStageEnd_ = 0;
    decodeFailed_ = false;
    peakAt_ = peakEnd_ = 0;
    peakOutput_ = peakDone_ = previewOutput_ = false;
    if (!blocksCommands()) waiting_ = Waiting::None;
    ++outputGeneration_;
}

void ScpiInstrument::reset() {
    discardOutput();
    waiting_ = Waiting::None;
    errorCount_ = errorHead_ = 0;
    eventStatus_ = eventEnable_ = requestEnable_ = 0;
    eventOperationPending_ = false;
    observedGeneratorFault_ = generator_.outputFaultCount();
    meterConfigPending_ = rangeConfigPending_ = secondary_ = singleOperation_ = autoOperation_ = false;
    keyState_ = KeyState::Idle;
    recoveryRequested_ = false;
    waveChannel_ = waveStop_ = wavePoints_ = 0;
    gainGround_ = {};
    gainCandidatePpm_ = 0;
    zeroCandidateValid_ = false;
    waveStart_ = 1;
    peakMode_ = false;
    releaseWave();
}

void ScpiInstrument::error(int16_t code) {
    constexpr unsigned Capacity = sizeof errors_ / sizeof *errors_;
    eventStatus_ |= code > -200 ? 0x20 : code > -300 ? 0x10 : code > -400 ? 0x08 : 0x04;
    if (errorCount_ == Capacity) {
        errors_[(errorHead_ + Capacity - 1) % Capacity] = -350;
        eventStatus_ |= 0x08;
    } else errors_[(errorHead_ + errorCount_++) % Capacity] = code;
}

bool ScpiInstrument::operationPending() const {
    return meterConfigPending_ || rangeConfigPending_ || singleOperation_ || autoOperation_ || remoteDeletePending_ || remoteCalibrationSavePending_ ||
           generator_.outputApplying() || keyState_ != KeyState::Idle || (scope_ && scope_->forcePending());
}

uint32_t ScpiInstrument::captureDurationMs() const {
    const auto period = scope_->acquisitionPeriod();
    const uint64_t duration = period.hz && period.ticks ?
        (1000ULL * period.ticks * scope_->recordDepth() + period.hz - 1) / period.hz :
        scope_->acquisitionTimebaseNs() / 100000;
    return uint32_t(std::min<uint64_t>(duration, 200000));
}

uint32_t ScpiInstrument::scopeOperationTimeoutMs() const {
    if (!scope_ || (!singleOperation_ && !scope_->forcePending())) return 0;
    return std::max<uint32_t>(10000, captureDurationMs() + 2000);
}

bool ScpiInstrument::operationExpired(uint32_t start, uint32_t &timeout) const {
    const auto elapsed = now_ - start;
    if (elapsed < timeout) return false;
    // Single may have cleared the previous timing plan before the host sent the wait command.
    timeout = std::max(timeout, scopeOperationTimeoutMs());
    return elapsed >= timeout;
}

bool ScpiInstrument::statusCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    if (*header != '*') {
        const bool errors = matches(header, "SYSTem:ERRor") || matches(header, "SYSTem:ERRor:NEXT");
        if (!errors && !matches(header, "SYSTem:VERSion")) return false;
        if (size) {
            if (query) queryError(-108);
            else error(-108);
        } else if (!query) error(-109);
        else if (errors) systemError();
        else reply("1999.0\n");
        return true;
    }
    const bool complete = matches(header, "*OPC"), clear = matches(header, "*CLS");
    const bool barrier = matches(header, "*WAI");
    const bool event = matches(header, "*ESR"), status = matches(header, "*STB");
    const bool eventEnable = matches(header, "*ESE"), requestEnable = matches(header, "*SRE");
    if (!(complete || barrier || clear || event || status || eventEnable || requestEnable)) return false;
    if ((query && (clear || barrier)) || ((query || (!eventEnable && !requestEnable)) && size)) {
        if (query) queryError(-108);
        else error(-108);
    } else if (clear) {
        errorCount_ = errorHead_ = 0;
        eventStatus_ = 0;
    } else if (complete || barrier) {
        uint32_t timeout = std::max<uint32_t>(keyState_ != KeyState::Idle ? MaximumKeyMs + 1000 : 8000, scopeOperationTimeoutMs());
        if (barrier) {
            const auto sweepMs = scope_ && scope_->active() ? uint32_t(scope_->nanosecondsPerDiv() / 100000) : 0;
            timeout = std::max<uint32_t>({timeout, 10000u, sweepMs + 2000});
        }
        if (!operationPending()) {
            if (query) reply("1\n");
            else if (complete) eventStatus_ |= 1;
        } else if (query || barrier) {
            waiting_ = query ? Waiting::Operation : Waiting::Barrier;
            requestedAt_ = now_;
            operationTimeout_ = timeout;
        } else {
            eventOperationPending_ = true;
            eventOperationAt_ = now_;
            eventOperationTimeout_ = timeout;
        }
    } else if (eventEnable || requestEnable) {
        auto &mask = eventEnable ? eventEnable_ : requestEnable_;
        if (query) number(mask);
        else {
            char text[48];
            Decimal decimal;
            uint64_t value;
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else if (!numeric(text, decimal, NumberUnit::None)) error(-104);
            else if (!scaled(decimal, 1, 0, true, value) || value > UINT8_MAX) error(-222);
            else mask = uint8_t(value);
        }
    } else if (!query) error(-109);
    else if (event) {
        number(eventStatus_);
        eventStatus_ = 0;
    } else if (status) {
        const unsigned summary = (errorCount_ ? 4u : 0u) | (available() ? 16u : 0u) |
                                 ((eventStatus_ & eventEnable_) ? 32u : 0u);
        number(summary | ((summary & requestEnable_) ? 64u : 0u));
    }
    return true;
}

void ScpiInstrument::systemError() {
    const auto code = errorCount_ ? errors_[errorHead_] : 0;
    if (errorCount_) {
        --errorCount_;
        errorHead_ = (errorHead_ + 1) % (sizeof errors_ / sizeof *errors_);
    }
    const char *reason = "Execution error";
    switch (code) {
    case 0: reason = "No error"; break;
    case -102: reason = "Syntax error"; break;
    case -104: reason = "Data type error"; break;
    case -108: reason = "Parameter not allowed"; break;
    case -109: reason = "Missing parameter"; break;
    case -113: reason = "Undefined header"; break;
    case -114: reason = "Header suffix out of range"; break;
    case -161: reason = "Invalid block data"; break;
    case -221: reason = "Settings conflict"; break;
    case -222: reason = "Data out of range"; break;
    case -223: reason = "Too much data"; break;
    case -224: reason = "Illegal parameter value"; break;
    case -230: reason = "Data corrupt or stale"; break;
    case -240: reason = "Hardware error"; break;
    case -241: reason = "Hardware missing"; break;
    case -250: reason = "Mass storage error"; break;
    case -256: reason = "File name not found"; break;
    case -257: reason = "File name error"; break;
    case -350: reason = "Queue overflow"; break;
    case -410: reason = "Query INTERRUPTED"; break;
    }
    char message[64];
    char *at = message;
    if (code < 0) *at++ = '-';
    at = writeNumber(at, unsigned(code < 0 ? -code : code));
    *at++ = ',';
    *at++ = '"';
    const auto length = std::strlen(reason);
    std::memcpy(at, reason, length);
    at += length;
    *at++ = '"';
    *at++ = '\n';
    *at = 0;
    reply(message);
}

void ScpiInstrument::reply(const char *text) {
    discardOutput();
    replyBytes_ = unsigned(std::strlen(text));
    std::memcpy(reply_, text, replyBytes_);
}

void ScpiInstrument::number(uint64_t value) {
    char text[32];
    auto *end = writeNumber(text, value);
    *end++ = '\n';
    *end = 0;
    reply(text);
}

void ScpiInstrument::numbers(std::initializer_list<uint64_t> values) {
    discardOutput();
    auto *start = reinterpret_cast<char *>(reply_);
    auto *at = start;
    for (const auto value : values) {
        if (at != start) *at++ = ',';
        at = writeNumber(at, value);
    }
    *at++ = '\n';
    replyBytes_ = unsigned(at - start);
}

void ScpiInstrument::stallReply() {
    if (!stalls_) return queryError(-230);
    // count,longest_ms[,at_ms:duration_ms:cause ...], with the newest entry last.
    discardOutput();
    static_assert(MaximumMessage >= 20 + 1 + 10 + 24 * StallHistory::Capacity + 1);
    auto *const start = reinterpret_cast<char *>(reply_);
    auto *at = writeNumber(start, stalls_->count());
    *at++ = ',';
    at = writeNumber(at, stalls_->longest());
    for (unsigned i = 0; i < stalls_->kept(); ++i) {
        const auto &entry = stalls_->entry(i);
        *at++ = ',';
        at = writeNumber(at, entry.at);
        *at++ = ':';
        at = writeNumber(at, entry.ms);
        *at++ = ':';
        if (entry.frame) *at++ = 'F';
    }
    *at++ = '\n';
    replyBytes_ = unsigned(at - start);
}

bool ScpiInstrument::timingCommand(const char *header, bool query, bool boot) {
    if (boot) {
        const bool bootIo = matches(header, "SYSTem:BOOT:IO");
        if (!bootIo && !matches(header, "SYSTem:BOOT")) return false;
        if (!query) error(-108);
        else if (!bootTiming_) queryError(-230);
        else {
            const unsigned first = bootIo ? BootTiming::CommonFields : 0;
            const unsigned end = bootIo ? unsigned(BootTiming::Count) : BootTiming::CommonFields;
            char text[BootTiming::CommonFields * 11 + 2];
            auto *at = text;
            for (unsigned stage = first; stage < end; ++stage) {
                if (stage != first) *at++ = ',';
                if (bootTiming_->has(stage)) at = writeNumber(at, bootTiming_->at[stage]);
            }
            *at++ = '\n';
            *at = 0;
            reply(text);
        }
        return true;
    }
    if (matches(header, "SYSTem:PERFormance")) {
        if (!query) error(-108);
        else if (!timing_ || !uptime_) queryError(-230);
        else {
            const auto &t = *timing_;
            numbers({*uptime_, t.coreHz, t.scopeRecords, t.scopeProjections, t.latchedFrames,
                     t.elapsedCycles, t.drawCycles});
        }
        return true;
    }
    const bool latency = matches(header, "SYSTem:PERFormance:LATency");
    const bool adc = matches(header, "SYSTem:PERFormance:ADC");
    const bool adcYields = matches(header, "SYSTem:PERFormance:ADC:YIELds");
    const bool burst = matches(header, "SYSTem:PERFormance:BURSt");
    const bool burstOverlap = matches(header, "SYSTem:PERFormance:BURSt:OVERlap");
    const bool burstRepair = matches(header, "SYSTem:PERFormance:BURSt:REPair");
    const bool generator = matches(header, "SYSTem:PERFormance:GENerator");
    const bool generatorFault = matches(header, "SYSTem:PERFormance:GENerator:FAULT");
    const bool meter = matches(header, "SYSTem:PERFormance:DMM");
    const bool meterLate = matches(header, "SYSTem:PERFormance:DMM:PACKet:LATE");
    const bool meterStages = matches(header, "SYSTem:PERFormance:DMM:PACKet");
    const bool scopeStages = matches(header, "SYSTem:PERFormance:SCOPe");
    const bool scopeFrame = matches(header, "SYSTem:PERFormance:SCOPe:FRAMe");
    const bool scopeHistory = matches(header, "SYSTem:PERFormance:SCOPe:HISTory");
    const bool meterHistory = matches(header, "SYSTem:PERFormance:DMM:PACKet:HISTory");
    const bool keyStages = matches(header, "SYSTem:PERFormance:KEY");
    const bool keyHistory = matches(header, "SYSTem:PERFormance:KEY:HISTory");
    if (!(latency || adc || adcYields || burst || burstOverlap || burstRepair || generator || generatorFault ||
          meter || meterLate || meterStages || scopeStages ||
          scopeFrame || scopeHistory || meterHistory || keyStages || keyHistory)) return false;
    if (!query) error(-108);
    else if (!timing_ || !uptime_) queryError(-230);
    else {
        const auto &t = *timing_;
        if (generator) numbers({t.dacStarts, t.dacLiveRetunes});
        else if (generatorFault) number(generator_.outputFaultCount());
        else if (latency) {
            const auto &key = t.keyToLatch, &scope = t.scopeToLatch, &packet = t.meterToLatch;
            const auto &function = t.meterFunctionToLatch, &estimate = t.meterRangeEstimateToLatch;
            const auto &refined = t.meterRangeRefinedToLatch;
            numbers({key.count, key.lastMs, key.maxMs, scope.count, scope.lastMs, scope.maxMs,
                     packet.count, packet.lastMs, packet.maxMs, function.count, function.lastMs, function.maxMs,
                     estimate.count, estimate.lastMs, estimate.maxMs, refined.count, refined.lastMs, refined.maxMs,
                     t.coalescedKeys});
        } else if (adc) numbers({t.adcTimerHz, t.adcTimerTicks, t.adcDecimation, t.adcBlockSamples, t.adcRecordDepth,
                                 t.dmaBlocks, t.dmaDroppedBlocks, t.dmaFaults, t.dmaPeakQueuedBlocks});
        else if (adcYields) numbers({t.dmaDrainYields, t.dmaDisplayYields});
        else if (burst) numbers({t.scopeBursts, t.scopeBurstSamples, t.lastBurstProcessingCycles,
                                 t.maxBurstProcessingCycles, t.burstProcessingYields, t.burstImmediateRearms});
        else if (burstOverlap) number(t.burstOverlappedFills);
        else if (burstRepair) {
            if (!scope_ || !scope_->fastAdcRepairAvailable()) queryError(-241);
            else numbers({t.adcBusGlitchesRepaired, t.lastAdcBusRepairCycles, t.maxAdcBusRepairCycles});
        }
        else if (meterLate) number(t.meterLatePackets);
        else if (scopeHistory) historyReply(t.scopeLatencyUs.count, t.scopeFrames);
        else if (meterHistory) historyReply(t.meterLatencyUs.count, t.meterFrames);
        else if (keyHistory) historyReply(t.keyLatencyUs.count, keyFrames_);
        else if (scopeFrame) {
            const uint32_t count = t.scopeLatencyUs.count;
            const auto &frame = t.scopeFrames[count % CarlOscTiming::FrameHistory];
            numbers({count, frame.sequence, frame.sourceUs, frame.submitUs, frame.latchUs});
        } else if (scopeStages || meterStages || keyStages) {
            const auto &stages = scopeStages ? t.scopeLatencyUs : meterStages ? t.meterLatencyUs : t.keyLatencyUs;
            numbers({stages.count, stages.lastCaptureToSubmitUs, stages.maxCaptureToSubmitUs,
                     stages.lastSubmitToLatchUs, stages.maxSubmitToLatchUs,
                     stages.lastCaptureToLatchUs, stages.maxCaptureToLatchUs});
        } else numbers({t.meterPackets, t.meterAutoRangeChanges});
    }
    return true;
}

void ScpiInstrument::historyReply(uint32_t count, const volatile PresentationFrameTiming *frames) {
    // Copy the chronological ring into one reply while the foreground owns it.
    constexpr unsigned Capacity = CarlOscTiming::FrameHistory, EntryBytes = 16;
    static_assert(sizeof reply_ >= 12 + 4 + Capacity * EntryBytes);
    const unsigned kept = std::min<uint32_t>(count, Capacity);
    discardOutput();
    auto *const length = reinterpret_cast<char *>(reply_ + 2);
    const unsigned digits = unsigned(writeNumber(length, 4 + kept * EntryBytes) - length);
    reply_[0] = '#';
    reply_[1] = uint8_t('0' + digits);
    replyBytes_ = 2 + digits;
    const auto append = [&](uint32_t value) {
        for (unsigned shift = 0; shift < 32; shift += 8) reply_[replyBytes_++] = uint8_t(value >> shift);
    };
    append(count);
    for (unsigned i = 0; i < kept; ++i) {
        const auto &frame = frames[(count - kept + 1 + i) % Capacity];
        append(frame.sequence);
        append(frame.sourceUs);
        append(frame.submitUs);
        append(frame.latchUs);
    }
    reply_[replyBytes_++] = '\n';
}

bool ScpiInstrument::powerCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    const bool power = matches(header, "SYSTem:POWer:TIMeout");
    const bool hold = matches(header, "SYSTem:POWer:HOLD");
    const bool timeout = matches(header, "SYSTem:DISPlay:TIMeout");
    if (!power && !hold && !timeout && !matches(header, "SYSTem:DISPlay:DIM")) return false;
    if (!meter_) {
        if (query) queryError(-241);
        else error(-241);
    } else if (query) {
        const auto &settings = meter_->powerSettings();
        number(hold ? settings.powerHoldMs() : power ? PowerSettings::OffMinutes[settings.offDelay] :
               timeout ? PowerSettings::DimSeconds[settings.dimDelay] : settings.idleDim);
    } else {
        using Field = Meter::IdlePowerField;
        const auto field = power ? Field::OffMinutes : timeout ? Field::DimSeconds : Field::DimPercent;
        char text[48];
        Decimal decimal;
        uint64_t value;
        if (!argument(arg, size, text)) error(size ? -104 : -109);
        else if (!numeric(text, decimal, NumberUnit::None)) error(-104);
        else if (!scaled(decimal, 1, 0, true, value) || value > UINT32_MAX ||
                 !(hold ? meter_->configurePowerHold(unsigned(value)) :
                          meter_->configureIdlePower(field, unsigned(value)))) error(-222);
    }
    return true;
}

bool ScpiInstrument::calibrationCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    const bool summary = matches(header, "SYSTem:CALibration:FACTory");
    const bool format = matches(header, "SYSTem:CALibration:FACTory:FORMat");
    const bool policy = matches(header, "SYSTem:CALibration:FACTory:POLicy");
    const bool scale = matches(header, "SYSTem:CALibration:SCOPe");
    const bool gain = matches(header, "SYSTem:CALibration:GAIN");
    const bool pwm = matches(header, "SYSTem:CALibration:PWM");
    const bool zero = matches(header, "SYSTem:CALibration:ZERO");
    const bool ground = matches(header, "SYSTem:CALibration:GAIN:GROund");
    const bool reference = matches(header, "SYSTem:CALibration:GAIN:REFerence");
    const bool zeroMeasure = matches(header, "SYSTem:CALibration:ZERO:MEASure");
    const bool zeroApply = matches(header, "SYSTem:CALibration:ZERO:APPLy");
    const bool apply = matches(header, "SYSTem:CALibration:GAIN:APPLy") || zeroApply;
    if (zeroMeasure) {
        if (!query) error(-109);
        else if (size) queryError(-108);
        else if (!scope_ || !wave_ || !calibration_) queryError(-241);
        else {
            zeroCandidateValid_ = false;
            gainCandidatePpm_ = 0;
            calibrationSeries_ = {};
            waveform(WaveQuery::ZeroMeasure);
        }
        return true;
    }
    const bool zeroProfile = matches(header, "SYSTem:CALibration:ZERO:PROFile");
    const bool zeroSave = matches(header, "SYSTem:CALibration:ZERO:SAVE");
    const bool profile = zeroProfile || matches(header, "SYSTem:CALibration:GAIN:PROFile");
    const bool save = zeroSave || matches(header, "SYSTem:CALibration:GAIN:SAVE");
    if (profile || save) {
        if (save && query) queryError(-108);
        else if (profile && !query) error(-109);
        else if (!scope_ || !calibration_ || (!calibration_->hasScale(0) && !calibration_->hasScale(1))) {
            if (query) queryError(-241);
            else error(-241);
        } else if (profile) {
            discardOutput();
            auto *const start = reinterpret_cast<char *>(reply_);
            replyBytes_ = unsigned(formatCalibrationProfile(start, zeroProfile) - start);
        } else if (size) error(-108);
        else if (!storage_ || !recoveryWriter_) error(-241);
        else if (!recoveryFilesAllowed_ || remoteCalibrationSavePending_ ||
                 (zeroSave ? !scope_->zeroProfileActive() || (pwmProfile_ && pwmProfile_->enabled()) :
                             !scope_->gainProfileActive())) error(-221);
        else {
            discardOutput();
            auto *const text = reinterpret_cast<char *>(reply_);
            const auto length = unsigned(formatCalibrationProfile(text, zeroSave) - text);
            using File = AwgStorage::CalibrationFile;
            const auto result = storage_->beginCalibrationSave(*recoveryWriter_, *calibration_,
                                                                zeroSave ? File::Zero : File::Gain, text, length);
            if (result) error(result);
            else remoteCalibrationSavePending_ = true;
        }
        return true;
    }
    if (apply) {
        char text[48];
        Decimal input;
        uint64_t sequence;
        if (query) queryError(-108);
        else if (!scope_ || !wave_ || !calibration_) error(-241);
        else if (!argument(arg, size, text) || !numeric(text, input, NumberUnit::None)) error(size ? -104 : -109);
        else if (!scaled(input, 1, 0, true, sequence) || sequence > UINT32_MAX) error(-222);
        else {
            const auto &setup = zeroApply ? calibrationSeries_.setup : gainGround_.setup;
            const bool candidate = zeroApply ? zeroCandidateValid_ : gainCandidatePpm_ != 0;
            if (!candidate || sequence != calibrationSequence_ || calibrationRevision_ != scope_->triggerRevision() ||
                calibration_->identity() != setup.factory) { error(-221); return true; }
            const auto ch = setup.channel;
            const auto settings = scope_->channelSettings(ch);
            if (!settings.enabled || settings.ac || settings.probe != setup.probe ||
                scope_->analogPosition(ch) != setup.position) { error(-221); return true; }
            const bool accepted = zeroApply ?
                scope_->configureZeroCorrection(ch, setup.range, setup.position, zeroCandidateQ8_) :
                scope_->configureGainCorrection(ch, setup.range, gainCandidatePpm_);
            if (!accepted) error(-221);
            else {
                gainCandidatePpm_ = 0;
                zeroCandidateValid_ = false;
                gainGround_ = {};
                refreshAfterAcquisitionChange();
            }
        }
        return true;
    }
    if (ground || reference) {
        if (!query) error(-109);
        else if (!scope_ || !wave_ || !calibration_) queryError(-241);
        else if (ground && size) queryError(-108);
        else if (ground) {
            gainGround_ = {};
            gainCandidatePpm_ = 0;
            zeroCandidateValid_ = false;
            calibrationSeries_ = {};
            waveform(WaveQuery::GainGround);
        } else {
            char text[48];
            Decimal voltage;
            uint64_t magnitude;
            if (!argument(arg, size, text) || !numeric(text, voltage, NumberUnit::Voltage)) queryError(size ? -104 : -109);
            else {
                const bool negative = voltage.negative;
                voltage.negative = false;
                if (!scaled(voltage, 1, 6, false, magnitude) || !magnitude || magnitude > 1000000000000ull) queryError(-222);
                else if (!gainGround_.valid) queryError(-221);
                else {
                    gainCandidatePpm_ = 0;
                    zeroCandidateValid_ = false;
                    calibrationSeries_ = {};
                    gainReferenceUv_ = negative ? -int64_t(magnitude) : int64_t(magnitude);
                    waveform(WaveQuery::GainReference);
                }
            }
        }
        return true;
    }
    if (!(summary || format || policy || scale || gain || pwm || zero)) return false;
    constexpr const char *Policies[] = {"AUTO", "LONG", "COMPACT", "MKR"};
    if (policy) {
        if (!scope_) {
            if (query) queryError(-241);
            else error(-241);
        } else if (query) {
            char text[12];
            std::strcpy(text, Policies[unsigned(scope_->factoryPolicy())]);
            std::strcat(text, "\n");
            reply(text);
        } else {
            char text[48];
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else {
                unsigned index = 0;
                while (index < std::size(Policies) && !matches(text, Policies[index])) ++index;
                if (index == std::size(Policies)) error(-224);
                else scope_->configureFactoryPolicy(FactoryCalibration::Policy(index));
            }
        }
    } else if (!query) error(-108);
    else if (gain || zero) {
        if (scope_) number(gain ? scope_->gainProfileActive() : scope_->zeroProfileActive());
        else queryError(-241);
    }
    else if (!calibration_) queryError(-230);
    else if (pwm) number(pwmProfile_ && pwmProfile_->enabled());
    else if (scale) {
        const unsigned calibrated = unsigned(calibration_->hasScale(0)) + unsigned(calibration_->hasScale(1));
        reply(calibration_->usesNominalScale() ? "NOMINAL\n" :
              calibrated == 2 ? "FACTORY\n" : calibrated == 1 ? "PARTIAL\n" : "COUNTS\n");
    } else if (format) {
        constexpr const char *Formats[] = {"INVALID", "LONG", "COMPACT", "MKR", "AMBIGUOUS"};
        char text[24];
        std::strcpy(text, Policies[unsigned(calibration_->policy())]);
        std::strcat(text, ",");
        std::strcat(text, Formats[unsigned(calibration_->format())]);
        std::strcat(text, "\n");
        reply(text);
    } else numbers({calibration_->format() != FactoryCalibration::Format::Missing, calibration_->identity(),
                    calibration_->gainWord(0), calibration_->gainWord(1), calibration_->hasScale(0), calibration_->hasScale(1)});
    return true;
}

bool ScpiInstrument::decoderCommand(const char *header, unsigned size, bool query) {
    const bool state = matches(header, "DECode:STATe"), protocol = matches(header, "DECode:PROTocol");
    const bool data = matches(header, "DECode:DATA"), save = matches(header, "DECode:SAVE");
    const bool result = matches(header, "DECode:RESult");
    if (!(state || protocol || data || save || result) || !scope_) return false;
    const bool enabled = scope_->active() && (scope_->decoderView() || scope_->annotationView());
    if (save) {
        if (!diskExport_) {
            if (query) queryError(-113);
            else error(-113);
        } else if (query) {
            const char *result = diskExport_->decoderSaveResult(*scope_);
            const auto length = std::strlen(result);
            char quoted[ScopeDiskExport::DecoderResultBytes + 3];
            quoted[0] = '"';
            std::memcpy(quoted + 1, result, length);
            quoted[length + 1] = '"';
            quoted[length + 2] = '\n';
            quoted[length + 3] = 0;
            reply(quoted);
        } else if (size) error(-108);
        else if (generator_.active()) error(-200);
        else if (const auto result = diskExport_->requestDecoderSave(*scope_)) error(result);
    } else if (!query) error(-113);
    else if (state) number(enabled);
    else if (protocol) {
        if (!enabled) reply("OFF\n");
        else {
            char name[16];
            const auto *selected = serialProtocolName(scope_->serialSettings().protocol);
            const auto length = std::strlen(selected);
            std::memcpy(name, selected, length);
            name[length] = '\n';
            name[length + 1] = 0;
            reply(name);
        }
    } else if (!scope_->active() || scope_->acquiring() || (result && !enabled)) {
        queryError(-230);
    } else if (result && reportedResult_[0] && reportedRecord_ == scope_->recordRevision() &&
               reportedSettings_ == scope_->decoderRevision() && reportedTimestampUs_ == scope_->recordTimestampUs()) {
        reply(reportedResult_);
    } else if (!decoder_.begin(*scope_, Scope::ExportKind::Decoder, result)) {
        queryError(-230);
    } else if (result) {
        reportSamples_ = reportClipped_ = 0;
        waiting_ = Waiting::DecoderReport;
    } else if (sizedDecodeBytes_ && sizedDecodeRecord_ == scope_->recordRevision() &&
               sizedDecodeSettings_ == scope_->decoderRevision() && sizedDecodeTimestampUs_ == scope_->recordTimestampUs()) {
        beginDecoderReply();
    } else {
        decodeSize_ = 0;
        decodeSizingTimestampUs_ = scope_->recordTimestampUs();
        waiting_ = Waiting::Decoder;
    }
    return true;
}

void ScpiInstrument::reportDecoder() {
    if (!scope_->active() || scope_->acquiring() || !(scope_->decoderView() || scope_->annotationView()) ||
        !decoder_.matches(*scope_)) return queryError(-230);
    const auto &events = decoder_.summarizeDecoder(*scope_);
    const auto &settings = scope_->serialSettings();
    const auto samples = scope_->count();
    const char *status = "done";
    unsigned processed = 0;
    if (events.needsDc) status = "ac_coupled";
    else if (events.needsCalibration) status = "no_scale";
    else if (events.missingInput) status = "channel_off";
    else if (events.slow) status = "timing";
    else {
        processed = samples;
        if (settings.differentialInput() && reportSamples_ < samples) {
            const auto end = std::min(samples, reportSamples_ + 512);
            reportClipped_ += decoder_.countDecoderClipped(*scope_, reportSamples_, end);
            reportSamples_ = end;
            if (end < samples) return;
        }
    }
    const char *protocol = settings.protocol == SerialProtocol::Rs232 ? "RS232" :
                           settings.protocol == SerialProtocol::Rs485 ? "RS485" : serialProtocolName(settings.protocol);
    auto *at = std::strcpy(reportedResult_, status) + std::strlen(status);
    *at++ = ',';
    at = std::strcpy(at, protocol) + std::strlen(protocol);
    const auto timestamp = scope_->recordTimestampUs();
    for (const uint64_t value : {uint64_t(events.totalCount()), uint64_t(0), uint64_t(0), uint64_t(0), uint64_t(reportClipped_),
                                 uint64_t(processed), uint64_t(samples), uint64_t(scope_->recordStream()),
                                 uint64_t(scope_->recordRevision()), timestamp, uint64_t(0)}) {
        *at++ = ',';
        at = writeNumber(at, value);
    }
    *at++ = ',';
    at = writeFingerprint(at, scope_->recordFingerprint());
    *at++ = ',';
    at = writeFingerprint(at, scope_->decoderSettingsFingerprint());
    const auto period = scope_->recordPeriod();
    reportedRecord_ = scope_->recordRevision();
    reportedSettings_ = scope_->decoderRevision();
    reportedTimestampUs_ = timestamp;
    for (const auto value : {period.hz, period.ticks, ++reportRevision_}) {
        *at++ = ',';
        at = writeNumber(at, value);
    }
    *at++ = '\n';
    *at = 0;
    reply(reportedResult_);
}

void ScpiInstrument::catalogCommand(const uint8_t *bytes, unsigned size, bool query) {
    if (!query) return error(-109);
    char text[48];
    if (!argument(bytes, size, text)) return queryError(-257);
    auto *at = text;
    const char quote = *at == '\'' || *at == '"' ? *at++ : 0;
    auto *name = at;
    while (*at && (quote ? *at != quote : *at != ',' && *at != ' ')) ++at;
    if (quote && !*at) return queryError(-257);
    const char suffix = *at;
    *at = 0;
    AwgStorage::DataFolder folder;
    if (!dataFolder(name, folder)) return queryError(-257);
    *at = suffix;
    const auto *tail = at + (quote != 0);
    while (*tail == ' ') ++tail;
    uint32_t start = 0;
    if (*tail) {
        if (*tail++ != ',') return queryError(-222);
        while (*tail == ' ') ++tail;
        if (!digit(*tail)) return queryError(-222);
        do {
            const unsigned next = unsigned(*tail++ - '0');
            if (start > (UINT32_MAX - next) / 10) return queryError(-222);
            start = start * 10 + next;
        } while (digit(*tail));
        if (*tail) return queryError(-222);
    }
    if (!storage_) return queryError(-250);
    if (!recoveryFilesAllowed_) return queryError(-200);
    if (const auto result = storage_->beginRemoteCatalog(folder)) return queryError(result);
    catalogStart_ = start;
    catalogCount_ = catalogTotal_ = 0;
    catalogUsed_ = CatalogPrefixBytes;
    catalogFull_ = false;
    waiting_ = Waiting::Catalog;
}

void ScpiInstrument::serviceCatalog() {
    constexpr unsigned EntriesPerPoll = 8;
    using Read = AwgStorage::SavedRead;
    auto *out = reinterpret_cast<char *>(reply_);
    for (unsigned i = 0; i < EntriesPerPoll; ++i) {
        const char *name;
        uint32_t bytes;
        const auto state = storage_->nextRemoteCatalog(name, bytes);
        if (state == Read::Error) return queryError(-250);
        if (state == Read::End) {
            auto *head = writeNumber(out, catalogTotal_);
            *head++ = ',';
            head = writeNumber(head, catalogCount_);
            const auto used = catalogUsed_ - CatalogPrefixBytes;
            std::memmove(head, out + CatalogPrefixBytes, used);
            head += used;
            *head++ = '\n';
            if (!catalogCount_ && catalogStart_ < catalogTotal_) error(-223);
            discardOutput();
            replyBytes_ = unsigned(head - out);
            return;
        }
        if (!name || catalogTotal_++ < catalogStart_ || catalogFull_) continue;
        const auto length = std::strlen(name);
        char number[10];
        const auto digits = writeNumber(number, bytes) - number;
        if (catalogUsed_ + length + digits + 4 >= sizeof reply_) {
            catalogFull_ = true;
            continue;
        }
        auto *at = out + catalogUsed_;
        *at++ = ',';
        *at++ = '"';
        std::memcpy(at, name, length);
        at += length;
        *at++ = '"';
        *at++ = ',';
        std::memcpy(at, number, digits);
        catalogUsed_ = unsigned(at + digits - out);
        ++catalogCount_;
    }
}

void ScpiInstrument::fileCommand(const uint8_t *bytes, unsigned size, bool query, bool remove) {
    if (remove && query) return queryError(-108);
    if (!remove && !query) return error(-109);
    const auto reject = [&](int16_t code) { if (query) queryError(code); else error(code); };
    char path[AwgStorage::RemoteArgumentBytes];
    if (!size || size >= sizeof path) return reject(-257);
    for (unsigned i = 0; i < size; ++i) {
        if (bytes[i] < 32 || bytes[i] == 127) return reject(-257);
        path[i] = char(bytes[i]);
    }
    path[size] = 0;
    auto *folderName = path;
    if (path[0] == '"' || path[0] == '\'') {
        folderName += 1;
        auto *closing = std::strchr(folderName, path[0]);
        if (!closing) return reject(-257);
        if (closing[1]) return reject(-108);
        *closing = 0;
    }
    auto *name = std::strchr(folderName, '/');
    if (!name) return reject(-257);
    *name++ = 0;
    AwgStorage::DataFolder folder;
    if (!dataFolder(folderName, folder)) return reject(-257);
    if (!storage_) return reject(-250);
    if (!recoveryFilesAllowed_) return reject(-200);
    if (remove) {
        if (remoteDeletePending_) return error(-200);
        if (!recoveryWriter_) return error(-250);
        if (const auto result = storage_->beginRemoteDelete(*recoveryWriter_, folder, name)) return error(result);
        remoteDeletePending_ = true;
        return;
    }
    uint32_t length;
    if (const auto result = storage_->openRemoteFile(folder, name, length)) return queryError(result);
    if (length > UINT32_MAX - 13) {
        storage_->closeRemoteRead();
        return queryError(-223);
    }
    discardOutput();
    auto *out = reinterpret_cast<char *>(reply_);
    const auto digits = writeNumber(out + 2, length) - (out + 2);
    out[0] = '#';
    out[1] = char('0' + digits);
    replyBytes_ = unsigned(digits + 2);
    fileBytes_ = length + 1;
    fileUnread_ = length;
    fileAt_ = fileEnd_ = 0;
    fileError_ = false;
    if (!length) storage_->closeRemoteRead();
}

void ScpiInstrument::fillFile() {
    if (!fileUnread_ || fileEnd_ - fileAt_ >= sizeof binaryStage_ / 2) return;
    fileEnd_ -= fileAt_;
    if (fileAt_ && fileEnd_) std::memmove(binaryStage_, binaryStage_ + fileAt_, fileEnd_);
    fileAt_ = 0;
    auto *out = binaryStage_ + fileEnd_;
    const auto requested = std::min<unsigned>(sizeof binaryStage_ - fileEnd_, fileUnread_);
    const auto read = fileError_ ? 0 : storage_->readRemoteFile(out, requested);
    if (read != requested) {
        std::memset(out + read, 0, requested - read);
        if (!fileError_) {
            storage_->closeRemoteRead();
            error(-250);
            fileError_ = true;
        }
    }
    fileEnd_ += requested;
    fileUnread_ -= requested;
    if (!fileUnread_) storage_->closeRemoteRead();
}

void ScpiInstrument::sizeDecoder() {
    if (!scope_->active() || scope_->acquiring() || !decoder_.matches(*scope_)) return queryError(-230);
    // Count the CSV one group of rows at a time before sending the definite block header.
    for (unsigned row = 0; row < 8; ++row) {
        if (const auto bytes = decoder_.nextDecoderSize(*scope_)) decodeSize_ += bytes;
        else {
            if (decodeSizingTimestampUs_ != scope_->recordTimestampUs()) return queryError(-230);
            if (!decoder_.begin(*scope_, Scope::ExportKind::Decoder)) return queryError(-230);
            sizedDecodeBytes_ = decodeSize_;
            sizedDecodeRecord_ = scope_->recordRevision();
            sizedDecodeSettings_ = scope_->decoderRevision();
            sizedDecodeTimestampUs_ = decodeSizingTimestampUs_;
            return beginDecoderReply();
        }
    }
}

void ScpiInstrument::beginDecoderReply() {
    discardOutput();
    auto *length = reinterpret_cast<char *>(reply_ + 2);
    const auto digits = unsigned(writeNumber(length, sizedDecodeBytes_) - length);
    reply_[0] = '#';
    reply_[1] = uint8_t('0' + digits);
    replyBytes_ = 2 + digits;
    decodeBytes_ = decodePending_ = sizedDecodeBytes_ + 1;
}

void ScpiInstrument::fillDecoder() {
    if (!decodePending_ || decodeStageEnd_ - decodeStageAt_ >= sizeof binaryStage_ / 2) return;
    decodeStageEnd_ -= decodeStageAt_;
    if (decodeStageAt_ && decodeStageEnd_)
        std::memmove(binaryStage_, binaryStage_ + decodeStageAt_, decodeStageEnd_);
    decodeStageAt_ = 0;
    auto *out = binaryStage_ + decodeStageEnd_;
    const unsigned payload = std::min<unsigned>(decodePending_, sizeof binaryStage_ - decodeStageEnd_);
    const unsigned body = std::min(payload, decodePending_ - 1);
    unsigned sent = 0;
    while (sent < body) {
        if (decodeAt_ == decodeEnd_) {
            decodeAt_ = 0;
            if (!decodeFailed_ && scope_->active() && !scope_->acquiring())
                decodeEnd_ = decoder_.next(*scope_, decodeLine_);
            else decodeEnd_ = 0;
            if (!decodeEnd_) {
                if (!decodeFailed_) error(-230);
                decodeFailed_ = true;
                // A local edit can invalidate the lease after the host has read the block header.
                std::memset(out + sent, 0, body - sent);
                break;
            }
        }
        const auto take = std::min(body - sent, decodeEnd_ - decodeAt_);
        std::memcpy(out + sent, decodeLine_ + decodeAt_, take);
        decodeAt_ += take;
        sent += take;
    }
    if (body < payload) out[body] = '\n';
    decodeStageEnd_ += payload;
    decodePending_ -= payload;
}

static char *writeReading(char *at, int32_t counts, int power) {
    if (counts < 0) *at++ = '-';
    uint64_t magnitude = uint64_t(counts < 0 ? -int64_t(counts) : counts);
    if (power >= 0) {
        while (power-- > 0) magnitude *= 10;
        return writeNumber(at, magnitude);
    }
    uint64_t divisor = 1;
    for (int i = 0; i > power; --i) divisor *= 10;
    at = writeNumber(at, magnitude / divisor);
    *at++ = '.';
    return writeNumber(at, magnitude % divisor, unsigned(-power));
}

static unsigned meterQuantity(Unit unit) {
    // OpenOSC's wire values for Quantity.
    enum Quantity : uint8_t { Voltage = 1, Current, Resistance, Capacitance, Temperature = 6 };
    constexpr Quantity Quantities[] = {Voltage, Voltage, Resistance, Resistance, Resistance,
        Current, Current, Current, Capacitance, Capacitance, Capacitance, Capacitance, Voltage, Temperature, Temperature,
        Capacitance, Temperature};
    static_assert(std::size(Quantities) == unsigned(Unit::Kelvin) + 1);
    return Quantities[unsigned(unit)];
}

void ScpiInstrument::meterStatisticsReply() {
    const auto stats = meter_->statisticsSnapshot();
    char text[160];
    auto *at = writeNumber(text, stats.count);
    if (stats.count) {
        uint64_t divisor = 1;
        for (unsigned i = 0; i < stats.decimals; ++i) divisor *= 10;
        const auto writeValue = [&](int64_t ticks, uint32_t remainder = 0) {
            uint64_t denominator = divisor;
            if (!stats.relative) {
                if (stats.unit == Unit::Fahrenheit) ticks -= int64_t(32 * denominator);
                else if (stats.unit == Unit::Kelvin) ticks -= int64_t(KelvinOffsetTenths * (denominator / 10));
            }
            // Keep three extra decimals of the stored fractional average when it fits.
            const int64_t factor = remainder && ticks < INT64_MAX / 5000 && ticks > INT64_MIN / 5000 ? 1000 : 1;
            const auto fraction = (uint64_t(remainder) * factor + stats.count / 2) / stats.count;
            ticks = ticks * factor + int64_t(fraction);
            denominator *= factor;
            if (stats.unit == Unit::Fahrenheit) { ticks *= 5; denominator *= 9; }
            *at++ = ',';
            at = writeRatio(at, uint64_t(ticks < 0 ? -ticks : ticks), denominator, ticks < 0);
        };
        writeValue(stats.minimum);
        writeValue(stats.maximum);
        writeValue(stats.average, stats.averageRemainder);
    } else {
        constexpr char Empty[] = ",NAN,NAN,NAN";
        std::memcpy(at, Empty, sizeof Empty - 1);
        at += sizeof Empty - 1;
    }
    *at++ = ',';
    at = writeNumber(at, stats.count ? meterQuantity(stats.unit) : 0);
    *at++ = ',';
    at = writeNumber(at, meter_->displayedSequence());
    *at++ = '\n';
    *at = 0;
    reply(text);
}

static int32_t celsiusTenthsFromDisplay(Unit unit, int32_t counts, bool relative) {
    if (unit == Unit::Kelvin) return counts - (relative ? 0 : KelvinOffsetTenths);
    const int64_t ticks = (int64_t(counts) - (relative ? 0 : 320)) * 5;
    return int32_t((ticks + (ticks < 0 ? -4 : 4)) / 9);
}

void ScpiInstrument::meterResultReply() {
    const auto result = meter_->result(now_);
    const auto &value = result.reading;
    using Status = MeterResult::Status;
    // OpenOSC orders amps before millivolts in the result function field.
    constexpr unsigned Functions[] = {0, 1, 2, 3, 4, 5, 8, 9, 6, 7, 10, 11, 12, 13};
    static_assert(std::size(Functions) == unsigned(Function::Other) + 1);
    constexpr unsigned FrequencyQuantity = 5;
    const bool hold = meter_->held() || value.chipHold;
    const bool relative = meter_->relative() || value.chipRelative;
    const bool haveFrequency = secondary_ && value.frequency.counts;
    const bool readableFrequency = haveFrequency && result.status != Status::NoData && result.status != Status::Stale;
    char text[128];
    auto *at = writeNumber(text, Functions[unsigned(value.function)]);
    const auto numberField = [&](uint64_t field) { *at++ = ','; at = writeNumber(at, field); };
    const auto missing = [&] { std::memcpy(at, "NAN", 3); at += 3; };
    *at++ = ',';
    if (result.status != Status::Ok) missing();
    else if (value.unit == Unit::Fahrenheit || value.unit == Unit::Kelvin) {
        const auto ticks = celsiusTenthsFromDisplay(value.unit, value.counts, relative);
        at = writeRatio(at, uint64_t(ticks < 0 ? -int64_t(ticks) : ticks), 10, ticks < 0);
    } else at = writeReading(at, value.counts, meterUnitExponent(value.unit) - value.decimals);
    numberField(unsigned(result.status));
    *at++ = ',';
    if (!readableFrequency) missing();
    else at = writeReading(at, value.frequency.counts, (value.frequency.kilo ? 3 : 0) - value.frequency.decimals);
    numberField(haveFrequency ? FrequencyQuantity : 0);
    numberField(unsigned(result.range + 1));
    if (value.autoRange || value.manualRange || (result.sequence && meterRangeCount(value.function))) numberField(value.autoRange);
    else { *at++ = ','; *at++ = '-'; *at++ = '1'; }
    numberField(hold);
    numberField(relative);
    numberField(result.sequence);
    numberField(result.timestampUs);
    *at++ = '\n';
    *at = 0;
    reply(text);
}

void ScpiInstrument::reading(int32_t counts, int power) {
    if (power < -19 || power > 6) return queryError(-230);
    char text[40];
    auto *at = writeReading(text, counts, power);
    *at++ = '\n';
    *at = 0;
    reply(text);
}

void ScpiInstrument::queryError(int16_t code) {
    error(code);
    reply("NAN\n");
}

bool ScpiInstrument::compatibleMeterIdentity() const {
    return meter_ && meter_->powerSettings().compatibleUsbIdentity && !generator_.active() && (!scope_ || !scope_->active());
}

void ScpiInstrument::meterReading(bool secondary) {
    const auto unavailable = [&] {
        error(-230);
        reply(compatibleMeterIdentity() ? "NON\n" : "NAN\n");
    };
    if (!meter_->live(now_) || meter_->changing()) return unavailable();
    const auto value = meter_->display(now_);
    if (value.state == ReadingState::Waiting) return unavailable();
    if (secondary) {
        if (!secondary_ || !value.frequency.counts) return reply("NON\n");
        return reading(value.frequency.counts, (value.frequency.kilo ? 3 : 0) - value.frequency.decimals);
    }
    if (value.state == ReadingState::Overload) return reply("1E+9\n");
    if (value.unit == Unit::Fahrenheit || value.unit == Unit::Kelvin) {
        const bool relative = meter_->relative() || value.chipRelative;
        return reading(celsiusTenthsFromDisplay(value.unit, value.counts, relative), -1);
    }
    reading(value.counts, meterUnitExponent(value.unit) - value.decimals);
}

void ScpiInstrument::poll(uint32_t now) {
    now_ = now;
    if (observedGeneratorFault_ != generator_.outputFaultCount()) {
        observedGeneratorFault_ = generator_.outputFaultCount();
        error(-240);
    }
    if (screenBytes_ && now - screenProgressAt_ >= ScreenSnapshot::IdleTimeoutMs) {
        discardOutput();
        error(-230);
    }
    if (remoteDeletePending_ && storage_->remoteDeleteState() != AwgStorage::DeleteState::Busy) {
        remoteDeletePending_ = false;
        if (storage_->remoteDeleteState() == AwgStorage::DeleteState::Failed) error(-250);
    }
    if (remoteCalibrationSavePending_ && !storage_->savingCalibration()) {
        remoteCalibrationSavePending_ = false;
        if (storage_->calibrationSaveState() == AwgStorage::CalibrationSave::Failed) error(-250);
    }
    if (fileBytes_) fillFile();
    if (decodeBytes_) fillDecoder();
    if (session_.running()) {
        if (generator_.active() || (scope_ && scope_->active())) session_.stop(now, MeterSession::End::ModeChange);
        else session_.poll(now);
    }
    if (peakOutput_ && preparing()) fillPeak();
    if (meterConfigPending_ && (meter_->selected() != meterFunction_ || !meter_->changing())) {
        const bool success = meter_->selected() == meterFunction_ && !meter_->failed();
        meterConfigPending_ = false;
        if (!success) error(-221);
    }
    if (rangeConfigPending_ && meter_->rangeResult() != Meter::RangeResult::Busy) {
        rangeConfigPending_ = false;
        if (meter_->rangeResult() != Meter::RangeResult::Complete) error(-221);
    }
    if (singleOperation_ && (!scope_->active() || !scope_->running() || scope_->triggerMode() != Scope::TriggerMode::Single))
        singleOperation_ = false;
    using Auto = Scope::AutoSetup;
    if (autoOperation_ && scope_->autoSetup() != Auto::Searching) {
        autoOperation_ = false;
        const auto result = scope_->autoSetup();
        if (result != Auto::Done) error(result == Auto::Cancelled ? -221 : -230);
    }
    if (eventOperationPending_) {
        if (!operationPending()) {
            eventStatus_ |= 1;
            eventOperationPending_ = false;
        } else if (operationExpired(eventOperationAt_, eventOperationTimeout_)) {
            error(-230);
            eventOperationPending_ = false;
        }
    }
    if (waiting_ == Waiting::Operation) {
        if (!operationPending()) reply("1\n");
        else if (operationExpired(requestedAt_, operationTimeout_)) queryError(-230);
        return;
    }
    if (waiting_ == Waiting::Barrier) {
        if (!operationPending()) waiting_ = Waiting::None;
        else if (operationExpired(requestedAt_, operationTimeout_)) {
            error(-230);
            waiting_ = Waiting::None;
        }
        return;
    }
    if (waiting_ == Waiting::Waveform) return waveform(waveQuery_);
    if (waiting_ == Waiting::Decoder) return sizeDecoder();
    if (waiting_ == Waiting::DecoderReport) return reportDecoder();
    if (waiting_ == Waiting::Catalog) return serviceCatalog();
    if (waiting_ == Waiting::Measurements) return measureSnapshot();
    if (waiting_ == Waiting::DcCalibration) return measureDcCalibration();
    if (waiting_ != Waiting::Reading) return;
    if (meter_->selected() != readingFunction_ || meter_->held() || meter_->packetHold(now))
        return queryError(-221);
    if (meter_->measurementSequence() != readingSequence_) return meterReading(false);
    if (now - requestedAt_ >= 2000) queryError(-230);
}

Key ScpiInstrument::sampleKey(uint32_t now) {
    if (keyState_ == KeyState::Queued) {
        keyAt_ = now;
        keyState_ = KeyState::Down;
    } else if (keyState_ == KeyState::Down && now - keyAt_ >= keyDuration_) {
        keyAt_ = now;
        keyState_ = KeyState::Releasing;
    } else if (keyState_ == KeyState::Releasing && now - keyAt_ >= KeyDebounceMs) {
        keyState_ = KeyState::Idle;
    }
    return keyState_ == KeyState::Down ? key_ : Key::Count;
}

void ScpiInstrument::keyCommand(const uint8_t *arg, unsigned size, bool query) {
    if (query) return queryError(-108);
    char text[48];
    if (!argument(arg, size, text)) return error(size ? -104 : -109);
    auto *duration = std::strchr(text, ',');
    if (duration) {
        auto *end = duration++;
        while (end > text && whitespace(uint8_t(end[-1]))) --end;
        *end = 0;
        while (whitespace(uint8_t(*duration))) ++duration;
    }
    static constexpr const char *Names[] = {"F1", "F2", "F3", "F4", "REL", "AUTO", "HOLD",
                                           "MODE", "UP", "DOWN", "LEFT", "RIGHT", "MENU"};
    static_assert(std::size(Names) == unsigned(Key::Count));
    unsigned index = 0;
    while (index < std::size(Names) && !matches(text, Names[index])) ++index;
    if (index == std::size(Names)) return error(-224);
    uint64_t hold = 100;
    if (duration) {
        Decimal value;
        if (!numeric(duration, value, NumberUnit::None)) return error(-104);
        if (!scaled(value, 1, 0, true, hold) || hold < 30 || hold > MaximumKeyMs) return error(-222);
    }
    if (remote_ || keyState_ != KeyState::Idle) return error(-221);
    key_ = Key(index);
    keyDuration_ = uint32_t(hold);
    keyState_ = KeyState::Queued;
}

void ScpiInstrument::remoteCommand(const uint8_t *arg, unsigned size, bool query) {
    if (query) {
        if (size) return queryError(-108);
        return number(remote_);
    }
    char text[48];
    if (!argument(arg, size, text)) return error(size ? -104 : -109);
    const bool enabled = matches(text, "ON") || matches(text, "1");
    if (!enabled && !matches(text, "OFF") && !matches(text, "0")) return error(-224);
    if (enabled == remote_) return;
    if (enabled && (!remoteAllowed_ || operationPending() || (meter_ && meter_->panelRangePending())))
        return error(-221);
    remote_ = enabled;
}

void ScpiInstrument::modeCommand(const uint8_t *arg, unsigned size, bool query) {
    enum class Mode { Scope, Meter, Generator };
    const auto current = generator_.active() ? Mode::Generator : scope_ && scope_->active() ? Mode::Scope : Mode::Meter;
    if (query) return reply(current == Mode::Generator ? "GEN\n" : current == Mode::Scope ? "SCOP\n" : "DMM\n");
    char text[48];
    if (!argument(arg, size, text)) return error(size ? -224 : -109);
    Mode mode;
    if (matches(text, "SCOPe")) mode = Mode::Scope;
    else if (matches(text, "DMM")) mode = Mode::Meter;
    else if (matches(text, "GENerator")) mode = Mode::Generator;
    else return error(-224);
    if (!selectMode(mode == Mode::Meter ? 0 : mode == Mode::Scope ? 1 : 2)) error(-221);
}

bool ScpiInstrument::selectMode(unsigned mode) {
    const bool meter = mode == 0, scope = mode == 1, generator = mode == 2;
    if ((!meter && !scope && !generator) || (scope && !scope_) || (meter && !meter_) ||
        (generator && !generator_.available())) return false;
    const unsigned current = generator_.active() ? 2 : scope_ && scope_->active() ? 1 : 0;
    if (mode == current) { if (meter_) meter_->closeRotations(); return true; }
    if (!generator && scope_ && (scope_->active() != scope)) {
        if (!scope_->selectScreen(scope)) return false;
        releaseWave();
        singleOperation_ = autoOperation_ = false;
    }
    generator_.show(generator);
    if (meter_) {
        meter_->closeRotations();
        meter_->setActive(meter);
        if (meter || meter_->setupInstrument() != InstrumentScreen::Meter) meter_->showReading();
    }
    return true;
}

bool ScpiInstrument::meterRangeCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    if (matches(header, "SYSTem:DMM:RANGe:LIST")) {
        if (!query) error(-109);
        else {
            const auto fn = meter_->selected();
            const auto count = meterRangeCount(fn);
            char text[192];
            auto *at = writeNumber(text, count);
            for (unsigned i = 0; i < count; ++i) {
                const auto scale = meterRangeFullScale(fn, i);
                *at++ = ',';
                at = writeReading(at, scale.counts, meterUnitExponent(scale.unit) - scale.decimals);
            }
            *at++ = '\n';
            *at = 0;
            reply(text);
        }
        return true;
    }
    const bool automatic = matches(header, "AUTO");
    if (!automatic && !matches(header, "RANGe")) return false;
    if (query) {
        const int range = meter_->rangeIndex(now_);
        if (automatic) {
            const auto reading = meter_->display(now_);
            if (!meter_->live(now_) || reading.state == ReadingState::Waiting) queryError(-230);
            else number(reading.autoRange);
        } else if (range < 0) queryError(-230);
        else number(unsigned(range + 1));
        return true;
    }

    char text[48];
    bool accepted;
    if (automatic && !size) accepted = meter_->configureAutorange(true, now_);
    else {
        if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
        if (automatic) {
            const bool enable = matches(text, "ON") || matches(text, "1");
            if (!enable && !matches(text, "OFF") && !matches(text, "0")) { error(-224); return true; }
            accepted = meter_->configureAutorange(enable, now_);
        } else {
            Decimal decimal;
            uint64_t value;
            if (!numeric(text, decimal, NumberUnit::None)) { error(-104); return true; }
            if (!scaled(decimal, 1, 0, true, value) || !value || value > 8) { error(-222); return true; }
            accepted = meter_->configureRange(unsigned(value - 1), now_);
        }
    }
    if (!accepted) error(-221);
    else rangeConfigPending_ = meter_->rangeResult() == Meter::RangeResult::Busy;
    return true;
}

bool ScpiInstrument::meterHoldCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    const auto match = [&](const char *pattern) { return matches(header, pattern); };
    if (match("SYSTem:DMM:HOLD:ARM")) {
        if (query) queryError(-108);
        else if (size) error(-108);
        else if (generator_.active() || (scope_ && scope_->active()) || !meter_->armHold(now_)) error(-221);
        return true;
    }
    if (match("SYSTem:DMM:HOLD:STATe")) {
        if (!query) error(-109);
        else {
            constexpr const char *Phases[] = {"IDLE", "DEL", "WAIT", "HELD"};
            const auto phase = meter_->holdPhase();
            char text[48];
            auto *at = text;
            for (auto *name = Phases[unsigned(phase)]; *name;) *at++ = *name++;
            const uint32_t values[]{phase != MeterHoldPhase::Idle && meter_->held(),
                                    meter_->holdCaptures(), meter_->holdRemainingMs(now_)};
            for (const auto value : values) {
                *at++ = ',';
                at = writeNumber(at, value);
            }
            *at++ = '\n';
            *at = 0;
            reply(text);
        }
        return true;
    }
    if (match("SYSTem:DMM:HOLD:MODE")) {
        constexpr const char *Modes[] = {"MANual", "DELayed", "STABle", "AUTO"};
        constexpr const char *Replies[] = {"MAN\n", "DEL\n", "STAB\n", "AUTO\n"};
        char text[48];
        if (query) reply(Replies[unsigned(meter_->holdMode())]);
        else if (!argument(arg, size, text)) error(size ? -104 : -109);
        else {
            for (unsigned i = 0; i < std::size(Modes); ++i) {
                if (!matches(text, Modes[i])) continue;
                meter_->configureHoldMode(MeterHoldMode(i));
                return true;
            }
            error(-224);
        }
        return true;
    }
    constexpr const char *Fields[] = {"SYSTem:DMM:HOLD:DELay", "SYSTem:DMM:HOLD:STABle", "SYSTem:DMM:HOLD:BAND",
                                      "SYSTem:DMM:HOLD:REARm", "SYSTem:DMM:HOLD:COUNt", "SYSTem:DMM:HOLD:ZERO"};
    static_assert(std::size(Fields) == Meter::HoldSettingCount);
    for (unsigned i = 0; i < std::size(Fields); ++i) {
        if (!match(Fields[i])) continue;
        const unsigned multiplier = i == MeterHoldTiming::DelaySeconds ? 1000 : 1;
        if (query) number(meter_->holdSetting(i) * multiplier);
        else {
            char text[48];
            Decimal decimal;
            uint64_t value;
            if (!argument(arg, size, text) || !numeric(text, decimal, NumberUnit::None)) error(size ? -104 : -109);
            else if (!scaled(decimal, 1, 0, true, value) || value > UINT16_MAX || value % multiplier ||
                     !meter_->configureHoldSetting(Meter::HoldSetting(i), unsigned(value / multiplier))) error(-222);
        }
        return true;
    }
    return false;
}

bool ScpiInstrument::meterTemperatureCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    const bool junction = matches(header, "SYSTem:DMM:TEMPerature:CJUNction");
    if (!junction && !matches(header, "SYSTem:DMM:TEMPerature:UNIT")) return false;
    if (query) {
        if (!junction) {
            constexpr const char *Units[]{"C\n", "F\n", "K\n"};
            reply(Units[unsigned(meter_->temperatureUnit())]);
        }
        else if (meter_->manualJunctionDeciC() == Meter::NoJunction) queryError(-230);
        else reading(meter_->manualJunctionDeciC(), -1);
        return true;
    }
    char text[48];
    if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
    if (!junction) {
        if (matches(text, "C")) meter_->configureTemperatureUnit(TemperatureUnit::Celsius);
        else if (matches(text, "F")) meter_->configureTemperatureUnit(TemperatureUnit::Fahrenheit);
        else if (matches(text, "K")) meter_->configureTemperatureUnit(TemperatureUnit::Kelvin);
        else error(-224);
    } else if (matches(text, "NONE")) {
        meter_->configureManualJunction(Meter::NoJunction);
    } else {
        Decimal decimal;
        uint64_t magnitude;
        if (!numeric(text, decimal, NumberUnit::None)) { error(-104); return true; }
        const bool negative = decimal.negative;
        decimal.negative = false;
        if (!scaled(decimal, 1, 1, true, magnitude) || magnitude > MeterPreferences::MaximumJunction ||
            !meter_->configureManualJunction(negative ? -int(magnitude) : int(magnitude))) error(-222);
    }
    return true;
}

bool ScpiInstrument::meterCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    if (!meter_) return false;
    if (matches(header, "SYSTem:DMM:RESult")) {
        if (query) meterResultReply();
        else error(-109);
        return true;
    }
    if (meterSessionCommand(header, arg, size, query)) return true;
    if (meterRangeCommand(header, arg, size, query)) return true;
    if (meterHoldCommand(header, arg, size, query) || meterTemperatureCommand(header, arg, size, query)) return true;
    if (matches(header, "SYSTem:DMM:STATistics:RESet")) {
        if (query) queryError(-108);
        else if (size) error(-108);
        else meter_->resetStatistics();
        return true;
    }
    if (matches(header, "SYSTem:DMM:STATistics")) {
        if (query) meterStatisticsReply();
        else error(-109);
        return true;
    }
    if (matches(header, "SYSTem:DMM:PACKet")) {
        if (query) meterPacketReply();
        else error(-109);
        return true;
    }
    if (matches(header, "RATE")) {
        if (query) reply("F\n");
        else {
            char text[48];
            if (!argument(arg, size, text) || !matches(text, "F")) error(-224);
        }
        return true;
    }
    const bool hold = matches(header, "SYSTem:DMM:HOLD");
    if (hold || matches(header, "SYSTem:DMM:RELative")) {
        if (query) number(hold ? meter_->held() || meter_->packetHold(now_) : meter_->relativeActive(now_));
        else {
            char text[48];
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else {
                const bool enabled = matches(text, "ON") || matches(text, "1");
                if (!enabled && !matches(text, "OFF") && !matches(text, "0")) error(-224);
                else if (generator_.active() || (scope_ && scope_->active()) ||
                         !(hold ? meter_->configureHold(enabled, now_) : meter_->configureRelative(enabled, now_))) error(-221);
            }
        }
        return true;
    }
    const bool primary = matches(header, "MEASure") || matches(header, "MEAS1") || matches(header, "FETCh");
    const bool secondary = matches(header, "MEAS2");
    const bool fresh = matches(header, "READ");
    if (primary || secondary || fresh) {
        if (!query) error(-109);
        else if (fresh) {
            if (meter_->held() || meter_->packetHold(now_)) queryError(-221);
            else {
                readingFunction_ = meter_->selected();
                readingSequence_ = meter_->measurementSequence();
                requestedAt_ = now_;
                waiting_ = Waiting::Reading;
            }
        } else meterReading(secondary);
        return true;
    }
    if (matches(header, "FUNCtion")) {
        const auto function = meter_->selected();
        if (!query) error(-108);
        else if (function >= Function::Other || (!compatibleMeterIdentity() &&
                 (!meter_->live(now_) || meter_->changing() || meter_->failed()))) queryError(-230);
        else reply(MeterFunctions[unsigned(function)].reply);
        return true;
    }
    if (matches(header, "FUNC2")) {
        char value[48];
        if (query) {
            const bool shown = meter_->live(now_) && !meter_->changing() && secondary_ && meter_->display(now_).frequency.counts;
            reply(shown ? "\"FREQ\"\n" : "\"NONe\"\n");
        } else if (!argument(arg, size, value)) error(size ? -104 : -109);
        else if (matches(value, "FREQuency")) secondary_ = true;
        else if (matches(value, "NONE")) secondary_ = false;
        else error(-224);
        return true;
    }
    for (unsigned i = 0; i < unsigned(Function::Other); ++i) {
        if (!matches(header, MeterFunctions[i].command)) continue;
        if (query) queryError(-108);
        else if (size) error(-108);
        else {
            const auto function = Function(i);
            if (!meter_->configureFunction(function, now_)) error(-221);
            else {
                meterFunction_ = function;
                meterConfigPending_ = meter_->changing();
            }
        }
        return true;
    }
    return false;
}

void ScpiInstrument::observeMeterPacket(uint32_t now, const uint8_t (&frame)[PacketStream::FrameBytes]) {
    std::memcpy(meterPacket_, frame, sizeof meterPacket_);
    haveMeterPacket_ = true;
    if (session_.running() && !generator_.active() && (!scope_ || !scope_->active()))
        session_.observe(meter_->sessionReading(), now);
}

void ScpiInstrument::meterPacketReply() {
    if (!haveMeterPacket_) return queryError(-230);
    constexpr char Hex[] = "0123456789ABCDEF";
    char text[2 * PacketStream::FrameBytes + 2];
    auto *at = text;
    for (const auto byte : meterPacket_) {
        *at++ = Hex[byte >> 4];
        *at++ = Hex[byte & 15];
    }
    *at++ = '\n';
    *at = 0;
    reply(text);
}

bool ScpiInstrument::queueMeterRow(void *context, const MeterSession::Row &row) {
    auto &self = *static_cast<ScpiInstrument *>(context);
    if (self.meterRowCount_ == MeterQueueSize) return false;
    self.meterRows_[(self.meterRowFirst_ + self.meterRowCount_++) % MeterQueueSize] = row;
    return true;
}

void ScpiInstrument::meterSessionRow() {
    if (!meterRowCount_) return reply("EMPTY\n");
    const auto &row = meterRows_[meterRowFirst_];
    meterRowFirst_ = (meterRowFirst_ + 1) % MeterQueueSize;
    --meterRowCount_;
    char text[MeterSessionLineBytes];
    meterSessionCsv(text, row, session_.exponent(), false);
    reply(text);
}

bool ScpiInstrument::meterSessionCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    if (matches(header, "DMM:SESSion")) {
        if (!query) error(-108);
        else {
            char text[48];
            auto *out = writeNumber(text, session_.running());
            *out++ = ',';
            for (auto *reason = meterSessionEndName(session_.ended()); *reason;) *out++ = *reason++;
            *out++ = ',';
            out = writeNumber(out, meterRowCount_);
            *out++ = '\n';
            *out = 0;
            reply(text);
        }
        return true;
    }
    if (matches(header, "DMM:SESSion:ROW")) {
        if (!query) error(-108);
        else meterSessionRow();
        return true;
    }
    if (matches(header, "DMM:SESSion:STOP")) {
        if (query) queryError(-108);
        else if (size) error(-108);
        else session_.stop(now_);
        return true;
    }
    if (!matches(header, "DMM:SESSion:STARt")) return false;
    if (query) { queryError(-108); return true; }
    MeterSession::Config config;
    if (size) {
        char fields[48];
        if (!argument(arg, size, fields)) { error(-104); return true; }
        auto *first = std::strchr(fields, ',');
        auto *second = first ? std::strchr(first + 1, ',') : nullptr;
        if (!second) { error(-109); return true; }
        *first++ = *second++ = 0;
        const bool event = matches(fields, "EVENt");
        if (!event && !matches(fields, "INTerval")) { error(-224); return true; }
        Decimal setting, duration;
        uint64_t value, seconds;
        if (!numeric(first, setting, NumberUnit::None) || !numeric(second, duration, NumberUnit::None)) {
            error(-104);
            return true;
        }
        if (!scaled(setting, 1, 0, true, value) || !scaled(duration, 1, 0, true, seconds) ||
            !value || value > (event ? 500u : 600u) || !seconds || seconds > 604800) {
            error(-222);
            return true;
        }
        config.mode = event ? MeterSession::Mode::Event : MeterSession::Mode::Interval;
        if (event) config.bandPermille = unsigned(value);
        else config.intervalMs = uint32_t(value * 1000);
        config.durationMs = uint32_t(seconds * 1000);
    }
    if (meterRowCount_ || !meter_->live(now_) || meter_->changing() || generator_.active() ||
        (scope_ && scope_->active()) || !session_.start(config, meter_->sessionReading(), now_)) error(-221);
    return true;
}

void ScpiInstrument::releaseWave(bool keepForce) {
    if (scope_ && !keepForce) scope_->cancelForce();
    forcedWave_ = keepForce;
    if (wave_) {
        if (scope_) scope_->releaseRawRecord(*wave_);
        wave_->count = 0;
    }
    preambleChannels_ = 0;
    refreshWavePending_ = false;
}

void ScpiInstrument::refreshWave() {
    const bool pinned = wave_->count != 0;
    if (pinned) waveAfter_ = wave_->sequence;
    const bool wait = pinned || refreshWavePending_;
    releaseWave();
    refreshWavePending_ = wait;
}

void ScpiInstrument::refreshAfterAcquisitionChange() {
    releaseWave();
    waveAfter_ = scope_->recordRevision();
    refreshWavePending_ = scope_->running();
}

void ScpiInstrument::finishAcquisitionSetting(uint32_t previousRevision, bool accepted, int16_t rejected) {
    if (!accepted) error(rejected);
    else if (scope_->revision() != previousRevision) refreshAfterAcquisitionChange();
}

char *ScpiInstrument::wavePreamble(char *at, unsigned channel, unsigned first, unsigned stride, unsigned points, bool peak) const {
    std::memcpy(at, peak ? "0,1," : "0,0,", 4);
    at = writeNumber(at + 4, points);
    std::memcpy(at, ",1,", 3);
    at = writeRatio(at + 3, uint64_t(wave_->period.ticks) * stride, wave_->period.hz);
    *at++ = ',';
    const int origin = int(first) - std::max(0, wave_->trigger);
    at = writeRatio(at, uint64_t(wave_->period.ticks) * unsigned(origin < 0 ? -origin : origin), wave_->period.hz, origin < 0);
    std::memcpy(at, ",0,", 3);
    at = writeRatio(at + 3, uint64_t(wave_->gain[channel]) * wave_->probe[channel], 3200000);
    *at++ = ',';
    const int zero = wave_->zero[channel];
    at = writeRatio(at, unsigned(zero < 0 ? -zero : zero), ScopeZeroProfile::Fraction, zero < 0);
    std::memcpy(at, ",128\n", 5);
    return at + 5;
}

void ScpiInstrument::nextWaveChannel() {
    waveOutputChannel_ = waveRemainingChannels_ & 1 ? 0 : 1;
    waveRemainingChannels_ &= ~(1u << waveOutputChannel_);
    waveIndex_ = waveFirst_;
    bucketEnd_ = std::min(waveEnd_, waveIndex_ + waveStride_);
}

uint64_t ScpiInstrument::measureTone(unsigned first, unsigned count) const {
    int8_t codes[Spectrum::ToneWindow];
    const auto sample = wave_->packed();
    for (unsigned i = 0; i < count; ++i) codes[i] = int8_t(sample.raw(first + i) >> (waveChannel_ * 8));
    return estimateHighTone(codes, count, wave_->period);
}

void ScpiInstrument::measureSnapshot() {
    if (!wave_->count) return queryError(-230);
    if (snapshotPhase_ == SnapshotPhase::Samples && !snapshotMeasurements_.step(*wave_)) return;
    const auto values = snapshotMeasurements_.values(wave_->period, wave_->zero[waveChannel_]);
    const uint64_t gain = uint64_t(wave_->gain[waveChannel_]) * wave_->probe[waveChannel_];
    const auto counter = scope_->counterReading(waveChannel_);
    const auto settled = [](CounterReading reading) {
        return reading.hasFrequency() && reading.quality != CounterQuality::Changing && reading.quality != CounterQuality::Uncertain;
    };
    uint64_t frequency = values.frequencyMilliHz, period = values.periodNs;
    const char *source = values.timed ? "EDGE\n" : "NONE\n";
    bool dutyValid = values.timed, pulsesValid = values.timed || values.pulses != 0;
    const uint64_t sampleRate = uint64_t(wave_->period.hz) * 1000 / wave_->period.ticks;
    if (measureWholeRecord_ && (!values.timed || frequency > sampleRate / 8)) {
        uint64_t tone = 0;
        const unsigned available = wave_->count >= 128 ? wave_->count / 2 : wave_->count;
        if (available >= 64 && values.acRms >= 512) {
            const unsigned length = std::min(Spectrum::ToneWindow, 1u << (31 - __builtin_clz(available)));
            if (snapshotPhase_ == SnapshotPhase::Samples) {
                snapshotPhase_ = SnapshotPhase::ToneFirst;
                return;
            }
            if (snapshotPhase_ == SnapshotPhase::ToneFirst) {
                tone = measureTone(0, length);
                if (tone && wave_->count >= 2 * length) {
                    firstTone_ = tone;
                    snapshotPhase_ = SnapshotPhase::ToneLast;
                    return;
                }
            } else if (const auto last = measureTone(wave_->count - length, length)) {
                const auto gap = std::max(last, firstTone_) - std::min(last, firstTone_);
                if (gap <= sampleRate / length) tone = (last + firstTone_ + 1) / 2;
            }
        }
        dutyValid = false;
        const auto gap = std::max(tone, frequency) - std::min(tone, frequency);
        const bool confirmsEdges = tone && values.timed && values.stablePeriod && gap <= tone / 40;
        if (!confirmsEdges) {
            frequency = tone;
            period = tone ? (1000000000000ull + tone / 2) / tone : 0;
            source = tone ? "SPEC\n" : "NONE\n";
            if (tone || values.timed) pulsesValid = false;
        }
    }
    if (!frequency && scope_->counterFallback()) {
        const unsigned end = !measureWholeRecord_ && waveStop_ ? waveStop_ : wave_->count;
        const unsigned first = measureWholeRecord_ ? 0 : waveStart_ - 1;
        const auto saved = shortWindowCounter(wave_->counters[waveChannel_], wave_->counterWindows[waveChannel_],
                                              wave_->captureEndMs, wave_->period, wave_->count, first, end);
        if (saved.hasFrequency()) {
            frequency = saved.millihertz;
            period = (1000000000000ull + frequency / 2) / frequency;
            source = saved.status == CounterStatus::Approximate ? "CNT?\n" : "CNT\n";
        }
    }
    char text[448];
    char *at = text;
    const auto field = [&](bool valid, uint64_t value = 0, uint64_t divisor = 1, bool negative = false) {
        if (valid) at = writeRatio(at, value, divisor, negative);
        else { std::memcpy(at, "NAN", 3); at += 3; }
        *at++ = ',';
    };
    const auto volts = [&](int value) {
        field(true, uint64_t(value < 0 ? -value : value) * gain, 3200000ull * 256, value < 0);
    };
    field(frequency != 0, frequency, 1000);
    volts(values.maximum - values.minimum);
    volts(values.rms);
    field(frequency != 0, period, 1000000000);
    volts(values.mean);
    volts(values.minimum);
    volts(values.maximum);
    volts(values.acRms);
    field(dutyValid, values.dutyTenths, 10);
    field(pulsesValid, values.pulses);
    field(false); // OFF.
    field(settled(counter), counter.millihertz, 1000);
    volts(values.top - values.bottom);
    volts(values.top);
    volts(values.bottom);
    *at++ = values.clippedLow || values.clippedHigh ? '1' : '0';
    *at++ = ',';
    std::strcpy(at, source);
    reply(text);
}

bool ScpiInstrument::pinCurrentWave() {
    return scope_->borrowRawRecord(*wave_) || scope_->copyRawRecord(*wave_);
}

char *ScpiInstrument::formatCalibrationProfile(char *begin, bool zero) const {
    constexpr auto Ranges = FactoryCalibration::Ranges, Positions = FactoryCalibration::OffsetPoints;
    // Worst case includes commas and brackets around two rows per range.
    constexpr unsigned GainBytes = 128 + Ranges * (2 * 9 + 6);
    constexpr unsigned ZeroBytes = 160 + Ranges * (2 * (Positions * 9 + 3) + 6);
    static_assert(GainBytes <= ScopeGainProfile::MaxFileBytes && GainBytes <= MaximumMessage);
    static_assert(ZeroBytes <= ScopeZeroProfile::MaxFileBytes && ZeroBytes <= MaximumMessage);
    const auto copy = [](char *out, const char *text) {
        const auto bytes = std::strlen(text);
        std::memcpy(out, text, bytes);
        return out + bytes;
    };
    const auto &gain = scope_->gainProfile();
    const auto &offset = scope_->zeroProfile();
    const bool enabled = zero ? offset.enabled() : gain.enabled();
    auto *out = copy(begin, enabled ? "{\"schema\":1,\"enabled\":true,\"factory_crc16\":" :
                                                 "{\"schema\":1,\"enabled\":false,\"factory_crc16\":");
    out = writeNumber(out, calibration_->identity());
    out = copy(out, ",\"millivolts_per_division\":[");
    for (unsigned range = 0; range < FactoryCalibration::Ranges; ++range) {
        if (range) *out++ = ',';
        out = writeNumber(out, ScopeVoltageRanges[range]);
    }
    out = copy(out, zero ? "],\"positions\":[20,40,60,80,100,120,140],\"zero_codes\":[" : "],\"gain\":[");
    for (unsigned ch = 0; ch < FactoryCalibration::Channels; ++ch) {
        if (ch) *out++ = ',';
        *out++ = '[';
        for (unsigned range = 0; range < FactoryCalibration::Ranges; ++range) {
            if (range) *out++ = ',';
            if (!zero) out = writeRatio(out, gain.factorPpm(ch, range), 1000000);
            else {
                *out++ = '[';
                for (unsigned point = 0; point < Positions; ++point) {
                    if (point) *out++ = ',';
                    constexpr unsigned Decimal = 10000, Fraction = ScopeZeroProfile::Fraction;
                    const auto position = ScopeZeroProfile::FirstPosition + point * ScopeZeroProfile::PositionStep;
                    const int correction = offset.correctionAt(ch, range, position);
                    // Four decimal places round back to every signed Q8 correction.
                    const auto value = (unsigned(std::abs(correction)) * Decimal + Fraction / 2) / Fraction;
                    out = writeRatio(out, value, Decimal, correction < 0);
                }
                *out++ = ']';
            }
        }
        *out++ = ']';
    }
    return copy(out, "]}\n");
}


void ScpiInstrument::stopDebugOutput(DebugSession &session) {
    if (session.generatorOwned && generator_.configureOutput(false)) session.generatorOwned = false;
    if (scope_) scope_->cancelRemoteImpedance(session.impedanceRun);
    session.impedanceRun = 0;
}

void ScpiInstrument::resetDebug(DebugSession &session) {
    stopDebugOutput(session);
    session.forceRequested = false;
    session.impedanceEnabled = false;
    session.calibrationBytes = 0;
    session.capture = {};
    session.fileCount = 0;
    if (scope_ && wave_) {
        scope_->cancelForce();
        releaseWave();
    }
}

unsigned ScpiInstrument::debugRequest(DebugSession &session, uint8_t opcode, const uint8_t *request, unsigned size,
                                      uint32_t now) {
    session.lastRequestAt = now;
    auto *out = session.reply + DebugSession::HeaderBytes;
    const auto status = [&](uint8_t value) { out[0] = value; return 1u; };
    const auto le = [](uint8_t *at, uint32_t value, unsigned bytes = 4) {
        for (unsigned i = 0; i < bytes; ++i) at[i] = uint8_t(value >> (i * 8));
    };
    const auto get = [](const uint8_t *at, unsigned bytes = 4) {
        uint32_t value = 0;
        for (unsigned i = 0; i < bytes; ++i) value |= uint32_t(at[i]) << (i * 8);
        return value;
    };
    const auto putFloat = [&](uint8_t *at, float value) {
        uint32_t bits;
        std::memcpy(&bits, &value, sizeof bits);
        le(at, bits);
    };
    constexpr Function Functions[]{Function::Dc, Function::Ac, Function::Resistance, Function::Continuity,
        Function::Diode, Function::Capacitance, Function::CurrentDc, Function::CurrentAc, Function::Temperature};
    constexpr GeneratorWave Waves[]{GeneratorWave::Sine, GeneratorWave::Square, GeneratorWave::Triangle,
        GeneratorWave::Sawtooth};
    constexpr AwgStorage::DataFolder Folders[]{AwgStorage::DataFolder::Logs, AwgStorage::DataFolder::Screenshots,
        AwgStorage::DataFolder::Captures};
    const bool impedance = scope_ && scope_->impedanceMode();
    const unsigned mode = session.impedanceEnabled && impedance ? 3 :
        generator_.active() ? 2 : scope_ && scope_->active() ? 1 : 0;
    const char *identity = "CarlOSC ZT703S " CARLOSC_VERSION;
    const auto meterRecord = [&](uint8_t *at) {
        const auto reading = meter_->display(now);
        auto function = meter_->changing() || reading.state == ReadingState::Waiting ? meter_->selected() : reading.function;
        if (function == Function::MillivoltsDc) function = Function::Dc;
        if (function == Function::MillivoltsAc) function = Function::Ac;
        if (function == Function::MilliampsDc) function = Function::CurrentDc;
        if (function == Function::MilliampsAc) function = Function::CurrentAc;
        const auto found = std::find(std::begin(Functions), std::end(Functions), function);
        const bool valid = found != std::end(Functions) && meter_->live(now) && !meter_->changing();
        const bool relative = meter_->relative() || reading.chipRelative;
        float value = float(reading.counts);
        if (function == Function::Temperature)
            value = celsiusTenthsFromDisplay(reading.unit, reading.counts, relative) * .1f + (relative ? 0.f : 273.15f);
        else {
            for (auto exponent = meterUnitExponent(reading.unit) - reading.decimals; exponent < 0; ++exponent)
                value *= .1f;
            for (auto exponent = meterUnitExponent(reading.unit) - reading.decimals; exponent > 0; --exponent)
                value *= 10.f;
        }
        putFloat(at, valid && reading.state == ReadingState::Number ? value : 0);
        at[4] = found == std::end(Functions) ? 0 : uint8_t(found - std::begin(Functions));
        at[5] = !valid || reading.state == ReadingState::Waiting ? 1 : reading.state == ReadingState::Overload ? 2 : 0;
        at[6] = uint8_t(meter_->functionLockedByHold(now) | (unsigned(relative) << 1));
        return 7u;
    };
    const auto copyText = [](char *at, const char *text) {
        const auto bytes = std::strlen(text);
        std::memcpy(at, text, bytes);
        return at + bytes;
    };
    if (opcode == 1 && !size) return unsigned(copyText(reinterpret_cast<char *>(out), identity) - reinterpret_cast<char *>(out));
    if (opcode == 2 && !size && meter_) return meterRecord(out);
    if (opcode == 3 && !size && meter_) {
        out[0] = uint8_t(mode);
        out[1] = 0;
        if (mode == 0) return 2 + meterRecord(out + 2);
        if (mode == 3) return 2;
        if (mode == 2) {
            out[1] = uint8_t(generator_.outputRunning());
            putFloat(out + 2, generator_.milliHz() * .001f);
            out[6] = uint8_t((generator_.high() * 100 + 2047) / 4095);
            const auto found = std::find(std::begin(Waves), std::end(Waves), generator_.wave());
            out[7] = found == std::end(Waves) ? 0 : uint8_t(found - std::begin(Waves));
            return 8;
        }
        const auto mask = scope_->displayedChannels();
        const auto channel = scope_->firstDisplayedChannel();
        const bool dual = mask == 3;
        const unsigned scaleChannel = dual ? scope_->selectedChannel() : channel;
        const int scale = scope_->tipUnitsPerDiv(scaleChannel);
        out[1] = uint8_t(unsigned(!scope_->running()) | (unsigned(dual) << 1) | (unsigned(mask == 2) << 2));
        le(out + 2, uint32_t(scope_->nanosecondsPerDiv()));
        le(out + 6, unsigned(std::max(scale, 1)));
        const auto triggerMode = scope_->triggerMode();
        out[10] = uint8_t(triggerMode);
        out[11] = uint8_t(scope_->triggerChannel());
        out[12] = uint8_t(!scope_->rising());
        const bool single = triggerMode == Scope::TriggerMode::Single;
        const bool forced = session.forceRequested && wave_ && wave_->count && !scope_->forcePending();
        if (forced) session.forceRequested = false;
        out[13] = forced ? 6 : !scope_->running() ? (single ? (scope_->count() ? 5 : 4) : 3)
            : scope_->forcePending() ? 0 : scope_->triggered() ? 2
            : triggerMode == Scope::TriggerMode::Auto && scope_->count() ? 1 : 0;
        int level = 0;
        scope_->remoteTriggerLevel(Scope::TriggerField::Level, level);
        le(out + 14, uint32_t(level));
        out[18] = uint8_t(scope_->pretrigger());
        constexpr unsigned Points = 256;
        const int window = scope_->viewSamples();
        const int origin = scope_->viewStart(window);
        const int first = std::max(0, origin);
        const int span = std::min(origin + window, int(scope_->count())) - first;
        if (span < 2 ||
            !scope_->voltage(channel) || (dual && !scope_->voltage(1)) || scale <= 0) return 19;
        if (span != window || scope_->zoomed()) {
            const auto timebase = uint64_t(scope_->periodNs()) * unsigned(span - 1) / 10;
            le(out + 2, uint32_t(std::clamp<uint64_t>(timebase, 1, UINT32_MAX)));
            if (scope_->triggered())
                out[18] = uint8_t(std::clamp((scope_->edgeIndex() - first) * 100 / (span - 1), 0, 100));
        }
        auto *samples = out + 19;
        for (unsigned ch = channel; ch <= (dual ? 1u : channel); ++ch) {
            for (unsigned i = 0; i < Points; ++i) {
                const auto index = unsigned(first) + unsigned(span - 1) * i / (Points - 1);
                const int64_t tip = int64_t(scope_->sample(index, ch)) * scope_->probeScale(ch);
                *samples++ = uint8_t(int8_t(std::clamp<int64_t>(tip * 127 / (4ll * scale), -127, 127)));
            }
        }
        return unsigned(samples - out);
    }
    if (opcode >= 5 && opcode <= 12) {
        if (!remoteAllowed_) return status(1);
        bool ok = false;
        if (opcode == 5 && size == 1) {
            if (scope_ && meter_ && request[0] <= 3 && (impedance || request[0] == 3)) {
                ok = (request[0] < 3 || session.impedanceEnabled) &&
                    selectInstrument(InstrumentScreen(request[0]), *meter_, *scope_, generator_, now);
                if (ok) releaseWave();
            } else ok = selectMode(request[0]);
            if (ok && request[0] != 1) session.forceRequested = false;
        }
        if (opcode == 6 && size == 1 && mode == 2 && request[0] <= 1) {
            ok = generator_.configureOutput(request[0] != 0);
            if (ok) session.generatorOwned = request[0] != 0;
        }
        if (opcode == 7 && size == 6 && mode == 2 && request[4] <= 100 && request[5] < std::size(Waves)) {
            const auto bits = get(request);
            float hz;
            std::memcpy(&hz, &bits, sizeof hz);
            if (hz >= .000999f && hz <= 1000000.f && !generator_.remoteBusy()) {
                const auto oldWave = generator_.wave();
                const auto oldFrequency = generator_.milliHz();
                ok = generator_.configureWave(Waves[request[5]]) &&
                     generator_.configureFrequency(uint32_t(hz * 1000.f + .5f)) &&
                     generator_.configureCodes(0, (unsigned(request[4]) * 4095 + 50) / 100);
                if (!ok) {
                    generator_.configureWave(oldWave);
                    generator_.configureFrequency(oldFrequency);
                }
            }
        }
        if (opcode == 8 && size == 1 && mode == 0 && meter_ && request[0] < std::size(Functions))
            ok = meter_->configureFunction(Functions[request[0]], now);
        if (opcode == 9 && size == 1 && request[0] <= 1) {
            if (mode == 0 && meter_) ok = meter_->configureHold(request[0] != 0, now);
            if (mode == 1) ok = scope_->commandCapture(request[0] ? Scope::CaptureCommand::Stop : Scope::CaptureCommand::Run);
        }
        if (opcode == 10 && size == 8 && mode == 1) {
            const auto channel = scope_->selectedChannel();
            auto settings = scope_->channelSettings(channel);
            const auto old = settings;
            const auto timebase = get(request), volts = get(request + 4);
            const auto probe = unsigned(scope_->probeScale(channel));
            if (volts && (!probe || volts % probe)) return status(1);
            if (volts) settings.millivolts = volts / probe;
            if (settings.millivolts == old.millivolts || scope_->configureChannel(channel, settings)) {
                ok = !timebase || scope_->configureTimebase(timebase);
                if (!ok && settings.millivolts != old.millivolts) scope_->configureChannel(channel, old);
            }
        }
        if (opcode == 11 && size == 8 && mode == 1 && request[0] <= 2 && request[1] < scope_->channels() &&
            request[2] <= 1 && request[3] <= 100) {
            const auto oldMode = scope_->triggerMode();
            const auto oldChannel = scope_->triggerChannel();
            const auto oldRising = scope_->rising();
            const auto oldPosition = scope_->pretriggerPermille();
            ok = scope_->configureTrigger(Scope::TriggerMode(request[0]), request[1], request[2] == 0, request[3]);
            if (ok && !scope_->configureTriggerLevel(Scope::TriggerField::Level, int32_t(get(request + 4)))) {
                scope_->configureTriggerPermille(oldMode, oldChannel, oldRising, oldPosition);
                ok = false;
            }
        }
        if (opcode == 12 && size == 1 && mode == 1) {
            if (!request[0] && scope_->triggerMode() == Scope::TriggerMode::Single)
                ok = scope_->commandCapture(Scope::CaptureCommand::Single);
            if (request[0] == 1 && wave_) {
                ok = scope_->forceCapture(*wave_);
                if (ok) session.forceRequested = scope_->forcePending();
            }
        }
        if (ok && (opcode == 5 || (mode == 1 && opcode >= 9))) session.capture = {};
        return status(ok ? 0 : 1);
    }
    if (opcode == 13 && size == 2 && storage_ && recoveryFilesAllowed_) {
        const auto cursor = get(request, 2);
        if (cursor == 0) {
            session.fileCount = 0;
            session.fileListBase = (session.fileListBase + 64) & 0x7fffffc0u;
            bool anyFolder = false;
            for (unsigned kind = 0; kind < std::size(Folders); ++kind) {
                if (storage_->beginRemoteCatalog(Folders[kind])) continue;
                anyFolder = true;
                while (session.fileCount < std::size(session.files)) {
                    const char *name;
                    uint32_t bytes;
                    if (storage_->nextRemoteCatalog(name, bytes) != AwgStorage::SavedRead::Item) break;
                    if (!name || std::strlen(name) >= sizeof session.files[0].name) continue;
                    auto &file = session.files[session.fileCount++];
                    file.kind = uint8_t(kind);
                    file.bytes = bytes;
                    file.stamp = storage_->remoteFileStamp();
                    std::strcpy(file.name, name);
                }
                storage_->closeRemoteRead();
            }
            if (!anyFolder) return status(1);
        }
        if (cursor > session.fileCount) return status(2);
        out[0] = out[3] = 0;
        unsigned index = cursor, used = 4;
        for (; index < session.fileCount; ++index) {
            const auto &file = session.files[index];
            const auto length = unsigned(std::strlen(file.name));
            if (used + 10 + length > DebugSession::MaxPayload) break;
            le(out + used, session.fileListBase + index + 1);
            out[used + 4] = file.kind;
            le(out + used + 5, file.bytes);
            out[used + 9] = uint8_t(length);
            std::memcpy(out + used + 10, file.name, length);
            used += 10 + length;
            ++out[3];
        }
        le(out + 1, index == session.fileCount ? 0xffff : index, 2);
        return used;
    }
    if (opcode == 14 && size == 10) {
        const auto id = get(request), offset = get(request + 4), count = get(request + 8, 2);
        if (!id || !count || count > DebugSession::MaxPayload - 9) return status(2);
        if (id == session.calibrationId && session.calibrationBytes) {
            if (offset > session.calibrationBytes || count > session.calibrationBytes - offset) return status(2);
            std::memcpy(out + 9, session.calibration + offset, count);
        } else {
            if (!storage_ || !recoveryFilesAllowed_) return status(1);
            if (id <= session.fileListBase || id - session.fileListBase > session.fileCount) return status(2);
            const auto &file = session.files[id - session.fileListBase - 1];
            if (offset > file.bytes || count > file.bytes - offset) return status(2);
            uint32_t bytes;
            const int result = storage_->openRemoteFile(Folders[file.kind], file.name, bytes);
            if (result) return status(result == -256 ? 2 : 1);
            const bool ok = bytes == file.bytes && storage_->remoteFileStamp() == file.stamp &&
                storage_->seekRemoteFile(offset) && storage_->readRemoteFile(out + 9, count) == count;
            storage_->closeRemoteRead();
            if (!ok) return status(2);
        }
        out[0] = 0;
        le(out + 1, id);
        le(out + 5, offset);
        return 9 + count;
    }
    if (opcode == 15 && !size && calibration_ && scope_) {
        constexpr unsigned MaxProfileBytes = 128 + FactoryCalibration::Ranges * (2 * 9 + 6)
            + 160 + FactoryCalibration::Ranges * (2 * (FactoryCalibration::OffsetPoints * 9 + 3) + 6);
        static_assert(MaxProfileBytes + 256 <= sizeof session.calibration);
        auto *at = copyText(session.calibration, "{\"schema\":1,\"identity\":\"");
        at = copyText(at, identity);
        at = copyText(at, "\",\"factory\":{\"crc16\":");
        at = writeNumber(at, calibration_->identity());
        at = copyText(at, "},\"profiles\":{\"gain\":{\"active\":");
        at = copyText(at, scope_->gainProfileActive() ? "true,\"profile\":" : "false,\"profile\":");
        at = formatCalibrationProfile(at, false);
        at = copyText(at, "},\"zero\":{\"active\":");
        at = copyText(at, scope_->zeroProfileActive() ? "true,\"profile\":" : "false,\"profile\":");
        at = formatCalibrationProfile(at, true);
        at = copyText(at, "}}}\n");
        session.calibrationBytes = unsigned(at - session.calibration);
        if (++session.calibrationId < 0x80000000u) session.calibrationId = 0x80000000u;
        out[0] = 0;
        le(out + 1, session.calibrationId);
        le(out + 5, session.calibrationBytes);
        return 9;
    }
    if (opcode == 0x11 && !size && mode == 1) {
        if (!session.capture.begin(*scope_)) return status(1);
        out[0] = 0;
        le(out + 1, session.capture.size());
        return 5;
    }
    if (opcode == 0x12 && size == 6) {
        if (mode != 1 || !session.capture.matches(*scope_)) {
            session.capture = {};
            return status(2);
        }
        const unsigned offset = get(request), count = get(request + 4, 2);
        if (offset != session.capture.offset() || !count || count > DebugSession::MaxPayload - 5 ||
            count > session.capture.size() - offset) return status(2);
        if (!session.capture.prepare(*scope_)) return status(3);
        if (session.capture.read(*scope_, reinterpret_cast<char *>(out + 5), count) != count) return status(2);
        out[0] = 0;
        le(out + 1, offset);
        return 5 + count;
    }
    if (opcode == 0x13 && size == 14) {
        if (mode != 3 || !remoteAllowed_ || request[13] > 1 ||
            !scope_->startRemoteImpedance(generator_, get(request), get(request + 4), get(request + 8),
                                          request[12], request[13] != 0)) return status(1);
        session.impedanceRun = scope_->impedanceRunId();
        return status(0);
    }
    if (opcode == 0x14 && !size) {
        if (!scope_ || !meter_ || !meter_->instrumentAvailable(InstrumentScreen::Impedance) || !generator_.available())
            return status(1);
        session.impedanceEnabled = true;
        if (!impedance) return status(0);
        out[0] = 0;
        out[1] = uint8_t(scope_->sweepState());
        out[2] = uint8_t(unsigned(scope_->sweepRunning()) |
            (unsigned(session.impedanceRun && session.impedanceRun == scope_->impedanceRunId() &&
                      !scope_->impedanceCalibrating()) << 1));
        out[3] = uint8_t(scope_->impedanceResultSource());
        le(out + 4, scope_->impedanceRunId());
        out[8] = uint8_t(scope_->impedanceAttemptCount());
        unsigned used = 9;
        for (unsigned i = 0; i < out[8]; ++i) {
            const auto point = scope_->impedanceAttempt(i);
            le(out + used, point.frequencyMilliHz);
            putFloat(out + used + 4, float(point.value.esrOhms));
            constexpr double TwoPi = 6.2831853071795864769;
            putFloat(out + used + 8, float(TwoPi * (point.frequencyMilliHz / 1000.0) * point.value.inductanceHenries));
            out[used + 12] = uint8_t(point.status == TransferStatus::Ready && !point.value.valid ? 10 : unsigned(point.status));
            out[used + 13] = uint8_t(point.calibrated);
            used += 14;
        }
        return used;
    }
    if (opcode == 0x15 && !size)
        return status(scope_ && scope_->cancelRemoteImpedance(session.impedanceRun) ? 0 : 1);
    if (opcode == 0x16 && size == 20) {
        if (mode != 1 || get(request) != scope_->recordRevision() || !session.capture.matches(*scope_))
            return status(2);
        const unsigned cursor = get(request + 4), baud = get(request + 8);
        const unsigned protocol = request[12], input = request[13], spiMode = request[14], bits = request[15];
        const unsigned options = request[16], parity = request[17], stop = request[18], gap = request[19];
        if (protocol > unsigned(SerialProtocol::Spi) || input > 1 || options > 1 ||
            (protocol == unsigned(SerialProtocol::Uart) &&
             (baud < 50 || baud > 2000000 || bits < 5 || bits > 9 ||
              parity >= unsigned(SerialParity::Count) || stop < 2 || stop > 4)) ||
            (protocol == unsigned(SerialProtocol::Spi) &&
             (spiMode > 3 || bits < 4 || bits > 16 || !gap || gap >= SerialSettings::SpiGapCount)))
            return status(1);
        SerialSettings settings;
        settings.protocol = SerialProtocol(protocol);
        settings.channel = input;
        settings.swap = settings.spiSwap = input != 0;
        settings.customBaud = baud;
        settings.spiMode = spiMode;
        settings.bits = settings.spiBits = bits;
        settings.inverted = options != 0;
        settings.spiMsb = options == 0;
        settings.parity = SerialParity(parity);
        settings.stopHalves = stop;
        settings.spiGapIndex = gap;
        auto &events = session.decoder;
        if (!scope_->decodeHeldCapture(events, settings, cursor)) return status(2);
        const unsigned next = events.truncated
            ? (settings.protocol == SerialProtocol::Uart ? events.uartResumeSample : cursor + events.count)
            : UINT32_MAX;
        if (next != UINT32_MAX && next <= cursor) return status(1);
        out[0] = 0;
        le(out + 1, next);
        out[5] = uint8_t(events.count);
        out[6] = uint8_t(unsigned(events.slow) | (unsigned(events.missingInput) << 1) |
            (unsigned(events.needsCalibration) << 2) | (unsigned(events.needsDc) << 3));
        unsigned used = 7;
        static_assert(7 + 10 * SerialEvents::Capacity <= DebugSession::MaxPayload);
        for (unsigned i = 0; i < events.count; ++i) {
            const auto &event = events.events[i];
            le(out + used, event.sample);
            out[used + 4] = uint8_t(event.kind);
            out[used + 5] = event.flags;
            le(out + used + 6, event.value, 2);
            le(out + used + 8, event.detail, 2);
            used += 10;
        }
        return used;
    }
    if (opcode == 16 && !size && timing_) {
        auto *begin = reinterpret_cast<char *>(out);
        auto *at = copyText(begin, "{\"schema\":1,\"uptime_ms\":");
        at = writeNumber(at, now);
        const auto field = [&](const char *name, uint32_t value) {
            at = writeNumber(copyText(at, name), value);
        };
        field(",\"cpu_hz\":", timing_->coreHz);
        field(",\"meter_packets\":", timing_->meterPackets);
        field(",\"meter_late_packets\":", timing_->meterLatePackets);
        field(",\"scope_records\":", timing_->scopeRecords);
        field(",\"lcd_frames\":", timing_->latchedFrames);
        field(",\"dma_faults\":", timing_->dmaFaults);
        field(",\"dma_dropped_blocks\":", timing_->dmaDroppedBlocks);
        field(",\"adc_timer_hz\":", timing_->adcTimerHz);
        field(",\"adc_timer_ticks\":", timing_->adcTimerTicks);
        field(",\"adc_record_depth\":", timing_->adcRecordDepth);
        field(",\"generator_faults\":", generator_.outputFaultCount());
        if (bootTiming_ && bootTiming_->has(BootTiming::Display)) field(",\"boot_display_ms\":", bootTiming_->at[BootTiming::Display]);
        at = copyText(at, "}");
        return unsigned(at - begin);
    }
    return status(1);
}

void ScpiInstrument::measureDcCalibration() {
    const auto samples = wave_->packed();
    const unsigned count = wave_->count, half = count / 2, ch = waveChannel_;
    const unsigned end = std::min(gainAt_ + 512, count);
    for (; gainAt_ < end; ++gainAt_) {
        const int code = int8_t(samples.raw(gainAt_) >> (8 * ch));
        if (code <= -125 || code >= 125) return queryError(-230);
        gainSum_[gainAt_ >= half] += code;
        gainSquares_ += unsigned(code * code);
    }
    if (end != count) return;
    const int32_t sum = gainSum_[0] + gainSum_[1];
    if (unsigned(std::abs(gainSum_[0] - gainSum_[1])) > half ||
        int64_t(gainSquares_) * count - int64_t(sum) * sum > 9 * int64_t(count) * count) return queryError(-230);
    const bool ground = waveQuery_ == WaveQuery::GainGround;
    if (ground && std::abs(int64_t(sum) * ScopeZeroProfile::Fraction - int64_t(wave_->zero[ch]) * count) >
                      int64_t(40 * ScopeZeroProfile::Fraction) * count) return queryError(-230);
    if (!calibrationSeries_.samples) {
        calibrationSeries_.minimumSum = calibrationSeries_.maximumSum = sum;
    } else {
        calibrationSeries_.minimumSum = std::min(calibrationSeries_.minimumSum, sum);
        calibrationSeries_.maximumSum = std::max(calibrationSeries_.maximumSum, sum);
        if (unsigned(calibrationSeries_.maximumSum - calibrationSeries_.minimumSum) > count) return queryError(-230);
    }
    calibrationSeries_.samples += count;
    calibrationSeries_.sum += sum;
    calibrationSeries_.endUs = wave_->timestampUs + calibrationSeries_.durationUs;
    if (calibrationSeries_.samples < Scope::MaximumDepth) {
        refreshWave();
        waiting_ = Waiting::Waveform;
        return;
    }
    if (waveQuery_ == WaveQuery::ZeroMeasure) {
        constexpr auto fraction = ScopeZeroProfile::Fraction;
        const int nominal = ScopeZeroProfile::factoryZero(wave_->analogPosition[ch], calibration_->acquisitionGain(ch));
        const int length = int(calibrationSeries_.samples);
        const int64_t raw = int64_t(calibrationSeries_.sum) * fraction;
        const int64_t residual = raw - int64_t(nominal) * length;
        if (std::abs(residual) > int64_t(ScopeZeroProfile::Maximum) * length) return queryError(-222);
        zeroCandidateQ8_ = int16_t((residual + (residual < 0 ? -length / 2 : length / 2)) / length);
        zeroCandidateValid_ = true;
        calibrationSequence_ = wave_->sequence;
        char text[48];
        auto *out = writeNumber(text, calibrationSequence_);
        *out++ = ',';
        out = writeRatio(out, unsigned(std::abs(zeroCandidateQ8_)), fraction, zeroCandidateQ8_ < 0);
        *out++ = '\n';
        *out = 0;
        return reply(text);
    }
    if (ground) {
        gainGround_ = {calibrationSeries_.setup, calibrationSeries_.endUs, wave_->sequence, calibrationSeries_.sum, true};
        return number(wave_->sequence);
    }
    // Capture gain is in millivolts per 3200 codes. The reference is in microvolts.
    const auto factoryGain = calibration_->acquisitionGain(ch) * gainGround_.setup.range;
    const double expected = double(gainReferenceUv_) * 16 / (5.0 * factoryGain * gainGround_.setup.probe);
    const double observed = double(calibrationSeries_.sum - gainGround_.sum) / calibrationSeries_.samples;
    if (std::abs(expected) < 40 || std::abs(expected) > 110 || std::abs(observed) < 40 ||
        (expected < 0) != (observed < 0)) return queryError(-222);
    const double factor = expected / observed;
    if (factor < 0.8 || factor > 1.25) return queryError(-222);
    calibrationSequence_ = wave_->sequence;
    gainCandidatePpm_ = unsigned(factor * 1000000 + 0.5);
    numbers({calibrationSequence_, gainCandidatePpm_});
}

void ScpiInstrument::waveform(WaveQuery query) {
    const bool measuringZero = query == WaveQuery::ZeroMeasure;
    const bool measuringDc = measuringZero || query == WaveQuery::GainGround || query == WaveQuery::GainReference;
    const bool collectingDc = measuringDc && calibrationSeries_.samples;
    if (collectingDc) {
        if (!scope_->active() || !scope_->running() || scope_->triggerRevision() != calibrationRevision_) return queryError(-221);
        if (now_ - calibrationSeries_.startMs >= calibrationSeries_.timeoutMs) return queryError(-230);
    }
    const bool combined = query == WaveQuery::Frame || query == WaveQuery::Envelope || query == WaveQuery::View;
    const bool needsNew = refreshWavePending_ && scope_->running() && scope_->recordRevision() == waveAfter_;
    if (!wave_->count && (singleOperation_ || autoOperation_ || scope_->forcePending() || needsNew || !pinCurrentWave())) {
        if (!scope_->active() || scope_->input() == Scope::Input::Fault) return queryError(-230);
        const bool waitForRecord = scope_->acquiring() && (combined || needsNew || singleOperation_ || scope_->forcePending());
        if (waiting_ != Waiting::Waveform) {
            waveTimeoutMs_ = 1000 + (waitForRecord ? captureDurationMs() : 0);
            waveQuery_ = query;
            requestedAt_ = now_;
            waiting_ = Waiting::Waveform;
        } else if (!collectingDc && now_ - requestedAt_ >= waveTimeoutMs_) {
            if (waitForRecord) waveTimeoutMs_ = std::max(waveTimeoutMs_, captureDurationMs() + 1000);
            if (now_ - requestedAt_ >= waveTimeoutMs_) queryError(-230);
        }
        return;
    }
    refreshWavePending_ = false;
    if (measuringDc) {
        const unsigned ch = waveChannel_, depth = wave_->count, position = wave_->analogPosition[ch];
        const bool shortCapture = depth < Scope::MaximumDepth;
        if (!scope_->active() || !calibration_->hasScale(ch) || depth < 128 || Scope::MaximumDepth % depth ||
            !(wave_->channels & (1u << ch)) || wave_->interleaved || wave_->acCoupled[ch] ||
            (measuringZero ? !ScopeZeroProfile::calibrationPosition(position) || (pwmProfile_ && pwmProfile_->enabled()) :
                             position != FactoryCalibration::CenterPosition) ||
            !wave_->gain[ch] || !wave_->probe[ch] || !wave_->millivoltsPerDiv[ch] ||
            (shortCapture && (!scope_->running() || !wave_->captureTimerStamped || !wave_->period.ticks || !wave_->period.hz)))
            return queryError(-221);

        const DcCalibrationSetup setup{wave_->period, ch, wave_->gain[ch], wave_->probe[ch], wave_->millivoltsPerDiv[ch],
                                     depth, position, wave_->zero[ch], calibration_->identity()};
        if (query == WaveQuery::GainReference && (gainGround_.setup != setup || wave_->sequence == gainGround_.sequence))
            return queryError(-221);
        if (collectingDc && calibrationSeries_.setup != setup) return queryError(-221);
        if (shortCapture) {
            const auto previousEnd = collectingDc ? calibrationSeries_.endUs :
                                     query == WaveQuery::GainReference ? gainGround_.endUs : 0;
            if (previousEnd && wave_->timestampUs <= previousEnd) {
                // Rolling records can overlap even when their sequence changed.
                if (!collectingDc) return queryError(-221);
                refreshWave();
                waiting_ = Waiting::Waveform;
                return;
            }
        }
        if (!collectingDc) {
            calibrationSeries_.setup = setup;
            calibrationSeries_.startMs = now_;
            if (shortCapture) {
                // Round up the duration between the first and last sample.
                const uint64_t ticks = uint64_t(depth - 1) * setup.period.ticks;
                const auto hz = setup.period.hz;
                calibrationSeries_.durationUs = ticks / hz * 1000000 + (ticks % hz * 1000000 + hz - 1) / hz;
                const auto expectedMs = (calibrationSeries_.durationUs / 1000) * (Scope::MaximumDepth / depth);
                calibrationSeries_.timeoutMs = uint32_t(std::clamp<uint64_t>(2 * expectedMs + 2000, 10000, 120000));
            }
            calibrationRevision_ = scope_->triggerRevision();
        }
        gainAt_ = 0;
        gainSum_[0] = gainSum_[1] = gainSquares_ = 0;
        waveQuery_ = query;
        waiting_ = Waiting::DcCalibration;
        return;
    }
    if (query == WaveQuery::Sequence) return number(wave_->sequence);
    if (query == WaveQuery::Timing) return number(0); // The exported period comes from the acquisition clock plan.
    if (query == WaveQuery::Event) return queryError(-230); // Capture does not latch a comparator event.
    if (query == WaveQuery::Stamp) {
        if (!wave_->captureTimerStamped) return queryError(-230);
        if (timing_) {
            const uint32_t count = timing_->scopeLatencyUs.count;
            for (unsigned i = 0; i < std::min<uint32_t>(count, CarlOscTiming::FrameHistory); ++i) {
                const auto &frame = timing_->scopeFrames[(count - i) % CarlOscTiming::FrameHistory];
                if (frame.sequence == wave_->sequence && frame.sourceUs == wave_->captureEndUs)
                    return numbers({wave_->sequence, wave_->captureEndMs, wave_->captureEndUs, 1, frame.submitUs, frame.latchUs});
            }
        }
        return numbers({wave_->sequence, wave_->captureEndMs, wave_->captureEndUs, 0, 0, 0});
    }
    if (query == WaveQuery::Position) return numbers({wave_->sequence, wave_->analogPosition[0], wave_->analogPosition[1]});
    if (query == WaveQuery::Scale) return numbers({wave_->sequence, wave_->millivoltsPerDiv[0], wave_->millivoltsPerDiv[1]});
    if (query == WaveQuery::Probe) return numbers({wave_->sequence, wave_->probe[0], wave_->probe[1]});
    if (query == WaveQuery::Coupling) return numbers({wave_->sequence, wave_->acCoupled[0], wave_->acCoupled[1]});
    if (query == WaveQuery::Interleave) return numbers({wave_->sequence, wave_->interleaved});
    if (query == WaveQuery::InterleaveGain) {
        if (!wave_->interleaved) return queryError(-230);
        return numbers({wave_->sequence, wave_->interleaveGainPpm});
    }
    if (query == WaveQuery::InterleaveFir) {
        if (!wave_->interleaved) return queryError(-230);
        return numbers({wave_->sequence, wave_->interleaveFir});
    }
    if (query == WaveQuery::InterleaveSkew) {
        if (!wave_->interleaved) return queryError(-230);
        char text[32];
        auto *out = writeNumber(text, wave_->sequence);
        *out++ = ',';
        if (wave_->interleaveSkewPs < 0) *out++ = '-';
        out = writeNumber(out, unsigned(std::abs(wave_->interleaveSkewPs)));
        *out++ = '\n';
        *out = 0;
        return reply(text);
    }
    if (query == WaveQuery::InterleaveOffset) {
        if (!wave_->interleaved) return queryError(-230);
        char text[32];
        auto *out = writeNumber(text, wave_->sequence);
        *out++ = ',';
        *out++ = wave_->interleaveHighFirst ? '1' : '0';
        *out++ = ',';
        *out++ = wave_->interleaveCalibrated ? '1' : '0';
        *out++ = ',';
        if (wave_->interleaveShift < 0) *out++ = '-';
        out = writeNumber(out, unsigned(std::abs(int(wave_->interleaveShift))));
        *out++ = '\n';
        *out = 0;
        return reply(text);
    }
    if (query == WaveQuery::Key) {
        char text[80];
        char *at = text;
        for (const uint64_t value : {uint64_t(wave_->generation), uint64_t(wave_->sequence),
                                     wave_->timestampUs, uint64_t(0), uint64_t(wave_->count)}) {
            at = writeNumber(at, value);
            *at++ = ',';
        }
        at = writeFingerprint(at, wave_->fingerprint);
        *at++ = '\n';
        *at = 0;
        return reply(text);
    }
    if (query == WaveQuery::Stop) return number(wave_->count);
    unsigned shown = wave_->channels & (combined ? 3u : 1u << waveChannel_);
    for (unsigned ch = 0; ch < 2; ++ch)
        if (!wave_->gain[ch]) shown &= ~(1u << ch);
    if (!shown || !wave_->period.hz || !wave_->period.ticks) return queryError(-230);

    const bool envelope = query == WaveQuery::Envelope;
    const bool reduced = envelope || query == WaveQuery::View;
    const bool whole = envelope || (query == WaveQuery::Measure && measureWholeRecord_);
    const unsigned start = whole ? 1 : waveStart_;
    const unsigned end = !whole && waveStop_ ? waveStop_ : wave_->count;
    if (start > end || end > wave_->count) return queryError(-222);
    const unsigned first = start - 1;
    const unsigned length = end - first;
    if (query == WaveQuery::Measure) {
        waiting_ = Waiting::Measurements;
        snapshotPhase_ = SnapshotPhase::Samples;
        snapshotMeasurements_.begin(waveChannel_, first, end, !measureWholeRecord_);
        return;
    }
    const unsigned limit = reduced ? waveBuckets_ : wavePoints_;
    const unsigned stride = limit ? (length + limit - 1) / limit : 1;
    const unsigned points = (length + stride - 1) / stride;
    const bool peak = reduced || (peakMode_ && wavePoints_);
    const unsigned lanes = shown == 3 ? 2 : 1;
    const unsigned payload = lanes * points * (peak ? 2 : 1);

    char text[320];
    if (query == WaveQuery::Preamble) {
        *wavePreamble(text, waveChannel_, first, stride, points, peak) = 0;
        preambleChannels_ |= 1u << waveChannel_;
        return reply(text);
    }
    if (combined) {
        auto *const metadata = text + 11;
        auto *at = writeNumber(metadata, wave_->sequence);
        *at++ = ',';
        *at++ = char('0' + lanes);
        *at++ = '\n';
        for (unsigned ch = 0; ch < 2; ++ch) {
            if (!(shown & (1u << ch))) continue;
            std::memcpy(at, "CHAN", 4);
            at += 4;
            *at++ = char('1' + ch);
            *at++ = ',';
            at = wavePreamble(at, ch, first, stride, points, peak);
        }
        *at = 0;
        text[0] = '#';
        text[1] = '9';
        writeNumber(text + 2, payload + unsigned(at - metadata), 9);
        preambleChannels_ = shown;
    } else {
        auto *at = writeNumber(text + 2, payload);
        text[0] = '#';
        text[1] = char('0' + (at - (text + 2)));
        *at = 0;
    }
    reply(text);
    waveFirst_ = first;
    waveEnd_ = end;
    waveStride_ = stride;
    waveBytes_ = payload + 1;
    peakOutput_ = peak;
    previewOutput_ = query == WaveQuery::View;
    // A staged preview can write directly to each channel's part of the reply.
    previewChannelBytes_ = previewOutput_ && lanes == 2 ? 2 * points : 0;
    waveRemainingChannels_ = previewChannelBytes_ ? 1 : shown;
    peakLow_ = 0xffff;
    peakHigh_ = 0;
    nextWaveChannel();
}

void ScpiInstrument::fillPeak() {
    // Stage at most one small slice of the pinned record per foreground pass.
    // USB packet assembly consumes only prepared bytes inside its critical section.
    auto *const stage = previewOutput_ ? previewStage_ : binaryStage_;
    const unsigned capacity = previewOutput_ ? sizeof previewStage_ : sizeof binaryStage_;
    const unsigned channelBytes = previewOutput_ ? previewChannelBytes_ : 0;
    if (peakAt_) {
        peakEnd_ -= peakAt_;
        std::memmove(stage, stage + peakAt_, peakEnd_);
        peakAt_ = 0;
    }
    constexpr unsigned Slice = 512;
    const auto samples = wave_->packed();
    unsigned budget = Slice;
    if (waveStride_ == 1) {
        while (waveIndex_ < waveEnd_ && budget && peakEnd_ + 2 <= capacity - channelBytes) {
            // A one-sample bucket repeats its code. Stage a contiguous run at once.
            const auto points = std::min({budget, waveEnd_ - waveIndex_, (capacity - channelBytes - peakEnd_) / 2});
            const auto slice = samples.slice(waveIndex_, points);
            const auto copy = [&](const uint16_t *pairs, unsigned length, unsigned at) {
                auto *out = stage + at;
                if (channelBytes) {
                    auto *other = out + channelBytes;
                    for (unsigned i = 0; i < length; ++i) {
                        const auto pair = pairs[i] ^ 0x8080u;
                        out[2 * i] = out[2 * i + 1] = uint8_t(pair);
                        other[2 * i] = other[2 * i + 1] = uint8_t(pair >> 8);
                    }
                } else {
                    const auto shift = waveOutputChannel_ * 8;
                    for (unsigned i = 0; i < length; ++i)
                        out[2 * i] = out[2 * i + 1] = uint8_t((pairs[i] >> shift) ^ 128u);
                }
            };
            copy(slice.head, slice.headCount, peakEnd_);
            if (slice.headCount < points) copy(slice.wrap, points - slice.headCount, peakEnd_ + 2 * slice.headCount);
            waveIndex_ += points;
            peakEnd_ += 2 * points;
            budget -= points;
            if (waveIndex_ == waveEnd_ && waveRemainingChannels_) nextWaveChannel();
        }
    } else while (waveIndex_ < waveEnd_ && budget && peakEnd_ + 2 <= capacity - channelBytes) {
        const unsigned limit = std::min(bucketEnd_, waveIndex_ + budget);
        budget -= limit - waveIndex_;
        if (limit - waveIndex_ >= 16) {
            // The scope's packed extrema scan can reduce two samples per word.
            const unsigned channels = channelBytes ? 3 : 1u << waveOutputChannel_;
            PackedAdcRecord::Bounds extrema[2];
            samples.bounds(channels, waveIndex_, limit, extrema);
            const auto &first = extrema[channelBytes ? 0 : waveOutputChannel_];
            const auto low = uint32_t(first.minimum + 128), high = uint32_t(first.maximum + 128);
            if (channelBytes) {
                peakLow_ = std::min(peakLow_ & 255u, low) |
                           (std::min(peakLow_ >> 8, uint32_t(extrema[1].minimum + 128)) << 8);
                peakHigh_ = std::max(peakHigh_ & 255u, high) |
                            (std::max(peakHigh_ >> 8, uint32_t(extrema[1].maximum + 128)) << 8);
            } else {
                peakLow_ = std::min(peakLow_, low);
                peakHigh_ = std::max(peakHigh_, high);
            }
        }
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
        else if (waveStride_ == 2 && limit - waveIndex_ == 2) {
            // A complete two-sample bucket needs just one comparison per lane.
            const auto slice = samples.slice(waveIndex_, 2);
            const uint32_t first = slice.head[0] ^ 0x8080u;
            const uint32_t second = (slice.headCount == 2 ? slice.head[1] : slice.wrap[0]) ^ 0x8080u;
            uint32_t low, high;
            asm("usub8 %0, %2, %3\n\t"
                "sel %0, %3, %2\n\t"
                "sel %1, %2, %3"
                : "=&r" (low), "=r" (high) : "r" (first), "r" (second) : "cc");
            const auto shift = waveOutputChannel_ * 8;
            peakLow_ = channelBytes ? low : uint8_t(low >> shift);
            peakHigh_ = channelBytes ? high : uint8_t(high >> shift);
        }
#endif
        else {
            // Split at the ring wrap once per bucket slice, then scan each span directly.
            const auto length = limit - waveIndex_;
            const auto slice = samples.slice(waveIndex_, length);
            const auto scan = [&](auto collect) __attribute__((always_inline)) {
                for (unsigned i = 0; i < slice.headCount; ++i) collect(slice.head[i]);
                for (unsigned i = 0; i < length - slice.headCount; ++i) collect(slice.wrap[i]);
            };
            auto low = peakLow_, high = peakHigh_;
            if (channelBytes) {
                // Track independent unsigned extrema in the two ADC byte lanes.
#if !defined(__ARM_FEATURE_DSP) || !defined(__ARMEL__)
                uint32_t low1 = uint8_t(low), low2 = low >> 8, high1 = uint8_t(high), high2 = high >> 8;
#endif
                scan([&](uint32_t sample) __attribute__((always_inline)) {
                    const uint32_t pair = sample ^ 0x8080u;
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
                    uint32_t scratch;
                    asm volatile("usub8 %0, %3, %1\n\t"
                                 "sel %1, %1, %3\n\t"
                                 "usub8 %0, %3, %2\n\t"
                                 "sel %2, %3, %2"
                                 : "=&r" (scratch), "+&r" (low), "+&r" (high) : "r" (pair) : "cc");
#else
                    low1 = std::min(low1, pair & 255u);
                    low2 = std::min(low2, pair >> 8);
                    high1 = std::max(high1, pair & 255u);
                    high2 = std::max(high2, pair >> 8);
#endif
                });
#if !defined(__ARM_FEATURE_DSP) || !defined(__ARMEL__)
                low = low1 | (low2 << 8);
                high = high1 | (high2 << 8);
#endif
            } else {
                const unsigned shift = waveOutputChannel_ * 8;
                scan([&](uint16_t sample) __attribute__((always_inline)) {
                    const uint32_t code = uint8_t((sample >> shift) ^ 0x80u);
                    low = std::min(low, code);
                    high = std::max(high, code);
                });
            }
            peakLow_ = low;
            peakHigh_ = high;
        }
        waveIndex_ = limit;
        if (waveIndex_ == bucketEnd_) {
            if (channelBytes) {
                stage[channelBytes + peakEnd_] = uint8_t(peakLow_ >> 8);
                stage[channelBytes + peakEnd_ + 1] = uint8_t(peakHigh_ >> 8);
            }
            stage[peakEnd_++] = uint8_t(peakLow_);
            stage[peakEnd_++] = uint8_t(peakHigh_);
            peakLow_ = 0xffff;
            peakHigh_ = 0;
            bucketEnd_ = std::min(waveEnd_, waveIndex_ + waveStride_);
            if (waveIndex_ == waveEnd_ && waveRemainingChannels_) nextWaveChannel();
        }
    }
    if (waveIndex_ == waveEnd_ && peakEnd_ + channelBytes < capacity) {
        peakEnd_ += channelBytes;
        stage[peakEnd_++] = '\n';
        peakDone_ = true;
        if (previewOutput_) refreshWave();
    }
}

unsigned ScpiInstrument::ready() const {
    if (preparingPreview()) return 0;
    const auto file = fileBytes_ ? fileEnd_ - fileAt_ + unsigned(!fileUnread_) : 0;
    const auto decoder = decodeBytes_ ? decodeStageEnd_ - decodeStageAt_ : 0;
    return replyBytes_ - replyOffset_ + (peakOutput_ ? peakEnd_ - peakAt_ : waveBytes_) + screenBytes_ + decoder + file;
}

void ScpiInstrument::frequencyCounter(unsigned channel, bool quality) {
    const auto value = scope_->counterReading(channel);
    if (!scope_->active() || !value.hasFrequency()) return queryError(-230);
    if (quality) {
        constexpr const char *Names[] = {"UNCERTAIN", "CLEAN", "CHANGING", "FILTERED", "UNVERIFIED"};
        char text[20];
        const auto *name = Names[unsigned(value.quality)];
        auto *end = std::strcpy(text, name) + std::strlen(name);
        *end++ = ',';
        *end++ = char('0' + value.filter);
        *end++ = '\n';
        *end = 0;
        return reply(text);
    }
    char text[40];
    auto *end = writeRatio(text, value.millihertz, 1000);
    *end++ = '\n';
    *end = 0;
    reply(text);
}

bool ScpiInstrument::channelCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    const auto *separator = std::strchr(header, ':');
    if (!separator || separator - header < 5 || separator - header > 8 ||
        upper(header[0]) != 'C' || upper(header[1]) != 'H' || upper(header[2]) != 'A' || upper(header[3]) != 'N')
        return false;
    const char *suffix = separator + 1;
    const bool display = matches(suffix, "DISPlay"), coupling = matches(suffix, "COUPling");
    const bool probe = matches(suffix, "PROBe"), scale = matches(suffix, "SCALe"), range = matches(suffix, "RANGe");
    const bool offset = matches(suffix, "OFFSet"), bandwidth = matches(suffix, "BWL"), counter = matches(suffix, "FCNT");
    const bool digitalOffset = matches(suffix, "OFFSet:DIGital");
    if (!(display || coupling || probe || scale || range || offset || digitalOffset || bandwidth || counter)) return false;
    char name[9]{};
    std::memcpy(name, header, unsigned(separator - header));
    const int index = channelArgument(name);
    if (index < 0 || unsigned(index) >= scope_->channels()) {
        if (query) queryError(-114);
        else error(-114);
        return true;
    }
    const unsigned channel = unsigned(index);
    const auto before = scope_->channelSettings(channel);
    auto settings = before;
    const unsigned tipScale = settings.millivolts * settings.probe;
    constexpr unsigned Center = FactoryCalibration::CenterPosition;
    if (query) {
        if (display) number(settings.enabled);
        else if (coupling) reply(settings.ac ? "AC\n" : "DC\n");
        else if (probe) number(settings.probe);
        else if (bandwidth) reply("OFF\n");
        else if (offset) {
            const int steps = int(Center) - int(scope_->analogPosition(channel));
            char text[40];
            auto *end = writeRatio(text, uint64_t(tipScale) * unsigned(std::abs(steps)), 20000, steps < 0);
            *end++ = '\n';
            *end = 0;
            reply(text);
        } else if (digitalOffset) reading(int(tipScale) * settings.halfDivisions / 2, -3);
        else if (counter) frequencyCounter(channel);
        else reading(int(tipScale * (range ? 8 : 1)), -3);
        return true;
    }
    if (counter) { error(-109); return true; }

    char text[48];
    if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
    if (display) {
        if (matches(text, "ON") || matches(text, "1")) settings.enabled = true;
        else if (matches(text, "OFF") || matches(text, "0")) settings.enabled = false;
        else { error(-224); return true; }
    } else if (coupling) {
        if (matches(text, "AC")) settings.ac = true;
        else if (matches(text, "DC")) settings.ac = false;
        else { error(-224); return true; }
    } else if (bandwidth) {
        if (!matches(text, "OFF")) error(-224);
        return true;
    } else {
        Decimal decimal;
        uint64_t value;
        if (!numeric(text, decimal, probe ? NumberUnit::None : NumberUnit::Voltage)) { error(-104); return true; }
        const bool negative = (offset || digitalOffset) && decimal.negative;
        if (offset || digitalOffset) decimal.negative = false;
        if (offset) {
            const auto stepDenominator = uint64_t(tipScale) * 1000;
            if (!scaled(decimal, 1, 6, false, value) || value > stepDenominator * 4) { error(-222); return true; }
            const unsigned steps = unsigned((value * 20 + stepDenominator / 2) / stepDenominator);
            const unsigned position = negative ? Center + steps : Center - steps;
            const bool changed = position != scope_->analogPosition(channel);
            if (!scope_->configureAnalogPosition(channel, position)) error(-221);
            else if (changed) refreshAfterAcquisitionChange();
            return true;
        }
        if (!scaled(decimal, 1, probe ? 0 : 3, !digitalOffset, value) || value > INT32_MAX) {
            error(-222);
            return true;
        }
        if (probe) settings.probe = unsigned(value);
        else if (digitalOffset) {
            if (value > uint64_t(tipScale) * 6) { error(-222); return true; }
            settings.halfDivisions = int((value * 2 + tipScale / 2) / tipScale) * (negative ? -1 : 1);
        } else {
            const unsigned factor = settings.probe * (range ? 8 : 1);
            if (value % factor) { error(-222); return true; }
            settings.millivolts = unsigned(value / factor);
        }
    }
    const bool inputChanged = settings.enabled != before.enabled || settings.ac != before.ac ||
                              settings.millivolts != before.millivolts || settings.probe != before.probe;
    if (!scope_->configureChannel(channel, settings)) error(display || coupling ? -221 : -222);
    else if (inputChanged) refreshAfterAcquisitionChange();
    return true;
}

bool ScpiInstrument::qualifiedTriggerCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    const auto match = [&](const char *pattern) { return matches(header, pattern); };
    using Field = Scope::TriggerField;
    const auto revision = scope_->revision();
    const bool edge = match("TRIGger:EDGE:LEVel"), low = match("TRIGger:LEVel:LOW"), high = match("TRIGger:LEVel:HIGH");
    if (edge || low || high) {
        const auto field = low ? Field::Low : high ? Field::High : Field::Level;
        int current;
        if (!scope_->remoteTriggerLevel(field, current)) {
            if (query) queryError(-230);
            else error(-230);
        } else if (query) reading(current, -3);
        else {
            char text[48];
            Decimal decimal;
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else if (!numeric(text, decimal, NumberUnit::Voltage)) error(-104);
            else {
                const bool negative = decimal.negative;
                decimal.negative = false;
                uint64_t value;
                if (!scaled(decimal, 1, 3, false, value) || value > INT32_MAX) error(-222);
                else finishAcquisitionSetting(revision, scope_->configureTriggerLevel(field, negative ? -int(value) : int(value)), -222);
            }
        }
        return true;
    }

    const bool type = match("TRIGger:MODE"), condition = match("TRIGger:WHEN"), noise = match("TRIGger:EDGE:NREJect");
    const bool lower = match("TRIGger:TIME:LOWer"), upper = match("TRIGger:TIME:UPPer");
    if (!(type || condition || noise || lower || upper)) return false;
    struct Keyword { const char *command, *response; };
    constexpr Keyword Types[] = {{"EDGE", "EDGE\n"}, {"PULSe", "PULS\n"}, {"RUNT", "RUNT\n"}, {"SLOPe", "SLOP\n"}};
    constexpr Keyword Conditions[] = {{"LESS", "LESS\n"}, {"GREater", "GRE\n"}, {"INSide", "INS\n"},
                                      {"OUTSide", "OUTS\n"}, {"ANY", "ANY\n"}};
    auto settings = scope_->qualification();
    auto &limit = lower ? settings.minimumNs : settings.maximumNs;
    if (query) {
        if (type) reply(Types[unsigned(settings.type)].response);
        else if (condition) reply(Conditions[unsigned(settings.condition)].response);
        else if (noise) number(settings.reject);
        else {
            char text[32];
            auto *end = writeRatio(text, limit, 1000000000);
            *end++ = '\n';
            *end = 0;
            reply(text);
        }
        return true;
    }
    char text[48];
    if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
    if (lower || upper) {
        Decimal decimal;
        uint64_t value;
        if (!numeric(text, decimal, NumberUnit::Time)) { error(-104); return true; }
        if (!scaled(decimal, 1, 9, false, value) || !value || value > 1000000000 ||
            (lower ? value > settings.maximumNs : value < settings.minimumNs)) { error(-222); return true; }
        limit = uint32_t(value);
    } else if (noise) {
        if (matches(text, "ON") || matches(text, "1")) settings.reject = true;
        else if (matches(text, "OFF") || matches(text, "0")) settings.reject = false;
        else { error(-224); return true; }
    } else {
        const auto *words = type ? Types : Conditions;
        const auto count = type ? std::size(Types) : std::size(Conditions);
        unsigned index = 0;
        while (index < count && !matches(text, words[index].command)) ++index;
        if (index == count) { error(-224); return true; }
        if (type) {
            settings.type = TriggerType(index);
            if (settings.type != TriggerType::Runt && settings.condition == TriggerCondition::Any)
                settings.condition = TriggerCondition::Less;
        } else {
            settings.condition = TriggerCondition(index);
            if (settings.condition == TriggerCondition::Any && settings.type != TriggerType::Runt) {
                error(-221);
                return true;
            }
        }
    }
    finishAcquisitionSetting(revision, scope_->configureQualification(settings));
    return true;
}

bool ScpiInstrument::captureCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    const auto match = [&](const char *pattern) { return matches(header, pattern); };
    using Capture = Scope::CaptureCommand;
    using Mode = Scope::TriggerMode;
    const auto revision = scope_->revision();
    if (match("AUToscale")) {
        if (query) queryError(-108);
        else if (size) error(-108);
        else if (!scope_->startAutoSetup()) error(-221);
        else {
            releaseWave();
            singleOperation_ = false;
            autoOperation_ = true;
        }
        return true;
    }
    if (match("TFORce") || match("TRIGger:FORCe")) {
        if (query) queryError(-108);
        else if (size) error(-108);
        else if (!scope_->forceCapture(*wave_)) error(-221);
        else if (scope_->forcePending()) releaseWave(true);
        return true;
    }
    const bool single = match("SINGle"), stop = match("STOP"), run = match("RUN");
    if (single || stop || run) {
        if (query) queryError(-108);
        else if (size) error(-108);
        else if (!scope_->commandCapture(single ? Capture::Single : stop ? Capture::Stop : Capture::Run)) error(-221);
        else {
            releaseWave();
            singleOperation_ = !stop && scope_->triggerMode() == Mode::Single;
        }
        return true;
    }
    if (match("TRIGger:STATus")) {
        if (!query) error(-109);
        else if (!scope_->active() || !scope_->acquiring()) reply("STOP\n");
        else if (scope_->autoSetup() == Scope::AutoSetup::Searching) reply("WAIT\n");
        else if (scope_->rolling()) reply("RUN\n");
        else if (scope_->triggerMode() == Mode::Single || (!scope_->count() && scope_->triggerMode() == Mode::Normal))
            reply("WAIT\n");
        else if (scope_->triggered()) reply("TD\n");
        else reply(scope_->triggerMode() == Mode::Auto ? "AUTO\n" : "RUN\n");
        return true;
    }
    if (match("ACQuire:FRAMe")) {
        if (!query) error(-109);
        else if (scope_->forcePending() || scope_->autoSetup() == Scope::AutoSetup::Searching) number(0);
        else if (scope_->active() && forcedWave_ && wave_->count) number(wave_->sequence);
        else number(scope_->active() && scope_->count() && !singleOperation_ ? scope_->recordRevision() : 0);
        return true;
    }
    if (match("ACQuire:PROGress")) {
        if (query && !size) {
            const auto progress = scope_->acquisitionProgress();
            numbers({progress.active, progress.sequence, progress.words, unsigned(progress.status)});
        } else if (query) queryError(-108);
        else error(-108);
        return true;
    }

    if (qualifiedTriggerCommand(header, arg, size, query)) return true;

    if (match("ACQuire:INTerleave:CALibrate")) {
        if (!scope_->burstAvailable()) {
            if (query) queryError(-241);
            else error(-241);
        } else if (query) {
            constexpr const char *Status[] = {"IDLE\n", "RUN\n", "DONE\n", "NOISY\n", "CLIPPED\n", "LIMIT\n",
                                              "TIMEOUT\n", "INTERRUPTED\n", "CANCELLED\n"};
            reply(Status[unsigned(scope_->interleaveCalibration())]);
        } else {
            char text[48];
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else if (matches(text, "CANCel")) scope_->cancelInterleaveCalibration();
            else if (!matches(text, "STARt")) error(-224);
            else if (!scope_->startInterleaveCalibration(now_)) error(-221);
        }
        return true;
    }
    if (match("ACQuire:INTerleave:SKEW")) {
        if (query) reading(scope_->interleaveSkew().picoseconds, 0);
        else {
            char text[48];
            int shift = 0;
            if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
            if (!matches(text, "OFF")) {
                Decimal value;
                if (!numeric(text, value, NumberUnit::None)) { error(-104); return true; }
                const bool negative = value.negative;
                value.negative = false;
                uint64_t magnitude;
                if (!scaled(value, 1, 0, true, magnitude) || magnitude > 5000) { error(-222); return true; }
                shift = negative ? -int(magnitude) : int(magnitude);
            }
            if (shift && !scope_->burstAvailable()) error(-241);
            else finishAcquisitionSetting(revision, scope_->configureInterleaveSkew(shift));
        }
        return true;
    }
    if (match("ACQuire:INTerleave:GAIN")) {
        if (query) number(scope_->interleaveGainPpm());
        else {
            char text[48];
            if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
            if (matches(text, "OFF")) {
                finishAcquisitionSetting(revision, scope_->configureInterleaveGain(Scope::InterleaveUnityPpm));
                return true;
            }
            if (!scope_->burstAvailable()) { error(-241); return true; }
            auto *separator = std::strchr(text, ',');
            if (!separator) { error(-109); return true; }
            *separator++ = 0;
            Decimal gain, center;
            if (!numeric(text, gain, NumberUnit::None) || !numeric(separator, center, NumberUnit::None)) {
                error(-104);
                return true;
            }
            const bool negative = center.negative;
            center.negative = false;
            uint64_t ppm, magnitude;
            if (!scaled(gain, 1, 0, true, ppm) || !scaled(center, 1, 0, true, magnitude) ||
                ppm < 800000 || ppm > 1200000 || magnitude > (negative ? 128u : 127u) * 256) error(-222);
            else finishAcquisitionSetting(revision, scope_->configureInterleaveGain(unsigned(ppm), negative ? -int(magnitude) : int(magnitude)));
        }
        return true;
    }
    if (match("ACQuire:INTerleave:FIR")) {
        if (query) {
            const auto *filter = scope_->interleaveFir();
            number(filter ? filter->signature() : 0);
            return true;
        }
        char text[72];
        if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
        Scope::InterleaveFir filter;
        if (!matches(text, "OFF")) {
            if (!scope_->burstAvailable()) { error(-241); return true; }
            char *field = text;
            for (unsigned i = 0; i <= Scope::InterleaveFir::Taps; ++i) {
                const bool last = i == Scope::InterleaveFir::Taps;
                auto *separator = std::strchr(field, ',');
                if (bool(separator) == last) { error(-109); return true; }
                if (separator) *separator = 0;
                Decimal value;
                if (!numeric(field, value, NumberUnit::None)) { error(-104); return true; }
                const bool negative = value.negative;
                value.negative = false;
                uint64_t magnitude;
                if (!scaled(value, 1, 0, true, magnitude) || magnitude > (negative ? 32768u : 32512u)) {
                    error(-222);
                    return true;
                }
                const int coefficient = negative ? -int(magnitude) : int(magnitude);
                if (last) filter.zeroQ8 = int16_t(coefficient);
                else {
                    filter.taps[i] = int16_t(coefficient);
                    field = separator + 1;
                }
            }
            if (!filter.valid()) { error(-222); return true; }
        }
        finishAcquisitionSetting(revision, scope_->configureInterleaveFir(filter));
        return true;
    }
    if (match("ACQuire:INTerleave:OFFSet")) {
        int8_t shift;
        if (!query) error(-109);
        else if (!scope_->interleaveOffset(shift)) queryError(-230);
        else reading(shift, 0);
        return true;
    }
    if (match("ACQuire:INTerleave:STATe") || match("ACQuire:INTerleave:MATCh")) {
        if (!query) error(-108);
        else if (match("ACQuire:INTerleave:MATCh"))
            number(scope_->interleaveGainPpm() != Scope::InterleaveUnityPpm ||
                   scope_->interleaveSkew().picoseconds != 0 || scope_->interleaveFir());
        else {
            const auto blockers = scope_->interleaveBlockers();
            numbers({!blockers, blockers});
        }
        return true;
    }

    const bool burstOverlap = match("ACQuire:BURSt:OVERlap"), burstRepair = match("ACQuire:BURSt:REPair");
    if (burstOverlap || burstRepair) {
        const bool supported = burstRepair ? scope_->fastAdcRepairAvailable() : scope_->burstAvailable();
        if (query) {
            if (supported) number(burstRepair ? scope_->fastAdcRepairEnabled() : scope_->burstOverlapEnabled());
            else queryError(-241);
        } else {
            char text[48];
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else {
                const bool enabled = matches(text, "ON") || matches(text, "1");
                if (!enabled && !matches(text, "OFF") && !matches(text, "0")) error(-224);
                else if (!supported) error(-241);
                else finishAcquisitionSetting(revision, burstRepair ? scope_->configureFastAdcRepair(enabled) :
                                                                      scope_->configureBurstOverlap(enabled));
            }
        }
        return true;
    }

    const bool interleave = match("ACQuire:INTerleave"), burst = match("ACQuire:BURSt");
    if (interleave || burst) {
        using Interleave = Scope::InterleaveMode;
        using Rate = Scope::BurstRate;
        if (query) {
            if (interleave) {
                const auto mode = scope_->interleaveMode();
                if (mode == Interleave::Auto) reply("AUTO\n");
                else number(mode == Interleave::On);
            } else number(scope_->burstRateMsps(scope_->burstRate()));
            return true;
        }
        char text[48];
        if (!argument(arg, size, text)) error(size ? -104 : -109);
        else {
            const bool off = matches(text, "OFF") || matches(text, "0");
            const bool on = matches(text, "ON") || matches(text, "1");
            const bool automatic = matches(text, "AUTO");
            Decimal decimal;
            uint64_t rate = 0;
            const bool burstRate = burst && numeric(text, decimal, NumberUnit::None) && scaled(decimal, 1, 0, true, rate);
            const bool slow = burstRate && rate == scope_->burstRateMsps(Rate::Rate50);
            const bool fast = burstRate && scope_->maximumBurstRate() == Rate::Rate100 && rate == scope_->burstRateMsps(Rate::Rate100);
            if (!(off || (interleave ? on || automatic : slow || fast || automatic))) error(-224);
            else if ((!off && !scope_->burstAvailable()) || (burst && automatic && !scope_->autoBurstAvailable())) error(-241);
            else finishAcquisitionSetting(revision,
                interleave ? scope_->configureInterleave(off ? Interleave::Off : on ? Interleave::On : Interleave::Auto) :
                             scope_->configureBurstRate(off ? Rate::Off : automatic ? Rate::Auto : slow ? Rate::Rate50 : Rate::Rate100));
        }
        return true;
    }

    if (match("ACQuire:SRATe:PLAN")) {
        if (query) reply(scope_->recordRate() ? "RECORD\n" : "SCREEN\n");
        else {
            char text[48];
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else {
                const bool record = matches(text, "RECord");
                if (!record && !matches(text, "SCReen")) error(-224);
                else if (record != scope_->recordRate()) finishAcquisitionSetting(revision, scope_->configureRecordRate(record));
            }
        }
        return true;
    }

    if (match("ACQuire:SRATe:DIVisor")) {
        if (query) number(scope_->sampleDivider());
        else {
            const auto timerHz = timing_ ? timing_->adcTimerHz : 0;
            char text[48];
            Decimal decimal;
            uint64_t ticks;
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else if (!numeric(text, decimal, NumberUnit::None)) error(-104);
            else if (!scaled(decimal, 1, 0, true, ticks) || ticks > 65536) error(-222);
            else if (ticks && !timerHz) error(-230);
            else finishAcquisitionSetting(revision, scope_->configureSampleDivider(unsigned(ticks), timerHz));
        }
        return true;
    }

    if (match("ACQuire:SRATe")) {
        if (!query) error(-108);
        else {
            const auto period = scope_->acquisitionPeriod();
            if (!period.ticks || !period.hz) queryError(-230);
            else {
                char text[32];
                auto *end = writeRatio(text, period.hz, period.ticks);
                *end++ = '\n';
                *end = 0;
                reply(text);
            }
        }
        return true;
    }

    const bool roll = match("ACQuire:ROLL"), vernier = match("TIMebase:VERNier");
    if (roll || vernier) {
        if (query) number(roll && scope_->rollAuto());
        else {
            char text[48];
            if (!argument(arg, size, text)) error(size ? -104 : -109);
            else {
                const bool enabled = matches(text, "ON") || matches(text, "1");
                if (!enabled && !matches(text, "OFF") && !matches(text, "0")) error(-224);
                else if (roll && enabled != scope_->rollAuto()) finishAcquisitionSetting(revision, scope_->configureRoll(enabled));
            }
        }
        return true;
    }

    const bool timebase = match("TIMebase:SCALe") || match("TIMebase:MAIN:SCALe");
    const bool offset = match("TIMebase:OFFSet") || match("TIMebase:MAIN:OFFSet");
    const bool depth = match("ACQuire:MDEPth"), position = match("TRIGger:POSition");
    const bool channel = match("TRIGger:EDGE:SOURce"), slope = match("TRIGger:EDGE:SLOPe") || match("TRIGger:POLarity");
    const bool sweep = match("TRIGger:SWEep") || match("TRIGger:EDGE:SWEep");
    if (!(timebase || offset || depth || position || channel || slope || sweep)) return false;
    auto mode = scope_->triggerMode();
    auto source = scope_->triggerChannel(), pretrigger = scope_->pretriggerPermille();
    bool positive = scope_->rising();
    if (query) {
        if (timebase || offset || position) {
            char text[32];
            const int hundredths = 500 - int(pretrigger);
            auto *end = offset ? writeRatio(text, scope_->nanosecondsPerDiv() * unsigned(std::abs(hundredths)),
                                            100000000000ull, hundredths < 0) :
                        position ? writeRatio(text, pretrigger, 10) : writeRatio(text, scope_->nanosecondsPerDiv(), 1000000000);
            *end++ = '\n';
            *end = 0;
            reply(text);
        } else if (depth) number(scope_->recordDepth());
        else if (channel) reply(source ? "CHAN2\n" : "CHAN1\n");
        else if (slope) reply(positive ? "POS\n" : "NEG\n");
        else reply(mode == Mode::Auto ? "AUTO\n" : mode == Mode::Normal ? "NORM\n" : "SING\n");
        return true;
    }

    char text[48];
    if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
    if (offset) {
        Decimal decimal;
        if (!numeric(text, decimal, NumberUnit::Time)) { error(-104); return true; }
        const bool negative = decimal.negative;
        decimal.negative = false;
        const auto stepPs = scope_->nanosecondsPerDiv() * 10; // One tenth of a percent of ten divisions.
        const auto centerPs = stepPs * 500;
        uint64_t magnitude;
        if (!scaled(decimal, 1, 12, false, magnitude) || magnitude > centerPs) { error(-222); return true; }
        const auto fromLeft = negative ? centerPs + magnitude : centerPs - magnitude;
        pretrigger = unsigned((fromLeft + stepPs / 2) / stepPs);
    } else if (position) {
        Decimal decimal;
        uint64_t millipercent, tenths;
        if (!numeric(text, decimal, NumberUnit::None)) { error(-104); return true; }
        if (!scaled(decimal, 1, 3, false, millipercent) || millipercent > 100000 ||
            !scaled(decimal, 1, 1, false, tenths)) { error(-222); return true; }
        pretrigger = unsigned(tenths);
    } else if (timebase || depth) {
        Decimal decimal;
        uint64_t value;
        if (!numeric(text, decimal, timebase ? NumberUnit::Time : NumberUnit::None)) { error(-104); return true; }
        if (!scaled(decimal, 1, timebase ? 9 : 0, depth, value) ||
            (timebase && (value < 10 || value > 20000000000ull)) ||
            (depth && (!value || value > std::min(Scope::MaximumUsbDepth, scope_->maximumRecordDepth())))) {
            error(-222);
            return true;
        }
        finishAcquisitionSetting(revision,
            timebase ? scope_->configureTimebase(value) : scope_->configureRecordDepth(unsigned(value)));
        return true;
    } else if (channel) {
        const int index = channelArgument(text);
        if (index < 0) { error(-224); return true; }
        source = unsigned(index);
    } else if (slope) {
        if (matches(text, "POSitive")) positive = true;
        else if (matches(text, "NEGative")) positive = false;
        else { error(-224); return true; }
    } else {
        if (matches(text, "AUTO")) mode = Mode::Auto;
        else if (matches(text, "NORMal")) mode = Mode::Normal;
        else if (matches(text, "SINGle")) mode = Mode::Single;
        else { error(-224); return true; }
    }
    finishAcquisitionSetting(revision, scope_->configureTriggerPermille(mode, source, positive, pretrigger));
    return true;
}

bool ScpiInstrument::scopeCommand(char root, const char *header, const uint8_t *arg, unsigned size, bool query) {
    if (!scope_ || !wave_) return false;
    if (root == 'C') return channelCommand(header, arg, size, query);
    if (root != 'M' && root != 'W') return captureCommand(header, arg, size, query);
    const auto match = [&](const char *pattern) { return matches(header, pattern); };
    if (root == 'M') {
        const bool quality = match("MEASure:FCNT:QUALity") || match("MEASure:COUNter:QUALity");
        if (!quality && !match("MEASure:FCNT") && !match("MEASure:COUNter")) return false;
        if (query) frequencyCounter(scope_->triggerChannel(), quality);
        else error(-109);
        return true;
    }
    const bool frame = match("WAVeform:FRAMe"), envelope = match("WAVeform:ENVelope"), view = match("WAVeform:VIEW");
    if (frame || envelope || view) {
        if (!query) { error(-109); return true; }
        if (envelope || view) {
            uint64_t buckets = view ? 320 : 1500;
            if (size) {
                char text[48];
                Decimal value;
                if (!argument(arg, size, text) || !numeric(text, value, NumberUnit::None)) {
                    queryError(-104);
                    return true;
                }
                if (!scaled(value, 1, 0, true, buckets) || buckets < 100 ||
                    buckets > (view ? MaximumPreviewBuckets : Scope::MaximumUsbDepth)) {
                    queryError(-222);
                    return true;
                }
            }
            waveBuckets_ = unsigned(buckets);
        }
        if (forcedWave_ && (wave_->count || scope_->forcePending())) forcedWave_ = false;
        else refreshWave();
        waveform(frame ? WaveQuery::Frame : envelope ? WaveQuery::Envelope : WaveQuery::View);
        return true;
    }

    if (match("WAVeform:SNAPshot")) {
        if (query) queryError(-108);
        else if (size) error(-108);
        else refreshWave();
        return true;
    }
    const bool position = match("WAVeform:POSition"), capturedScale = match("WAVeform:SCALe");
    const bool stamp = match("WAVeform:STAMP"), capturedProbe = match("WAVeform:PROBe");
    if (match("WAVeform:COUPling")) {
        if (query) waveform(WaveQuery::Coupling);
        else error(-109);
        return true;
    }
    const bool timing = match("WAVeform:TIMing"), event = match("WAVeform:EVENt");
    if (timing || event) {
        if (query) waveform(timing ? WaveQuery::Timing : WaveQuery::Event);
        else error(-109);
        return true;
    }
    const bool capturedInterleave = match("WAVeform:INTerleave");
    const bool capturedInterleaveOffset = match("WAVeform:INTerleave:OFFSet");
    const bool capturedInterleaveGain = match("WAVeform:INTerleave:GAIN");
    const bool capturedInterleaveSkew = match("WAVeform:INTerleave:SKEW");
    const bool capturedInterleaveFir = match("WAVeform:INTerleave:FIR");
    if (position || capturedScale || stamp || capturedProbe || capturedInterleave || capturedInterleaveOffset || capturedInterleaveGain ||
        capturedInterleaveSkew || capturedInterleaveFir) {
        if (query) waveform(stamp ? WaveQuery::Stamp : position ? WaveQuery::Position :
                            capturedProbe ? WaveQuery::Probe : capturedInterleave ? WaveQuery::Interleave :
                            capturedInterleaveOffset ? WaveQuery::InterleaveOffset :
                            capturedInterleaveGain ? WaveQuery::InterleaveGain :
                            capturedInterleaveSkew ? WaveQuery::InterleaveSkew :
                            capturedInterleaveFir ? WaveQuery::InterleaveFir : WaveQuery::Scale);
        else error(-109);
        return true;
    }
    if (match("WAVeform:MEASure")) {
        if (!query) { error(-109); return true; }
        measureWholeRecord_ = false;
        if (size) {
            char text[48];
            if (!argument(arg, size, text)) { queryError(-224); return true; }
            if (matches(text, "RECord")) measureWholeRecord_ = true;
            else if (!matches(text, "SCReen")) { queryError(-224); return true; }
        }
        waveform(WaveQuery::Measure);
        return true;
    }
    if (match("WAVeform:PREamble") || match("WAVeform:DATA") || match("WAVeform:SEQuence") || match("WAVeform:KEY")) {
        if (!query) { error(-109); return true; }
        if (match("WAVeform:PREamble")) {
            if (preambleChannels_ & (1u << waveChannel_)) releaseWave();
            waveform(WaveQuery::Preamble);
        } else waveform(match("WAVeform:DATA") ? WaveQuery::Data : match("WAVeform:KEY") ? WaveQuery::Key : WaveQuery::Sequence);
        return true;
    }

    if (match("WAVeform:POINts:MODE")) {
        char value[48];
        if (query) reply(peakMode_ ? "PEAK\n" : "STR\n");
        else if (!argument(arg, size, value)) error(size ? -104 : -109);
        else if (matches(value, "PEAK")) peakMode_ = true;
        else if (matches(value, "STRide")) peakMode_ = false;
        else error(-224);
        return true;
    }

    const bool source = match("WAVeform:SOURce"), format = match("WAVeform:FORMat"), mode = match("WAVeform:MODE");
    const bool start = match("WAVeform:STARt"), stop = match("WAVeform:STOP"), points = match("WAVeform:POINts");
    if (!(source || format || mode || start || stop || points)) return false;
    if (query) {
        if (source) reply(waveChannel_ ? "CHAN2\n" : "CHAN1\n");
        else if (format) reply("BYTE\n");
        else if (mode) reply("RAW\n");
        else if (start) number(waveStart_);
        else if (points) number(wavePoints_);
        else if (waveStop_) number(waveStop_);
        else waveform(WaveQuery::Stop);
        return true;
    }
    char value[48];
    if (!argument(arg, size, value)) { error(size ? -104 : -109); return true; }
    if (source) {
        const int index = channelArgument(value);
        if (index < 0) error(-224);
        else waveChannel_ = unsigned(index);
    } else if (format || mode) {
        if (!matches(value, format ? "BYTE" : "RAW")) error(-224);
    } else {
        Decimal decimal;
        uint64_t number;
        if (!numeric(value, decimal, NumberUnit::None)) error(-104);
        else if (!scaled(decimal, 1, 0, true, number) || number > Scope::MaximumUsbDepth ||
                 (points ? number && number < 100 : !number)) error(-222);
        else (start ? waveStart_ : stop ? waveStop_ : wavePoints_) = unsigned(number);
    }
    return true;
}

namespace {
void copyStridedWaveChannel(PackedAdcRecord samples, uint8_t *output, unsigned first,
                            unsigned count, unsigned stride, unsigned channel) {
    const auto copy = [stride, channel](const uint16_t *pairs, uint8_t *out, unsigned points) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        const auto *codes = reinterpret_cast<const uint8_t *>(pairs) + channel;
        const unsigned step = stride * sizeof *pairs;
        unsigned copied = 0, offset = 0;
        // Pack four selected codes and apply the offset-binary bias in one word.
        for (; points - copied >= 4; copied += 4, offset += 4 * step) {
            const uint32_t packed = (uint32_t(codes[offset]) | (uint32_t(codes[offset + step]) << 8) |
                (uint32_t(codes[offset + 2 * step]) << 16) | (uint32_t(codes[offset + 3 * step]) << 24)) ^ 0x80808080u;
            std::memcpy(out + copied, &packed, sizeof packed);
        }
        for (; copied < points; ++copied, offset += step) out[copied] = codes[offset] ^ 128;
#else
        const unsigned shift = channel * 8;
        for (unsigned i = 0, offset = 0; i < points; ++i, offset += stride) out[i] = uint8_t(pairs[offset] >> shift) ^ 128;
#endif
    };
    if (first < samples.headCount) {
        const unsigned available = samples.headCount - 1 - first;
        const unsigned beforeWrap = (count - 1) * stride <= available ? count : available / stride + 1;
        copy(samples.head + first, output, beforeWrap);
        if (beforeWrap == count) return;
        first += beforeWrap * stride;
        output += beforeWrap;
        count -= beforeWrap;
    }
    copy(samples.wrap + (first - samples.headCount), output, count);
}
}

unsigned ScpiInstrument::read(uint8_t *bytes, unsigned capacity) {
    if (preparingPreview()) return 0;
    const unsigned count = std::min(capacity, replyBytes_ - replyOffset_);
    if (count) std::memcpy(bytes, reply_ + replyOffset_, count);
    replyOffset_ += count;
    if (fileBytes_) {
        const auto payload = std::min(capacity - count, fileEnd_ - fileAt_);
        if (payload) std::memcpy(bytes + count, binaryStage_ + fileAt_, payload);
        fileAt_ += payload;
        fileBytes_ -= payload;
        if (fileBytes_ == 1 && count + payload < capacity) {
            bytes[count + payload] = '\n';
            fileBytes_ = 0;
            return count + payload + 1;
        }
        return count + payload;
    }
    if (decodeBytes_) {
        const auto payload = std::min(capacity - count, decodeStageEnd_ - decodeStageAt_);
        if (payload) std::memcpy(bytes + count, binaryStage_ + decodeStageAt_, payload);
        decodeStageAt_ += payload;
        decodeBytes_ -= payload;
        return count + payload;
    }
    if (screenBytes_) {
        const unsigned payload = std::min(screenBytes_, capacity - count);
        const unsigned pixels = screen_->read(bytes + count, std::min(payload, screenBytes_ - 1));
        if (pixels < payload) bytes[count + pixels] = '\n';
        screenBytes_ -= payload;
        if (payload) screenProgressAt_ = now_;
        return count + payload;
    }
    if (peakOutput_) {
        const unsigned payload = std::min(capacity - count, peakEnd_ - peakAt_);
        const auto *const stage = previewOutput_ ? previewStage_ : binaryStage_;
        if (payload) std::memcpy(bytes + count, stage + peakAt_, payload);
        peakAt_ += payload;
        waveBytes_ -= payload;
        return count + payload;
    }
    if (!waveBytes_ || count == capacity) return count;
    const unsigned payload = std::min(waveBytes_ - 1, capacity - count);
    unsigned written = 0;
    while (written < payload) {
        const unsigned remaining = waveStride_ == 1 ? waveEnd_ - waveIndex_ : 1 + (waveEnd_ - 1 - waveIndex_) / waveStride_;
        const unsigned points = std::min(payload - written, remaining);
        const unsigned shift = waveOutputChannel_ * 8;
        const auto samples = wave_->packed();
        auto *output = bytes + count + written;
        if (waveStride_ == 1) {
            const auto slice = samples.slice(waveIndex_, points);
            copyOffsetBinaryChannel(slice.head, output, slice.headCount, shift);
            if (slice.headCount < points)
                copyOffsetBinaryChannel(slice.wrap, output + slice.headCount, points - slice.headCount, shift);
        } else copyStridedWaveChannel(samples, output, waveIndex_, points, waveStride_, waveOutputChannel_);
        written += points;
        waveIndex_ += points * waveStride_;
        if (waveIndex_ >= waveEnd_ && waveRemainingChannels_) nextWaveChannel();
    }
    waveBytes_ -= written;
    if (waveBytes_ == 1 && count + written < capacity) {
        bytes[count + written++] = '\n';
        waveBytes_ = 0;
    }
    return count + written;
}

void ScpiInstrument::dataReply() {
    const auto points = generator_.arbitraryPoints();
    char length[12];
    const unsigned digits = unsigned(writeNumber(length, points * 2) - length);
    discardOutput();
    reply_[0] = '#';
    reply_[1] = uint8_t('0' + digits);
    std::memcpy(reply_ + 2, length, digits);
    replyBytes_ = 2 + digits;
    for (unsigned i = 0; i < points; ++i) {
        const unsigned code = generator_.arbitraryData()[i];
        reply_[replyBytes_++] = uint8_t(code);
        reply_[replyBytes_++] = uint8_t(code >> 8);
    }
    reply_[replyBytes_++] = '\n';
}

void ScpiInstrument::screenReply() {
    if (!screen_ || !screen_->presented || screen_->pending()) return queryError(-200);
    discardOutput();
    if (!screen_->captureFrame(screen_->presented)) return queryError(-200);
    reply_[0] = '#';
    auto *const length = reinterpret_cast<char *>(reply_ + 2);
    const auto digits = unsigned(writeNumber(length, ScreenSnapshot::FileBytes) - length);
    reply_[1] = uint8_t('0' + digits);
    replyBytes_ = 2 + digits;
    screenBytes_ = ScreenSnapshot::FileBytes + 1;
    screenProgressAt_ = now_;
}

void ScpiInstrument::upload(const uint8_t *bytes, unsigned size) {
    if (!size) return error(-109);
    if (*bytes != '#') return error(-104);
    if (size < 2 || bytes[1] < '1' || bytes[1] > '9') return error(-161);
    const unsigned header = 2 + bytes[1] - '0';
    if (size < header) return error(-161);
    unsigned count = 0;
    for (unsigned i = 2; i < header; ++i) {
        if (bytes[i] < '0' || bytes[i] > '9') return error(-161);
        count = count * 10 + bytes[i] - '0';
    }
    if (count > 2 * Generator::MaxPoints) return error(-223);
    if (count < 4 || (count & 1) || count > size - header) return error(-161);
    for (unsigned i = header + count; i < size; ++i)
        if (!whitespace(bytes[i]) && bytes[i] != '\n' && bytes[i] != '\r') return error(-161);
    uint16_t codes[Generator::MaxPoints];
    for (unsigned i = 0; i < count / 2; ++i) {
        codes[i] = bytes[header + i * 2] | (uint16_t(bytes[header + i * 2 + 1]) << 8);
        if (codes[i] > 4095) return error(-222);
    }
    if (!generator_.loadRemoteAwg(codes, count / 2)) error(-200);
}

void ScpiInstrument::oversize() {
    discardOutput();
    error(-223);
}

bool ScpiInstrument::generatorLevelCommand(const char *header, const uint8_t *arg, unsigned size, bool query) {
    if (matches(header, "SOURce:VOLTage")) {
        if (query) queryError(-241);
        else error(-241);
        return true;
    }
    if (matches(header, "SOURce:LEVel:PATH")) {
        if (query) reply(generator_.usesPwm() ? "PWM\n" : "DAC\n");
        else error(-113);
        return true;
    }
    const bool profile = matches(header, "SOURce:LEVel:PROFile"), drive = matches(header, "SOURce:SQUare:DRIVe");
    const bool low = matches(header, "SOURce:LEVel:LOW"), high = matches(header, "SOURce:LEVel:HIGH");
    const bool duty = matches(header, "SOURce:PULSe:DCYCle");
    if (!(profile || drive || low || high || duty)) return false;
    constexpr const char *Profiles[] = {"DEDicated", "LOW", "HIGH", "CUSTom"};
    constexpr const char *ProfileReplies[] = {"Dedicated\n", "Low\n", "High\n", "Custom\n"};
    constexpr const char *Drives[] = {"DAC", "PWM", "FACTory"};
    constexpr const char *DriveReplies[] = {"DAC\n", "PWM\n", "FACT\n"};
    if (query) {
        if (profile) reply(ProfileReplies[unsigned(generator_.level())]);
        else if (drive) reply(DriveReplies[unsigned(generator_.squareDrive())]);
        else if (duty) reading(int32_t(generator_.duty()), -1);
        else number(low ? generator_.low() : generator_.high());
        return true;
    }
    char text[48];
    if (!argument(arg, size, text)) { error(size ? -104 : -109); return true; }
    if (profile || drive) {
        const auto *names = profile ? Profiles : Drives;
        const unsigned count = profile ? std::size(Profiles) : std::size(Drives);
        unsigned at = 0;
        while (at < count && !matches(text, names[at])) ++at;
        if (at == count) error(-224);
        else if (!(profile ? generator_.configureLevel(GeneratorLevel(at)) : generator_.configureSquareDrive(GeneratorSquareDrive(at))))
            error(-221);
        return true;
    }
    Decimal decimal;
    uint64_t value;
    if (!numeric(text, decimal, duty ? NumberUnit::Percent : NumberUnit::None)) error(-104);
    else if (!scaled(decimal, 1, duty ? 1 : 0, !duty, value) || value > (duty ? 1000u : 4095u) ||
             (duty && generator_.wave() != GeneratorWave::Square) || (low && value > generator_.high()) ||
             (high && value < generator_.low())) error(-222);
    else if (!(duty ? generator_.configureDuty(unsigned(value)) :
               generator_.configureCodes(low ? unsigned(value) : generator_.low(), high ? unsigned(value) : generator_.high())))
        error(-221);
    return true;
}

void ScpiInstrument::message(const uint8_t *bytes, unsigned size) {
    dispatch(bytes, size, nullptr);
}

unsigned ScpiInstrument::programUnit(const uint8_t *bytes, unsigned size, char (&path)[HeaderBytes]) {
    unsigned at = 0;
    while (at < size && whitespace(bytes[at])) ++at;
    while (at < size && !whitespace(bytes[at]) && bytes[at] != ';' && bytes[at] != '\n' && bytes[at] != '\r') ++at;
    while (at < size && whitespace(bytes[at])) ++at;

    // A definite-length block can contain separators, quotes and NUL bytes.
    if (at + 1 < size && bytes[at] == '#' && digit(bytes[at + 1])) {
        const unsigned digits = unsigned(bytes[at + 1] - '0');
        at += 2;
        unsigned length = 0;
        if (!digits || digits > size - at) at = size;
        else {
            for (unsigned i = 0; i < digits; ++i) {
                if (!digit(bytes[at])) { at = size; break; }
                length = length * 10 + unsigned(bytes[at++] - '0');
            }
            at += std::min(length, size - at);
        }
    }

    uint8_t quote = 0;
    while (at < size && bytes[at] != '\n' && bytes[at] != '\r') {
        const auto byte = bytes[at];
        if (!quote && byte == ';') break;
        if (byte == quote) quote = 0;
        else if (!quote && (byte == '"' || byte == '\'')) quote = byte;
        ++at;
    }
    if (quote) error(-102);
    else dispatch(bytes, at, path);
    if (at < size && bytes[at] != ';') path[0] = 0;
    return at + unsigned(at < size);
}

void ScpiInstrument::dispatch(const uint8_t *bytes, unsigned size, char *path) {
    unsigned first = 0;
    while (first < size && whitespace(bytes[first])) ++first;
    if (first == size) return;
    const bool rooted = bytes[first] == ':';
    if (rooted && ++first == size) return error(-113);
    if (available() || waiting_ != Waiting::None) {
        discardOutput();
        error(-410);
    }
    unsigned end = first;
    while (end < size && !whitespace(bytes[end]) && bytes[end] != '\n' && bytes[end] != '\r') ++end;
    const bool query = end > first && bytes[end - 1] == '?';
    const unsigned length = end - first - unsigned(query);
    const bool common = bytes[first] == '*';
    const auto prefix = path && !rooted && !common ? std::strlen(path) : 0;
    char header[HeaderBytes];
    if (!length || prefix + length >= sizeof header || std::memchr(bytes + first, 0, length)) return error(-113);
    if (prefix) std::memcpy(header, path, prefix);
    std::memcpy(header + prefix, bytes + first, length);
    header[prefix + length] = 0;
    // Route after applying the SCPI parent path. The handlers still validate the complete keyword.
    const char root = upper(header[0]);
    const char second = upper(header[1]);
    const bool source = root == 'S' && second == 'O';
    const auto *systemSuffix = root == 'S' && second == 'Y' ? std::strchr(header, ':') : nullptr;
    const char systemChild = systemSuffix ? upper(systemSuffix[1]) : 0;
    if (path && !common) {
        const auto *colon = std::strrchr(header, ':');
        const auto parent = colon ? colon - header + 1 : 0;
        std::memcpy(path, header, parent);
        path[parent] = 0;
    }
    while (end < size && whitespace(bytes[end])) ++end;
    const auto *arg = bytes + end;
    unsigned argBytes = size - end;
    if (!generator_.available() && (source || matches(header, "OUTPut"))) {
        if (query) return queryError(-241);
        return error(-241);
    }
    if (source && !query && matches(header, "SOURce:ARBitrary:DATA")) return upload(arg, argBytes);
    while (argBytes && (whitespace(arg[argBytes - 1]) || arg[argBytes - 1] == '\n' || arg[argBytes - 1] == '\r')) --argBytes;
    if ((common || systemChild == 'E' || systemChild == 'V') && statusCommand(header, arg, argBytes, query)) return;
    if (systemChild == 'M' && matches(header, "SYSTem:MEMory:STACk")) {
        if (!query) return error(-108);
        if (argBytes) return queryError(-108);
        if (!stack_.floor) return queryError(-230);
        const auto capacity = stack_.capacity(), untouched = stack_.untouched();
        return numbers({capacity, capacity - untouched, untouched});
    }
    const bool memory = systemChild == 'M' && matches(header, "SYSTem:MEMory");
    const bool wireless = systemChild == 'W' && matches(header, "SYSTem:WIRE:STATus");
    if (memory || wireless) {
        if (!query) return error(-108);
        if (argBytes) return queryError(-108);
        if (wireless) return queryError(-241);
        return reply("0,NAN,NAN,NAN,NAN,NAN,NAN\n"); // CarlOSC has no GUI heap.
    }
    if (systemChild == 'S' && matches(header, "SYSTem:STALl")) {
        if (!query) return error(-108);
        if (argBytes) return queryError(-108);
        return stallReply();
    }
    if (systemChild == 'C' && matches(header, "SYSTem:CLOCk:STATus")) {
        if (!query) return error(-108);
        if (argBytes) return queryError(-108);
        if (!timing_ || !timing_->coreHz || !timing_->clockRequestedHz) return queryError(-230);
        const auto boot = timing_->clockBoot;
        if (boot == ClockBoot::Unknown || boot >= ClockBoot::Count) return queryError(-230);
        constexpr const char *Names[] = {"", "HSI", "RECOVERY", "BENCH", "HANDOFF_REJECTED", "PLL_ROLLBACK", "PLL_FALLBACK",
                                         "GUARDED_FALLBACK", "STANDALONE"};
        static_assert(std::size(Names) == unsigned(ClockBoot::Count));
        char text[64];
        auto *end = writeNumber(text, timing_->clockRequestedHz);
        *end++ = ',';
        end = writeNumber(end, timing_->coreHz);
        *end++ = ',';
        end = std::strcpy(end, Names[unsigned(boot)]) + std::strlen(Names[unsigned(boot)]);
        *end++ = '\n';
        *end = 0;
        return reply(text);
    }
    if (systemChild == 'C' && matches(header, "SYSTem:CLOCk:MODE")) {
        constexpr uint32_t HertzPerMegahertz = 1000000;
        const auto activeHz = timing_ ? timing_->coreHz : 0;
        if (query) {
            if (argBytes) return queryError(-108);
            if (!activeHz) return queryError(-230);
            return number(activeHz / HertzPerMegahertz);
        }
        char value[48];
        Decimal decimal;
        uint64_t requestedMhz;
        if (!argument(arg, argBytes, value)) return error(argBytes ? -104 : -109);
        if (!numeric(value, decimal, NumberUnit::None)) return error(-104);
        if (!scaled(decimal, 1, 0, true, requestedMhz) || !requestedMhz || requestedMhz > 1000)
            return error(-224);
        if (!activeHz) return error(-230);
        // CarlOSC fixes the clock at boot. Reapplying that selection is safe for a shared client.
        if (requestedMhz * HertzPerMegahertz != activeHz) return error(-241);
        return;
    }
    if (systemChild == 'R' && matches(header, "SYSTem:RECovery")) {
        if (query) return queryError(-108);
        if (argBytes) return error(-108);
        if (!recoveryInstalled_) return error(-241);
        const bool exportQueued = scope_ && scope_->exportToDisk() && scope_->exportStatus() == Scope::ExportStatus::Requested;
        if (!recoveryIdle_ || operationPending() || awaitingReply() || session_.running() ||
            exportQueued || (diskExport_ && diskExport_->active()) || (storage_ && storage_->diskInUse())) return error(-221);
        recoveryRequested_ = true;
        return;
    }
    if (recoveryRequested_) {
        if (query) return queryError(-221);
        return error(-221);
    }
    if (root == 'M' && second == 'M') {
        if (matches(header, "MMEMory:CATalog")) return catalogCommand(arg, argBytes, query);
        if (matches(header, "MMEMory:DATA")) return fileCommand(arg, argBytes, query, false);
        if (matches(header, "MMEMory:DELete")) return fileCommand(arg, argBytes, query, true);
    }
    if (systemChild == 'R' && matches(header, "SYSTem:REMote")) return remoteCommand(arg, argBytes, query);
    if (query && argBytes && meter_ && systemChild == 'D' &&
        (matches(header, "SYSTem:DMM:HOLD:ARM") || matches(header, "SYSTem:DMM:STATistics:RESet"))) return queryError(-108);
    if (query && argBytes && !matches(header, "SYSTem:CALibration:GAIN:REFerence") &&
        !matches(header, "SYSTem:CALibration:GAIN:GROund") &&
        !(scope_ && wave_ && (matches(header, "WAVeform:ENVelope") || matches(header, "WAVeform:VIEW") ||
                            matches(header, "WAVeform:MEASure") || matches(header, "ACQuire:PROGress")))) return error(-224);
    if (systemChild == 'I' && matches(header, "SYSTem:IDN:PROFile")) {
        if (!meter_) {
            if (query) queryError(-241);
            else error(-241);
        } else if (query) reply(meter_->powerSettings().compatibleUsbIdentity ? "COMPAT\n" : "NATIVE\n");
        else {
            char value[48];
            if (!argument(arg, argBytes, value)) error(argBytes ? -104 : -109);
            else if (matches(value, "NATive")) meter_->configureUsbIdentity(false);
            else if (matches(value, "COMPATible")) meter_->configureUsbIdentity(true);
            else error(-224);
        }
        return;
    }
    if (common && query && matches(header, "*IDN")) {
        if (compatibleMeterIdentity()) return reply("CarlOSC,XDM1041,0," CARLOSC_VERSION "\n");
        if (meter_ && meter_->powerSettings().compatibleUsbIdentity && scope_ && scope_->active() && !generator_.active())
            return reply("CarlOSC,DS1052,0," CARLOSC_VERSION "\n");
        return reply("CarlOSC,ZT703S,0," CARLOSC_VERSION "\n");
    }
    if (systemChild == 'P' && matches(header, "SYSTem:PREFerences")) {
        if (!query) return error(-109);
        if (!meter_ || !scope_) return queryError(-221);
        const Preferences preferences{meter_->powerSettings(), scope_->traceInterpolation(), uint8_t(scope_->traceStyle()),
                                      scope_->waveformAa(), scope_->measurementViewport(), meter_->logSettings(),
                                      meter_->uiPreferences(), meter_->holdTiming(), meter_->selectionPreference(),
                                      scope_->acquisitionPreferences(), generator_.preferences(), meter_->rotations(),
                                      scope_->impedanceReferenceProfiles()};
        uint8_t bytes[PreferenceJournal::DiskFileBytes];
        const unsigned length = PreferenceJournal::exportDisk(preferences, bytes);
        constexpr char Hex[] = "0123456789ABCDEF";
        char out[sizeof bytes * 2 + 2];
        for (unsigned i = 0; i < length; ++i) {
            out[2 * i] = Hex[bytes[i] >> 4];
            out[2 * i + 1] = Hex[bytes[i] & 15];
        }
        out[length * 2] = '\n';
        out[length * 2 + 1] = 0;
        return reply(out);
    }
    const char childSecond = systemChild ? upper(systemSuffix[2]) : 0;
    const bool performance = systemChild == 'P' && childSecond == 'E';
    if ((systemChild == 'B' || performance) && timingCommand(header, query, systemChild == 'B')) return;
    const bool power = systemChild == 'P' && childSecond == 'O';
    const bool idleDisplay = systemChild == 'D' && childSecond == 'I';
    if ((power || idleDisplay) && powerCommand(header, arg, argBytes, query)) return;
    if (systemChild == 'C' && calibrationCommand(header, arg, argBytes, query)) return;
    if (root == 'D' && second == 'E' && decoderCommand(header, argBytes, query)) return;
    if (systemChild == 'K' && matches(header, "SYSTem:KEY")) return keyCommand(arg, argBytes, query);
    if (systemChild == 'M' && matches(header, "SYSTem:MODE")) return modeCommand(arg, argBytes, query);
    if (root == 'D' && matches(header, "DISPlay:WAVeform:AA")) {
        if (!scope_) {
            if (query) return queryError(-241);
            return error(-241);
        }
        if (query) return number(scope_->waveformAa());
        char value[48];
        if (!argument(arg, argBytes, value)) return error(argBytes ? -104 : -109);
        const bool enabled = matches(value, "ON") || matches(value, "1");
        if (!enabled && !matches(value, "OFF") && !matches(value, "0")) return error(-224);
        return scope_->configureWaveformAa(enabled);
    }
    if ((root == 'D' && matches(header, "DISPlay:DATA")) || (root == 'H' && matches(header, "HCOPy:DATA"))) {
        if (!query) return error(-108);
        return screenReply();
    }
    if (source && query && matches(header, "SOURce:ARBitrary:DATA")) return dataReply();
    if (source && query && matches(header, "SOURce:ARBitrary:POINts")) return number(generator_.arbitraryPoints());
    if (source && query && matches(header, "SOURce:ARBitrary:SOURce")) {
        constexpr const char *Sources[] = {"NONE\n", "LOCAL\n", "FILE\n", "REM\n"};
        return reply(Sources[unsigned(generator_.arbitrarySource())]);
    }

    const bool meterRoot = (systemChild == 'D' && childSecond == 'M') || root == 'A' || root == 'C' || root == 'F' || root == 'R' ||
                           (root == 'D' && second == 'M') || (root == 'M' && second == 'E');
    if (meterRoot && meterCommand(header, arg, argBytes, query)) return;
    const bool scopeRoot = root == 'A' || root == 'C' || root == 'M' || root == 'R' || root == 'T' || root == 'W' ||
                           (root == 'S' && (second == 'I' || second == 'T'));
    if (scopeRoot && scopeCommand(root, header, arg, argBytes, query)) return;
    if (source && generatorLevelCommand(header, arg, argBytes, query)) return;
    if (!source && root != 'O') return error(-113);

    if (matches(header, "OUTPut:STARtup")) {
        if (query) return reply("OFF\n");
        char value[48];
        if (!argument(arg, argBytes, value)) return error(argBytes ? -104 : -109);
        if (matches(value, "RESTore")) return error(-221);
        if (matches(value, "OFF")) return;
        return error(-224);
    }

    const bool rate = matches(header, "SOURce:ARBitrary:SRATe"), frequency = matches(header, "SOURce:FREQuency");
    const bool wave = matches(header, "SOURce:FUNCtion"), output = matches(header, "OUTPut");
    if (!(rate || frequency || wave || output)) return error(-113);
    const bool emptyAwg = generator_.arbitrary() && !generator_.arbitraryPoints();
    if (query) {
        if (rate) return number(generator_.sampleRate());
        if (output) return number(generator_.outputRunning());
        if (frequency) {
            if (emptyAwg) return queryError(-221);
            const uint64_t microHz = generator_.arbitrary() ?
                (uint64_t(generator_.sampleRate()) * 1000000 + generator_.arbitraryPoints() / 2) / generator_.arbitraryPoints() :
                uint64_t(generator_.milliHz()) * 1000;
            char text[40];
            auto *end = writeNumber(text, microHz / 1000000);
            *end++ = '.';
            end = writeNumber(end, microHz % 1000000, 6);
            *end++ = '\n';
            *end = 0;
            return reply(text);
        }
        char name[12];
        unsigned i = 0;
        const char *const full = WaveNames[unsigned(generator_.wave())];
        while (full[i] >= 'A' && full[i] <= 'Z') { name[i] = full[i]; ++i; }
        name[i++] = '\n';
        name[i] = 0;
        return reply(name);
    }

    char text[48];
    if (!argBytes) return error(-109);
    if (!argument(arg, argBytes, text)) return error(-104);
    if (output) {
        const bool on = matches(text, "ON") || matches(text, "1");
        if (!on && !matches(text, "OFF") && !matches(text, "0")) return error(-224);
        if (on && emptyAwg) return error(-221);
        if (!generator_.configureOutput(on)) error(-200);
        return;
    }
    if (wave) {
        for (unsigned i = 0; i < unsigned(GeneratorWave::Count); ++i) {
            if (!matches(text, WaveNames[i])) continue;
            if (!generator_.configureWave(GeneratorWave(i))) error(-200);
            return;
        }
        return error(-224);
    }
    Decimal value;
    if (!numeric(text, value, frequency ? NumberUnit::Frequency : NumberUnit::None)) return error(-104);
    if (frequency && emptyAwg) return error(-221);
    const bool sampleRate = rate || generator_.arbitrary();
    const unsigned factor = frequency && sampleRate ? generator_.arbitraryPoints() : 1;
    uint64_t requested;
    if (!scaled(value, factor, sampleRate ? 0 : 3, rate, requested) || !requested) return error(-222);
    if (sampleRate) {
        if (requested > generator_.maximumSampleRate()) return error(-222);
        if (!generator_.configureSampleRate(uint32_t(requested))) error(-200);
    } else if (requested > UINT32_MAX || !generator_.configureFrequency(uint32_t(requested))) error(-222);
}
}
