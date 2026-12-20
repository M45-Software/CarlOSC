// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "preferences.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
// Only use commands that keep the addressing state inherited from Recovery unchanged.
inline const char *settingsNorWriteIssue(bool (*read)(uint32_t, uint8_t *, unsigned), uint32_t capacity,
                                         const uint8_t *id = nullptr) {
    const auto word = [](const uint8_t *data) {
        return uint32_t(data[0]) | uint32_t(data[1]) << 8 | uint32_t(data[2]) << 16 | uint32_t(data[3]) << 24;
    };
    uint8_t header[8];
    if (!capacity) return "NOT DETECTED";
    if (!read(0, header, sizeof header)) return "SFDP READ ERROR";
    if (std::memcmp(header, "SFDP", 4) || header[5] != 1 || header[6] > 15) return "NO VALID SFDP";
    uint8_t basic[44]{}, instructions[8]{};
    unsigned basicWords = 0, basicRevision = 0;
    for (unsigned i = 0; i <= header[6]; ++i) {
        uint8_t parameter[8];
        if (!read(8 + 8 * i, parameter, sizeof parameter)) return "SFDP READ ERROR";
        if (parameter[7] != 255) continue;
        const uint32_t address = word(parameter + 4) & 0xffffff;
        if (parameter[0] == 0x81) return "SECTOR MAP UNSUPPORTED";
        if (parameter[2] != 1) continue;
        if (parameter[0] == 0 && parameter[3] >= 9 && parameter[3] > basicWords) {
            basicWords = parameter[3];
            basicRevision = parameter[1];
            if (!read(address, basic, std::min<unsigned>(basicWords * 4, sizeof basic))) return "SFDP READ ERROR";
        }
        if (parameter[0] == 0x84 && parameter[3] >= sizeof instructions / 4 &&
            !read(address, instructions, sizeof instructions)) return "SFDP READ ERROR";
    }
    // Puya's 16 MiB part documents a 256-byte page but advertises only nine BFPT words in SFDP 1.0.
    const bool puyaLegacyTable = id && id[0] == 0x85 && id[1] == 0x20 && id[2] == 0x18 &&
                                 capacity == 0x1000000 && basicWords == 9 && basicRevision == 0;
    if (basicWords < sizeof basic / 4 && !puyaLegacyTable) return "SFDP TABLE TOO SHORT";
    if (!puyaLegacyTable && (basic[40] >> 4) != 8) return "PAGE SIZE UNSUPPORTED";
    const unsigned addressMode = (basic[2] >> 1) & 3;
    const bool wide = capacity > 0x1000000;
    if (addressMode == 3 || (wide ? addressMode == 0 : addressMode == 2)) return "ADDRESS MODE UNSUPPORTED";
    const uint32_t density = word(basic + 4);
    const uint32_t exponent = density & 0x7fffffff;
    const uint64_t bits = density >> 31 ? (exponent < 35 ? uint64_t(1) << exponent : 0) : uint64_t(density) + 1;
    if (bits != uint64_t(capacity) * 8) return "DENSITY MISMATCH";
    const auto commands = word(instructions);
    for (unsigned type = 0; type < 4; ++type) {
        if (basic[28 + 2 * type] != 12 || basic[29 + 2 * type] != 0x20) continue;
        const uint32_t required = (1u << 0) | (1u << 6) | (1u << (9 + type)); // 0x13 read, 0x12 program, erase type.
        if (!wide || ((commands & required) == required && instructions[4 + type] == 0x21)) return nullptr;
    }
    return wide ? "4-BYTE OPCODES UNSUPPORTED" : "NO 4K ERASE COMMAND";
}

inline bool settingsNorSupportsWrites(bool (*read)(uint32_t, uint8_t *, unsigned), uint32_t capacity) {
    return settingsNorWriteIssue(read, capacity) == nullptr;
}

inline char *formatStorageNorId(char *out, const uint8_t (&id)[3]) {
    constexpr char Hex[] = "0123456789ABCDEF";
    for (unsigned i = 0; i < 3; ++i) {
        if (i) *out++ = ' ';
        *out++ = Hex[id[i] >> 4];
        *out++ = Hex[id[i] & 15];
    }
    return out;
}

// Known IDs retain read access on older chips without parameter tables. For a
// new part, require its tables to confirm the density and commands our board uses.
inline uint32_t storageNorCapacity(const uint8_t (&id)[3], bool (*readSfdp)(uint32_t, uint8_t *, unsigned)) {
    if (!id[0] || id[0] == 0xff || id[0] == 0x7f || id[2] < 0x16 || id[2] > 0x1c) return 0;
    const uint32_t bytes = uint32_t(1) << id[2];
    const bool knownMaker = id[0] == 0xef || id[0] == 0xc8 || id[0] == 0xc2 ||
                            id[0] == 0x20 || id[0] == 0x1c || id[0] == 0x85;
    const bool knownType = id[1] == 0x20 || id[1] == 0x40 || id[1] == 0x60;
    if (knownMaker && knownType) return bytes;
    return settingsNorSupportsWrites(readSfdp, bytes) ? bytes : 0;
}

struct StorageNorProbe {
    enum Status { Ready, Busy, StatusTimeout, StatusFF, IdTimeout, Unsupported };
    Status status = StatusTimeout;
    uint8_t id[3]{};
    uint32_t bytes = 0;

    const char *notice(char (&message)[32]) const {
        switch (status) {
        case Ready: return nullptr;
        case Busy: return "FILE STORAGE NOT READY AFTER 3 SECONDS.";
        case StatusTimeout: return "FLASH STATUS READ TIMED OUT.";
        case StatusFF: return "FLASH STATUS RETURNED FF.";
        case IdTimeout: return "FLASH ID READ TIMED OUT.";
        case Unsupported:
            if (!id[0] && !id[1] && !id[2]) return "FLASH ID RETURNED 00 00 00.";
            if (id[0] == 255 && id[1] == 255 && id[2] == 255) return "FLASH ID RETURNED FF FF FF.";
            std::strcpy(message, "FLASH ID XX XX XX UNSUPPORTED.");
            formatStorageNorId(message + 9, id);
            return message;
        }
        return nullptr;
    }
};

template<class ReadStatus, class ReadId, class Clock, class Delay>
StorageNorProbe probeStorageNor(ReadStatus readStatus, ReadId readId,
                                bool (*readSfdp)(uint32_t, uint8_t *, unsigned),
                                Clock now, Delay delay, uint32_t budgetMs) {
    const uint32_t start = now();
    StorageNorProbe result;
    for (;;) {
        uint8_t status;
        if (!readStatus(status)) result.status = StorageNorProbe::StatusTimeout;
        else if (status == 0xff) result.status = StorageNorProbe::StatusFF;
        else if (status & 1) result.status = StorageNorProbe::Busy;
        else if (!readId(result.id)) result.status = StorageNorProbe::IdTimeout;
        else {
            result.bytes = storageNorCapacity(result.id, readSfdp);
            result.status = result.bytes ? StorageNorProbe::Ready : StorageNorProbe::Unsupported;
        }
        if (result.bytes) return result;
        const uint32_t elapsed = now() - start;
        if (elapsed >= budgetMs) return result;
        // Poll an erase in progress promptly. Give an unresponsive chip longer between reads.
        const uint32_t interval = result.status == StorageNorProbe::Busy ? 5 : 50;
        delay(std::min(interval, budgetMs - elapsed));
    }
}

// The two slots are allocated by the Recovery FAT filesystem and each owns one erase block.
class NorPreferences {
public:
    static constexpr unsigned BlockBytes = 4096;
    enum class Status : uint8_t { Busy, Ready, Fault };
    using Read = bool (*)(uint32_t, uint8_t *, unsigned);
    using Erase = bool (*)(uint32_t);
    using Program = bool (*)(uint32_t, const uint8_t *, unsigned);
    using Poll = Status (*)();
    NorPreferences(Read read, Erase erase, Program program, Poll poll) : read_(read), erase_(erase), program_(program), poll_(poll) {}

    bool load(const uint32_t (&addresses)[2], Preferences &settings, bool writable) {
        enabled_ = false;
        if (addresses[0] == addresses[1] || addresses[0] % BlockBytes || addresses[1] % BlockBytes) return false;
        Preferences values[2];
        uint32_t serial[2]{};
        bool valid[2]{};
        bool isolated = true;
        uint8_t unused[128];
        for (unsigned i = 0; i < 2; ++i) {
            addresses_[i] = addresses[i];
            uint8_t record[PreferenceJournal::DiskFileBytes];
            if (!read_(addresses[i], record, sizeof record)) {
                isolated = false;
                continue;
            }
            const unsigned size = PreferenceJournal::diskRecordSize(record);
            if (!erased(record + size, sizeof record - size)) {
                isolated = false;
                continue;
            }
            valid[i] = PreferenceJournal::decodeDisk(record, size, values[i], serial[i]);
            for (unsigned at = sizeof record; at < BlockBytes;) {
                const unsigned chunk = BlockBytes - at < sizeof unused ? BlockBytes - at : sizeof unused;
                if (!read_(addresses[i] + at, unused, chunk) || !erased(unused, chunk)) {
                    isolated = false;
                    valid[i] = false;
                    break;
                }
                at += chunk;
            }
        }
        if (!valid[0] && !valid[1]) return false;
        current_ = valid[1] && (!valid[0] || int32_t(serial[1] - serial[0]) > 0) ? 1 : 0;
        sequence_ = serial[current_];
        settings = values[current_];
        saved_ = observed_ = settings;
        enabled_ = writable && isolated;
        return true;
    }

    // Check completion without waiting on the chip. A new save waits for stable settings.
    void service(const Preferences &settings, uint32_t now, bool quiet, bool shuttingDown = false, bool immediate = false) {
        if (!enabled_) return;
        if (busy()) {
            const auto status = poll_();
            if (status == Status::Busy && now - operationAt_ < 3000) return;
            if (status != Status::Ready) { fail(); return; }
            const auto address = addresses_[current_ ^ 1];
            if (stage_ == Stage::Erasing) {
                uint8_t blank[PreferenceJournal::DiskFileBytes];
                if (!read_(address, blank, sizeof blank) || !erased(blank, sizeof blank)) { fail(); return; }
            }
            if (programmed_ < writingSize_) {
                constexpr unsigned Page = 256;
                const unsigned length = std::min(Page, writingSize_ - programmed_);
                if (!program_(address + programmed_, writing_ + programmed_, length)) { fail(); return; }
                programmed_ += length;
                stage_ = Stage::Programming;
                operationAt_ = now;
            } else {
                uint8_t verify[PreferenceJournal::DiskFileBytes];
                if (!read_(address, verify, sizeof verify) || std::memcmp(verify, writing_, sizeof verify)) { fail(); return; }
                saved_ = committing_;
                current_ ^= 1;
                ++sequence_;
                stage_ = Stage::Idle;
            }
            return;
        }
        if (!PreferenceJournal::sameValues(settings, observed_)) {
            observed_ = settings;
            changedAt_ = now;
        }
        if (!quiet || PreferenceJournal::sameValues(settings, saved_) ||
            (!immediate && now - changedAt_ < 2000 && !generatorRestartCancellationPending(settings) &&
             !(shuttingDown && shutdownSavePending(settings))) ||
            !settings.holdTiming.valid() || !settings.meter.valid() || !settings.meterSelection.valid() ||
            !settings.scope.valid() || !settings.generator.valid() || !settings.rotations.valid()) return;
        const auto status = poll_();
        if (status == Status::Fault) { fail(); return; }
        if (status != Status::Ready) return;
        committing_ = settings;
        writingSize_ = PreferenceJournal::exportDisk(committing_, writing_, sequence_ + 1);
        programmed_ = 0;
        if (!erase_(addresses_[current_ ^ 1])) { fail(); return; }
        stage_ = Stage::Erasing;
        operationAt_ = now;
    }

    bool busy() const { return stage_ != Stage::Idle; }
    bool writable() const { return enabled_; }
    bool savePending(const Preferences &settings) const {
        return enabled_ && !PreferenceJournal::sameValues(settings, saved_);
    }
    bool rotationsSavePending(const Preferences &settings) const {
        return enabled_ && !(settings.rotations == saved_.rotations);
    }
    bool shutdownSavePending(const Preferences &settings) const {
        return enabled_ && (settings.power.batteryGainPermille != saved_.power.batteryGainPermille ||
                            settings.power.batteryOffsetMv != saved_.power.batteryOffsetMv ||
                            settings.power.fkeyHold != saved_.power.fkeyHold ||
                            settings.power.batteryPercent != saved_.power.batteryPercent ||
                            settings.power.batteryColorByPercent != saved_.power.batteryColorByPercent ||
                            settings.power.lowBatteryMode != saved_.power.lowBatteryMode ||
                            settings.power.powerSaver != saved_.power.powerSaver ||
                            settings.power.alternatingRows != saved_.power.alternatingRows ||
                            settings.power.scopeStatusTint != saved_.power.scopeStatusTint ||
                            rotationsSavePending(settings) || !(settings.impedanceReferences == saved_.impedanceReferences) ||
                            settings.meter.probeZero != saved_.meter.probeZero ||
                            !(settings.meter.typeK == saved_.meter.typeK) ||
                            settings.meter.largeReadout != saved_.meter.largeReadout ||
                            settings.meter.highDetail != saved_.meter.highDetail ||
                            settings.meter.hideTrailingZeros != saved_.meter.hideTrailingZeros || settings.meter.cycles != saved_.meter.cycles ||
                            settings.meter.favorites != saved_.meter.favorites ||
                            !(settings.meter.uiColors == saved_.meter.uiColors) || settings.meter.hybrid != saved_.meter.hybrid || !(settings.meter.appearance == saved_.meter.appearance) ||
                            settings.scope.layout != saved_.scope.layout || settings.scope.swapChannels != saved_.scope.swapChannels ||
                            settings.scope.persistence != saved_.scope.persistence ||
                            settings.scope.gridStyle != saved_.scope.gridStyle ||
                            settings.scope.plotColors != saved_.scope.plotColors ||
                            !(settings.scope.plotOverrides == saved_.scope.plotOverrides) ||
                            settings.scope.gridBrightness != saved_.scope.gridBrightness ||
                            settings.scope.reduction != saved_.scope.reduction ||
                            settings.scope.hiddenPlotLabels != saved_.scope.hiddenPlotLabels ||
                            settings.scope.view != saved_.scope.view || !(settings.scope.fft == saved_.scope.fft) ||
                            !(settings.scope.viewport == saved_.scope.viewport) ||
                            !(settings.scope.cursors == saved_.scope.cursors) ||
                            !(settings.scope.readouts == saved_.scope.readouts) ||
                            !(settings.scope.math == saved_.scope.math) ||
                            !(settings.scope.triggerLevels[0] == saved_.scope.triggerLevels[0]) ||
                            !(settings.scope.triggerLevels[1] == saved_.scope.triggerLevels[1]) ||
                            !(settings.scope.sweep == saved_.scope.sweep) ||
                            !(settings.scope.counter == saved_.scope.counter) ||
                            !(settings.scope.interleave == saved_.scope.interleave) ||
                            !(settings.scope.interleaveMatch == saved_.scope.interleaveMatch) ||
                            !(settings.scope.interleaveFir == saved_.scope.interleaveFir));
    }
    bool generatorRestartCancellationPending(const Preferences &settings) const {
        const auto &durable = busy() ? committing_.generator : saved_.generator;
        return enabled_ && durable.restoreOutput && durable.lastOutputOn &&
               (!settings.generator.restoreOutput || !settings.generator.lastOutputOn);
    }

private:
    static bool erased(const uint8_t *data, unsigned count) {
        for (unsigned i = 0; i < count; ++i) if (data[i] != 255) return false;
        return true;
    }
    void fail() { stage_ = Stage::Idle; enabled_ = false; }

    enum class Stage : uint8_t { Idle, Erasing, Programming } stage_ = Stage::Idle;
    Read read_;
    Erase erase_;
    Program program_;
    Poll poll_;
    uint32_t addresses_[2]{}, sequence_ = 0, changedAt_ = 0, operationAt_ = 0;
    Preferences saved_, observed_, committing_;
    uint8_t writing_[PreferenceJournal::DiskFileBytes];
    unsigned writingSize_ = 0, programmed_ = 0;
    unsigned current_ = 0;
    bool enabled_ = false;
};
}
