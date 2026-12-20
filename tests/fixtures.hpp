// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter.hpp"
#include "scope.hpp"
#include <algorithm>
#include <array>
#include <cassert>

namespace fixture {
using namespace carl;
inline void openMeterSetup(Meter &meter, uint32_t now) {
    meter.key(Key::Menu, now);
    assert(meter.info() && meter.setupPage() == Meter::SetupPage::Menu);
}

inline void openMeterSetupItem(Meter &meter, Meter::SetupItem item, uint32_t now) {
    assert(meter.info() && meter.setupPage() == Meter::SetupPage::Menu);
    const auto moveTo = [&](Meter::SetupItem target) {
        const auto list = meter.setupList(Meter::setupParent(target));
        const unsigned from = list.index(Meter::SetupItem(meter.setupRow())), to = list.index(target);
        for (unsigned i = std::min(from, to); i < std::max(from, to); ++i)
            meter.key(to > from ? Key::Down : Key::Up, now);
        assert(meter.setupRow() == unsigned(target));
    };
    const auto parent = Meter::setupParent(item);
    if (Meter::setupParent(Meter::SetupItem(meter.setupRow())) != parent) {
        if (Meter::setupParent(Meter::SetupItem(meter.setupRow())) != Meter::SetupItem::Count) meter.key(Key::F4, now);
        if (parent != Meter::SetupItem::Count) {
            moveTo(parent);
            meter.key(Key::Menu, now);
        }
    }
    moveTo(item);
    meter.key(Key::Menu, now);
}

inline void openPowerGroup(Meter &meter, Meter::PowerGroup group, uint32_t now) {
    assert(meter.powerSetup());
    if (!meter.powerCategories()) meter.key(Key::F4, now);
    assert(meter.powerCategories() && unsigned(group) < meter.powerGroupCount());
    const int delta = int(group) - int(meter.powerGroup());
    for (int i = 0; i < std::abs(delta); ++i) meter.key(delta < 0 ? Key::Up : Key::Down, now);
    meter.key(Key::Menu, now);
    assert(meter.powerGroup() == group);
}

inline void openScopeCursors(Scope &scope) {
    if (!scope.measurementMenu()) {
        if (scope.control() == Scope::Control::Zoom) scope.key(Key::F4);
        scope.key(Key::F4);
    }
    assert(scope.measurementMenu());
    const auto row = scope.spectrum() ? Scope::SpectrumRow : 0u;
    while (scope.analyzeRow() > row) scope.key(Key::Up);
    while (scope.analyzeRow() < row) scope.key(Key::Down);
    scope.key(Key::F3);
    assert(scope.cursorMenu());
}

inline void editMeterReadout(Meter &meter, Meter::ControlField field, uint32_t now) {
    openMeterSetupItem(meter, Meter::SetupItem::Controls, now);
    while (meter.controlField(meter.controlRow()) != field) meter.key(Key::Down, now);
    meter.key(Key::Menu, now);
}

inline void selectTraceControl(Scope &scope, Scope::Control control) {
    for (unsigned i = 0; i < 2 && scope.control() != control; ++i) scope.key(Key::F2);
    assert(scope.control() == control);
}

inline void selectChannelSetting(Scope &scope, Scope::ChannelSetting field) {
    assert(scope.channelMenu() && !scope.channelDensityEdit() && !scope.channelAnalogEdit());
    const unsigned from = unsigned(scope.channelSetting()), to = unsigned(field);
    assert(to < scope.channelSettingsCount());
    for (unsigned i = std::min(from, to); i < std::max(from, to); ++i)
        scope.key(to > from ? Key::Down : Key::Up);
    assert(scope.channelSetting() == field);
}

inline void selectTriggerField(Scope &scope, Scope::TriggerField field) {
    unsigned row = 0;
    while (row < scope.triggerFieldCount() && scope.triggerField(row) != field) ++row;
    assert(scope.triggerMenu() && row < scope.triggerFieldCount());
    const auto previous = scope.triggerMenuRow();
    for (unsigned i = std::min(row, previous); i < std::max(row, previous); ++i)
        scope.key(row > previous ? Key::Down : Key::Up);
}

// Exercise the front-panel Mode row, leaving the trigger card selected.
inline void selectTriggerMode(Scope &scope, Scope::TriggerMode mode) {
    if (scope.control() != Scope::Control::Trigger) scope.key(Key::F3);
    scope.key(Key::Menu);
    const auto previous = scope.triggerMenuRow();
    selectTriggerField(scope, Scope::TriggerField::Mode);
    const auto row = scope.triggerMenuRow();
    for (unsigned i = 0; i < 2 && scope.triggerMode() != mode; ++i) scope.key(Key::Right);
    assert(scope.triggerMode() == mode);
    for (unsigned i = std::min(row, previous); i < std::max(row, previous); ++i)
        scope.key(row > previous ? Key::Up : Key::Down);
    scope.key(Key::F4);
}

inline constexpr std::array<uint8_t,18> Overload =
    {0xff, 0x00, 0x10, 0x61, 0xeb, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfe, 0xff, 0xff, 0x0e, 0x50, 0xba};
inline void seal(std::array<uint8_t,18> &p) {
    unsigned sum = 255;
    for (unsigned i = 1; i < 17; ++i) {
        sum += p[i];
        if (i != 16) sum = (sum & 255) + (sum >> 8);
    }
    p[17] = uint8_t(sum);
}

inline std::array<uint8_t,18> packet(Function mode, const char *digits, unsigned decimals, bool neg = false, bool manual = false) {
    constexpr uint8_t segments[] = {0xeb, 0x0a, 0xad, 0x8f, 0x4e, 0xc7, 0xe7, 0x8a, 0xef, 0xcf};
    std::array<uint8_t,18> p{255};
    for (unsigned i = 0; i < 5; ++i) p[5-i] = segments[digits[i]-'0'];
    if (neg) p[5] |= 0x10;
    if (decimals) p[decimals] |= 0x10;
    p[11] = (mode == Function::Dc ? 0x10 : mode == Function::Ac ? 0x40 : 0) | (manual ? 8 : 4);
    p[16] = mode == Function::Resistance ? 0x60 : 2;
    seal(p);
    return p;
}

inline bool push(PacketStream &stream, const std::array<uint8_t,18> &packet, Reading &reading) {
    bool accepted = false;
    for (uint8_t b : packet) accepted |= stream.push(b, reading);
    return accepted;
}

inline std::array<uint8_t,18> dcMillivolts(const char *digits, unsigned decimals, bool negative = false) {
    auto frame = packet(Function::Dc, digits, decimals, negative);
    frame[16] |= 8;
    seal(frame);
    return frame;
}

inline void dmx512(uint32_t (&samples)[512]) {
    unsigned at = 0;
    const auto level = [&](bool high, unsigned length) {
        for (unsigned i = 0; i < length; ++i) samples[at++] = high ? 64 : 0;
    };
    level(true, 16);
    level(false, 176);
    level(true, 16);
    for (unsigned word : {0u, 0xa5u, 0x34u}) {
        level(false, 8);
        for (unsigned bit = 0; bit < 8; ++bit) level(word & (1u << bit), 8);
        level(true, 16);
    }
    level(true, 512 - at);
}

template<typename Sample, unsigned Size, unsigned Words>
void linFrame(Sample (&samples)[Size], const unsigned (&words)[Words], unsigned bitSamples = 6,
              unsigned offset = 0, unsigned sync = 0x55) {
    unsigned at = offset;
    const auto level = [&](bool high, unsigned bits) {
        for (unsigned i = 0; i < bits * bitSamples; ++i) samples[at++] = high ? 64 : 0;
    };
    const auto byte = [&](unsigned value) {
        level(false, 1);
        for (unsigned bit = 0; bit < 8; ++bit) level(value & (1u << bit), 1);
        level(true, 1);
    };
    level(true, 2);
    level(false, 13);
    level(true, 1);
    byte(sync);
    for (const auto word : words) byte(word);
    while (at < Size) samples[at++] = 64;
}

template<typename Sample, unsigned Size>
unsigned canFrame(Sample (&samples)[Size], unsigned id, bool extended, bool remote, unsigned dlc, const uint8_t *data,
                  unsigned offset = 0, unsigned lead = 12, bool ack = true, bool badCrc = false,
                  bool badStuff = false, bool badDelimiter = false) {
    constexpr unsigned BitSamples = 6;
    unsigned at = offset, run = 0, previous = 1, count = 0;
    uint8_t crcBits[128]{};
    const auto raw = [&](unsigned level) {
        assert(at + BitSamples <= Size);
        for (unsigned i = 0; i < BitSamples; ++i) samples[at++] = level ? 64 : 0;
    };
    const auto stuffed = [&](unsigned level) {
        raw(level);
        run = previous == level ? run + 1 : 1;
        previous = level;
        if (run != 5) return;
        raw(badStuff ? level : level ^ 1);
        badStuff = false;
        previous ^= 1;
        run = 1;
    };
    const auto field = [&](unsigned value, unsigned bits) {
        while (bits--) crcBits[count++] = uint8_t((value >> bits) & 1);
    };
    for (unsigned i = 0; i < lead; ++i) raw(1);
    field(0, 1);
    field(extended ? id >> 18 : id, 11);
    field(extended || remote, 1);
    field(extended, 1);
    if (extended) {
        field(id, 18);
        field(remote, 1);
    }
    field(0, 1);
    if (extended) field(0, 1);
    field(dlc, 4);
    for (unsigned i = 0; !remote && i < dlc && i < 8; ++i) field(data[i], 8);
    for (unsigned i = 0; i < count; ++i) stuffed(crcBits[i]);
    // Polynomial long division over the unstuffed message, independently of the decoder's CRC register.
    for (unsigned i = 0; i < count; ++i)
        if (crcBits[i]) for (unsigned j = 0; j < 16; ++j) crcBits[i + j] ^= (0xc599 >> (15 - j)) & 1;
    crcBits[count + 14] ^= badCrc;
    for (unsigned i = 0; i < 15; ++i) stuffed(crcBits[count + i]);
    raw(!badDelimiter);
    raw(!ack);
    raw(1);
    for (unsigned i = 0; i < 7; ++i) raw(1);
    for (unsigned i = at; i < Size; ++i) samples[i] = 64;
    return at;
}

template<typename Sample, unsigned Size>
unsigned canFdFrame(Sample (&samples)[Size], unsigned id, bool extended, unsigned dlc, const uint8_t *data,
                    unsigned nominal, unsigned faster = 0, bool badCrc = false, bool badCount = false,
                    bool badFixed = false, unsigned ackLength = 1, bool extraDelimiter = false, bool esi = false,
                    unsigned nominalPoint = 750, unsigned dataPoint = 750) {
    constexpr unsigned Length[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    unsigned at = 0, run = 0, last = 1, dynamic = 0, count = 0, period = nominal;
    uint8_t division[720]{};
    const auto raw = [&](unsigned level, unsigned width) {
        assert(at + width <= Size);
        for (unsigned i = 0; i < width; ++i) samples[at++] = level ? 64 : 0;
        last = level;
    };
    const auto physical = [&](unsigned level, unsigned width) {
        run = last == level ? run + 1 : 1;
        raw(level, width);
        division[count++] = uint8_t(level);
    };
    const auto bit = [&](unsigned level, bool switchRate = false) {
        if (run == 5) { physical(last ^ 1, period); ++dynamic; }
        physical(level, switchRate ? nominal * nominalPoint / 1000 + faster * (1000 - dataPoint) / 1000 : period);
        if (switchRate) period = faster;
    };
    const auto field = [&](unsigned value, unsigned width) {
        while (width--) bit((value >> width) & 1);
    };
    raw(1, 6 * nominal);
    field(0, 1);
    field(extended ? id >> 18 : id, 11);
    field(extended ? 3 : 0, 2); // SRR/RRS and IDE.
    if (extended) { field(id, 18); field(0, 1); }
    field(2, 2); // FDF = 1, res = 0.
    bit(faster != 0, faster != 0);
    field(esi, 1);
    field(dlc, 4);
    for (unsigned i = 0; i < Length[dlc]; ++i) field(data[i], 8);

    constexpr uint8_t StuffCodes[] = {0x0, 0x3, 0x6, 0x5, 0xc, 0xf, 0xa, 0x9};
    const auto code = StuffCodes[(dynamic + unsigned(badCount)) & 7];
    const unsigned crcLength = dlc > 10 ? 21 : 17;
    const unsigned polynomial = dlc > 10 ? 0x302899 : 0x3685b;
    raw(last ^ unsigned(!badFixed), period);
    for (unsigned i = 0; i < 4; ++i) {
        const unsigned value = (code >> (3 - i)) & 1;
        raw(value, period);
        division[count++] = uint8_t(value);
    }
    division[0] ^= 1; // The highest bit of the initial register is set.
    for (unsigned i = 0; i < count; ++i)
        if (division[i]) for (unsigned j = 0; j <= crcLength; ++j) division[i + j] ^= (polynomial >> (crcLength - j)) & 1;
    division[count + crcLength - 1] ^= badCrc;
    for (unsigned i = 0; i < crcLength; ++i) {
        if (!(i % 4)) raw(last ^ 1, period);
        raw(division[count + i], period);
    }
    raw(1, faster ? faster * dataPoint / 1000 + nominal * (1000 - nominalPoint) / 1000 : nominal);
    if (extraDelimiter) raw(1, nominal);
    raw(!ackLength, nominal * (ackLength ? ackLength : 1));
    raw(1, 8 * nominal); // ACK delimiter and EOF.
    for (unsigned i = at; i < Size; ++i) samples[i] = 64;
    return at;
}

inline void i2cRead(uint32_t (&samples)[512], bool tenBit = false) {
    unsigned at = 0;
    const auto drive = [&](bool data, bool clock, unsigned size = 3) {
        const unsigned value = (data ? 64u : 0u) | (clock ? 64u << 8 : 0u);
        while (size--) samples[at++] = value;
    };
    const auto bit = [&](bool level) { drive(level, false); drive(level, true); };
    const auto byte = [&](unsigned value, bool nack = false) {
        for (unsigned mask = 128; mask; mask >>= 1) bit(value & mask);
        bit(nack);
    };
    drive(true, true);
    drive(false, true);
    byte(tenBit ? 0xf4 : 0xa0);
    if (tenBit) byte(0xaa);
    byte(0x10);
    bit(true);
    drive(false, true);
    byte(tenBit ? 0xf5 : 0xa1);
    byte(0xa5, true);
    bit(false);
    drive(true, true, 512 - at);
}

inline unsigned spiWords(uint32_t (&samples)[512], unsigned value, unsigned bits = 8,
                         unsigned mode = 0, bool msb = true, bool swap = false, unsigned halfPeriod = 4) {
    unsigned at = 0;
    const bool idle = mode & 2;
    const auto drive = [&](bool clock, bool data, unsigned length) {
        const auto port = (clock ? 64u : 0) << (swap ? 8 : 0) | (data ? 64u : 0) << (swap ? 0 : 8);
        while (length--) samples[at++] = port;
    };
    for (unsigned burst = 0; burst < 2; ++burst) {
        drive(idle, false, 24);
        for (unsigned bit = 0; bit < bits; ++bit) {
            const bool data = value & (1u << (msb ? bits - 1 - bit : bit));
            drive(mode & 1 ? !idle : idle, data, halfPeriod);
            drive(mode & 1 ? idle : !idle, data, halfPeriod);
        }
        drive(idle, false, halfPeriod);
    }
    const unsigned end = at;
    drive(idle, false, 512 - at);
    return end;
}

inline void uartWords(uint32_t (&samples)[512], unsigned sampleHz, unsigned baud,
                      bool inverted = false, bool ch2 = false, bool repeated = false) {
    uint64_t bitEnd = 0;
    unsigned at = 0;
    const auto drive = [&](bool high, unsigned bits = 1) {
        bitEnd += uint64_t(bits) * sampleHz;
        const auto level = (high != inverted ? 64u : 0u) << (ch2 ? 8 : 0);
        const auto end = (bitEnd + baud / 2) / baud;
        while (at < end && at < 512) samples[at++] = level;
    };
    drive(true, 2);
    for (unsigned value : {0xb5u, 0x04u, 0xe3u, 0x69u, 0x51u, 0x1eu}) {
        drive(false);
        for (unsigned i = 0; i < 8; ++i) drive((repeated ? 0x55u : value) & (1u << i));
        drive(true);
    }
    const auto idle = (inverted ? 0u : 64u) << (ch2 ? 8 : 0);
    while (at < 512) samples[at++] = idle;
}
}
