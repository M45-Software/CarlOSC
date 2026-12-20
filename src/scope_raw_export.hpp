// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

namespace carl {
class Scope;

// Native OpenOSC OSCRAW1 version 3, or version 4 for interleaved CH1.
class ScopeRawExport {
public:
    static constexpr unsigned HeaderBytes = 160;
    bool begin(const Scope &scope);
    unsigned size() const { return payload_ ? HeaderBytes + payload_ : 0; }
    unsigned offset() const { return offset_; }
    bool matches(const Scope &scope) const;
    bool prepare(const Scope &scope);
    unsigned read(const Scope &scope, char *out, unsigned capacity);

private:
    char header_[HeaderBytes]{};
    uint32_t revision_ = 0, crc_ = 0;
    unsigned payload_ = 0, hashed_ = 0, offset_ = 0, channels_ = 0;
    bool prepared_ = false;
};
}
