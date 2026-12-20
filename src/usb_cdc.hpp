// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "scpi_instrument.hpp"

namespace carl {
// CDC-ACM byte stream. SCPI programs end at CR or LF outside binary blocks.
class UsbCdc {
public:
    static constexpr unsigned PacketBytes = 64;
    explicit UsbCdc(ScpiInstrument &scpi, DebugSession *debug = nullptr) : scpi_(scpi), debug_(debug) {}
    void reset();
    bool poll(uint32_t now);
    bool acceptsOut() const { return packetAt_ == packetEnd_; }
    bool receive(const uint8_t *data, unsigned count);
    bool wantsWork() const;
    bool readPacket(uint8_t (&packet)[PacketBytes], unsigned &count);

private:
    bool append(uint8_t byte);
    void resetLine();
    void pollDebug(uint32_t now);
    bool usingDebug() const;

    ScpiInstrument &scpi_;
    DebugSession *debug_;
    unsigned debugReplyAt_ = 0, debugReplyEnd_ = 0;
#if defined(CARLOSC_USB_DEBUG)
    static constexpr unsigned InputBytes = DebugSession::HeaderBytes + DebugSession::MaxPayload;
#else
    static constexpr unsigned InputBytes = ScpiInstrument::MaximumMessage;
#endif
    static_assert(InputBytes >= DebugSession::HeaderBytes + DebugSession::MaxPayload);
    uint8_t input_[InputBytes];
    uint8_t packet_[PacketBytes];
    char path_[ScpiInstrument::HeaderBytes]{};
    unsigned size_ = 0, programAt_ = 0, packetAt_ = 0, packetEnd_ = 0;
    uint32_t blockBytes_ = 0;
    uint8_t lengthDigits_ = 0, quote_ = 0;
    bool blockPrefix_ = false, overflow_ = false, programReady_ = false, zlp_ = false;
};
}
