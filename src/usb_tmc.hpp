// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "scpi_instrument.hpp"

namespace carl {
// USBTMC bulk message state. The USB device driver owns endpoint scheduling.
class UsbTmc {
public:
    static constexpr unsigned PacketBytes = 64;
    explicit UsbTmc(ScpiInstrument &scpi) : scpi_(scpi) {}
    bool poll(uint32_t now);
    bool acceptsOut() const { return canReceive() && !deferredBytes_; }
    bool receive(const uint8_t *data, unsigned count);
    bool wantsWork() const {
        return (programEnd_ && !scpi_.awaitingReply() && !scpi_.blocksCommands()) || scpi_.preparingPreview() ||
               ((requested_ || replyRemaining_) && scpi_.preparing());
    }
    bool readPacket(uint8_t (&packet)[PacketBytes], unsigned &count);
    struct Status {
        uint8_t outTag, inTag;
        bool outActive, inActive;
        uint32_t outBytes, inBytes;
    };
    Status status() const;
    void reset();
    void clear();
    void abortOut();
    void abortIn();
private:
    bool header();
    void endTransfer();
    void serviceProgram(bool starting = false);
    bool canReceive() const {
        return !scpi_.blocksCommands() && (!programEnd_ || scpi_.awaitingReply());
    }

    ScpiInstrument &scpi_;
    uint8_t input_[ScpiInstrument::MaximumMessage];
    char path_[ScpiInstrument::HeaderBytes]{};
    unsigned programAt_ = 0, programEnd_ = 0;
    uint8_t deferred_[PacketBytes];
    unsigned deferredBytes_ = 0;
    uint8_t header_[12]{}, replyHeader_[12]{};
    unsigned headerBytes_ = 0, messageBytes_ = 0, padding_ = 0;
    uint32_t remaining_ = 0, requested_ = 0;
    unsigned replyHeaderAt_ = sizeof replyHeader_, replyRemaining_ = 0, replyPadding_ = 0;
    unsigned outputGeneration_ = 0;
    uint32_t outBytes_ = 0, inBytes_ = 0;
    uint8_t inputTag_ = 0, requestTag_ = 0;
    bool end_ = false, overflow_ = false, failed_ = false, zlp_ = false;
};
}
