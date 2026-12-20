// SPDX-License-Identifier: MPL-2.0
#include "usb_cdc.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
bool UsbCdc::usingDebug() const {
#if defined(CARLOSC_USB_DEBUG)
    // The Debug image always supplies a DebugSession. Leave the SCPI parser unlinked.
    return true;
#else
    return debug_ != nullptr;
#endif
}

void UsbCdc::resetLine() {
    size_ = programAt_ = 0;
    blockBytes_ = 0;
    lengthDigits_ = quote_ = 0;
    blockPrefix_ = overflow_ = programReady_ = false;
    path_[0] = 0;
}

void UsbCdc::reset() {
    resetLine();
    packetAt_ = packetEnd_ = 0;
    zlp_ = false;
    debugReplyAt_ = debugReplyEnd_ = 0;
    if (usingDebug()) scpi_.resetDebug(*debug_);
    else {
        scpi_.reset();
        scpi_.restoreLocalControl();
    }
}

bool UsbCdc::receive(const uint8_t *data, unsigned count) {
    if (!acceptsOut() || count > PacketBytes) return false;
    if (count) std::memcpy(packet_, data, count);
    packetAt_ = 0;
    packetEnd_ = count;
    return true;
}

bool UsbCdc::append(uint8_t byte) {
    if (lengthDigits_) {
        if (byte >= '0' && byte <= '9') {
            blockBytes_ = blockBytes_ * 10 + byte - '0';
            --lengthDigits_;
        } else {
            blockBytes_ = 0;
            lengthDigits_ = 0;
            if (byte == '\n' || byte == '\r') return true;
        }
    } else if (blockBytes_) --blockBytes_;
    else {
        // A terminator also resynchronizes an unterminated quoted argument.
        if (byte == '\n' || byte == '\r') return true;
        if (blockPrefix_) {
            if (byte > '0' && byte <= '9') lengthDigits_ = uint8_t(byte - '0');
            blockPrefix_ = false;
        } else if (quote_) {
            if (byte == quote_) quote_ = 0;
        } else if (byte == '"' || byte == '\'') quote_ = byte;
        else if (byte == '#') blockPrefix_ = true;
    }
    if (size_ < sizeof input_) input_[size_++] = byte;
    else overflow_ = true;
    return false;
}

bool UsbCdc::wantsWork() const {
    if (usingDebug()) return debugReplyAt_ != debugReplyEnd_ || zlp_ || !acceptsOut();
    const bool dispatchable = !scpi_.awaitingReply() && !scpi_.blocksCommands();
    return scpi_.preparing() || scpi_.ready() || zlp_ || (dispatchable && (programReady_ || !acceptsOut()));
}

bool UsbCdc::poll(uint32_t now) {
    if (usingDebug()) {
        pollDebug(now);
        return true;
    }
    scpi_.poll(now);
    if (scpi_.awaitingReply() || scpi_.blocksCommands()) return true;
    while (!programReady_ && packetAt_ < packetEnd_) {
        if (!append(packet_[packetAt_++])) continue;
        if (overflow_) {
            scpi_.oversize();
            resetLine();
        } else if (size_) programReady_ = true;
        else resetLine();
    }
    constexpr unsigned UnitsPerPass = 4;
    for (unsigned unit = 0; programReady_ && unit < UnitsPerPass; ++unit) {
        if (scpi_.awaitingReply() || scpi_.blocksCommands()) break;
        programAt_ += scpi_.programUnit(input_ + programAt_, size_ - programAt_, path_);
        if (programAt_ == size_) resetLine();
    }
    return true;
}

void UsbCdc::pollDebug(uint32_t now) {
    if (debugReplyAt_ != debugReplyEnd_ || zlp_) return;
    constexpr unsigned Header = DebugSession::HeaderBytes;
    while (packetAt_ < packetEnd_) {
        const auto byte = packet_[packetAt_++];
        if (!size_ && byte != 0x43) continue;
        if (size_ == 1 && byte != 0x4f) {
            size_ = unsigned(byte == 0x43);
            continue;
        }
        input_[size_++] = byte;
        if (size_ < Header) continue;
        const unsigned bytes = input_[4] | unsigned(input_[5]) << 8;
        if (input_[2] != 1 || (input_[3] & 0x80) || bytes > DebugSession::MaxPayload) {
            size_ = 0;
            continue;
        }
        if (size_ != Header + bytes) continue;
        auto *reply = debug_->reply;
        const unsigned length = scpi_.debugRequest(*debug_, input_[3], input_ + Header, bytes, now);
        reply[0] = 0x43;
        reply[1] = 0x4f;
        reply[2] = 1;
        reply[3] = input_[3] | 0x80;
        reply[4] = uint8_t(length);
        reply[5] = uint8_t(length >> 8);
        size_ = debugReplyAt_ = 0;
        debugReplyEnd_ = Header + length;
        return;
    }
}

bool UsbCdc::readPacket(uint8_t (&packet)[PacketBytes], unsigned &count) {
    if (zlp_) {
        zlp_ = false;
        count = 0;
        return true;
    }
    if (usingDebug()) {
        count = std::min(debugReplyEnd_ - debugReplyAt_, PacketBytes);
        if (!count) return false;
        std::memcpy(packet, debug_->reply + debugReplyAt_, count);
        debugReplyAt_ += count;
        zlp_ = count == PacketBytes && debugReplyAt_ == debugReplyEnd_;
        return true;
    }
    const auto ready = std::min(scpi_.ready(), PacketBytes);
    if (!ready) return false;
    count = scpi_.read(packet, ready);
    zlp_ = count == PacketBytes && !scpi_.available();
    return count != 0;
}
}
