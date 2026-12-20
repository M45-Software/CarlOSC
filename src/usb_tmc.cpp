// SPDX-License-Identifier: MPL-2.0
#include "usb_tmc.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
void UsbTmc::abortOut() {
    headerBytes_ = messageBytes_ = padding_ = remaining_ = 0;
    programAt_ = programEnd_ = 0;
    deferredBytes_ = 0;
    end_ = overflow_ = failed_ = false;
}

void UsbTmc::abortIn() {
    const bool needsShortPacket = requested_ || replyRemaining_ || replyPadding_ || zlp_;
    programAt_ = programEnd_ = 0;
    requested_ = replyRemaining_ = replyPadding_ = 0;
    replyHeaderAt_ = sizeof replyHeader_;
    zlp_ = needsShortPacket;
    scpi_.discardOutput();
}

UsbTmc::Status UsbTmc::status() const {
    return {inputTag_, requestTag_, bool(messageBytes_ || remaining_ || padding_ || overflow_),
            bool(requested_ || replyRemaining_ || replyPadding_ || zlp_), outBytes_, inBytes_};
}

void UsbTmc::clear() {
    abortOut();
    abortIn();
    scpi_.reset();
}

void UsbTmc::reset() {
    clear();
    scpi_.restoreLocalControl();
    zlp_ = false;
    inputTag_ = requestTag_ = 0;
    outBytes_ = inBytes_ = 0;
}

bool UsbTmc::header() {
    if (!header_[1] || uint8_t(header_[1] ^ header_[2]) != 0xff ||
        header_[3] || header_[10] || header_[11]) return false;
    const uint32_t size = uint32_t(header_[4]) | (uint32_t(header_[5]) << 8) |
                          (uint32_t(header_[6]) << 16) | (uint32_t(header_[7]) << 24);
    if (header_[0] == 1) {
        if ((header_[8] & ~1u) || header_[9] || size > 1048576) return false;
        // A new host message supersedes any commands queued behind an unread reply.
        programAt_ = programEnd_ = 0;
        inputTag_ = header_[1];
        outBytes_ = 0;
        remaining_ = size;
        padding_ = (4 - (size & 3)) & 3;
        end_ = header_[8] & 1;
        if (size > sizeof input_ - messageBytes_) overflow_ = true;
        if (!size) endTransfer();
        return true;
    }
    if (header_[0] == 2) {
        // The host's receive limit can be larger than the pending response.
        if (!size || requested_ || replyRemaining_ || replyPadding_ || zlp_ || header_[8]) return false;
        requested_ = size;
        requestTag_ = header_[1];
        inBytes_ = 0;
        return true;
    }
    return false;
}

void UsbTmc::endTransfer() {
    if (!end_) return;
    if (overflow_) scpi_.oversize();
    else if (messageBytes_) {
        path_[0] = 0;
        programAt_ = 0;
        programEnd_ = messageBytes_;
        serviceProgram(true);
    }
    messageBytes_ = 0;
    end_ = overflow_ = false;
}

void UsbTmc::serviceProgram(bool starting) {
    // Bound the amount of synchronous command work between foreground acquisition passes.
    constexpr unsigned UnitsPerPass = 4;
    for (unsigned units = 0; programAt_ < programEnd_ && units < UnitsPerPass; ++units) {
        if (!(starting && !units) && (scpi_.blocksCommands() || scpi_.awaitingReply())) break;
        programAt_ += scpi_.programUnit(input_ + programAt_, programEnd_ - programAt_, path_);
    }
    if (programAt_ == programEnd_) programAt_ = programEnd_ = 0;
}

bool UsbTmc::receive(const uint8_t *data, unsigned count) {
    while (count && !failed_) {
        if (!canReceive()) {
            // Keep any tail from the current packet while the OUT endpoint is unarmed.
            if (count > sizeof deferred_ - deferredBytes_) {
                failed_ = true;
                return false;
            }
            std::memmove(deferred_ + deferredBytes_, data, count);
            deferredBytes_ += count;
            break;
        }
        if (remaining_) {
            const unsigned take = unsigned(std::min<uint32_t>(count, remaining_));
            if (!overflow_) {
                std::memcpy(input_ + messageBytes_, data, take);
                messageBytes_ += take;
            }
            remaining_ -= take;
            outBytes_ += take;
            data += take;
            count -= take;
            if (!remaining_ && !padding_) endTransfer();
        } else if (padding_) {
            const unsigned take = std::min(count, padding_);
            data += take;
            count -= take;
            padding_ -= take;
            if (!padding_) endTransfer();
        } else {
            header_[headerBytes_++] = *data++;
            --count;
            if (headerBytes_ == sizeof header_) {
                headerBytes_ = 0;
                failed_ = !header();
            }
        }
    }
    return !failed_;
}

bool UsbTmc::poll(uint32_t now) {
    scpi_.poll(now);
    serviceProgram();
    if (deferredBytes_ && canReceive()) {
        const auto count = deferredBytes_;
        deferredBytes_ = 0;
        return receive(deferred_, count);
    }
    return !failed_;
}

bool UsbTmc::readPacket(uint8_t (&packet)[PacketBytes], unsigned &count) {
    count = 0;
    if (zlp_) {
        zlp_ = false;
        return true;
    }
    if (requested_) {
        if (!scpi_.available()) return false;
        const unsigned total = unsigned(std::min<uint32_t>(requested_, scpi_.available()));
        std::memset(replyHeader_, 0, sizeof replyHeader_);
        replyHeader_[0] = 2;
        replyHeader_[1] = requestTag_;
        replyHeader_[2] = uint8_t(~requestTag_);
        for (unsigned i = 0; i < 4; ++i) replyHeader_[4 + i] = uint8_t(total >> (8 * i));
        replyHeader_[8] = total == scpi_.available();
        replyHeaderAt_ = 0;
        outputGeneration_ = scpi_.outputGeneration();
        replyRemaining_ = total;
        replyPadding_ = (4 - (total & 3)) & 3;
        requested_ = 0;
    }
    const unsigned headerBytes = sizeof replyHeader_ - replyHeaderAt_;
    const unsigned payload = std::min(PacketBytes - headerBytes, replyRemaining_);
    const bool intact = outputGeneration_ == scpi_.outputGeneration();
    if (intact && scpi_.ready() < payload) return false;
    while (replyHeaderAt_ < sizeof replyHeader_) packet[count++] = replyHeader_[replyHeaderAt_++];
    if (payload) {
        // A subsequently interrupted query cannot expose bytes from a new response.
        const unsigned read = intact ? scpi_.read(packet + count, payload) : 0;
        std::memset(packet + count + read, 0, payload - read);
        replyRemaining_ -= payload;
        inBytes_ += payload;
        count += payload;
    }
    if (!replyRemaining_) {
        while (replyPadding_ && count < PacketBytes) {
            packet[count++] = 0;
            --replyPadding_;
        }
        zlp_ = count == PacketBytes && !replyPadding_;
    }
    return count != 0;
}
}
