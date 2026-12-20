// SPDX-License-Identifier: MPL-2.0
#include "nor_write_batch.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
namespace {
bool erasedPage(const uint8_t *page) {
    return std::all_of(page, page + NorWriteBatch::PageBytes, [](uint8_t byte) { return byte == 255; });
}
}

bool NorWriteBatch::begin(uint32_t capacity) {
    if (state_ != State::Idle || (buffersBusy_ && *buffersBusy_) || !capacity || capacity % BlockBytes) return false;
    count_ = block_ = page_ = 0;
    capacity_ = capacity;
    staged_ = true;
    full_ = false;
    state_ = State::Staging;
    return true;
}

bool NorWriteBatch::inRange(uint32_t address, unsigned size) const {
    return address <= capacity_ && size <= capacity_ - address;
}

unsigned NorWriteBatch::find(uint32_t address) const {
    for (unsigned i = 0; i < count_; ++i)
        if (blocks_[i].address == address) return i;
    return count_;
}

bool NorWriteBatch::write(uint32_t address, const uint8_t *data, unsigned size) {
    if (state_ != State::Staging || !staged_) return false;
    if (!inRange(address, size) || (size && !data)) return staged_ = false;
    while (size) {
        const unsigned offset = address % BlockBytes;
        const uint32_t base = address - offset;
        const unsigned chunk = std::min(size, BlockBytes - offset);
        const unsigned slot = find(base);
        if (slot == MaximumBlocks) { full_ = true; return staged_ = false; }
        auto &block = blocks_[slot];
        if (slot == count_) {
            block.address = base;
            block.knownPages = block.stagedPages = 0;
            ++count_;
        }
        const unsigned end = offset + chunk;
        const unsigned firstPage = offset / PageBytes, lastPage = (end - 1) / PageBytes;
        const auto preserve = [&](unsigned page) {
            const auto mask = uint16_t(1u << page);
            if (block.knownPages & mask) return true;
            const auto start = page * PageBytes;
            if (!read_(base + start, block.data + start, PageBytes)) return false;
            block.knownPages |= mask;
            return true;
        };
        // Only a partial page needs its original bytes during the staging call.
        if ((offset % PageBytes && !preserve(firstPage)) || (end % PageBytes && !preserve(lastPage)))
            return staged_ = false;
        const auto pages = uint16_t(((1u << (lastPage - firstPage + 1)) - 1) << firstPage);
        std::memcpy(block.data + offset, data, chunk);
        block.knownPages |= pages;
        block.stagedPages |= pages;
        address += chunk;
        data += chunk;
        size -= chunk;
    }
    return true;
}

bool NorWriteBatch::read(uint32_t address, uint8_t *data, unsigned size) const {
    if (state_ != State::Staging || !staged_ || !inRange(address, size) || (size && !data)) return false;
    while (size) {
        const unsigned offset = address % BlockBytes;
        const unsigned chunk = std::min(size, BlockBytes - offset);
        const unsigned slot = find(address - offset);
        if (slot == count_) {
            if (!read_(address, data, chunk)) return false;
        } else {
            const auto &block = blocks_[slot];
            const unsigned end = offset + chunk;
            const auto known = [&](unsigned byte) { return (block.knownPages >> (byte / PageBytes)) & 1u; };
            for (unsigned at = offset; at < end;) {
                const bool inMemory = known(at);
                unsigned next = std::min(end, (at / PageBytes + 1) * PageBytes);
                while (next < end && known(next) == inMemory) next = std::min(end, next + PageBytes);
                auto *const out = data + (at - offset);
                if (inMemory) std::memcpy(out, block.data + at, next - at);
                else if (!read_(block.address + at, out, next - at)) return false;
                at = next;
            }
        }
        address += chunk;
        data += chunk;
        size -= chunk;
    }
    return true;
}

bool NorWriteBatch::seal() {
    if (state_ != State::Staging || !staged_) return false;
    programPages_ = 0;
    step_ = Step::Preserve;
    nextPreserveBlock();
    state_ = count_ ? State::Writing : State::Complete;
    return true;
}

void NorWriteBatch::nextPreserveBlock() {
    while (block_ < count_ && blocks_[block_].knownPages == AllPages) ++block_;
    if (block_ == count_) {
        block_ = 0;
        step_ = Step::Check;
    }
}

void NorWriteBatch::nextBlock() {
    if (++block_ == count_) state_ = State::Complete;
    page_ = programPages_ = 0;
    step_ = Step::Check;
}

void NorWriteBatch::selectPage() {
    if (!programPages_) { nextBlock(); return; }
    page_ = unsigned(__builtin_ctz(unsigned(programPages_))) * PageBytes;
    step_ = Step::Program;
}

void NorWriteBatch::service(uint32_t now) {
    if (state_ != State::Writing) return;
    auto &block = blocks_[block_];
    const auto address = block.address + page_;
    const auto *page = block.data + page_;
    switch (step_) {
    case Step::Preserve: {
        // Finish every block image before issuing the first erase or program.
        const unsigned missing = uint16_t(~block.knownPages);
        const unsigned pageIndex = unsigned(__builtin_ctz(missing));
        const unsigned offset = pageIndex * PageBytes;
        if (!read_(block.address + offset, block.data + offset, PageBytes)) { state_ = State::Failed; return; }
        block.knownPages |= uint16_t(1u << pageIndex);
        nextPreserveBlock();
        break;
    }
    case Step::Check: {
        const unsigned remaining = block.stagedPages >> (page_ / PageBytes);
        page_ += unsigned(__builtin_ctz(remaining)) * PageBytes;
        uint8_t current[PageBytes];
        if (!read_(block.address + page_, current, sizeof current)) { state_ = State::Failed; return; }
        if (std::memcmp(current, block.data + page_, sizeof current)) {
            // Only program a previously erased page in place. If an occupied
            // page changes, rebuild the complete sector, including its neighbors.
            if (!erasedPage(current)) {
                page_ = 0;
                programPages_ = AllPages;
                step_ = Step::Erase;
                return;
            }
            programPages_ |= uint16_t(1u << (page_ / PageBytes));
        }
        page_ += PageBytes;
        if (!(block.stagedPages >> (page_ / PageBytes))) selectPage();
        break;
    }
    case Step::Erase:
        if (!erase_(block.address)) { state_ = State::Failed; return; }
        commandAt_ = now;
        step_ = Step::EraseWait;
        break;
    case Step::EraseWait:
    case Step::ProgramWait: {
        const auto status = poll_();
        if (status == Status::Busy && now - commandAt_ < 3000) return;
        if (status != Status::Ready) { state_ = State::Failed; return; }
        step_ = step_ == Step::EraseWait ? Step::Program : Step::Verify;
        break;
    }
    case Step::Program:
        if (erasedPage(page)) {
            step_ = Step::Verify;
            break;
        }
        if (!program_(address, page, PageBytes)) { state_ = State::Failed; return; }
        commandAt_ = now;
        step_ = Step::ProgramWait;
        break;
    case Step::Verify: {
        uint8_t verify[PageBytes];
        if (!read_(address, verify, sizeof verify) || std::memcmp(verify, page, sizeof verify)) {
            state_ = State::Failed;
            return;
        }
        programPages_ &= uint16_t(~(1u << (page_ / PageBytes)));
        selectPage();
        break;
    }
    }
}

bool NorWriteBatch::retry() {
    if (state_ != State::Failed || poll_() != Status::Ready) return false;
    if (step_ != Step::Preserve) {
        page_ = 0;
        programPages_ = AllPages;
        step_ = Step::Erase;
    }
    state_ = State::Writing;
    return true;
}

void NorWriteBatch::discard() {
    // Keep the only known image of an interrupted block in RAM until retry succeeds.
    if (state_ != State::Writing && state_ != State::Failed) state_ = State::Idle;
}
}
