// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <array>
#include <cstdint>

namespace carl {

// Stage the changed sectors in RAM before issuing any NOR commands. The owner
// can discard before sealing. Once sealed, retain the images until verified.
class NorWriteBatch {
public:
    static constexpr unsigned BlockBytes = 4096, PageBytes = 256, MaximumBlocks = 6;
    enum class Status : uint8_t { Busy, Ready, Fault };
    enum class State : uint8_t { Idle, Staging, Writing, Complete, Failed };
    using Read = bool (*)(uint32_t, uint8_t *, unsigned);
    using Erase = bool (*)(uint32_t);
    using Program = bool (*)(uint32_t, const uint8_t *, unsigned);
    using Poll = Status (*)();
    using Sector = uint8_t[BlockBytes];
    using Buffers = std::array<Sector *, MaximumBlocks>;
    NorWriteBatch(Read read, Erase erase, Program program, Poll poll, const Buffers &buffers)
        : read_(read), erase_(erase), program_(program), poll_(poll) {
        for (unsigned i = 0; i < MaximumBlocks; ++i) blocks_[i].data = *buffers[i];
    }
#if !defined(__ARM_ARCH_7EM__)
    NorWriteBatch(Read read, Erase erase, Program program, Poll poll)
        : read_(read), erase_(erase), program_(program), poll_(poll) {
        for (unsigned i = 0; i < MaximumBlocks; ++i) blocks_[i].data = owned_[i];
    }
#endif
    NorWriteBatch(const NorWriteBatch &) = delete;
    NorWriteBatch &operator=(const NorWriteBatch &) = delete;

    bool begin(uint32_t capacity);
    bool write(uint32_t address, const uint8_t *data, unsigned size);
    bool read(uint32_t address, uint8_t *data, unsigned size) const;
    bool seal();
    void service(uint32_t now);
    bool retry();
    void discard();
    State state() const { return state_; }
    bool stagingFull() const { return full_; }
    bool holdsBuffers() const { return state_ == State::Staging || state_ == State::Writing || state_ == State::Failed; }
    void blockBeginWhile(const bool &busy) { buffersBusy_ = &busy; }

private:
    struct Block {
        uint32_t address;
        uint16_t knownPages, stagedPages;
        uint8_t *data;
    };
    unsigned find(uint32_t address) const;
    bool inRange(uint32_t address, unsigned size) const;
    void nextPreserveBlock();
    void nextBlock();
    void selectPage();
    static constexpr unsigned Pages = BlockBytes / PageBytes;
    static_assert(Pages == 16);
    static constexpr uint16_t AllPages = UINT16_MAX;
    enum class Step : uint8_t { Preserve, Check, Erase, EraseWait, Program, ProgramWait, Verify };
    Read read_;
    Erase erase_;
    Program program_;
    Poll poll_;
    const bool *buffersBusy_ = nullptr;
    Block blocks_[MaximumBlocks];
#if !defined(__ARM_ARCH_7EM__)
    Sector owned_[MaximumBlocks];
#endif
    uint32_t capacity_ = 0, commandAt_ = 0;
    unsigned count_ = 0, block_ = 0, page_ = 0;
    State state_ = State::Idle;
    uint16_t programPages_ = 0;
    Step step_ = Step::Check;
    bool staged_ = false, full_ = false;
};

}
