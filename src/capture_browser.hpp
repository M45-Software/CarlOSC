// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "awg_storage.hpp"
#include "meter.hpp"

namespace carl {
class CaptureBrowser {
public:
    enum class State : uint8_t { Closed, Listing, Ready, Confirm, Deleting, ConfirmClear, Clearing, ReadError, DeleteError, Opening, Preview, PreviewError };
    static constexpr unsigned PageSize = 5;
    struct Entry { char name[AwgStorage::CaptureNameBytes]; uint32_t bytes; };

    State state() const { return state_; }
    bool active() const { return state_ != State::Closed; }
    unsigned count() const { return count_; }
    unsigned selected() const { return selected_; }
    bool hasPrevious() const { return first_ != 0; }
    bool hasNext() const { return more_; }
    bool canDelete() const { return writable_; }
    unsigned cleared() const { return cleared_; }
    bool stopping() const { return stopClear_; }
    const Entry &entry(unsigned row) const { return entries_[row]; }
    void allowDelete(bool writable) { writable_ = writable; }
    void open() { cleared_ = 0; list(0); }
    bool close() {
        if (state_ == State::Deleting || state_ == State::Clearing) return false;
        state_ = State::Closed;
        return true;
    }
    static constexpr unsigned PreviewSamples = 240, TextRows = 7, TextWidth = 42;
    bool previewSupported() const;
    bool previewRaw() const;
    unsigned previewCount() const { return previewCount_; }
    unsigned previewStart() const { return previewOffset_; }
    unsigned previewChannels() const { return previewChannels_; }
    uint8_t sample(unsigned i, unsigned channel) const {
        return preview_[previewChannels_ == 3 ? 2 * i + channel : i] ^ 128u;
    }
    const char *textRow(unsigned i) const { return reinterpret_cast<const char *>(preview_ + i * (TextWidth + 1)); }
    bool key(Key key);
    bool service(AwgStorage &storage, bool available, NorWriteBatch *writer);

private:
    bool loadPage(AwgStorage &storage);
    void list(unsigned first);
    uint8_t preview_[2 * PreviewSamples]{};
    unsigned previewOffset_ = 0, previewNext_ = 0, previewCount_ = 0, previewChannels_ = 0;
    bool prevPage_ = false;
    bool clear(AwgStorage &storage, bool available, NorWriteBatch *writer);
    Entry entries_[PageSize];
    unsigned count_ = 0, selected_ = 0, first_ = 0, seen_ = 0;
    bool more_ = false, opened_ = false, writable_ = false;
    unsigned cleared_ = 0;
    bool clearingFile_ = false, stopClear_ = false;
    State state_ = State::Closed;
};
}
