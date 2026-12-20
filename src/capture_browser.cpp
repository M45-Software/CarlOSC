// SPDX-License-Identifier: MPL-2.0
#include "capture_browser.hpp"
#include "crc32.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
void CaptureBrowser::list(unsigned first) {
    first_ = first;
    seen_ = count_ = selected_ = 0;
    opened_ = more_ = false;
    state_ = State::Listing;
}

namespace {
bool extension(const char *name, const char *wanted) {
    const char *ext = std::strrchr(name, '.');
    if (!ext) return false;
    for (++ext; *ext && *wanted; ++ext, ++wanted) {
        const char upper = *ext >= 'a' && *ext <= 'z' ? char(*ext - 'a' + 'A') : *ext;
        if (upper != *wanted) return false;
    }
    return !*ext && !*wanted;
}
uint32_t le32(const uint8_t *p) {
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
}

bool CaptureBrowser::previewRaw() const { return count_ && extension(entries_[selected_].name,"RAW"); }
bool CaptureBrowser::previewSupported() const {
    return count_ && (previewRaw() || extension(entries_[selected_].name,"CSV"));
}

// Open only while reading one page. Acquisition and the other storage clients
// can continue while the operator inspects the saved data.
bool CaptureBrowser::loadPage(AwgStorage &storage) {
    uint32_t bytes;
    if (storage.openRemoteFile(AwgStorage::DataFolder::Captures, entries_[selected_].name, bytes)) return false;
    struct Close { AwgStorage &storage; ~Close() { storage.closeRemoteRead(); } } close{storage};
    if (previewRaw()) {
        uint8_t header[160];
        if (storage.readRemoteFile(header,sizeof header) != sizeof header || std::memcmp(header,"OSCRAW1",8) ||
            header[8] != sizeof header || header[9] || header[50] < 1 || header[50] > 3 ||
            le32(header+156) != ~crc32::update(UINT32_MAX, header,156)) return false;
        previewChannels_ = header[50];
        const unsigned stride = previewChannels_ == 3 ? 2 : 1;
        const unsigned samples = le32(header+16), payload = bytes - sizeof header;
        if (!samples || samples != payload / stride || payload % stride || payload != le32(header+12) ||
            previewOffset_ >= samples || !storage.seekRemoteFile(sizeof header + previewOffset_ * stride)) return false;
        previewCount_ = std::min(PreviewSamples,samples - previewOffset_);
        previewNext_ = previewOffset_ + previewCount_ < samples ? previewOffset_ + previewCount_ : 0;
        return storage.readRemoteFile(preview_,previewCount_ * stride) == previewCount_ * stride;
    }
    // CarlOSC waveform CSV rows fit within TextWidth. Bound reads even for
    // files copied from a PC, and retain the exact byte offset of each page.
    uint8_t data[512];
    if (prevPage_) {
        const auto start = previewOffset_ > sizeof data ? previewOffset_ - sizeof data : 0u;
        unsigned length = previewOffset_ - start;
        if (!storage.seekRemoteFile(start) || storage.readRemoteFile(data,length) != length) return false;
        unsigned lines = 0;
        while (length && (data[length-1] != '\n' || ++lines <= TextRows)) --length;
        previewOffset_ = start + length;
        prevPage_ = false;
    }
    if (previewOffset_ >= bytes || !storage.seekRemoteFile(previewOffset_)) return false;
    const unsigned length = std::min<unsigned>(sizeof data,bytes-previewOffset_);
    if (storage.readRemoteFile(data,length) != length) return false;
    previewCount_ = 0;
    unsigned pos = 0;
    while (previewCount_ < TextRows && pos < length) {
        auto *row = preview_ + previewCount_ * (TextWidth + 1);
        unsigned n = 0;
        while (pos < length && data[pos] != '\n') {
            const unsigned ch = data[pos++];
            if (ch == '\r') continue;
            if (ch < 32 || ch > 126) return false;
            if (n < TextWidth) row[n++] = uint8_t(ch);
        }
        if (pos == length && previewOffset_ + pos != bytes) {
            if (!previewCount_) return false;
            break;
        }
        row[n] = 0;
        ++previewCount_;
        if (pos < length) ++pos;
        previewNext_ = previewOffset_ + pos < bytes ? previewOffset_ + pos : 0;
    }
    return previewCount_ != 0;
}

bool CaptureBrowser::key(Key key) {
    if (state_ == State::Ready && key == Key::F1 && previewSupported()) {
        previewOffset_ = previewNext_ = 0;
        prevPage_ = false;
        state_ = State::Opening;
        return true;
    }
    if (state_ == State::Opening || state_ == State::Preview || state_ == State::PreviewError) {
        if (key == Key::F4 || key == Key::Mode) state_ = State::Ready;
        else if (state_ == State::Preview && key == Key::Right && previewNext_) {
            previewOffset_ = previewNext_;
            state_ = State::Opening;
        } else if (state_ == State::Preview && key == Key::Left && previewOffset_) {
            if (previewRaw()) previewOffset_ -= std::min(PreviewSamples,previewOffset_);
            else prevPage_ = true;
            state_ = State::Opening;
        } else return false;
        return true;
    }
    if (state_ == State::Deleting) return false;
    if (state_ == State::Clearing) {
        if (key != Key::F4 || stopClear_) return false;
        stopClear_ = true;
        return true;
    }
    if (state_ == State::Confirm || state_ == State::ConfirmClear) {
        if (key == Key::F1) {
            opened_ = false;
            if (state_ == State::ConfirmClear) {
                cleared_ = 0;
                clearingFile_ = stopClear_ = false;
                state_ = State::Clearing;
            } else state_ = State::Deleting;
        } else if (key == Key::F4 || key == Key::Mode) state_ = State::Ready;
        else return false;
        return true;
    }
    if (key == Key::F4 || key == Key::Mode || key == Key::Menu) state_ = State::Closed;
    else if (state_ == State::DeleteError && key == Key::F2) list(first_);
    else if (state_ != State::Ready) return false;
    else if (key == Key::Left && hasPrevious()) list(first_ - PageSize);
    else if (key == Key::Right && more_) list(first_ + PageSize);
    else if (key == Key::Up && selected_) --selected_;
    else if (key == Key::Down && selected_ + 1 < count_) ++selected_;
    else if (key == Key::F2 && count_ && writable_) state_ = State::ConfirmClear;
    else if (key == Key::F3 && count_ && writable_) state_ = State::Confirm;
    else return false;
    return true;
}

bool CaptureBrowser::clear(AwgStorage &storage, bool available, NorWriteBatch *writer) {
    using Delete = AwgStorage::DeleteState;
    using Read = AwgStorage::SavedRead;
    if (clearingFile_) {
        if (storage.deleteState() == Delete::Busy) return false;
        clearingFile_ = false;
        if (storage.deleteState() == Delete::Complete) ++cleared_;
        else state_ = State::DeleteError;
        return true;
    }
    if (stopClear_) {
        storage.closeCaptureList();
        list(0);
        return true;
    }
    if (!available) {
        storage.closeCaptureList();
        opened_ = false;
        return false;
    }
    if (!writer || (!opened_ && !storage.beginCaptureList())) {
        storage.closeCaptureList();
        state_ = State::DeleteError;
        return true;
    }
    opened_ = true;
    // Open a fresh directory after each verified unlink. Its old cursor is no
    // longer valid after remounting for the write, and FatFs can reuse slots.
    for (unsigned step = 0; step < 8; ++step) {
        Entry candidate{};
        const auto result = storage.nextCapture(candidate.name, candidate.bytes);
        if (result == Read::Item && !candidate.name[0]) continue;
        storage.closeCaptureList();
        opened_ = false;
        if (result == Read::End) list(0);
        else if (result == Read::Item && storage.beginCaptureDelete(*writer, candidate.name)) {
            clearingFile_ = true;
            return false;
        } else state_ = State::DeleteError;
        return true;
    }
    return false;
}

bool CaptureBrowser::service(AwgStorage &storage, bool available, NorWriteBatch *writer) {
    if (state_ == State::Opening) {
        if (!available) return false;
        state_ = loadPage(storage) ? State::Preview : State::PreviewError;
        return true;
    }
    if (state_ == State::Clearing) return clear(storage, available, writer);
    if (state_ == State::Deleting) {
        using Delete = AwgStorage::DeleteState;
        if (!opened_) {
            if (!available) return false;
            if (writer && storage.beginCaptureDelete(*writer, entries_[selected_].name)) {
                opened_ = true;
                return false;
            }
            state_ = State::DeleteError;
        } else if (storage.deleteState() == Delete::Complete) list(first_);
        else if (storage.deleteState() == Delete::Failed) state_ = State::DeleteError;
        else return false;
        return true;
    }
    if (state_ != State::Listing || !opened_ || !available) {
        storage.closeCaptureList();
        opened_ = false;
    }
    if (state_ != State::Listing || !available) return false;
    if (!opened_) {
        if (!storage.beginCaptureList()) { state_ = State::ReadError; return true; }
        opened_ = true;
        seen_ = count_ = 0;
    }
    for (unsigned step = 0; step < 8; ++step) {
        Entry item{};
        const auto result = storage.nextCapture(item.name, item.bytes);
        if (result == AwgStorage::SavedRead::Item && !item.name[0]) continue;
        if (result == AwgStorage::SavedRead::Item && seen_++ < first_) continue;
        if (result == AwgStorage::SavedRead::Item && count_ < PageSize) {
            entries_[count_++] = item;
            continue;
        }
        storage.closeCaptureList();
        opened_ = false;
        if (result == AwgStorage::SavedRead::Error) state_ = State::ReadError;
        else if (!count_ && first_) list(first_ - PageSize);
        else {
            more_ = result == AwgStorage::SavedRead::Item;
            state_ = State::Ready;
        }
        return true;
    }
    return false;
}
}
