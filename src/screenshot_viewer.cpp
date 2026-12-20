// SPDX-License-Identifier: MPL-2.0
#include "screenshot_viewer.hpp"
#include "crc32.hpp"
#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace carl {
namespace {
uint32_t big(const uint8_t *bytes) {
    return uint32_t(bytes[0]) << 24 | uint32_t(bytes[1]) << 16 | uint32_t(bytes[2]) << 8 | bytes[3];
}

uint32_t little(const uint8_t *bytes, unsigned size) {
    uint32_t value = 0;
    for (unsigned i = 0; i < size; ++i) value |= uint32_t(bytes[i]) << (8 * i);
    return value;
}

uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue) {
    return uint16_t((red >> 3) << 11 | (green >> 2) << 5 | blue >> 3);
}

uint8_t paeth(int left, int above, int corner) {
    const int dl = std::abs(above - corner), da = std::abs(left - corner), dc = std::abs(left + above - 2 * corner);
    return uint8_t(dl <= da && dl <= dc ? left : da <= dc ? above : corner);
}

}

void ScreenshotReader::close() {
    if (!inflating_) return;
    inflateEnd(&stream_);
    workspace_.release(stream_);
    inflating_ = false;
}

bool ScreenshotReader::read(AwgStorage &storage, uint8_t *out, unsigned bytes) {
    if (bytes > fileBytes_ - offset_ || storage.readRemoteFile(out, bytes) != bytes) return false;
    offset_ += bytes;
    return true;
}

bool ScreenshotReader::seek(AwgStorage &storage, uint32_t offset) {
    if (offset > fileBytes_ || !storage.seekRemoteFile(offset)) return false;
    offset_ = offset;
    return true;
}

bool ScreenshotReader::bitmap(AwgStorage &storage, uint8_t (&header)[66]) {
    if (!read(storage, header + 8, sizeof header - 8)) return false;
    const auto dib = little(header + 14, 4), offset = little(header + 10, 4);
    const auto height = little(header + 22, 4), compression = little(header + 30, 4);
    const auto bits = little(header + 28, 2);
    if ((dib != 40 && dib != 52 && dib != 56 && dib != 108 && dib != 124) || little(header + 18, 4) != Width ||
        (height != Height && height != uint32_t(-Height)) || little(header + 26, 2) != 1 || offset < 14 + dib) return false;
    if (bits == 16) {
        if (compression != 3 || offset < 66 || little(header + 54, 4) != 0xf800 ||
            little(header + 58, 4) != 0x07e0 || little(header + 62, 4) != 0x001f) return false;
    } else if (bits != 24 || compression) return false;
    bitmapBytes_ = bits / 8;
    topDown_ = height != Height;
    static_assert((Width * 2) % 4 == 0 && (Width * 3) % 4 == 0);
    return uint64_t(offset) + bitmapBytes_ * Width * Height <= fileBytes_ && seek(storage, offset);
}

bool ScreenshotReader::png(AwgStorage &storage) {
    uint8_t header[25];
    constexpr uint8_t Format[] = {8, 2, 0, 0, 0};
    if (!read(storage, header, sizeof header) || big(header) != 13 || std::memcmp(header + 4, "IHDR", 4) ||
        big(header + 8) != Width || big(header + 12) != Height || std::memcmp(header + 16, Format, sizeof Format) ||
        ~crc32::update(UINT32_MAX, header + 4, 17) != big(header + 21)) return false;
    if (!workspace_.acquire(stream_, ZlibWorkspace::Use::Inflate)) return false;
    if (inflateInit(&stream_) != Z_OK) {
        workspace_.release(stream_);
        return false;
    }
    inflating_ = true;
    stream_.next_out = row_;
    stream_.avail_out = sizeof row_;
    std::memset(above_, 0, sizeof above_);
    return true;
}

bool ScreenshotReader::begin(AwgStorage &storage, uint32_t bytes) {
    close();
    constexpr uint32_t MaximumImageBytes = 1024 * 1024;
    if (bytes > MaximumImageBytes) return false;
    constexpr uint8_t Signature[] = {137, 'P', 'N', 'G', 13, 10, 26, 10};
    uint8_t header[66];
    fileBytes_ = bytes;
    offset_ = y_ = bitmapBytes_ = chunkBytes_ = 0;
    seenData_ = ended_ = drain_ = false;
    if (!read(storage, header, 8)) return false;
    if (header[0] == 'B' && header[1] == 'M') return bitmap(storage, header);
    return !std::memcmp(header, Signature, sizeof Signature) && png(storage);
}

ScreenshotReader::Result ScreenshotReader::refill(AwgStorage &storage) {
    if (!chunkBytes_) {
        uint8_t chunk[8];
        if (!read(storage, chunk, sizeof chunk)) return Result::Error;
        const auto size = big(chunk);
        if (fileBytes_ - offset_ < 4 || size > fileBytes_ - offset_ - 4) return Result::Error;
        const auto *type = chunk + 4;
        if (!std::memcmp(type, "IEND", 4)) {
            uint8_t crc[4];
            return !size && ended_ && fileBytes_ - offset_ == sizeof crc && read(storage, crc, sizeof crc) &&
                ~crc32::update(UINT32_MAX, type, 4) == big(crc) ? Result::Complete : Result::Error;
        }
        if (std::memcmp(type, "IDAT", 4)) {
            // Optional PNG chunks may surround the uninterrupted IDAT stream.
            if ((seenData_ && !ended_) || (!(type[0] & 32) && std::memcmp(type, "PLTE", 4))) return Result::Error;
            return seek(storage, offset_ + size + 4) ? Result::Busy : Result::Error;
        }
        if (ended_ && size) return Result::Error;
        seenData_ = true;
        chunkBytes_ = size;
        crc_ = crc32::update(UINT32_MAX, type, 4);
    }
    const unsigned count = std::min<uint32_t>(chunkBytes_, sizeof input_);
    if (count && !read(storage, input_, count)) return Result::Error;
    crc_ = crc32::update(crc_, input_, count);
    chunkBytes_ -= count;
    if (!chunkBytes_) {
        uint8_t crc[4];
        if (!read(storage, crc, sizeof crc) || ~crc_ != big(crc)) return Result::Error;
    }
    stream_.next_in = input_;
    stream_.avail_in = count;
    return Result::Busy;
}

bool ScreenshotReader::decodeRow(ScreenSnapshot &preview) {
    const unsigned filter = row_[0];
    if (filter > 4 || y_ >= Height) return false;
    auto *rgb = row_ + 1;
    if (filter) {
        for (unsigned i = 0; i < sizeof above_; ++i) {
            const unsigned left = i < 3 ? 0 : rgb[i - 3], above = above_[i], corner = i < 3 ? 0 : above_[i - 3];
            unsigned predicted;
            switch (filter) {
            case 1: predicted = left; break;
            case 2: predicted = above; break;
            case 3: predicted = (left + above) / 2; break;
            default: predicted = paeth(int(left), int(above), int(corner)); break;
            }
            rgb[i] = uint8_t(rgb[i] + predicted);
        }
    }
    uint16_t pixels[Width];
    for (unsigned x = 0; x < Width; ++x) pixels[x] = rgb565(rgb[3 * x], rgb[3 * x + 1], rgb[3 * x + 2]);
    preview.writePreviewRow(y_++, pixels);
    std::memcpy(above_, rgb, sizeof above_);
    return true;
}

ScreenshotReader::Result ScreenshotReader::step(AwgStorage &storage, ScreenSnapshot &preview) {
    for (unsigned work = 0; work < 4; ++work) {
        if (bitmapBytes_) {
            if (!read(storage, row_, bitmapBytes_ * Width)) return Result::Error;
            uint16_t pixels[Width];
            for (unsigned x = 0; x < Width; ++x) {
                const auto *pixel = row_ + x * bitmapBytes_;
                pixels[x] = bitmapBytes_ == 2 ? uint16_t(little(pixel, 2)) : rgb565(pixel[2], pixel[1], pixel[0]);
            }
            preview.writePreviewRow(topDown_ ? y_ : Height - 1 - y_, pixels);
            if (++y_ == Height) return Result::Complete;
        } else if (ended_ || (!stream_.avail_in && !drain_)) {
            const auto result = refill(storage);
            if (result != Result::Busy) return result;
        } else {
            const int result = inflate(&stream_, Z_NO_FLUSH);
            if (result != Z_OK && result != Z_STREAM_END && result != Z_BUF_ERROR) return Result::Error;
            drain_ = !stream_.avail_out;
            if (drain_) {
                if (!decodeRow(preview)) return Result::Error;
                stream_.next_out = row_;
                stream_.avail_out = y_ < Height ? sizeof row_ : 1;
            }
            if (result == Z_STREAM_END) {
                if (y_ != Height || stream_.avail_in || chunkBytes_) return Result::Error;
                ended_ = true;
            } else if (result == Z_BUF_ERROR && stream_.avail_in) return Result::Error;
        }
    }
    return Result::Busy;
}

void ScreenshotViewer::list(unsigned first) {
    first_ = first;
    seen_ = count_ = selected_ = 0;
    more_ = false;
    state_ = State::Listing;
}

void ScreenshotViewer::open() {
    cleared_ = 0;
    list(0);
    ++revision_;
}

void ScreenshotViewer::close() {
    if (state_ == State::Clearing) key(Key::F4);
    else if (state_ != State::Deleting && state_ != State::Closed) {
        state_ = State::Closed;
        ++revision_;
    }
}

bool ScreenshotViewer::key(Key key) {
    if (state_ == State::Closed || state_ == State::Deleting) return false;
    if (state_ == State::Clearing) {
        if ((key != Key::F4 && key != Key::Mode) || stopClear_) return false;
        stopClear_ = true;
    } else if (state_ == State::ConfirmDelete || state_ == State::ConfirmClear) {
        if (key == Key::F1 && writable_) {
            state_ = state_ == State::ConfirmClear ? State::Clearing : State::Deleting;
            deleting_ = stopClear_ = false;
            cleared_ = 0;
        } else if (key == Key::F4 || key == Key::Mode) state_ = State::Ready;
        else return false;
    } else if (key == Key::F4 || key == Key::Mode) {
        if (key == Key::F4 && (state_ == State::Loading || state_ == State::Preview)) list(first_);
        else state_ = State::Closed;
    } else if (key == Key::F2 && state_ == State::DeleteError) list(0);
    else if (state_ != State::Ready) return false;
    else if ((key == Key::Menu || key == Key::F1) && count_) state_ = State::Loading;
    else if (key == Key::Up && selected_) --selected_;
    else if (key == Key::Down && selected_ + 1 < count_) ++selected_;
    else if (key == Key::Left && previous()) list(first_ - PageSize);
    else if (key == Key::Right && more_) list(first_ + PageSize);
    else if (key == Key::F2 && writable_ && count_) state_ = State::ConfirmClear;
    else if (key == Key::F3 && writable_ && count_) state_ = State::ConfirmDelete;
    else return false;
    ++revision_;
    return true;
}

void ScreenshotViewer::closeRead(AwgStorage &storage) {
    reader_.close();
    if (reading_) storage.closeRemoteRead();
    reading_ = readingFile_ = false;
}

void ScreenshotViewer::fail(AwgStorage &storage) {
    closeRead(storage);
    if (preview_) image_.endPreview();
    preview_ = false;
    state_ = State::ReadError;
    ++revision_;
}

void ScreenshotViewer::serviceDelete(AwgStorage &storage, bool available, NorWriteBatch *writer) {
    using Delete = AwgStorage::DeleteState;
    const bool clear = state_ == State::Clearing;
    const auto failDelete = [&] {
        closeRead(storage);
        state_ = State::DeleteError;
        ++revision_;
    };
    if (deleting_) {
        const auto result = storage.deleteState();
        if (result == Delete::Busy) return;
        deleting_ = false;
        if (result != Delete::Complete) { failDelete(); return; }
        if (!clear) { list(first_); ++revision_; return; }
        ++cleared_;
        ++revision_;
    }
    if (clear && stopClear_) {
        closeRead(storage);
        list(0);
        ++revision_;
        return;
    }
    if (!available && !reading_) return;
    if (!writer) { failDelete(); return; }
    if (!clear) {
        deleting_ = storage.beginScreenshotDelete(*writer, names_[selected_]);
        if (!deleting_) failDelete();
        return;
    }
    if (!reading_) {
        if (storage.beginRemoteCatalog(AwgStorage::DataFolder::Screenshots)) { failDelete(); return; }
        reading_ = true;
    }
    // Remount and scan from the start after each verified unlink. The directory
    // cursor from before the write can't be reused.
    for (unsigned i = 0; i < 8; ++i) {
        const char *name;
        uint32_t bytes;
        const auto result = storage.nextRemoteCatalog(name, bytes);
        if (result == AwgStorage::SavedRead::Error) { failDelete(); return; }
        if (result == AwgStorage::SavedRead::End) {
            closeRead(storage);
            list(0);
            ++revision_;
            return;
        }
        if (!AwgStorage::screenshotName(name)) continue;
        char target[NameBytes];
        std::strcpy(target, name);
        closeRead(storage);
        deleting_ = storage.beginScreenshotDelete(*writer, target);
        if (!deleting_) failDelete();
        return;
    }
}

void ScreenshotViewer::service(AwgStorage &storage, bool available, NorWriteBatch *writer) {
    if (writable_ != (writer != nullptr)) {
        writable_ = writer != nullptr;
        if (active()) ++revision_;
    }
    if (state_ == State::Deleting || state_ == State::Clearing) {
        serviceDelete(storage, available, writer);
        return;
    }
    if (state_ != State::Loading && readingFile_) closeRead(storage);
    if (state_ != State::Loading && state_ != State::Preview && preview_) {
        image_.endPreview();
        preview_ = false;
    }
    if (state_ != State::Loading && state_ != State::Listing) {
        closeRead(storage);
        return;
    }
    if (state_ == State::Listing) {
        if (!reading_) {
            if (!available) return;
            if (storage.beginRemoteCatalog(AwgStorage::DataFolder::Screenshots)) { fail(storage); return; }
            reading_ = true;
        }
        bool finished = false;
        for (unsigned i = 0; i < 8; ++i) {
            const char *name;
            uint32_t bytes;
            const auto result = storage.nextRemoteCatalog(name, bytes);
            if (result == AwgStorage::SavedRead::Error) { fail(storage); return; }
            if (result == AwgStorage::SavedRead::End) { finished = true; break; }
            if (!AwgStorage::screenshotName(name) || seen_++ < first_) continue;
            if (count_ == PageSize) { more_ = finished = true; break; }
            std::strcpy(names_[count_++], name);
        }
        if (!finished) return;
        closeRead(storage);
        if (!count_ && first_) list(first_ - PageSize);
        else state_ = State::Ready;
        ++revision_;
        return;
    }
    if (!reading_) {
        if (!available) return;
        if (!image_.beginPreview()) { fail(storage); return; }
        preview_ = true;
        uint32_t bytes;
        if (storage.openRemoteFile(AwgStorage::DataFolder::Screenshots, names_[selected_], bytes)) { fail(storage); return; }
        reading_ = readingFile_ = true;
        if (!reader_.begin(storage, bytes)) { fail(storage); return; }
    }
    const auto result = reader_.step(storage, image_);
    if (result == ScreenshotReader::Result::Error) fail(storage);
    else if (result == ScreenshotReader::Result::Complete) {
        closeRead(storage);
        state_ = State::Preview;
        ++revision_;
    }
}
}
