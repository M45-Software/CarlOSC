// SPDX-License-Identifier: MPL-2.0
#include "screenshot.hpp"
#include "awg_storage.hpp"
#include "crc32.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
namespace {
bool packScreen(const uint16_t *source, uint8_t *dest, unsigned capacity) {
    // Encode RGB565 deltas against the preceding row. Tokens describe up to 128
    // literal words or repetitions of one word. Token 128 repeats the previous
    // row. The first row uses a zero base.
    uint16_t row[Width];
    auto *const end = dest + capacity;
    for (unsigned y = 0; y < Height; ++y, source += Width) {
        if (!y) std::memcpy(row, source, sizeof row);
        else {
            const auto *above = source - Width;
            if (!std::memcmp(source, above, sizeof row)) {
                if (dest == end) return false;
                *dest++ = 128;
                continue;
            }
            for (unsigned x = 0; x < Width; ++x) row[x] = source[x] ^ above[x];
        }
        unsigned x = 0;
        const auto repeats = [&](unsigned at) {
            return at + 1 < Width && row[at] == row[at + 1];
        };
        while (x < Width) {
            const unsigned first = x++;
            const unsigned limit = std::min<unsigned>(Width, first + 128);
            if (repeats(first)) {
                while (x < limit && row[x] == row[first]) ++x;
                if (end - dest < 3) return false;
                *dest++ = uint8_t(127 + x - first);
                *dest++ = uint8_t(row[first]);
                *dest++ = uint8_t(row[first] >> 8);
            } else {
                while (x < limit && !repeats(x)) ++x;
                if (unsigned(end - dest) < 1 + 2 * (x - first)) return false;
                *dest++ = uint8_t(x - first - 1);
                for (unsigned i = first; i < x; ++i) {
                    *dest++ = uint8_t(row[i]);
                    *dest++ = uint8_t(row[i] >> 8);
                }
            }
        }
    }
    return true;
}

void bigEndian(uint8_t *out, uint32_t word) {
    for (unsigned i = 0; i < 4; ++i) out[i] = uint8_t(word >> (24 - i * 8));
}

uint8_t *sealChunk(uint8_t *chunk, const char *type, unsigned size) {
    bigEndian(chunk, size);
    std::memcpy(chunk + 4, type, 4);
    const auto crc = crc32::update(UINT32_MAX, chunk + 4, 4 + size);
    bigEndian(chunk + 8 + size, ~crc);
    return chunk + 12 + size;
}

unsigned reversed(unsigned code, unsigned count) {
#if defined(__ARM_ARCH_7EM__)
    unsigned result;
    asm("rbit %0, %1" : "=r" (result) : "r" (code));
    return result >> (32 - count);
#else
    unsigned result = 0;
    for (unsigned i = 0; i < count; ++i, code >>= 1) result = (result << 1) | (code & 1u);
    return result;
#endif
}
}

void ScreenSnapshot::readPacked(uint8_t *bytes, unsigned count) {
    while (count) {
        if (!packetBytes_) {
            const unsigned token = *packedAt_++;
            packetBytes_ = token == 128 ? sizeof row_ : 2 * ((token & 127) + 1);
            repeat_ = token & 128;
            if (token == 128) delta_[0] = delta_[1] = 0;
            else if (repeat_) {
                delta_[0] = *packedAt_++;
                delta_[1] = *packedAt_++;
            }
        }
        // Tokens end within a row. The offset can be odd after a short USB read.
        const unsigned chunk = std::min(count, packetBytes_);
        auto *const row = row_ + rowAt_;
        if (repeat_) {
            if (!(delta_[0] | delta_[1])) std::memcpy(bytes, row, chunk);
            else for (unsigned i = 0; i < chunk; ++i) bytes[i] = row[i] ^= delta_[(rowAt_ + i) & 1];
        } else {
            for (unsigned i = 0; i < chunk; ++i) bytes[i] = row[i] ^= packedAt_[i];
            packedAt_ += chunk;
        }
        packetBytes_ -= chunk;
        rowAt_ += chunk;
        if (rowAt_ == sizeof row_) rowAt_ = 0;
        bytes += chunk;
        count -= chunk;
    }
}

bool ScreenSnapshot::captureFrame(const uint16_t *frame) {
    if (!frame || pending()) return false;
    if (stopSplitBurst) stopSplitBurst(captureContext);
    packed_ = stopBurst && packScreen(frame, tail_, TailBytes);
    if (packed_) {
        std::memset(row_, 0, sizeof row_);
        rowAt_ = packetBytes_ = 0;
        packedAt_ = tail_;
    } else {
        if (stopBurst) stopBurst(captureContext);
        const auto *source = reinterpret_cast<const uint8_t *>(frame);
        std::memcpy(head_, source, HeadBytes);
        std::memcpy(tail_, source + HeadBytes, TailBytes);
    }
    auto *header = header_;
    std::memset(header, 0, HeaderBytes);
    const auto put = [&](unsigned at, uint32_t value) {
        for (unsigned i = 0; i < 4; ++i) header[at + i] = uint8_t(value >> (8 * i));
    };
    header[0] = 'B';
    header[1] = 'M';
    put(2, FileBytes);
    put(10, HeaderBytes);
    put(14, 40);
    put(18, Width);
    put(22, uint32_t(-Height)); // Rows run top to bottom, in framebuffer order.
    header[26] = 1;
    header[28] = 16;
    put(30, 3); // BI_BITFIELDS with RGB565 masks.
    put(34, PixelBytes);
    put(54, 0xf800);
    put(58, 0x07e0);
    put(62, 0x001f);
    remaining_ = FileBytes;
    return true;
}

unsigned ScreenSnapshot::read(uint8_t *bytes, unsigned capacity) {
    const unsigned available = std::min(capacity, remaining_);
    if (!available) return 0;
    const unsigned offset = FileBytes - remaining_;
    const unsigned header = offset < HeaderBytes ? std::min(available, HeaderBytes - offset) : 0;
    if (header) std::memcpy(bytes, header_ + offset, header);
    const unsigned pixels = available - header;
    if (pixels && packed_) readPacked(bytes + header, pixels);
    else if (pixels) {
        const unsigned at = offset + header - HeaderBytes;
        const unsigned head = at < HeadBytes ? std::min(pixels, HeadBytes - at) : 0;
        if (head) std::memcpy(bytes + header, head_ + at, head);
        if (head < pixels) std::memcpy(bytes + header + head, tail_ + at + head - HeadBytes, pixels - head);
    }
    remaining_ -= available;
    return available;
}

bool ScreenSnapshot::beginPreview() {
    if (pending()) return false;
    if (stopBurst) stopBurst(captureContext);
    preview_ = true;
    return true;
}

void ScreenSnapshot::writePreviewRow(unsigned row, const uint16_t *pixels) {
    const auto *bytes = reinterpret_cast<const uint8_t *>(pixels);
    constexpr unsigned RowBytes = Width * sizeof(uint16_t);
    const unsigned at = row * RowBytes;
    const unsigned head = at < HeadBytes ? std::min(RowBytes, HeadBytes - at) : 0;
    if (head) std::memcpy(head_ + at, bytes, head);
    if (head < RowBytes) std::memcpy(tail_ + at + head - HeadBytes, bytes + head, RowBytes - head);
}

void ScreenSnapshot::drawPreview(uint16_t *pixels) const {
    auto *bytes = reinterpret_cast<uint8_t *>(pixels);
    std::memcpy(bytes, head_, HeadBytes);
    std::memcpy(bytes + HeadBytes, tail_, TailBytes);
}

void PngScreenshot::begin(ScreenSnapshot &image) {
    uint8_t header[ScreenSnapshot::HeaderBytes];
    image.read(header, sizeof header);
    row_ = bitCount_ = pendingBits_ = adlerB_ = 0;
    adlerA_ = 1;
    std::memset(above_, 0, sizeof above_);
}

void PngScreenshot::bits(uint8_t *&out, unsigned value, unsigned count) {
    pendingBits_ |= uint32_t(value) << bitCount_;
    bitCount_ += count;
    while (bitCount_ >= 8) {
        *out++ = uint8_t(pendingBits_);
        pendingBits_ >>= 8;
        bitCount_ -= 8;
    }
}

void PngScreenshot::symbol(uint8_t *&out, unsigned code) {
    // RFC 1951 fixed literal/length codes.
    if (code < 144) bits(out, reversed(0x30 + code, 8), 8);
    else if (code < 256) bits(out, reversed(0x190 + code - 144, 9), 9);
    else if (code < 280) bits(out, reversed(code - 256, 7), 7);
    else bits(out, reversed(0xc0 + code - 280, 8), 8);
}

unsigned PngScreenshot::nextRow(ScreenSnapshot &image, uint8_t *out) {
    uint8_t pixels[2 * Width];
    if (row_ >= Height || image.read(pixels, sizeof pixels) != sizeof pixels) return 0;
    auto *const start = out;
    if (!row_) {
        constexpr uint8_t Signature[] = {137, 'P', 'N', 'G', 13, 10, 26, 10};
        constexpr uint8_t Format[] = {8, 2, 0, 0, 0}; // RGB, no interlace.
        std::memcpy(out, Signature, sizeof Signature);
        out += sizeof Signature;
        bigEndian(out + 8, Width);
        bigEndian(out + 12, Height);
        std::memcpy(out + 16, Format, sizeof Format);
        out = sealChunk(out, "IHDR", 13);
    }
    auto *const chunk = out;
    out += 8;
    if (!row_) {
        *out++ = 0x38;
        *out++ = 0x11; // zlib header with the 2 KiB window used by OpenOSC's viewer.
        bits(out, 3, 3); // Final block, fixed Huffman codes.
    }
    uint8_t filtered[ScanlineBytes];
    filtered[0] = 2; // PNG Up filter.
    uint32_t a = adlerA_ + filtered[0], b = adlerB_ + a;
    const auto filter = [&](unsigned at, uint8_t value) __attribute__((always_inline)) {
        const auto delta = uint8_t(value - above_[at]);
        filtered[at + 1] = delta;
        above_[at] = value;
        a += delta;
        b += a;
    };
    for (unsigned x = 0; x < Width; ++x) {
        const unsigned value = pixels[2 * x] | (unsigned(pixels[2 * x + 1]) << 8);
        const unsigned red = value >> 11, green = (value >> 5) & 63, blue = value & 31;
        filter(3 * x, uint8_t((red << 3) | (red >> 2)));
        filter(3 * x + 1, uint8_t((green << 2) | (green >> 4)));
        filter(3 * x + 2, uint8_t((blue << 3) | (blue >> 2)));
    }
    // Fold the checksum once per row, in the same byte order as the encoder.
    adlerA_ = a % 65521;
    adlerB_ = b % 65521;
    // Short matches cover runs of a single byte or a repeated RGB triplet.
    constexpr unsigned LengthBase[] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51,
                                       59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    for (unsigned i = 0; i < sizeof filtered;) {
        const unsigned maximum = std::min(258u, unsigned(sizeof filtered) - i);
        unsigned length = 2, distance = 0;
        for (unsigned gap : {1u, 3u}) {
            if (i < gap || length == maximum) continue;
            unsigned match = 0;
            while (match < maximum && filtered[i + match] == filtered[i + match - gap]) ++match;
            if (match > length) { length = match; distance = gap; }
        }
        if (!distance) { symbol(out, filtered[i++]); continue; }
        const auto *base = std::upper_bound(LengthBase, LengthBase + sizeof LengthBase / sizeof LengthBase[0], length) - 1;
        const unsigned index = unsigned(base - LengthBase);
        symbol(out, 257 + index);
        if (index >= 8 && index < 28) bits(out, length - *base, (index - 4) / 4);
        bits(out, reversed(distance - 1, 5), 5);
        i += length;
    }
    const bool last = ++row_ == Height;
    if (last) {
        symbol(out, 256);
        if (bitCount_) bits(out, 0, 8 - bitCount_);
        bigEndian(out, (adlerB_ << 16) | adlerA_);
        out += 4;
    }
    out = sealChunk(chunk, "IDAT", unsigned(out - chunk - 8));
    if (last) out = sealChunk(out, "IEND", 0);
    return unsigned(out - start);
}

const char *ScreenshotSave::notice(uint32_t now) const {
    return active_ || now - finishedAt_ < (message_ == savedNotice_ ? 4000u : 2000u) ? message_ : nullptr;
}

void ScreenshotSave::finish(const char *message, uint32_t now) {
    if (ownsImage_) image_.discard();
    ownsImage_ = active_ = false;
    message_ = message;
    finishedAt_ = now;
}

void ScreenshotSave::request(const uint16_t *frame, bool available, const char *blocked, uint32_t now) {
    if (active_) return;
    if (blocked) { finish(blocked, now); return; }
    if (!available || !image_.captureFrame(frame)) { finish("SCREENSHOT BUSY", now); return; }
    ownsImage_ = active_ = true;
    png_.begin(image_);
    opened_ = finalizing_ = retried_ = false;
    tries_ = buffered_ = 0;
    message_ = "SAVING SCREENSHOT";
}

void ScreenshotSave::service(AwgStorage &storage, NorWriteBatch &writer, uint32_t now) {
    if (!active_) return;
    using State = AwgStorage::LogState;
    if (!opened_) {
        if (storage.openExport(writer, number_, AwgStorage::ExportFolder::Screenshot)) opened_ = true;
        else if (storage.logState() != State::NameTaken || ++tries_ >= 10000) {
            finish("SCREENSHOT SAVE FAILED", now);
            return;
        }
        number_ = (number_ + 1) % 10000;
        return;
    }
    storage.serviceLog(now);
    const auto state = storage.logState();
    if (state == State::Failed) {
        if (!retried_ && storage.retryLog()) { retried_ = true; return; }
        finish("SCREENSHOT SAVE FAILED", now);
        return;
    }
    if (finalizing_ && state == State::Complete) {
        const char *path = storage.completedExportPath();
        // Screenshot exports always use the fixed SHOTnnnn.PNG basename.
        constexpr auto NameLength = sizeof "SHOT0000.PNG" - 1;
        std::memcpy(savedNotice_, path + std::strlen(path) - NameLength, NameLength);
        std::strcpy(savedNotice_ + NameLength, " SAVED");
        finish(savedNotice_, now);
        return;
    }
    if (state != State::Ready) return;
    retried_ = false;
    constexpr unsigned RoomForRow = sizeof buffer_ - PngScreenshot::MaximumRowBytes;
    for (unsigned rows = 0; ownsImage_ && rows < 2 && buffered_ <= RoomForRow; ++rows) {
        const auto count = png_.nextRow(image_, reinterpret_cast<uint8_t *>(buffer_) + buffered_);
        if (!count) {
            storage.leaveLog();
            finish("SCREENSHOT SAVE FAILED", now);
            return;
        }
        buffered_ += count;
        ownsImage_ = image_.pending();
    }
    if (buffered_ && (!ownsImage_ || buffered_ > RoomForRow)) {
        const auto count = buffered_;
        buffered_ = 0;
        if (storage.appendLog(buffer_, count)) return;
    } else if (ownsImage_) return;
    else if ((finalizing_ = storage.finalizeLog())) return;
    storage.leaveLog();
    finish("SCREENSHOT SAVE FAILED", now);
}
}
