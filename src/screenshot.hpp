// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "nor_write_batch.hpp"
#include "screen.hpp"

namespace carl {
class AwgStorage;

class ScreenSnapshot {
public:
    static constexpr unsigned HeadBytes = 128 * 1024;
    static constexpr unsigned PixelBytes = Width * Height * sizeof(uint16_t);
    static constexpr unsigned TailBytes = PixelBytes - HeadBytes;
    static constexpr unsigned HeaderBytes = 66, FileBytes = HeaderBytes + PixelBytes;
    static constexpr uint32_t IdleTimeoutMs = 5000;
    ScreenSnapshot(uint8_t *head, uint8_t *tail) : head_(head), tail_(tail) {}
    bool captureFrame(const uint16_t *frame);
    unsigned read(uint8_t *bytes, unsigned capacity);
    void discard() { remaining_ = 0; }
    bool pending() const { return remaining_ != 0 || preview_; }
    bool blocksBurst(bool split = false) const {
        return preview_ || (remaining_ && (!packed_ || (split && stopSplitBurst)));
    }
    bool beginPreview();
    void endPreview() { preview_ = false; }
    void writePreviewRow(unsigned row, const uint16_t *pixels);
    void drawPreview(uint16_t *pixels) const;
    const uint16_t *presented = nullptr;
    void (*stopBurst)(void *) = nullptr;
    void (*stopSplitBurst)(void *) = nullptr;
    void *captureContext = nullptr;

private:
    void readPacked(uint8_t *bytes, unsigned count);
    uint8_t *head_, *tail_;
    unsigned remaining_ = 0, rowAt_ = 0, packetBytes_ = 0;
    const uint8_t *packedAt_ = nullptr;
    uint8_t header_[HeaderBytes];
    uint8_t row_[Width * sizeof(uint16_t)], delta_[2]{};
    bool packed_ = false, repeat_ = false, preview_ = false;
};

class PngScreenshot {
public:
    // One IDAT chunk per row and up to nine bits per byte of image data.
    static constexpr unsigned ScanlineBytes = 1 + 3 * Width;
    static constexpr unsigned MaximumRowBytes = (9 * ScanlineBytes + 7) / 8 + 64;
    void begin(ScreenSnapshot &image);
    unsigned nextRow(ScreenSnapshot &image, uint8_t *out);

private:
    void bits(uint8_t *&out, unsigned value, unsigned count);
    void symbol(uint8_t *&out, unsigned code);
    uint8_t above_[3 * Width];
    unsigned row_ = 0, bitCount_ = 0;
    uint32_t pendingBits_ = 0, adlerA_ = 1, adlerB_ = 0;
};

class ScreenshotSave {
public:
    ScreenshotSave(ScreenSnapshot &image, char (&buffer)[NorWriteBatch::BlockBytes]) : image_(image), buffer_(buffer) {}
    void request(const uint16_t *frame, bool available, const char *blocked, uint32_t now);
    void service(AwgStorage &storage, NorWriteBatch &writer, uint32_t now);
    bool active() const { return active_; }
    const char *notice(uint32_t now) const;

private:
    void finish(const char *message, uint32_t now);
    ScreenSnapshot &image_;
    char (&buffer_)[NorWriteBatch::BlockBytes];
    PngScreenshot png_;
    char savedNotice_[sizeof "SHOT0000.PNG SAVED"]{};
    const char *message_ = nullptr;
    unsigned number_ = 0, tries_ = 0, buffered_ = 0;
    uint32_t finishedAt_ = 0;
    bool active_ = false, ownsImage_ = false, opened_ = false, finalizing_ = false, retried_ = false;
};
}
