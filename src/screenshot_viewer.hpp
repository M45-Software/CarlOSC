// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "awg_storage.hpp"
#include "screenshot.hpp"
#include "zlib_workspace.hpp"

namespace carl {
class ScreenshotReader {
public:
    enum class Result : uint8_t { Busy, Complete, Error };
    explicit ScreenshotReader(ZlibWorkspace &workspace) : workspace_(workspace) {}
    ~ScreenshotReader() { close(); }
    ScreenshotReader(const ScreenshotReader &) = delete;
    ScreenshotReader &operator=(const ScreenshotReader &) = delete;
    bool begin(AwgStorage &storage, uint32_t bytes);
    Result step(AwgStorage &storage, ScreenSnapshot &preview);
    void close();

private:
    bool read(AwgStorage &storage, uint8_t *out, unsigned bytes);
    bool seek(AwgStorage &storage, uint32_t offset);
    bool bitmap(AwgStorage &storage, uint8_t (&header)[66]);
    bool png(AwgStorage &storage);
    Result refill(AwgStorage &storage);
    bool decodeRow(ScreenSnapshot &preview);
    ZlibWorkspace &workspace_;
    z_stream stream_{};
    uint8_t row_[1 + 3 * Width], above_[3 * Width], input_[512];
    uint32_t fileBytes_ = 0, offset_ = 0, chunkBytes_ = 0, crc_ = 0;
    unsigned y_ = 0, bitmapBytes_ = 0;
    bool topDown_ = false, inflating_ = false, drain_ = false, seenData_ = false, ended_ = false;
};

class ScreenshotViewer {
public:
    enum class State : uint8_t {
        Closed, Listing, Ready, Loading, Preview, ReadError, ConfirmDelete, Deleting, ConfirmClear, Clearing, DeleteError
    };
    ScreenshotViewer(ScreenSnapshot &image, ZlibWorkspace &workspace) : image_(image), reader_(workspace) {}
    void open();
    void close();
    bool key(Key key);
    void service(AwgStorage &storage, bool available, NorWriteBatch *writer = nullptr);
    bool active() const { return state_ != State::Closed; }
    State state() const { return state_; }
    unsigned revision() const { return revision_; }
    unsigned count() const { return count_; }
    unsigned selected() const { return selected_; }
    bool previous() const { return first_ != 0; }
    bool more() const { return more_; }
    bool canDelete() const { return writable_; }
    unsigned cleared() const { return cleared_; }
    bool stopping() const { return stopClear_; }
    const char *name(unsigned index) const { return names_[index]; }
    void drawImage(uint16_t *pixels) const { image_.drawPreview(pixels); }

private:
    void list(unsigned first);
    void closeRead(AwgStorage &storage);
    void fail(AwgStorage &storage);
    void serviceDelete(AwgStorage &storage, bool available, NorWriteBatch *writer);
    static constexpr unsigned PageSize = 6;
    static constexpr unsigned NameBytes = AwgStorage::RemoteArgumentBytes;
    ScreenSnapshot &image_;
    ScreenshotReader reader_;
    char names_[PageSize][NameBytes];
    unsigned first_ = 0, seen_ = 0, count_ = 0, selected_ = 0, revision_ = 0;
    bool reading_ = false, readingFile_ = false, preview_ = false, more_ = false;
    bool writable_ = false, deleting_ = false, stopClear_ = false;
    unsigned cleared_ = 0;
    State state_ = State::Closed;
};
}
