// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "nor_write_batch.hpp"
#include <cstdint>
#include <zlib.h>

namespace carl {

class ZlibWorkspace {
public:
    ZlibWorkspace() = default;
    ZlibWorkspace(const ZlibWorkspace &) = delete;
    ZlibWorkspace &operator=(const ZlibWorkspace &) = delete;

    enum class Use { Inflate, Deflate };
    bool available() const { return !owner_; }

    NorWriteBatch::Buffers norBuffers() {
        NorWriteBatch::Buffers buffers;
        for (unsigned i = 0; i < buffers.size(); ++i) buffers[i] = &arena_.sectors[i];
        return buffers;
    }

    void shareNorBuffers(NorWriteBatch &writer) {
        writer_ = &writer;
        writer.blockBeginWhile(inflating_);
    }

    bool acquire(z_stream &stream, Use use) {
        const bool inflate = use == Use::Inflate;
        if (owner_ || (inflate && writer_ && writer_->holdsBuffers())) return false;
        inflating_ = inflate;
        capacity_ = inflate ? sizeof arena_ : sizeof arena_.deflate;
        owner_ = &stream;
        used_ = 0;
        stream = {};
        stream.zalloc = allocate;
        stream.zfree = free;
        stream.opaque = this;
        return true;
    }

    // Release after the caller ends inflate or deflate.
    void release(z_stream &stream) {
        if (owner_ == &stream) {
            owner_ = nullptr;
            inflating_ = false;
        }
    }

private:
    static void *allocate(void *context, unsigned items, unsigned size) {
        auto &workspace = *static_cast<ZlibWorkspace *>(context);
        const unsigned start = (workspace.used_ + 7) & ~7u;
        if (!size || start > workspace.capacity_ || items > (workspace.capacity_ - start) / size) return nullptr;
        workspace.used_ = start + items * size;
        return reinterpret_cast<uint8_t *>(&workspace.arena_) + start;
    }

    static void free(void *, void *) {}

    // Inflate can use all 42 KiB. Deflate's 1 KiB window and minimal hash tables fit before the NOR sectors.
    struct alignas(8) Arena {
        uint8_t deflate[18 * 1024];
        NorWriteBatch::Sector sectors[NorWriteBatch::MaximumBlocks];
    } arena_;
    static_assert(sizeof(Arena) == 42 * 1024);
    z_stream *owner_ = nullptr;
    NorWriteBatch *writer_ = nullptr;
    unsigned used_ = 0, capacity_ = 0;
    bool inflating_ = false;
};

}
