// SPDX-License-Identifier: MPL-2.0
#include "scope_disk_export.hpp"
#include "awg_storage.hpp"
#include "crc32.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
namespace {
template<class Visit>
void rawSegments(const Scope::PackedRecord &record, unsigned channels, unsigned offset, unsigned length, Visit visit) {
    const unsigned headBytes = record.headCount * (channels == 3 ? 2 : 1);
    if (offset < headBytes) {
        const unsigned first = std::min(headBytes - offset, length);
        visit(record.head, offset, first);
        offset += first;
        length -= first;
    }
    if (length) visit(record.wrap, offset - headBytes, length);
}

#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
uint8_t pairedByte(const uint16_t *samples, unsigned offset) {
    return uint8_t(samples[offset / 2] >> ((offset & 1) * 8));
}
#endif

void little(char *out, uint64_t value, unsigned bytes) {
    for (unsigned i = 0; i < bytes; ++i, value >>= 8) out[i] = char(value & 255);
}

void littleDouble(char *out, double value) {
    uint64_t bits;
    static_assert(sizeof bits == sizeof value);
    std::memcpy(&bits, &value, sizeof bits);
    little(out, bits, sizeof bits);
}
}

bool ScopeRawExport::begin(const Scope &scope) {
    payload_ = 0;
    const auto period = scope.recordPeriod();
    if (!scope.exportReady(Scope::ExportKind::WaveformRaw) || !scope.rawAdcRecord() || !period.hz || !period.ticks)
        return false;
    revision_ = scope.recordRevision();
    channels_ = scope.displayedChannels();
    const bool interleaved = scope.recordInterleaved_;
    payload_ = scope.count() * (channels_ == 3 ? 2 : 1);
    offset_ = hashed_ = 0;
    crc_ = UINT32_MAX;
    prepared_ = false;
    std::memset(header_, 0, sizeof header_);
    std::memcpy(header_, "OSCRAW1", 8);
    little(header_ + 8, HeaderBytes, 2);
    little(header_ + 10, interleaved ? 4 : 3, 2);
    little(header_ + 12, payload_, 4);
    little(header_ + 16, scope.count(), 4);
    const unsigned ring = scope.count() + unsigned(interleaved && (scope.count() & 1));
    little(header_ + 20, ring, 4); // Origin zero. Interleaved source rings contain pairs of points.
    little(header_ + 28, revision_, 4);
    little(header_ + 32, scope.recordTimestampUs(), 8);
    little(header_ + 40, period.hz, 4);
    little(header_ + 44, period.ticks, 4);
    if (interleaved) {
        header_[48] = 2; // OpenOSC InterleavedCh1 layout.
        const float offset = scope.recordInterleaveShift_;
        uint32_t bits;
        static_assert(sizeof bits == sizeof offset);
        std::memcpy(&bits, &offset, sizeof bits);
        little(header_ + 144, bits, 4);
        header_[148] = 1; // The chronological file samples already include the applied ADC correction.
    }
    header_[49] = char((scope.triggered() ? 2 : 0) | (scope.recordRolling() ? 4 : 0));
    header_[50] = char(channels_);
    for (unsigned ch = 0; ch < 2; ++ch) {
        auto *out = header_ + 52 + ch * 40;
        little(out, scope.recordMillivoltsDiv_[ch], 4);
        little(out + 4, scope.recordProbe_[ch], 4);
        little(out + 8, 1, 4);
        littleDouble(out + 12, double(scope.recordMultiplier_[ch]) / 3200000);
        if (scope.recordZero_[ch]) littleDouble(out + 20, double(scope.recordZero_[ch]) / ScopeZeroProfile::Fraction);
        little(out + 28, scope.recordFactoryIdentity_[ch], 2);
        out[30] = char(scope.recordAc_[ch]);
        out[31] = char(scope.recordMultiplier_[ch] > 0);
        little(out + 32, scope.recordAnalogPosition_[ch], 2);
    }
    if (scope.triggered()) little(header_ + 132, unsigned(scope.edgeIndex()), 4);
    little(header_ + 136, scope.recordTimebaseNs_, 8);
    return true;
}

bool ScopeRawExport::matches(const Scope &scope) const {
    return payload_ && !scope.running() && scope.recordRevision() == revision_ && scope.rawAdcValid_;
}

bool ScopeRawExport::prepare(const Scope &scope) {
    if (!matches(scope)) return false;
    if (prepared_) return true;
    const auto record = scope.rawAdcRecord();
    constexpr unsigned ChecksumSlice = 2048;
    const unsigned count = std::min(payload_ - hashed_, ChecksumSlice);
    uint32_t crc = crc_;
    rawSegments(record, channels_, hashed_, count, [&](const uint16_t *samples, unsigned start, unsigned length) {
        if (channels_ == 3) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
            const auto *data = reinterpret_cast<const unsigned char *>(samples) + start;
            crc = crc32::update(crc, data, length);
#else
            for (unsigned i = 0; i < length; ++i) crc = crc32::byte(crc, pairedByte(samples, start + i));
#endif
        } else {
            const unsigned shift = channels_ == 2 ? 8 : 0;
            visitAdcChannel(samples + start, length, shift,
                            [&](uint32_t word) __attribute__((always_inline)) { crc = crc32::word(crc, word); },
                            [&](uint8_t byte) __attribute__((always_inline)) { crc = crc32::byte(crc, byte); });
        }
    });
    crc_ = crc;
    hashed_ += count;
    if (hashed_ < payload_) return false;
    little(header_ + 152, ~crc_, 4);
    const uint32_t headerCrc = crc32::update(UINT32_MAX, header_, HeaderBytes - 4);
    little(header_ + 156, ~headerCrc, 4);
    prepared_ = true;
    return true;
}

unsigned ScopeRawExport::read(const Scope &scope, char *out, unsigned capacity) {
    if (!prepared_ || !matches(scope)) return 0;
    const auto record = scope.rawAdcRecord();
    const unsigned size = std::min(capacity, HeaderBytes + payload_ - offset_);
    if (!size) return 0;
    unsigned copied = 0;
    if (offset_ < HeaderBytes) {
        copied = std::min(size, HeaderBytes - offset_);
        std::memcpy(out, header_ + offset_, copied);
    }
    if (copied < size)
        rawSegments(record, channels_, offset_ + copied - HeaderBytes, size - copied,
                    [&](const uint16_t *samples, unsigned start, unsigned length) {
            if (channels_ == 3) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
                std::memcpy(out + copied, reinterpret_cast<const char *>(samples) + start, length);
#else
                for (unsigned i = 0; i < length; ++i) out[copied + i] = char(pairedByte(samples, start + i));
#endif
            } else {
                const unsigned shift = channels_ == 2 ? 8 : 0;
                copyRawAdcChannel(samples + start, reinterpret_cast<uint8_t *>(out + copied), length, shift);
            }
            copied += length;
        });
    offset_ += size;
    return size;
}

ScopeDiskExport::~ScopeDiskExport() { endGzip(); }

bool ScopeDiskExport::beginGzip() {
    if (!workspace_.acquire(stream_, ZlibWorkspace::Use::Deflate)) return false;
    inputSize_ = inputOffset_ = trailerOffset_ = 0;
    gzipCrc_ = UINT32_MAX;
    sourceEof_ = deflateEnded_ = false;
    // Raw DEFLATE with a 1 KiB window and the smallest zlib hash table.
    // The gzip wrapper is emitted here because the firmware builds zlib without it.
    if (deflateInit2(&stream_, 6, Z_DEFLATED, -10, 1, Z_DEFAULT_STRATEGY) == Z_OK) return true;
    workspace_.release(stream_);
    return false;
}

void ScopeDiskExport::endGzip() {
    if (stream_.state) deflateEnd(&stream_);
    workspace_.release(stream_);
}

bool ScopeDiskExport::fillGzip(const Scope &scope) {
    auto &input = gzipInput_;
    if (inputOffset_ == inputSize_ && !sourceEof_) {
        inputOffset_ = 0;
        if (raw_) {
            inputSize_ = rawExport_.read(scope, input, sizeof input);
            sourceEof_ = inputSize_ < sizeof input;
        } else {
            inputSize_ = 0;
            for (unsigned rows = 0; rows < 32 && inputSize_ <= sizeof input - ScopeCsv::Capacity; ++rows) {
                char line[ScopeCsv::Capacity];
                const unsigned bytes = csv_.next(scope, line);
                if (!bytes) { sourceEof_ = true; break; }
                std::memcpy(input + inputSize_, line, bytes);
                inputSize_ += bytes;
            }
        }
    }
    if (!deflateEnded_) {
        stream_.next_in = reinterpret_cast<Bytef *>(input + inputOffset_);
        stream_.avail_in = inputSize_ - inputOffset_;
        stream_.next_out = reinterpret_cast<Bytef *>(buffer_ + size_);
        stream_.avail_out = sizeof buffer_ - size_;
        const int result = deflate(&stream_, sourceEof_ ? Z_FINISH : Z_NO_FLUSH);
        if (result != Z_OK && result != Z_STREAM_END) return false;
        deflateEnded_ = result == Z_STREAM_END;
        const auto consumedEnd = inputSize_ - stream_.avail_in;
        gzipCrc_ = crc32::update(gzipCrc_, input + inputOffset_, consumedEnd - inputOffset_);
        inputOffset_ = consumedEnd;
        size_ = sizeof buffer_ - stream_.avail_out;
    }
    if (deflateEnded_) {
        char trailer[8];
        little(trailer, ~gzipCrc_, 4);
        little(trailer + 4, uint32_t(stream_.total_in), 4);
        const unsigned bytes = std::min(unsigned(sizeof trailer) - trailerOffset_, unsigned(sizeof buffer_) - size_);
        std::memcpy(buffer_ + size_, trailer + trailerOffset_, bytes);
        size_ += bytes;
        trailerOffset_ += bytes;
        eof_ = trailerOffset_ == sizeof trailer;
    }
    return true;
}

const char *ScopeDiskExport::decoderSaveResult(const Scope &scope) const {
    using Export = Scope::ExportStatus;
    if (active_ && decoder_) return "BUSY";
    const auto status = scope.exportStatus();
    if (scope.exportKind() == Scope::ExportKind::Decoder && scope.exportToDisk() &&
        (status == Export::Requested || status == Export::Sending || status == Export::Finalizing)) return "BUSY";
    return decoderResult_;
}

int16_t ScopeDiskExport::requestDecoderSave(Scope &scope) {
    using Export = Scope::ExportStatus;
    const auto status = scope.exportStatus();
    if (active_ || status == Export::Requested || status == Export::Sending || status == Export::Finalizing) return -200;
    if (!(scope.decoderView() || scope.annotationView()) || !scope.requestDecoderExport()) return -230;
    std::strcpy(decoderResult_, "CANCELLED");
    return 0;
}

void ScopeDiskExport::finish(Scope &scope, Scope::ExportStatus status, const char *path) {
    using Export = Scope::ExportStatus;
    active_ = cleaning_ = false;
    endGzip();
    if (decoder_) {
        const auto *result = path ? path : status == Export::Idle ? "CANCELLED" :
                             status == Export::DiskUnavailable ? "DISK UNAVAILABLE" : "DISK ERROR";
        const auto length = std::min(std::strlen(result), sizeof decoderResult_ - 1);
        std::memcpy(decoderResult_, result, length);
        decoderResult_[length] = 0;
    }
    if (scope.exportToDisk() && scope.exportSequence() == sequence_ &&
        (scope.exportStatus() == Export::Requested || scope.exportStatus() == Export::Sending ||
         scope.exportStatus() == Export::Finalizing))
        scope.setExportStatus(status);
}

void ScopeDiskExport::abort(Scope &scope, AwgStorage &storage, NorWriteBatch &writer, bool writable,
                            Scope::ExportStatus status) {
    storage.leaveLog();
    if (compressed_ && writable && storage.beginCaptureExportCleanup(writer)) {
        endGzip();
        cleanupStatus_ = status;
        cleaning_ = true;
    } else finish(scope, status);
}

void ScopeDiskExport::service(Scope &scope, AwgStorage &storage, NorWriteBatch &writer, uint32_t now,
                              bool available, bool writable) {
    using Export = Scope::ExportStatus;
    using Log = AwgStorage::LogState;
    if (cleaning_) {
        storage.serviceDelete(now);
        using Delete = AwgStorage::DeleteState;
        if (storage.deleteState() == Delete::Complete) finish(scope, cleanupStatus_);
        else if (storage.deleteState() == Delete::Failed) finish(scope, Export::DiskError);
        return;
    }
    const bool panel = scope.active() && scope.exportToDisk() && scope.exportPanel() && scope.exportReady();
    if (!active_) {
        if (!panel || scope.exportStatus() != Export::Requested) return;
        if (!writable) {
            sequence_ = scope.exportSequence();
            decoder_ = scope.exportKind() == Scope::ExportKind::Decoder;
            finish(scope, Export::DiskUnavailable);
            return;
        }
        if (!available) return;
        if (sequence_ != scope.exportSequence()) {
            sequence_ = scope.exportSequence();
            nameTries_ = 0;
            raw_ = scope.exportKind() == Scope::ExportKind::WaveformRaw;
            decoder_ = scope.exportKind() == Scope::ExportKind::Decoder;
            compressed_ = scope.gzipExport();
            const bool started = raw_ ? rawExport_.begin(scope) : csv_.begin(scope, scope.exportKind());
            if (!started) { finish(scope, raw_ ? Export::RawUnavailable : Export::Idle); return; }
        }
        if (!(raw_ ? rawExport_.matches(scope) : csv_.matches(scope))) { finish(scope, Export::Idle); return; }
        if (raw_ && !rawExport_.prepare(scope)) return;
        if (compressed_) {
            if (!workspace_.available()) return;
            if (!beginGzip()) { finish(scope, Export::DiskError); return; }
        }
        using Folder = AwgStorage::ExportFolder;
        const auto folder = raw_ ? Folder::WaveformRaw : scope.exportKind() == Scope::ExportKind::Decoder ? Folder::Decoder :
                            scope.exportKind() == Scope::ExportKind::Sweep ? Folder::Sweep : Folder::Waveform;
        auto &number = nextFile_[unsigned(folder)];
        if (!storage.openExport(writer, number, folder, compressed_)) {
            endGzip();
            if (storage.logState() == Log::NameTaken && ++nameTries_ < 10000) number = (number + 1) % 10000;
            else finish(scope, Export::DiskError);
            return;
        }
        number = (number + 1) % 10000;
        size_ = 0;
        if (compressed_) {
            constexpr uint8_t Header[] = {0x1f, 0x8b, 8, 0, 0, 0, 0, 0, 0, 255};
            std::memcpy(buffer_, Header, sizeof Header);
            size_ = sizeof Header;
        }
        active_ = true;
        finalizing_ = eof_ = cancelled_ = retryWaiting_ = retried_ = false;
        scope.setExportStatus(Export::Sending);
        return;
    }

    if (!finalizing_ && (!panel || scope.exportSequence() != sequence_ ||
                         scope.exportStatus() != Export::Sending ||
                         !(raw_ ? rawExport_.matches(scope) : csv_.matches(scope)))) cancelled_ = true;
    storage.serviceLog(now);
    const auto state = storage.logState();
    if (state == Log::Failed) {
        if (!retryWaiting_) { retryWaiting_ = true; retryAt_ = now; }
        if (!retried_ && storage.retryLog()) retried_ = true;
        else if (retried_ || !storage.logOwnsDisk() || now - retryAt_ >= 3000)
            abort(scope, storage, writer, writable, Export::DiskError);
        return;
    }
    if (finalizing_ && state == Log::Complete) { finish(scope, Export::Done, storage.completedExportPath()); return; }
    if (state != Log::Ready) return;
    retryWaiting_ = retried_ = false;
    if (cancelled_) {
        abort(scope, storage, writer, writable, Export::Idle);
        return;
    }
    constexpr unsigned RowsPerService = 32;
    if (compressed_ && !eof_ && !fillGzip(scope)) {
        abort(scope, storage, writer, writable, Export::DiskError);
        return;
    }
    if (!compressed_ && raw_ && !eof_) {
        size_ = rawExport_.read(scope, buffer_, sizeof buffer_);
        eof_ = size_ < sizeof buffer_;
    }
    for (unsigned rows = 0; !compressed_ && !raw_ && rows < RowsPerService && size_ <= sizeof buffer_ - ScopeCsv::Capacity && !eof_; ++rows) {
        char line[ScopeCsv::Capacity];
        const unsigned bytes = csv_.next(scope, line);
        if (!bytes) { eof_ = true; break; }
        std::memcpy(buffer_ + size_, line, bytes);
        size_ += bytes;
    }
    const unsigned flushAt = compressed_ ? sizeof buffer_ : sizeof buffer_ - ScopeCsv::Capacity + 1;
    if (size_ && (eof_ || size_ >= flushAt)) {
        if (!storage.appendLog(buffer_, size_)) {
            abort(scope, storage, writer, writable, Export::DiskError);
        }
        size_ = 0;
        return;
    }
    if (eof_) {
        finalizing_ = storage.finalizeLog();
        if (finalizing_) scope.setExportStatus(Export::Finalizing);
        else abort(scope, storage, writer, writable, Export::DiskError);
    }
}
}
