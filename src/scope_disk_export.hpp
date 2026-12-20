// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "nor_write_batch.hpp"
#include "scope.hpp"
#include "scope_raw_export.hpp"
#include "zlib_workspace.hpp"

namespace carl {
class AwgStorage;

class ScopeDiskExport {
public:
    static constexpr unsigned GzipInputBytes = 1024;
    ScopeDiskExport(char (&buffer)[NorWriteBatch::BlockBytes], char (&gzipInput)[GzipInputBytes],
                    ZlibWorkspace &workspace)
        : buffer_(buffer), gzipInput_(gzipInput), workspace_(workspace) {}
    ~ScopeDiskExport();
    ScopeDiskExport(const ScopeDiskExport &) = delete;
    ScopeDiskExport &operator=(const ScopeDiskExport &) = delete;
    void service(Scope &scope, AwgStorage &storage, NorWriteBatch &writer, uint32_t now, bool available, bool writable);
    bool active() const { return active_; }
    const char *decoderSaveResult(const Scope &scope) const;
    int16_t requestDecoderSave(Scope &scope);
    static constexpr unsigned DecoderResultBytes = 32;

private:
    void finish(Scope &scope, Scope::ExportStatus status, const char *path = nullptr);
    void abort(Scope &scope, AwgStorage &storage, NorWriteBatch &writer, bool writable, Scope::ExportStatus status);
    bool fillGzip(const Scope &scope);
    bool beginGzip();
    void endGzip();
    ScopeCsv csv_;
    ScopeRawExport rawExport_;
    char (&buffer_)[NorWriteBatch::BlockBytes];
    char (&gzipInput_)[GzipInputBytes];
    ZlibWorkspace &workspace_;
    z_stream stream_{};
    uint32_t gzipCrc_ = UINT32_MAX;
    unsigned inputSize_ = 0, inputOffset_ = 0, trailerOffset_ = 0;
    uint32_t sequence_ = 0, retryAt_ = 0;
    unsigned size_ = 0, nextFile_[4]{}, nameTries_ = 0;
    char decoderResult_[DecoderResultBytes]{};
    bool raw_ = false, decoder_ = false, compressed_ = false, sourceEof_ = false, deflateEnded_ = false;
    bool active_ = false, finalizing_ = false, eof_ = false, cancelled_ = false;
    bool retryWaiting_ = false, retried_ = false;
    Scope::ExportStatus cleanupStatus_ = Scope::ExportStatus::Idle;
    bool cleaning_ = false;
};
}
