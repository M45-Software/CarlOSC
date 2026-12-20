// SPDX-License-Identifier: MPL-2.0
#include "meter_log.hpp"
#include "awg_storage.hpp"
#include <cstring>

namespace carl {
namespace {
constexpr unsigned Limit = 4 * 1024 * 1024, FooterRoom = MeterSessionLineBytes;

char *writeText(char *out, const char *text) {
    while (*text) *out++ = *text++;
    return out;
}
}

bool MeterLog::active() const {
    return state_ == MeterLogState::Starting || state_ == MeterLogState::Recording || state_ == MeterLogState::Saving;
}

void MeterLog::start(const Meter &meter, uint32_t now, bool available) {
    if (active()) return;
    if (!available || storage_.logOwnsDisk()) { state_ = MeterLogState::NoDisk; return; }
    if (!meter.live(now) || meter.changing()) { state_ = MeterLogState::NoSignal; return; }
    const auto &settings = meter.logSettings();
    config_ = {settings.event ? MeterSession::Mode::Event : MeterSession::Mode::Interval,
               settings.interval() * 1000, settings.duration() * 1000, settings.band()};
    buffered_ = bytes_ = records_ = nameTries_ = 0;
    sealed_ = retried_ = closing_ = false;
    if (!session_.start(config_, meter.sessionReading(), now)) { state_ = MeterLogState::NoSignal; return; }
    flushedAt_ = now;
    header();
    state_ = MeterLogState::Starting;
}

bool MeterLog::buffer(const char *text, unsigned size) {
    if (size > sizeof buffer_ - buffered_) return false;
    std::memcpy(buffer_ + buffered_, text, size);
    buffered_ += size;
    return true;
}

bool MeterLog::collect(void *context, const MeterSession::Row &row) {
    auto &self = *static_cast<MeterLog *>(context);
    char text[MeterSessionLineBytes];
    const auto size = meterSessionCsv(text, row, self.session_.exponent(), true);
    if (self.bytes_ + self.buffered_ + size > Limit - FooterRoom || !self.buffer(text, size)) return false;
    ++self.records_;
    return true;
}

void MeterLog::header() {
    char text[MeterSessionLineBytes];
    auto *out = writeText(text, "# CarlOSC DMM session 1\r\n# mode=");
    out = writeText(out, config_.mode == MeterSession::Mode::Event ? "event" : "interval");
    out = meterSessionDecimal(writeText(out, ",interval_s="), config_.intervalMs, 3);
    out = meterSessionDecimal(writeText(out, ",duration_s="), config_.durationMs, 3);
    out = meterSessionDecimal(writeText(out, ",threshold_pct="), config_.bandPermille, 1);
    out = writeText(out, ",floor_counts=5\r\n# function=");
    out = writeText(out, functionName(session_.function()));
    out = meterSessionDecimal(writeText(out, ",dmm_relative="), session_.relative());
    out = writeText(out, ",board=ZT703S,values=SI\r\n");
    buffer(text, unsigned(out - text));
    buffer(MeterSessionColumns, sizeof MeterSessionColumns - 1);
    buffer("\r\n", 2);
}

void MeterLog::footer() {
    char text[FooterRoom];
    auto *out = writeText(text, "# end=");
    out = writeText(out, meterSessionEndName(session_.ended()));
    out = meterSessionDecimal(writeText(out, ",elapsed_s="), session_.endedAt(), 3);
    out = meterSessionDecimal(writeText(out, ",records="), records_);
    const auto &stats = session_.summary();
    out = meterSessionDecimal(writeText(out, ",readings="), stats.readings);
    out = meterSessionDecimal(writeText(out, ",deviations="), stats.deviations);
    out = meterSessionDecimal(writeText(out, ",overloads="), stats.overloads);
    const unsigned decimals = unsigned(-session_.exponent());
    out = writeText(out, ",min=");
    if (stats.readings) out = meterSessionDecimal(out, stats.minimum, decimals);
    out = writeText(out, ",max=");
    if (stats.readings) out = meterSessionDecimal(out, stats.maximum, decimals);
    out = writeText(out, ",avg=");
    if (stats.readings) out = meterSessionDecimal(out, stats.average, decimals);
    out = writeText(out, "\r\n");
    sealed_ = buffer(text, unsigned(out - text));
}

void MeterLog::stop(uint32_t now, MeterSession::End reason) { session_.stop(now, reason); }

void MeterLog::service(uint32_t now, bool canOpen) {
    using Log = AwgStorage::LogState;
    if (!active()) return;
    session_.poll(now);
    if (state_ == MeterLogState::Starting) {
        if (!canOpen) return;
        if (!storage_.openLog(writer_, number_)) {
            if (storage_.logState() == Log::NameTaken && ++nameTries_ < 10000) {
                number_ = (number_ + 1) % 10000;
                return;
            }
            state_ = MeterLogState::Error;
            session_.stop(now, MeterSession::End::StorageFull);
            return;
        }
        number_ = (number_ + 1) % 10000;
        state_ = session_.running() ? MeterLogState::Recording : MeterLogState::Saving;
        return;
    }
    if (!session_.running()) state_ = MeterLogState::Saving;
    storage_.serviceLog(now);
    const auto log = storage_.logState();
    if (log == Log::Failed) {
        if (!retried_ && storage_.logOwnsDisk()) {
            if (!retryAt_) retryAt_ = now | 1u;
            if (storage_.retryLog()) { retried_ = true; return; }
            if (int32_t(now - retryAt_) < 3000) return;
        }
        state_ = MeterLogState::Error;
        session_.stop(now, MeterSession::End::StorageFull);
        return;
    }
    if (closing_ && log == Log::Complete) { state_ = MeterLogState::Saved; return; }
    if (log != Log::Ready) return;
    retried_ = false;
    retryAt_ = 0;
    const bool stopped = !session_.running();
    if (stopped && !sealed_) footer();
    if (buffered_ && (stopped || buffered_ >= sizeof buffer_ - 2 * MeterSessionLineBytes ||
                      bytes_ == 0 || now - flushedAt_ >= 60000)) {
        if (!storage_.appendLog(buffer_, buffered_)) { state_ = MeterLogState::Error; session_.stop(now); return; }
        bytes_ += buffered_;
        buffered_ = 0;
        flushedAt_ = now;
    } else if (stopped && sealed_) {
        closing_ = storage_.finalizeLog();
        if (!closing_) state_ = MeterLogState::Error;
    }
}
}
