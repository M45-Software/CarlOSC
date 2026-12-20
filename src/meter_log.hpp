// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter_session.hpp"
#include "nor_write_batch.hpp"

namespace carl {

class AwgStorage;
class MeterLog {
public:
    MeterLog(AwgStorage &storage, NorWriteBatch &writer, char (&buffer)[NorWriteBatch::BlockBytes])
        : storage_(storage), writer_(writer), buffer_(buffer) {}
    void start(const Meter &meter, uint32_t now, bool available);
    void observe(const Reading &reading, uint32_t now) { session_.observe(reading, now); }
    void stop(uint32_t now, MeterSession::End reason);
    void service(uint32_t now, bool canOpen);
    bool active() const;
    MeterLogState state() const { return state_; }

private:
    static bool collect(void *context, const MeterSession::Row &row);
    bool buffer(const char *text, unsigned size);
    void header();
    void footer();
    AwgStorage &storage_;
    NorWriteBatch &writer_;
    MeterSession session_{collect, this};
    MeterSession::Config config_;
    MeterLogState state_ = MeterLogState::Idle;
    char (&buffer_)[NorWriteBatch::BlockBytes];
    uint32_t retryAt_ = 0, flushedAt_ = 0, bytes_ = 0, records_ = 0;
    unsigned buffered_ = 0, number_ = 0, nameTries_ = 0;
    bool sealed_ = false, retried_ = false, closing_ = false;
};

}
