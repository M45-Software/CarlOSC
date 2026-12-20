// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter.hpp"

namespace carl {

class MeterSession {
public:
    enum class Mode : uint8_t { Interval, Event };
    enum class End : uint8_t { None, Manual, Duration, ModeChange, StorageFull, Shutdown };
    enum class Status : uint8_t { Ok, Overload, Held, NoReading, OtherFunction, NoData };
    enum class Trigger : uint8_t { None, Start, Deviation, State, Resume };
    struct Config {
        Mode mode = Mode::Interval;
        uint32_t intervalMs = 1000, durationMs = 3600000;
        unsigned bandPermille = 50;
    };
    struct Row {
        int64_t first = 0, last = 0, minimum = 0, maximum = 0, average = 0;
        uint32_t index = 0, start = 0, end = 0, readings = 0, overloads = 0;
        Status status = Status::NoData;
        Trigger trigger = Trigger::None;
    };
    struct Summary {
        int64_t minimum = 0, maximum = 0, average = 0;
        uint32_t readings = 0, overloads = 0, deviations = 0;
    };
    using Sink = bool (*)(void *, const Row &);
    MeterSession(Sink sink, void *context) : sink_(sink), context_(context) {}
    bool start(Config config, const Reading &reading, uint32_t now);
    void observe(const Reading &reading, uint32_t now);
    void poll(uint32_t now);
    void stop(uint32_t now, End reason = End::Manual);
    bool running() const { return running_; }
    End ended() const { return ended_; }
    uint32_t endedAt() const { return endedAt_; }
    Function function() const { return function_; }
    bool relative() const { return relative_; }
    int exponent() const { return exponent_; }
    const Summary &summary() const { return summary_; }

private:
    Status classify(const Reading &reading, int64_t &value, int64_t &quantum) const;
    void accumulate(Status status, int64_t value);
    bool emit(Row row);
    bool finishRow(uint32_t end);
    bool gap(uint32_t next);
    void advance(uint32_t at);
    void finish(uint32_t at, End reason);

    Sink sink_;
    void *context_;
    Config config_;
    Row row_;
    Summary accumulating_, summary_;
    int64_t remainder_ = 0, summaryRemainder_ = 0, referenceQuantum_ = 0;
    uint32_t started_ = 0, lastPacket_ = 0, nextIndex_ = 0, endedAt_ = 0;
    Function function_ = Function::Other;
    End ended_ = End::None;
    int exponent_ = 0;
    bool running_ = false, relative_ = false, rowOpen_ = false;
};

inline constexpr char MeterSessionColumns[] = "index,start_s,end_s,status,trigger,readings,first,last,min,max,avg,overloads";
inline constexpr unsigned MeterSessionLineBytes = 256;
unsigned meterSessionCsv(char (&text)[MeterSessionLineBytes], const MeterSession::Row &row, int exponent, bool crlf);
char *meterSessionDecimal(char *out, int64_t value, unsigned decimals = 0);
const char *meterSessionEndName(MeterSession::End reason);

}
