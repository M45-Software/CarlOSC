// SPDX-License-Identifier: MPL-2.0
#include "meter_log_view.hpp"
#include "awg_storage.hpp"
#include "meter_session.hpp"
#include <algorithm>
#include <cstring>

namespace carl {
namespace {
constexpr uint32_t MaxTime = 7 * 24 * 60 * 60 * 1000u;
constexpr int64_t MaxValue = 10000000000000000LL;

bool digit(char c) { return c >= '0' && c <= '9'; }
char upper(char c) { return c >= 'a' && c <= 'z' ? char(c - 'a' + 'A') : c; }
bool same(const char *a, const char *b) {
    while (*a && upper(*a) == upper(*b)) { ++a; ++b; }
    return !*a && !*b;
}

bool decimal(const char *text, int scale, int64_t &value) {
    const bool negative = *text == '-';
    if (negative || *text == '+') ++text;
    uint64_t mantissa = 0;
    bool fractional = false, any = false;
    while (digit(*text) || (*text == '.' && !fractional)) {
        if (*text == '.') { fractional = true; ++text; continue; }
        if (mantissa > 99999999999999999ULL) return false;
        mantissa = mantissa * 10 + unsigned(*text++ - '0');
        scale -= fractional;
        any = true;
    }
    if (!any) return false;
    if (upper(*text) == 'E') {
        ++text;
        const bool minus = *text == '-';
        if (minus || *text == '+') ++text;
        if (!digit(*text)) return false;
        int exponent = 0;
        do { exponent = std::min(100, exponent * 10 + (*text++ - '0')); } while (digit(*text));
        scale += minus ? -exponent : exponent;
    }
    if (*text) return false;
    while (mantissa && scale < 0) { mantissa /= 10; ++scale; }
    while (mantissa && scale > 0) {
        if (mantissa > uint64_t(MaxValue) / 10) return false;
        mantissa *= 10;
        --scale;
    }
    if (mantissa > uint64_t(MaxValue)) return false;
    value = negative ? -int64_t(mantissa) : int64_t(mantissa);
    return true;
}

uint32_t footerDuration(const char *text) {
    const auto *elapsed = std::strstr(text, "elapsed_s=");
    if (!elapsed) return 0;
    char time[24]{};
    const auto length = std::strcspn(elapsed + 10, ",");
    if (length >= sizeof time) return 0;
    std::memcpy(time, elapsed + 10, length);
    int64_t ms;
    return decimal(time, 3, ms) && ms > 0 && ms <= MaxTime ? uint32_t(ms) : 0;
}
}

void MeterLogView::open() { list(Page::First, 0); }
void MeterLogView::close() { change(State::Closed); }

void MeterLogView::list(Page page, unsigned anchor) {
    page_ = page;
    anchor_ = anchor;
    count_ = selected_ = maxOrder_ = 0;
    minOrder_ = UINT32_MAX;
    opened_ = older_ = newer_ = false;
    change(State::Listing);
}

void MeterLogView::addItem(const char *name) {
    unsigned order;
    bool temporary;
    if (!AwgStorage::savedLogName(name, order, temporary)) return;
    minOrder_ = std::min(minOrder_, order);
    maxOrder_ = std::max(maxOrder_, order);
    if ((page_ == Page::Older && order >= anchor_) || (page_ == Page::Newer && order <= anchor_)) return;
    const bool full = count_ == PageSize;
    const unsigned pos = full ? (page_ != Page::Newer ? PageSize - 1 : 0) : count_++;
    if (full &&
        (page_ == Page::Newer ? order >= items_[pos].order : order <= items_[pos].order)) return;
    auto &item = items_[pos];
    std::strcpy(item.name, name);
    item.order = order;
    item.temporary = temporary;
    std::sort(items_, items_ + count_, [](const Item &a, const Item &b) { return a.order > b.order; });
}

void MeterLogView::openFile() {
    offset_ = lineAt_ = duration_ = cursor_ = lastEnd_ = previewSpan_ = 0;
    length_ = rows_ = corrupt_ = checkpointsUsed_ = 0;
    opened_ = haveMagic_ = haveColumns_ = event_ = footer_ = lineTooLong_ = stopRead_ = false;
    function_[0] = 0;
    unit_ = "";
    exponent_ = -10;
    change(State::Indexing);
}

void MeterLogView::configureWindow(uint32_t start, uint32_t span) {
    span_ = std::max<uint32_t>(span, 1);
    window_ = duration_ > span_ ? std::min(start, duration_ - span_) : 0;
    cursor_ = std::clamp(cursor_, window_, window_ + span_);
    clearPlot();
    opened_ = lineTooLong_ = stopRead_ = false;
    length_ = offset_ = lineAt_ = 0;
    change(State::Plotting);
}

void MeterLogView::clearPlot() {
    for (auto &column : columns_) column = {};
    minimum_ = maximum_ = 0;
    haveScale_ = false;
}

unsigned MeterLogView::cursorColumn() const {
    return std::min(Columns - 1, unsigned(uint64_t(cursor_ - window_) * Columns / span_));
}

void MeterLogView::key(Key key) {
    if (!active() || state_ == State::Deleting) return;
    if (state_ == State::ConfirmDelete) {
        if (key == Key::F1) { opened_ = false; change(State::Deleting); }
        else if (key == Key::F4) change(State::List);
        return;
    }
    if (key == Key::F4) {
        if (state_ == State::Listing || state_ == State::List || state_ == State::DiskError ||
            state_ == State::DeleteError) close();
        else list(page_, anchor_);
        return;
    }
    if (state_ == State::List && count_) {
        if (key == Key::F1 || key == Key::Menu) openFile();
        else if (key == Key::F3 && allowDelete_) change(State::ConfirmDelete);
        else if (key == Key::Right && older_) list(Page::Older, items_[count_ - 1].order);
        else if (key == Key::Left && newer_) list(Page::Newer, items_[0].order);
        else if (key == Key::Up || key == Key::Down) {
            const auto next = unsigned(std::clamp(int(selected_) + (key == Key::Down ? 1 : -1), 0, int(count_ - 1)));
            if (next != selected_) { selected_ = next; ++revision_; }
        }
        return;
    }
    if (state_ != State::Plot && state_ != State::Plotting) return;
    if (key == Key::F3) { configureWindow(0, duration_); return; }
    if (key == Key::Up || key == Key::Down || key == Key::F1 || key == Key::F2) {
        const bool zoomIn = key == Key::Up || key == Key::F1;
        const auto next = zoomIn ? std::max(std::min<uint32_t>(duration_, 250), span_ / 2) : std::min(duration_, span_ * 2);
        if (next != span_ && next) configureWindow(cursor_ > next / 2 ? cursor_ - next / 2 : 0, next);
        return;
    }
    if (key != Key::Left && key != Key::Right) return;
    const int step = int(std::max<uint32_t>(1, span_ / Columns));
    const auto next = uint32_t(std::clamp(int(cursor_) + (key == Key::Right ? step : -step), 0, int(duration_)));
    if (next == cursor_) return;
    cursor_ = next;
    if (cursor_ < window_ || cursor_ > window_ + span_) configureWindow(cursor_ > span_ / 2 ? cursor_ - span_ / 2 : 0, span_);
    else ++revision_;
}

void MeterLogView::readMetadata(const char *line) {
    if (!std::strncmp(line, "# mode=", 7)) event_ = !std::strncmp(line + 7, "event", 5);
    if (!std::strncmp(line, "# end=", 6)) {
        footer_ = true;
        duration_ = std::max(duration_, footerDuration(line));
    }
    if (std::strncmp(line, "# function=", 11)) return;
    const auto length = std::min(sizeof function_ - 1, std::strcspn(line + 11, ","));
    for (unsigned i = 0; i < length; ++i)
        function_[i] = line[11 + i] == '_' ? ' ' : upper(line[11 + i]);
    function_[length] = 0;
    const auto quantity = [&](const char *token) { return std::strstr(line, token) != nullptr; };
    if (same(function_, "RESISTANCE") || same(function_, "CONTINUITY") || quantity("quantity=resistance"))
        { exponent_ = -4; unit_ = "OHM"; }
    else if (same(function_, "CAPACITANCE") || quantity("quantity=capacitance")) { exponent_ = -13; unit_ = "F"; }
    else if (same(function_, "TYPE K TEMP") || same(function_, functionName(Function::Temperature)) || quantity("quantity=temperature")) { exponent_ = -1; unit_ = "DEG C"; }
    else if (same(function_, "DC CURRENT") || same(function_, "AC CURRENT") || quantity("quantity=current")) unit_ = "A";
    else if (quantity("quantity=frequency")) unit_ = "HZ";
    else unit_ = "V";
}

void MeterLogView::plot(uint32_t first, uint32_t last, const Column &row) {
    const auto end = window_ + span_;
    if (first > end || (first == end && (last > first || end != duration_))) { stopRead_ = true; return; }
    if (last <= window_ && first < window_) return;
    const auto bin = [&](uint32_t at) {
        return std::min(Columns - 1, unsigned(uint64_t(std::clamp(at, window_, end) - window_) * Columns / span_));
    };
    const unsigned left = bin(first), right = bin(last > first ? last - 1 : last);
    if (row.readings) {
        minimum_ = haveScale_ ? std::min(minimum_, row.minimum) : row.minimum;
        maximum_ = haveScale_ ? std::max(maximum_, row.maximum) : row.maximum;
        haveScale_ = true;
    }
    for (unsigned i = left; i <= right; ++i) {
        auto &column = columns_[i];
        column.gap |= row.gap;
        column.overload |= row.overload;
        if (!row.readings) continue;
        if (!column.readings) {
            column.minimum = row.minimum;
            column.maximum = row.maximum;
            column.average = row.average;
        } else {
            column.minimum = std::min(column.minimum, row.minimum);
            column.maximum = std::max(column.maximum, row.maximum);
            const int64_t delta = row.average - column.average;
            const int64_t weight = row.readings, total = int64_t(column.readings) + weight;
            column.average += delta / total * weight + (delta % total) * weight / total;
        }
        column.readings = std::min<uint32_t>(2000000, column.readings + row.readings);
    }
}

void MeterLogView::line() {
    const bool index = state_ == State::Indexing;
    if (lineTooLong_) { if (index) ++corrupt_; return; }
    if (length_ && line_[length_ - 1] == '\r') --length_;
    line_[length_] = 0;
    if (!length_) return;
    if (index && !haveMagic_) {
        haveMagic_ = !std::strcmp(line_, "# CarlOSC DMM session 1") || !std::strcmp(line_, "# OpenOSC DMM session 1");
        if (!haveMagic_) stopRead_ = true;
        return;
    }
    if (line_[0] == '#') {
        if (index) {
            const auto previousExponent = exponent_;
            readMetadata(line_);
            if (haveColumns_ && exponent_ != previousExponent) previewSpan_ = 0;
        }
        return;
    }
    if (index && !haveColumns_) {
        haveColumns_ = !std::strcmp(line_, MeterSessionColumns);
        if (!haveColumns_) stopRead_ = true;
        return;
    }
    const auto bad = [&] { if (index) ++corrupt_; };
    char *fields[12]{line_};
    for (unsigned i = 1; i < sizeof fields / sizeof *fields; ++i) {
        auto *comma = std::strchr(fields[i - 1], ',');
        if (!comma) { bad(); return; }
        *comma = 0;
        fields[i] = comma + 1;
    }
    int64_t record, first, last, readings, overloads;
    if (!decimal(fields[0], 0, record) || record < 0 ||
        !decimal(fields[1], 3, first) || !decimal(fields[2], 3, last) ||
        first < 0 || last < first || last > MaxTime || uint32_t(first) < lastEnd_ ||
        !decimal(fields[5], 0, readings) || !decimal(fields[11], 0, overloads) ||
        readings < 0 || readings > 2000000 || overloads < 0) { bad(); return; }
    Column row;
    if (same(fields[3], "ok")) {
        if (!readings || !decimal(fields[8], -exponent_, row.minimum) || !decimal(fields[9], -exponent_, row.maximum) ||
            !decimal(fields[10], -exponent_, row.average) || row.minimum > row.maximum ||
            row.average < row.minimum || row.average > row.maximum) { bad(); return; }
        row.readings = uint32_t(readings);
    } else if (same(fields[3], "overload") || same(fields[3], "no_reading") || same(fields[3], "held") ||
               same(fields[3], "other_function") || same(fields[3], "no_data")) {
        row.gap = true;
    } else { bad(); return; }
    row.overload = overloads || same(fields[3], "overload");
    lastEnd_ = uint32_t(last);
    if (index) {
        ++rows_;
        duration_ = std::max(duration_, uint32_t(last));
        if (checkpointsUsed_ < MaxCount && (!checkpointsUsed_ || lineAt_ - checkpoints_[checkpointsUsed_ - 1].offset >= checkpointStride_))
            checkpoints_[checkpointsUsed_++] = {uint32_t(first), lineAt_};
        if (previewSpan_ && duration_ <= previewSpan_) plot(uint32_t(first), uint32_t(last), row);
    } else plot(uint32_t(first), uint32_t(last), row);
}

bool MeterLogView::probeFooter(AwgStorage &storage) {
    // Split the FAT walk so a large file cannot hold up the UI during one service call.
    constexpr uint32_t SeekStep = 128 * 1024;
    if (offset_ < footerPosition_) {
        offset_ += std::min(footerPosition_ - offset_, SeekStep);
        return storage.seekSavedLog(offset_);
    }
    uint8_t data[ReadSliceBytes];
    unsigned length;
    bool end;
    if (!storage.readSavedLog(data, sizeof data, length, end) || !end) return false;
    while (length && (data[length - 1] == '\n' || data[length - 1] == '\r')) --length;
    unsigned first = length;
    while (first && data[first - 1] != '\n') --first;
    if ((first || !footerPosition_) && length - first < sizeof line_ && !std::memchr(data + first, 0, length - first)) {
        std::memcpy(line_, data + first, length - first);
        line_[length - first] = 0;
        if (!std::strncmp(line_, "# end=", 6)) previewSpan_ = footerDuration(line_);
    }
    if (previewSpan_) {
        span_ = previewSpan_;
        window_ = 0;
        clearPlot();
    }
    probingFooter_ = false;
    offset_ = 0;
    return storage.seekSavedLog(0);
}

void MeterLogView::scan(AwgStorage &storage) {
    uint8_t data[ReadSliceBytes];
    unsigned length;
    bool end;
    if (!storage.readSavedLog(data, sizeof data, length, end)) {
        storage.closeSavedLogs();
        change(State::DiskError);
        return;
    }
    for (unsigned i = 0; i < length && !stopRead_;) {
        const auto *const first = data + i;
        const auto *const newline = static_cast<const uint8_t *>(std::memchr(first, '\n', length - i));
        const unsigned span = newline ? unsigned(newline - first) : length - i;
        if (!lineTooLong_) {
            if (span >= sizeof line_ - length_ || std::memchr(first, 0, span)) lineTooLong_ = true;
            else {
                std::memcpy(line_ + length_, first, span);
                length_ += span;
            }
        }
        const unsigned consumed = span + unsigned(newline != nullptr);
        offset_ += consumed;
        i += consumed;
        if (newline) {
            line();
            length_ = 0;
            lineTooLong_ = false;
            lineAt_ = offset_;
        }
    }
    if (!end && !stopRead_) return;
    if (end && !stopRead_ && (length_ || lineTooLong_)) {
        // A torn last row can still parse if it lost digits from its last column.
        if (!selected().temporary) line();
        else if (state_ == State::Indexing) ++corrupt_;
    }
    storage.closeSavedLogs();
    if (state_ == State::Indexing) {
        if (!haveMagic_ || !haveColumns_ || !rows_) change(State::Invalid);
        else if (footer_ && duration_ == previewSpan_ && previewSpan_) change(State::Plot);
        else configureWindow(0, duration_);
    } else change(State::Plot);
}

void MeterLogView::service(AwgStorage &storage, bool available, NorWriteBatch *writer) {
    if (state_ == State::Deleting) {
        using Delete = AwgStorage::DeleteState;
        if (!opened_) {
            if (!available) return;
            if (!writer || !storage.beginDelete(*writer, selected().name)) change(State::DeleteError);
            else opened_ = true;
        } else if (storage.deleteState() == Delete::Complete) list(page_, anchor_);
        else if (storage.deleteState() == Delete::Failed) change(State::DeleteError);
        return;
    }
    const bool scanning = state_ == State::Listing || state_ == State::Indexing || state_ == State::Plotting;
    if (!scanning || !opened_) storage.closeSavedLogs();
    if (!scanning || !available) return;
    if (!opened_) {
        uint32_t bytes = 0;
        if (!storage.beginSavedLogs() || (state_ != State::Listing && !storage.openSavedLog(selected().name, bytes))) {
            storage.closeSavedLogs();
            change(State::DiskError);
            return;
        }
        if (state_ == State::Indexing) {
            // Spread the fixed-size index across the file, including logs over 4 MiB.
            constexpr unsigned Intervals = MaxCount - 1;
            checkpointStride_ = std::max<uint32_t>(CheckpointBytes, bytes / Intervals + (bytes % Intervals != 0));
            probingFooter_ = !selected().temporary;
            footerPosition_ = bytes > ReadSliceBytes ? bytes - ReadSliceBytes : 0;
        } else if (state_ == State::Plotting) {
            offset_ = checkpoints_[0].offset;
            for (unsigned i = 1; i < checkpointsUsed_ && checkpoints_[i].time < window_; ++i)
                offset_ = checkpoints_[i].offset;
            lastEnd_ = 0;
            lineAt_ = offset_;
            if (!storage.seekSavedLog(offset_)) { storage.closeSavedLogs(); change(State::DiskError); return; }
        }
        opened_ = true;
        return;
    }
    if (state_ != State::Listing) {
        if (state_ == State::Indexing && probingFooter_) {
            if (!probeFooter(storage)) { storage.closeSavedLogs(); change(State::DiskError); }
        } else scan(storage);
        return;
    }
    char name[13];
    const auto result = storage.nextSavedLog(name);
    if (result == AwgStorage::SavedRead::Item) { addItem(name); return; }
    storage.closeSavedLogs();
    if (result == AwgStorage::SavedRead::Error) change(State::DiskError);
    else {
        if (!count_ && minOrder_ != UINT32_MAX && page_ != Page::First) { list(Page::First, 0); return; }
        if (count_) {
            newer_ = items_[0].order < maxOrder_;
            older_ = items_[count_ - 1].order > minOrder_;
        }
        change(State::List);
    }
}
}
