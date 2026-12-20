// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter.hpp"

namespace carl {

class AwgStorage;
class NorWriteBatch;

class MeterLogView {
public:
    static constexpr unsigned PageSize = 6, Columns = 240;
    enum class State : uint8_t { Closed, Listing, List, Indexing, Plotting, Plot, Invalid, DiskError,
                                 ConfirmDelete, Deleting, DeleteError };
    struct Item { char name[13]{}; unsigned order = 0; bool temporary = false; };
    struct Column {
        int64_t minimum = 0, maximum = 0, average = 0;
        uint32_t readings = 0;
        bool gap = false, overload = false;
    };

    void open();
    void close();
    void key(Key key);
    void service(AwgStorage &storage, bool available, NorWriteBatch *writer = nullptr);
    void allowDelete(bool allowed) { allowDelete_ = allowed; }
    bool deletionAllowed() const { return allowDelete_; }
    State state() const { return state_; }
    bool active() const { return state_ != State::Closed; }
    uint32_t revision() const { return revision_; }
    unsigned count() const { return count_; }
    unsigned selection() const { return selected_; }
    const Item &item(unsigned i) const { return items_[i]; }
    const Item &selected() const { return items_[selected_]; }
    bool hasOlder() const { return older_; }
    bool hasNewer() const { return newer_; }
    const char *function() const { return function_; }
    const char *unit() const { return unit_; }
    bool event() const { return event_; }
    bool unfinished() const { return selected().temporary || !footer_; }
    unsigned corrupt() const { return corrupt_; }
    unsigned rows() const { return rows_; }
    uint32_t duration() const { return duration_; }
    uint32_t windowStart() const { return window_; }
    uint32_t windowSpan() const { return span_; }
    uint32_t cursor() const { return cursor_; }
    int exponent() const { return exponent_; }
    int64_t minimum() const { return minimum_; }
    int64_t maximum() const { return maximum_; }
    const Column &column(unsigned i) const { return columns_[i]; }
    unsigned cursorColumn() const;

private:
    struct Checkpoint { uint32_t time, offset; };
    enum class Page : uint8_t { First, Older, Newer };
    void list(Page page, unsigned anchor);
    void addItem(const char *name);
    void openFile();
    bool probeFooter(AwgStorage &storage);
    void scan(AwgStorage &storage);
    void line();
    void configureWindow(uint32_t start, uint32_t span);
    void clearPlot();
    void plot(uint32_t first, uint32_t last, const Column &row);
    void readMetadata(const char *line);
    void change(State next) { state_ = next; ++revision_; }

    static constexpr unsigned CheckpointBytes = 32768, MaxCount = 128, ReadSliceBytes = 512;
    Checkpoint checkpoints_[MaxCount];
    Column columns_[Columns];
    Item items_[PageSize];
    char line_[256], function_[25]{};
    const char *unit_ = "";
    uint32_t revision_ = 0, offset_ = 0, lineAt_ = 0, duration_ = 0, window_ = 0, span_ = 1, cursor_ = 0;
    uint32_t lastEnd_ = 0;
    int64_t minimum_ = 0, maximum_ = 0;
    unsigned anchor_ = 0, count_ = 0, selected_ = 0, checkpointsUsed_ = 0, length_ = 0, rows_ = 0, corrupt_ = 0;
    unsigned minOrder_ = 0, maxOrder_ = 0;
    uint32_t checkpointStride_ = CheckpointBytes, footerPosition_ = 0, previewSpan_ = 0;
    int exponent_ = -10;
    State state_ = State::Closed;
    Page page_ = Page::First;
    bool older_ = false, newer_ = false, opened_ = false, haveMagic_ = false, haveColumns_ = false;
    bool event_ = false, footer_ = false, lineTooLong_ = false, stopRead_ = false, haveScale_ = false;
    bool allowDelete_ = false, probingFooter_ = false;
};

}
