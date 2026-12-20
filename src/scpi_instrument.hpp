// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "meter_session.hpp"
#include "screenshot.hpp"
#include "scope_raw_export.hpp"
#include "stack_watermark.hpp"
#include "timing.hpp"
#include <cstddef>
#include <initializer_list>

namespace carl {
class FactoryCalibration;
class ScopeDiskExport;
struct DebugSession {
    static constexpr unsigned HeaderBytes = 6, MaxPayload = 1024;
    uint8_t reply[HeaderBytes + MaxPayload];
    ScopeRawExport capture;
    SerialEvents decoder;
    char calibration[3072];
    uint32_t calibrationId = 0, calibrationBytes = 0;
    struct File {
        uint32_t bytes;
        uint32_t stamp;
        uint8_t kind;
        char name[AwgStorage::CaptureNameBytes];
    };
    File files[48];
    uint32_t fileListBase = 0, lastRequestAt = 0;
    unsigned fileCount = 0;
    uint32_t impedanceRun = 0;
    bool generatorOwned = false, forceRequested = false, impedanceEnabled = false;
};
class ScpiInstrument {
public:
    static constexpr unsigned MaximumMessage = Generator::MaxPoints * 2 + 64;
    static constexpr unsigned HeaderBytes = 40;
    explicit ScpiInstrument(Generator &generator, Meter *meter = nullptr,
                            Scope *scope = nullptr, RawScopeRecord *wave = nullptr, ScreenSnapshot *screen = nullptr)
        : generator_(generator), meter_(meter), scope_(scope), wave_(wave), screen_(screen) {}
    ~ScpiInstrument() { if (scope_ && wave_) scope_->releaseRawRecord(*wave_); }
    void poll(uint32_t now);
    void observeMeterPacket(uint32_t now, const uint8_t (&frame)[PacketStream::FrameBytes]);
    unsigned debugRequest(DebugSession &session, uint8_t opcode, const uint8_t *request, unsigned size, uint32_t now);
    void stopDebugOutput(DebugSession &session);
    void resetDebug(DebugSession &session);
    bool meterSessionRunning() const { return session_.running(); }
    void message(const uint8_t *bytes, unsigned size);
    unsigned programUnit(const uint8_t *bytes, unsigned size, char (&path)[HeaderBytes]);
    void oversize();
    void reset();
    void setTiming(const volatile CarlOscTiming &timing, const volatile uint32_t &uptime,
                   const volatile PresentationFrameTiming (&keyFrames)[CarlOscTiming::FrameHistory]) {
        timing_ = &timing;
        uptime_ = &uptime;
        keyFrames_ = keyFrames;
    }
    void setStallHistory(const StallHistory &history) { stalls_ = &history; }
    void setBootTiming(const BootTiming &timing) { bootTiming_ = &timing; }
    void setStackWatermark(StackWatermark stack) { stack_ = stack; }
    void setCalibration(const FactoryCalibration &calibration, const ScopePwmProfile *pwm = nullptr) {
        calibration_ = &calibration;
        pwmProfile_ = pwm;
    }
    void setScopeDiskExport(ScopeDiskExport &diskExport) { diskExport_ = &diskExport; }
    void setUartPages(SerialUartPages &pages) { decoder_.setUartPages(pages); }
    void setRecoveryStorage(AwgStorage &storage) { storage_ = &storage; }
    void allowRemote(bool allow) { remoteAllowed_ = allow; }
    bool remote() const { return remote_; }
    void restoreLocalControl() { remote_ = false; }
    void allowRecovery(bool installed, bool idle) { recoveryInstalled_ = installed; recoveryIdle_ = idle; }
    bool recoveryRequested() const { return recoveryRequested_; }
    void rejectRecovery() { recoveryRequested_ = false; error(-221); }
    void allowRecoveryFiles(bool allow, NorWriteBatch *writer = nullptr) {
        recoveryFilesAllowed_ = allow;
        recoveryWriter_ = writer;
    }
    Key sampleKey(uint32_t now);
    void discardOutput();
    unsigned outputGeneration() const { return outputGeneration_; }
    unsigned available() const { return replyBytes_ - replyOffset_ + waveBytes_ + screenBytes_ + decodeBytes_ + fileBytes_; }
    unsigned ready() const;
    bool screenPending() const { return screenBytes_ != 0; }
    bool screenBlocksBurst() const { return screenPending() && screen_->blocksBurst(); }
    bool blocksCommands() const { return waiting_ == Waiting::Barrier; }
    bool awaitingReply() const { return available() || (waiting_ != Waiting::None && !blocksCommands()); }
    bool preparingPreview() const { return previewOutput_ && !peakDone_; }
    bool preparing() const {
        return waiting_ == Waiting::Decoder || waiting_ == Waiting::DecoderReport || waiting_ == Waiting::Measurements ||
               waiting_ == Waiting::DcCalibration ||
               (peakOutput_ && !peakDone_ && (previewOutput_ || peakEnd_ - peakAt_ < sizeof binaryStage_ - 1));
    }
    unsigned read(uint8_t *bytes, unsigned capacity);
private:
    bool selectMode(unsigned mode);
    void dispatch(const uint8_t *bytes, unsigned size, char *path);
    void error(int16_t code);
    void reply(const char *text);
    void dataReply();
    void screenReply();
    void upload(const uint8_t *bytes, unsigned size);
    void systemError();
    bool statusCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool operationPending() const;
    uint32_t captureDurationMs() const;
    uint32_t scopeOperationTimeoutMs() const;
    bool operationExpired(uint32_t start, uint32_t &timeout) const;
    void number(uint64_t value);
    void numbers(std::initializer_list<uint64_t> values);
    void reading(int32_t counts, int power);
    void meterReading(bool secondary);
    bool compatibleMeterIdentity() const;
    void queryError(int16_t code);
    void keyCommand(const uint8_t *argument, unsigned size, bool query);
    void remoteCommand(const uint8_t *argument, unsigned size, bool query);
    void modeCommand(const uint8_t *argument, unsigned size, bool query);
    bool meterRangeCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool meterHoldCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool meterTemperatureCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    void meterPacketReply();
    void meterStatisticsReply();
    void meterResultReply();
    bool meterCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool meterSessionCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    static bool queueMeterRow(void *context, const MeterSession::Row &row);
    void meterSessionRow();
    void frequencyCounter(unsigned channel, bool quality = false);
    bool channelCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool captureCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool qualifiedTriggerCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool scopeCommand(char root, const char *header, const uint8_t *argument, unsigned size, bool query);
    bool timingCommand(const char *header, bool query, bool boot);
    void stallReply();
    void historyReply(uint32_t count, const volatile PresentationFrameTiming *frames);
    bool powerCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    bool calibrationCommand(const char *header, const uint8_t *arg, unsigned size, bool query);
    bool decoderCommand(const char *header, unsigned size, bool query);
    void catalogCommand(const uint8_t *argument, unsigned size, bool query);
    void serviceCatalog();
    void fileCommand(const uint8_t *argument, unsigned size, bool query, bool remove);
    void fillFile();
    bool generatorLevelCommand(const char *header, const uint8_t *argument, unsigned size, bool query);
    void sizeDecoder();
    void beginDecoderReply();
    void reportDecoder();
    void fillDecoder();
    enum class WaveQuery : uint8_t {
        Preamble, Data, Stop, Sequence, Key, Frame, Envelope, View, Measure, Position, Scale, Probe, Coupling, Stamp,
        Interleave, InterleaveOffset, InterleaveGain, InterleaveSkew, InterleaveFir, Timing, Event, GainGround, GainReference, ZeroMeasure
    };
    void waveform(WaveQuery query);
    bool pinCurrentWave();
    void refreshWave();
    void refreshAfterAcquisitionChange();
    void finishAcquisitionSetting(uint32_t previousRevision, bool accepted, int16_t rejected = -221);
    void measureSnapshot();
    void measureDcCalibration();
    char *formatCalibrationProfile(char *out, bool zero) const;
    uint64_t measureTone(unsigned first, unsigned count) const;
    void releaseWave(bool keepForce = false);
    char *wavePreamble(char *out, unsigned channel, unsigned first, unsigned stride, unsigned points, bool peak) const;
    void nextWaveChannel();
    void fillPeak();
    enum class Waiting : uint8_t { None, Reading, Operation, Barrier, Waveform, Decoder, DecoderReport, Measurements, Catalog, DcCalibration };
    enum class KeyState : uint8_t { Idle, Queued, Down, Releasing };

    Generator &generator_;
    Meter *meter_;
    uint8_t meterPacket_[PacketStream::FrameBytes];
    bool haveMeterPacket_ = false;
    Scope *scope_;
    RawScopeRecord *wave_;
    bool recoveryInstalled_ = false, recoveryIdle_ = false, recoveryRequested_ = false;
    bool remoteAllowed_ = true, remote_ = false;
    ScreenSnapshot *screen_;
    const FactoryCalibration *calibration_ = nullptr;
    const ScopePwmProfile *pwmProfile_ = nullptr;
    ScopeDiskExport *diskExport_ = nullptr;
    AwgStorage *storage_ = nullptr;
    NorWriteBatch *recoveryWriter_ = nullptr;
    bool recoveryFilesAllowed_ = false, remoteDeletePending_ = false, remoteCalibrationSavePending_ = false;
    uint32_t catalogStart_ = 0, catalogTotal_ = 0, catalogCount_ = 0;
    unsigned catalogUsed_ = 0;
    bool catalogFull_ = false;
    uint32_t fileBytes_ = 0, fileUnread_ = 0;
    unsigned fileAt_ = 0, fileEnd_ = 0;
    bool fileError_ = false;
    const volatile CarlOscTiming *timing_ = nullptr;
    const volatile PresentationFrameTiming *keyFrames_ = nullptr;
    const StallHistory *stalls_ = nullptr;
    const BootTiming *bootTiming_ = nullptr;
    StackWatermark stack_;
    const volatile uint32_t *uptime_ = nullptr;
    unsigned screenBytes_ = 0;
    uint32_t screenProgressAt_ = 0;
    ScopeCsv decoder_;
    unsigned decodeSize_ = 0, decodeBytes_ = 0, decodeAt_ = 0, decodeEnd_ = 0;
    unsigned decodePending_ = 0, decodeStageAt_ = 0, decodeStageEnd_ = 0;
    unsigned sizedDecodeBytes_ = 0;
    uint32_t sizedDecodeRecord_ = 0, sizedDecodeSettings_ = 0;
    uint64_t decodeSizingTimestampUs_ = 0, sizedDecodeTimestampUs_ = 0;
    unsigned reportSamples_ = 0, reportClipped_ = 0;
    uint32_t reportedRecord_ = 0, reportedSettings_ = 0, reportRevision_ = 0;
    uint64_t reportedTimestampUs_ = 0;
    char reportedResult_[240]{};
    char decodeLine_[ScopeCsv::Capacity];
    bool decodeFailed_ = false;
    unsigned waveChannel_ = 0, waveStart_ = 1, waveStop_ = 0, wavePoints_ = 0, preambleChannels_ = 0;
    unsigned waveFirst_ = 0, waveIndex_ = 0, waveStride_ = 1, waveBytes_ = 0;
    unsigned waveOutputChannel_ = 0, waveRemainingChannels_ = 0, waveBuckets_ = 0;
    uint32_t waveAfter_ = 0, waveTimeoutMs_ = 0;
    bool refreshWavePending_ = false, forcedWave_ = false;
    SnapshotMeasurements snapshotMeasurements_;
    struct DcCalibrationSetup {
        SamplePeriod period;
        unsigned channel = 0, gain = 0, probe = 0, range = 0, depth = 0, position = 0;
        int32_t zero = 0;
        uint16_t factory = 0;
        bool operator!=(const DcCalibrationSetup &other) const {
            return period != other.period || channel != other.channel || gain != other.gain || probe != other.probe ||
                   range != other.range || depth != other.depth || position != other.position ||
                   zero != other.zero || factory != other.factory;
        }
    };
    struct GainGround {
        DcCalibrationSetup setup;
        uint64_t endUs = 0;
        uint32_t sequence = 0;
        int32_t sum = 0;
        bool valid = false;
    } gainGround_;
    struct DcCalibrationSeries {
        DcCalibrationSetup setup;
        uint64_t endUs = 0, durationUs = 0;
        uint32_t startMs = 0, timeoutMs = 0;
        unsigned samples = 0;
        int32_t sum = 0, minimumSum = 0, maximumSum = 0;
    } calibrationSeries_;
    uint32_t calibrationSequence_ = 0, calibrationRevision_ = 0;
    unsigned gainCandidatePpm_ = 0;
    bool zeroCandidateValid_ = false;
    int16_t zeroCandidateQ8_ = 0;
    int64_t gainReferenceUv_ = 0;
    unsigned gainAt_ = 0;
    int32_t gainSum_[2]{};
    uint32_t gainSquares_ = 0;
    bool measureWholeRecord_ = false;
    enum class SnapshotPhase : uint8_t { Samples, ToneFirst, ToneLast } snapshotPhase_ = SnapshotPhase::Samples;
    uint64_t firstTone_ = 0;
    unsigned peakAt_ = 0, peakEnd_ = 0, bucketEnd_ = 0, waveEnd_ = 0;
    unsigned previewChannelBytes_ = 0;
    uint32_t peakLow_ = 0xffff, peakHigh_ = 0;
    static constexpr unsigned MaximumPreviewBuckets = 1024;
    uint8_t previewStage_[4 * MaximumPreviewBuckets + 1];
    uint8_t binaryStage_[128];
    bool peakMode_ = false, peakOutput_ = false, peakDone_ = false, previewOutput_ = false;
    WaveQuery waveQuery_ = WaveQuery::Preamble;
    Waiting waiting_ = Waiting::None;
    bool meterConfigPending_ = false, rangeConfigPending_ = false, secondary_ = false, singleOperation_ = false;
    bool autoOperation_ = false;
    unsigned observedGeneratorFault_ = 0;
    KeyState keyState_ = KeyState::Idle;
    Key key_ = Key::Count;
    uint32_t keyAt_ = 0, keyDuration_ = 0;
    uint32_t operationTimeout_ = 8000;
    uint32_t eventOperationAt_ = 0, eventOperationTimeout_ = 0;
    bool eventOperationPending_ = false;
    Function meterFunction_ = Function::Other, readingFunction_ = Function::Other;
    uint32_t now_ = 0, requestedAt_ = 0, readingSequence_ = 0;

    static constexpr unsigned MeterQueueSize = 16;
    MeterSession session_{queueMeterRow, this};
    MeterSession::Row meterRows_[MeterQueueSize];
    unsigned meterRowFirst_ = 0, meterRowCount_ = 0;
    uint8_t reply_[MaximumMessage];
    unsigned replyBytes_ = 0, replyOffset_ = 0, outputGeneration_ = 0;
    int16_t errors_[8]{};
    unsigned errorHead_ = 0, errorCount_ = 0;
    uint8_t eventStatus_ = 0, eventEnable_ = 0, requestEnable_ = 0;
};
}
