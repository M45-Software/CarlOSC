// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "generator.hpp"
#include "ff.h"

namespace carl {
struct Preferences;
class NorWriteBatch;
class FactoryCalibration;
class ScopeGainProfile;
class ScopePwmProfile;
class ScopeZeroProfile;
// Browses and reads AWG files in bounded slices from the Recovery FAT volume.
class AwgStorage {
public:
    using Read = bool (*)(uint32_t address, uint8_t *data, unsigned size);
    using Capacity = uint32_t (*)();
    AwgStorage(Read read, Capacity capacity) : read_(read), capacity_(capacity) {}
    void service(Generator &generator, NorWriteBatch *directoryWriter = nullptr);
    bool creatingAwgDirectory() const { return creatingAwgDirectory_; }
    void serviceAwgDirectory(Generator &generator, uint32_t now);
    void beginStartupReads();
    void endStartupReads();
    bool loadPreferences(Preferences &preferences);
    bool loadLastSession(Preferences &preferences, SessionOptions &options, InstrumentScreen &screen);
    bool stageLastSession(NorWriteBatch &writer, const Preferences &preferences, SessionOptions options, InstrumentScreen screen);
    bool loadGainProfile(const FactoryCalibration &factory, ScopeGainProfile &profile);
    enum class CalibrationFile : uint8_t { Gain, Zero };
    enum class CalibrationSave : uint8_t { Idle, Writing, Publishing, Complete, Failed };
    CalibrationSave calibrationSaveState() const { return calibrationSave_; }
    bool savingCalibration() const { return calibrationSave_ == CalibrationSave::Writing || calibrationSave_ == CalibrationSave::Publishing; }
    int16_t beginCalibrationSave(NorWriteBatch &writer, const FactoryCalibration &factory, CalibrationFile profile,
                                 const char *text, unsigned size);
    void serviceCalibrationSave(uint32_t now);
    bool loadPwmProfile(const FactoryCalibration &factory, ScopePwmProfile &profile);
    bool loadZeroProfile(const FactoryCalibration &factory, ScopeZeroProfile &profile);
    bool preferenceSlots(uint32_t (&addresses)[2]);
    enum class LogState : uint8_t { Idle, Busy, Ready, Complete, NameTaken, Failed };
    LogState logState() const { return logState_; }
    bool stageCrashLog(NorWriteBatch &writer, const char *line, unsigned size, volatile uint32_t &offset);
    bool openLog(NorWriteBatch &writer, unsigned number);
    enum class ExportFolder : uint8_t { Waveform, Decoder, Sweep, WaveformRaw, Screenshot };
    bool openExport(NorWriteBatch &writer, unsigned number, ExportFolder folder, bool gzip = false);
    bool appendLog(const char *text, unsigned size);
    bool finalizeLog();
    void leaveLog();
    void serviceLog(uint32_t now);
    bool retryLog();
    bool logOwnsDisk() const;
    bool openTransferVolume();
    void closeTransferVolume() { transferBlocks_ = 0; }
    uint32_t transferBlocks() const { return transferBlocks_; }
    uint16_t transferBlockSize() const { return transferBlockSize_; }
    bool readTransferBlocks(uint32_t first, unsigned count, uint8_t *out);
    bool diskInUse() const { return transferBlocks_ || logOwnsDisk() || readingRemote_ != RemoteRead::None || startup_ == Startup::Mounted; }
    const char *completedExportPath() const { return completedLog_; }
    enum class SavedRead : uint8_t { Item, End, Error };
    enum class DataFolder : uint8_t { Screenshots, Logs, Captures, Decoder, Sweep };
    static constexpr unsigned RemoteArgumentBytes = 160;
    static const char *dataFolderName(DataFolder folder);
    int16_t beginRemoteCatalog(DataFolder folder);
    SavedRead nextRemoteCatalog(const char *&name, uint32_t &bytes);
    int16_t openRemoteFile(DataFolder folder, const char *name, uint32_t &bytes);
    unsigned readRemoteFile(uint8_t *out, unsigned bytes);
    uint32_t remoteFileStamp() const { return (uint32_t(entry_.fdate) << 16) | entry_.ftime; }
    bool seekRemoteFile(uint32_t offset);
    void closeRemoteRead() { if (readingRemote_ != RemoteRead::None) close(); }
    bool beginSavedLogs();
    SavedRead nextSavedLog(char (&name)[13]);
    bool openSavedLog(const char *name, uint32_t &bytes);
    bool seekSavedLog(uint32_t offset);
    bool readSavedLog(uint8_t *data, unsigned limit, unsigned &used, bool &end);
    void closeSavedLogs();
    bool readingSavedLogs() const { return readingLogs_; }
    static bool savedLogName(const char *name, unsigned &order, bool &temporary);
    static constexpr unsigned CaptureNameBytes = 80;
    bool beginCaptureList();
    SavedRead nextCapture(char (&name)[CaptureNameBytes], uint32_t &size);
    void closeCaptureList() { if (readingCaptures_) close(); }
    enum class DeleteState : uint8_t { Idle, Busy, Complete, Failed };
    DeleteState deleteState() const { return deleteState_; }
    DeleteState remoteDeleteState() const { return remoteDeleteState_; }
    int16_t beginRemoteDelete(NorWriteBatch &writer, DataFolder folder, const char *name);
    bool beginDelete(NorWriteBatch &writer, const char *name);
    bool beginCaptureDelete(NorWriteBatch &writer, const char *name);
    bool beginCaptureExportCleanup(NorWriteBatch &writer);
    static bool screenshotName(const char *name);
    bool beginScreenshotDelete(NorWriteBatch &writer, const char *name);
    void serviceDelete(uint32_t now);
private:
    bool beginDeletePath(NorWriteBatch &writer);
    int16_t locateRemoteFile(DataFolder folder, const char *name, NorWriteBatch *writer = nullptr);
    void startDelete(bool remote);
    bool beginList(const char *path);
    static constexpr unsigned MaximumBytes = 65536;
    bool mount(NorWriteBatch *writer = nullptr);
    bool mountStartupFile();
    void finishStartupFile(FRESULT result);
    static unsigned readMountedFile(const char *path, void *data, unsigned capacity, FRESULT &result);
    unsigned readStartupFile(const char *path, void *data, unsigned capacity);
    template<class Profile>
    bool loadCalibrationProfile(CalibrationFile file, const FactoryCalibration &factory, Profile &profile);
    void close();
    void list(Generator &generator);
    void closeFile();
    bool finishLogBatch();
    bool failLogBatch();
    bool openExportFile(NorWriteBatch &writer, unsigned number, const char *directory, const char *name,
                        const char *extension = "CSV");
    bool stageDelete();
    bool restartDeleteStage();
    void failDelete();
    Generator::AwgCsvError consume(const uint8_t *bytes, unsigned size);
    Generator::AwgCsvError endLine();

    uint32_t transferBase_ = 0, transferBlocks_ = 0;
    uint16_t transferBlockSize_ = 0;
    Read read_;
    Capacity capacity_;
    FATFS volume_{};
    FIL file_{};
    DIR directory_{};
    FILINFO entry_{};
    bool directoryOpen_ = false, pendingEntry_ = false;
    unsigned nextEntry_ = 0, pageEntries_ = 0;
    char filenames_[Generator::AwgPageSize][FF_LFN_BUF + 1];
    uint16_t codes_[Generator::MaxPoints];
    unsigned count_ = 0, lineLength_ = 0, bytes_ = 0, lineNumber_ = 1;
    bool header_ = false, bom_ = false, carriage_ = false, open_ = false;
    bool creatingAwgDirectory_ = false, directoryRetried_ = false, directoryRetryPending_ = false;
    uint32_t directoryRetryAt_ = 0;
    char line_[64];
    LogState logState_ = LogState::Idle;
    uint32_t lastSessionSequence_ = 0;
    unsigned lastSessionSlot_ = 1;
    bool finalizing_ = false, readingLogs_ = false, readingCaptures_ = false;
    enum class RemoteRead : uint8_t { None, Catalog, File } readingRemote_ = RemoteRead::None;
    enum class Startup : uint8_t { Closed, Pending, Mounted } startup_ = Startup::Closed;
    static constexpr unsigned LogPathBytes = sizeof "/openosc/SCREENSHOTS/SHOT0000.TMP";
    char temporaryLog_[LogPathBytes]{}, completedLog_[sizeof "/openosc/SCREENSHOTS/" + RemoteArgumentBytes - 1]{};
    CalibrationFile calibrationFile_ = CalibrationFile::Gain;
    CalibrationSave calibrationSave_ = CalibrationSave::Idle;
    bool calibrationRotate_ = false, calibrationRetryPending_ = false, calibrationRetried_ = false;
    uint32_t calibrationRetryAt_ = 0;
    DeleteState deleteState_ = DeleteState::Idle, remoteDeleteState_ = DeleteState::Idle;
    bool deletingRemote_ = false;
    uint32_t truncateClusters_ = 0, deleteRetryAt_ = 0;
    bool deleteStaging_ = false, deleteLast_ = false, deleteRetried_ = false, deleteRetryPending_ = false;
};
}
