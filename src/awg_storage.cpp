// SPDX-License-Identifier: MPL-2.0
#include "awg_storage.hpp"
#include "preferences.hpp"
#include "nor_preferences.hpp"
#include "nor_write_batch.hpp"
#include "diskio.h"
#include "storage_recovery.hpp"
#include <algorithm>
#include <cstring>

namespace {
carl::AwgStorage::Read diskRead = nullptr;
carl::NorWriteBatch *diskWriter = nullptr;
uint32_t diskBytes = 0;
WORD sectorBytes = 0;
struct FormatMedia {
    carl::FlashRead read;
    carl::FlashWrite write;
    void *context;
    uint32_t bytes;
    uint32_t base = 0;
};
FormatMedia *formatMedia = nullptr;
constexpr char LogFolder[] = "/openosc/LOGS/";
constexpr char CaptureFolder[] = "/openosc/CAPTURES";
constexpr char CalibrationFolder[] = "/openosc/CALIBRATION";
constexpr char SettingsFolder[] = "/openosc/SETTINGS";
constexpr const char *SessionPaths[]{"/openosc/SETTINGS/SESSION0.BIN", "/openosc/SETTINGS/SESSION1.BIN"};
// The session files reuse the preferences checksum. Their sequence word also records the instrument and save options.
constexpr unsigned SessionOptionShift = 26, SessionScreenShift = 30;
constexpr uint32_t SessionSequenceMask = (1u << SessionOptionShift) - 1;
static_assert(carl::BenchInstrumentCount == 4 && carl::SessionOptions::Mask == 15);
struct CalibrationPaths { const char *primary, *backup, *temporary; };
constexpr CalibrationPaths GainPaths{"/openosc/CALIBRATION/scope_gain.json", "/openosc/CALIBRATION/scope_gain.bak",
                                     "/openosc/CALIBRATION/scope_gain.tmp"};
constexpr CalibrationPaths ZeroPaths{"/openosc/CALIBRATION/scope_zero.json", "/openosc/CALIBRATION/scope_zero.bak",
                                     "/openosc/CALIBRATION/scope_zero.tmp"};

const CalibrationPaths &calibrationPaths(carl::AwgStorage::CalibrationFile file) {
    return file == carl::AwgStorage::CalibrationFile::Gain ? GainPaths : ZeroPaths;
}

template<class Profile>
bool validCalibration(const char *text, unsigned size, const carl::FactoryCalibration &factory, bool requireEnabled) {
    Profile profile;
    return profile.load(text, size, factory) && (!requireEnabled || profile.enabled());
}

bool unlinkIfPresent(const char *path) {
    const auto result = f_unlink(path);
    return result == FR_OK || result == FR_NO_FILE;
}

// A factory FAT volume can already have user files but no instrument folders.
FRESULT makeDataDirectory(const char *path) {
    auto result = f_mkdir(path);
    if (result == FR_NO_PATH) {
        result = f_mkdir("/openosc");
        if (result == FR_OK || result == FR_EXIST) result = f_mkdir(path);
    }
    return result;
}

char upper(char c) { return c >= 'a' && c <= 'z' ? char(c - 'a' + 'A') : c; }

bool logPrefix(const char *name, const char *prefix) {
    while (*prefix) if (upper(*name++) != *prefix++) return false;
    return true;
}

bool temporaryFile(const char *name) {
    const auto *extension = std::strrchr(name, '.');
    return extension && std::strlen(extension) == 4 && logPrefix(extension, ".TMP");
}

bool captureName(const char *name) {
    if (!name || std::strpbrk(name, "/\\:")) return false;
    const auto length = std::strlen(name);
    if (length >= carl::AwgStorage::CaptureNameBytes) return false;
    constexpr const char *Extensions[] = {".CSV", ".RAW", ".CSV.GZ", ".RAW.GZ"};
    for (const auto *extension : Extensions) {
        const auto bytes = std::strlen(extension);
        if (length > bytes && logPrefix(name + length - bytes, extension)) return true;
    }
    return false;
}

template<unsigned N>
void logPath(char (&path)[N], const char *name) {
    static_assert(N >= sizeof LogFolder + 12);
    std::memcpy(path, LogFolder, sizeof LogFolder - 1);
    std::strcpy(path + sizeof LogFolder - 1, name);
}

uint16_t little16(const uint8_t *p) {
    return p[0] | (uint16_t(p[1]) << 8);
}

uint32_t little32(const uint8_t *p) {
    return little16(p) | (uint32_t(little16(p + 2)) << 16);
}

bool supportedSectorSize(WORD size) {
    return size == 512 || size == 1024 || size == 2048 || size == 4096;
}

// Prefer the size recorded by a volume at byte zero. For partitioned volumes, let
// FatFs locate and validate the partition at each supported logical sector size.
bool mountFat(FATFS &volume, carl::FlashRead read) {
    uint8_t boot[512];
    if (!read(0, boot, sizeof boot)) return false;
    const WORD preferred = little16(boot + 11);
    const auto trySize = [&](WORD size) {
        sectorBytes = size;
        return f_mount(&volume, "", 1) == FR_OK;
    };
    if (supportedSectorSize(preferred) && trySize(preferred)) return true;
    for (const WORD size : {4096, 512, 1024, 2048})
        if (size != preferred && trySize(size)) return true;
    f_mount(nullptr, "", 0);
    return false;
}
}

extern "C" DSTATUS disk_initialize(BYTE drive) {
    if (!drive && formatMedia) return 0;
    return drive || !diskRead ? STA_NOINIT : diskWriter ? 0 : STA_PROTECT;
}
extern "C" DSTATUS disk_status(BYTE drive) { return disk_initialize(drive); }

extern "C" DRESULT disk_read(BYTE drive, BYTE *data, LBA_t lba, UINT count) {
    if (!drive && formatMedia) {
        const auto sectors = formatMedia->bytes / sectorBytes;
        if (!data || !count || lba >= sectors || count > sectors - lba) return RES_PARERR;
        return formatMedia->read(formatMedia->base + uint32_t(lba * sectorBytes), data,
                                 count * sectorBytes) ? RES_OK : RES_ERROR;
    }
    if (drive || !diskRead) return RES_NOTRDY;
    const auto sectors = diskBytes / sectorBytes;
    if (!data || !count || lba >= sectors || count > sectors - lba) return RES_PARERR;
    const uint32_t address = uint32_t(lba * sectorBytes);
    const unsigned size = count * sectorBytes;
    const bool ok = diskWriter ? diskWriter->read(address, data, size) : diskRead(address, data, size);
    return ok ? RES_OK : RES_ERROR;
}

extern "C" DRESULT disk_write(BYTE drive, const BYTE *data, LBA_t lba, UINT count) {
    if (!drive && formatMedia) {
        const auto sectors = formatMedia->bytes / sectorBytes;
        if (!data || !count || lba >= sectors || count > sectors - lba) return RES_PARERR;
        for (UINT i = 0; i < count; ++i)
            if (!formatMedia->write(formatMedia->context, formatMedia->base + uint32_t((lba + i) * sectorBytes),
                                    data + i * sectorBytes, sectorBytes)) return RES_ERROR;
        return RES_OK;
    }
    if (drive || !diskRead) return RES_NOTRDY;
    if (!diskWriter) return RES_WRPRT;
    const auto sectors = diskBytes / sectorBytes;
    if (!data || !count || lba >= sectors || count > sectors - lba) return RES_PARERR;
    return diskWriter->write(uint32_t(lba * sectorBytes), data, count * sectorBytes) ? RES_OK : RES_ERROR;
}

extern "C" DRESULT disk_ioctl(BYTE drive, BYTE command, void *output) {
    if (!drive && formatMedia) {
        if (command == CTRL_SYNC) return RES_OK;
        if (!output) return RES_PARERR;
        if (command == GET_SECTOR_COUNT) *static_cast<LBA_t *>(output) = formatMedia->bytes / sectorBytes;
        else if (command == GET_SECTOR_SIZE) *static_cast<WORD *>(output) = sectorBytes;
        else if (command == GET_BLOCK_SIZE) *static_cast<DWORD *>(output) = 4096 / sectorBytes;
        else return RES_PARERR;
        return RES_OK;
    }
    if (drive || !diskRead) return RES_NOTRDY;
    if (command == CTRL_SYNC)
        return diskWriter && diskWriter->state() == carl::NorWriteBatch::State::Staging ? RES_OK : RES_ERROR;
    if (command != GET_SECTOR_SIZE || !output) return RES_PARERR;
    *static_cast<WORD *>(output) = sectorBytes;
    return RES_OK;
}

namespace carl {
const char *formatFileStorage(FlashRead read, FlashWrite write, void *context, uint32_t capacity,
                              uint32_t factoryVolumeBytes, bool restoreFactoryCapacity) {
    if (diskRead || formatMedia || factoryVolumeBytes > capacity || factoryVolumeBytes < 4 * 1024 * 1024)
        return "STORAGE GEOMETRY UNAVAILABLE";
    FormatMedia media{read, write, context, capacity};
    formatMedia = &media;
    struct Unmount {
        ~Unmount() { f_mount(nullptr, "", 0); formatMedia = nullptr; }
    } unmount;

    FATFS volume{};
    alignas(4) uint8_t workspace[4096];
    if (mountFat(volume, read)) {
        const auto start = volume.volbase;
        if (disk_read(0, workspace, start, 1) != RES_OK) return "CANNOT READ VOLUME GEOMETRY";
        uint32_t sectors = little16(workspace + 19);
        if (!sectors) sectors = little32(workspace + 32);
        // Rewriting a partition must stay within the physical device and its MBR entry.
        if (start) {
            if (!read(0, workspace, 512)) return "CANNOT READ PARTITION TABLE";
            bool found = false;
            for (unsigned entry = 446; entry < 510; entry += 16) {
                if (little32(workspace + entry + 8) != start) continue;
                const auto partitionSectors = little32(workspace + entry + 12);
                if (!partitionSectors || sectors > partitionSectors) return "INVALID PARTITION SIZE";
                found = true;
                break;
            }
            if (!found) return "PARTITION GEOMETRY UNAVAILABLE";
        }
        const auto physicalSectors = capacity / sectorBytes;
        if (start >= physicalSectors || !sectors) return "INVALID VOLUME SIZE";
        if (!start && restoreFactoryCapacity) sectors = std::min(sectors, factoryVolumeBytes / sectorBytes);
        if (sectors > physicalSectors - start) return "INVALID VOLUME SIZE";
        media.base = uint32_t(start * sectorBytes);
        media.bytes = sectors * sectorBytes;
    } else {
        // Blank or unreadable media is initialized with the factory superfloppy layout.
        media.bytes = factoryVolumeBytes;
        sectorBytes = 4096;
    }
    f_mount(nullptr, "", 0);
    if (media.bytes < 4 * 1024 * 1024) return "VOLUME TOO SMALL TO FORMAT";

    FRESULT result = FR_MKFS_ABORTED;
    for (const unsigned clusterBytes : {4096, 8192, 16384, 32768}) {
        const MKFS_PARM format{FM_FAT | FM_SFD, 2, 4096u / sectorBytes, 512, clusterBytes};
        result = f_mkfs("", &format, workspace, sizeof workspace);
        if (result != FR_MKFS_ABORTED) break;
    }
    if (result != FR_OK || disk_read(0, workspace, 0, 1) != RES_OK) return "FAT FORMAT FAILED";
    // FatFs changes the root label only. Keep the boot-sector label in sync for the factory updater.
    std::memcpy(workspace + 43, "FLASH      ", 11);
    const uint32_t start = media.base / sectorBytes;
    for (unsigned i = 0; i < 4; ++i) workspace[28 + i] = uint8_t(start >> (8 * i));
    if (disk_write(0, workspace, 0, 1) != RES_OK) return "BOOT SECTOR WRITE FAILED";
    if (f_mount(&volume, "", 1) != FR_OK || f_setlabel("FLASH") != FR_OK || f_mkdir("/firmware") != FR_OK)
        return "CANNOT CREATE FIRMWARE FOLDER";
    char label[12]{};
    FILINFO folder{};
    if (f_mount(&volume, "", 1) != FR_OK || f_getlabel("", label, nullptr) != FR_OK ||
        std::strcmp(label, "FLASH") || f_stat("/firmware", &folder) != FR_OK || !(folder.fattrib & AM_DIR))
        return "NEW FAT VOLUME COULD NOT BE VERIFIED";
    return nullptr;
}

bool AwgStorage::mount(NorWriteBatch *writer) {
    if (transferBlocks_) return false;
    const auto capacity = capacity_();
    if (capacity < 512) return false;
    if (writer && !writer->begin(capacity)) return false;
    diskBytes = capacity;
    diskRead = read_;
    diskWriter = writer;
    return mountFat(volume_, read_);
}

// Export only the mounted FAT volume, including when the chip contains a partition table.
bool AwgStorage::openTransferVolume() {
    if (diskRead || diskInUse()) return false;
    if (!mount()) { close(); return false; }
    const uint32_t first = volume_.volbase;
    const uint32_t capacity = diskBytes / sectorBytes;
    uint32_t blocks = 0;
    if (first < capacity && read_(first * sectorBytes, volume_.win, 512) && little16(volume_.win + 11) == sectorBytes) {
        blocks = little16(volume_.win + 19);
        if (!blocks) blocks = little32(volume_.win + 32);
    }
    transferBase_ = first * sectorBytes;
    transferBlockSize_ = sectorBytes;
    close();
    if (!blocks || blocks > capacity - first) return false;
    transferBlocks_ = blocks;
    return true;
}

bool AwgStorage::readTransferBlocks(uint32_t first, unsigned count, uint8_t *out) {
    if (!out || !count || first >= transferBlocks_ || count > transferBlocks_ - first) return false;
    return read_(transferBase_ + first * transferBlockSize_, out, count * transferBlockSize_);
}

void AwgStorage::beginStartupReads() {
    if (startup_ == Startup::Closed) startup_ = Startup::Pending;
}

void AwgStorage::endStartupReads() {
    if (startup_ == Startup::Mounted) close();
    startup_ = Startup::Closed;
}

bool AwgStorage::mountStartupFile() {
    if (startup_ == Startup::Mounted) return true;
    if (diskRead || directoryOpen_ || open_) return false;
    if (!mount()) { close(); return false; }
    if (startup_ == Startup::Pending) startup_ = Startup::Mounted;
    return true;
}

void AwgStorage::finishStartupFile(FRESULT result) {
    // An absent optional file leaves the volume usable. Reprobe after disk errors.
    if (startup_ != Startup::Mounted || (result != FR_OK && result != FR_NO_FILE && result != FR_NO_PATH)) close();
}

unsigned AwgStorage::readMountedFile(const char *path, void *data, unsigned capacity, FRESULT &result) {
    FIL profile{};
    result = f_open(&profile, path, FA_READ);
    UINT count = 0;
    if (result == FR_OK) {
        const auto size = f_size(&profile);
        if (size && size <= capacity) {
            result = f_read(&profile, data, UINT(size), &count);
            if (size != count) count = 0;
        }
        const auto closed = f_close(&profile);
        if (result == FR_OK) result = closed;
    }
    return result == FR_OK ? count : 0;
}

unsigned AwgStorage::readStartupFile(const char *path, void *data, unsigned capacity) {
    if (!mountStartupFile()) return 0;
    FRESULT result;
    const auto count = readMountedFile(path, data, capacity, result);
    finishStartupFile(result);
    return count;
}

bool AwgStorage::loadPreferences(Preferences &preferences) {
    uint8_t data[PreferenceJournal::DiskFileBytes];
    const auto count = readStartupFile("/openosc/SETTINGS/CARLOSC.BIN", data, sizeof data);
    Preferences candidate;
    uint32_t sequence;
    if (!PreferenceJournal::decodeDisk(data, count, candidate, sequence) || sequence) return false;
    preferences = candidate;
    return true;
}

bool AwgStorage::loadLastSession(Preferences &preferences, SessionOptions &options, InstrumentScreen &screen) {
    bool loaded = false;
    for (unsigned slot = 0; slot < std::size(SessionPaths); ++slot) {
        uint8_t record[PreferenceJournal::DiskFileBytes];
        const auto count = readStartupFile(SessionPaths[slot], record, sizeof record);
        // Session files are padded to the maximum preference size of the writing firmware.
        constexpr unsigned beforeReferences = sizeof record - PreferenceJournal::ImpedanceReferenceBytes;
        constexpr unsigned previous = beforeReferences - PreferenceJournal::RgbDetailBytes;
        constexpr unsigned beforePoints = previous - PreferenceJournal::TypeKPointBytes;
        if (count != sizeof record && count != beforeReferences && count != previous && count != beforePoints &&
            count != beforePoints - PreferenceJournal::TypeKBytes) continue;
        const unsigned size = PreferenceJournal::diskRecordSize(record, count);
        if (size > count) continue;
        Preferences candidate;
        uint32_t tag;
        if (!PreferenceJournal::decodeDisk(record, size, candidate, tag)) continue;
        const auto instrument = InstrumentScreen(tag >> SessionScreenShift);
        const uint32_t sequence = tag & SessionSequenceMask;
        const uint32_t newer = (sequence - lastSessionSequence_) & SessionSequenceMask;
        if (instrument >= InstrumentScreen::Count || (loaded && (!newer || newer > SessionSequenceMask / 2))) continue;
        lastSessionSlot_ = slot;
        lastSessionSequence_ = sequence;
        options = {(tag >> SessionOptionShift) & SessionOptions::Mask};
        screen = instrument;
        preferences = candidate;
        loaded = true;
    }
    return loaded;
}

bool AwgStorage::stageLastSession(NorWriteBatch &writer, const Preferences &preferences, SessionOptions options,
                                  InstrumentScreen screen) {
    if (diskRead || directoryOpen_ || open_ || diskInUse() || writer.state() != NorWriteBatch::State::Idle ||
        unsigned(screen) >= BenchInstrumentCount || options.enabled > SessionOptions::Mask) return false;
    uint8_t record[PreferenceJournal::DiskFileBytes];
    const unsigned tag = ((lastSessionSequence_ + 1) & SessionSequenceMask) | (options.enabled << SessionOptionShift) |
                         (unsigned(screen) << SessionScreenShift);
    const auto bytes = PreferenceJournal::exportDisk(preferences, record, tag);
    Preferences checked;
    uint32_t checkedTag;
    if (!PreferenceJournal::decodeDisk(record, bytes, checked, checkedTag) || checkedTag != tag) return false;
    std::memset(record + bytes, 255, sizeof record - bytes);
    if (!mount(&writer)) return failLogBatch();
    const auto directory = makeDataDirectory(SettingsFolder);
    if (directory != FR_OK && directory != FR_EXIST) return failLogBatch();
    if (f_open(&file_, SessionPaths[lastSessionSlot_ ^ 1], FA_WRITE | FA_OPEN_ALWAYS) != FR_OK) return failLogBatch();
    open_ = true;
    UINT wrote = 0;
    if (f_write(&file_, record, sizeof record, &wrote) != FR_OK || wrote != sizeof record ||
        f_truncate(&file_) != FR_OK || f_close(&file_) != FR_OK) return failLogBatch();
    open_ = false;
    finalizing_ = true;
    return finishLogBatch();
}

template<class Profile>
bool AwgStorage::loadCalibrationProfile(CalibrationFile file, const FactoryCalibration &factory, Profile &profile) {
    if ((!factory.hasScale(0) && !factory.hasScale(1)) || !mountStartupFile()) return false;
    const auto &paths = calibrationPaths(file);
    char data[Profile::MaxFileBytes];
    FRESULT result;
    const auto size = readMountedFile(paths.primary, data, sizeof data, result);
    bool loaded = profile.load(data, size, factory);
    if (!loaded && (result == FR_OK || result == FR_NO_FILE)) {
        const auto backup = readMountedFile(paths.backup, data, sizeof data, result);
        loaded = profile.load(data, backup, factory);
    }
    finishStartupFile(result);
    return loaded;
}

bool AwgStorage::loadGainProfile(const FactoryCalibration &factory, ScopeGainProfile &profile) {
    return loadCalibrationProfile(CalibrationFile::Gain, factory, profile);
}

int16_t AwgStorage::beginCalibrationSave(NorWriteBatch &writer, const FactoryCalibration &factory, CalibrationFile file,
                                        const char *text, unsigned size) {
    if (diskRead || diskInUse() || directoryOpen_ || open_ || writer.state() != NorWriteBatch::State::Idle) return -200;
    const auto validate = file == CalibrationFile::Gain ? validCalibration<ScopeGainProfile> : validCalibration<ScopeZeroProfile>;
    if (!validate(text, size, factory, true)) return -230;
    const auto &paths = calibrationPaths(file);
    const auto fail = [&]() -> int16_t {
        if (diskWriter) diskWriter->discard();
        open_ = false;
        close();
        calibrationSave_ = CalibrationSave::Failed;
        return -250;
    };
    if (!mount(&writer)) return fail();
    const auto directory = makeDataDirectory(CalibrationFolder);
    if (directory != FR_OK && directory != FR_EXIST) return fail();

    // Keep an existing backup when the primary has already been lost or damaged.
    char previous[ScopeZeroProfile::MaxFileBytes];
    FRESULT result;
    const auto bytes = readMountedFile(paths.primary, previous, sizeof previous, result);
    if (result != FR_OK && result != FR_NO_FILE) return fail();
    calibrationRotate_ = validate(previous, bytes, factory, false);
    if (!unlinkIfPresent(paths.temporary) || f_open(&file_, paths.temporary, FA_WRITE | FA_CREATE_NEW) != FR_OK) return fail();
    open_ = true;
    UINT wrote = 0;
    if (f_write(&file_, text, size, &wrote) != FR_OK || wrote != size || f_close(&file_) != FR_OK) return fail();
    open_ = false;
    if (!diskWriter->seal()) return fail();
    calibrationRetried_ = calibrationRetryPending_ = false;
    calibrationFile_ = file;
    calibrationSave_ = CalibrationSave::Writing;
    return 0;
}

void AwgStorage::serviceCalibrationSave(uint32_t now) {
    using State = NorWriteBatch::State;
    if (!savingCalibration()) return;
    diskWriter->service(now);
    if (diskWriter->state() == State::Failed) {
        if (!calibrationRetryPending_) { calibrationRetryAt_ = now; calibrationRetryPending_ = true; }
        if (!calibrationRetried_ && diskWriter->retry()) calibrationRetried_ = true;
        else if (calibrationRetried_ || now - calibrationRetryAt_ >= 3000) calibrationSave_ = CalibrationSave::Failed;
        return;
    }
    if (diskWriter->state() != State::Complete) return;
    diskWriter->discard();
    if (calibrationSave_ == CalibrationSave::Publishing) {
        close();
        calibrationSave_ = CalibrationSave::Complete;
        return;
    }
    const auto &paths = calibrationPaths(calibrationFile_);
    const auto rotate = [&] {
        if (!calibrationRotate_) return unlinkIfPresent(paths.primary);
        return unlinkIfPresent(paths.backup) && f_rename(paths.primary, paths.backup) == FR_OK;
    };
    // Publish only after all sectors of the temporary file have been verified.
    if (diskWriter->begin(diskBytes) && rotate() && f_rename(paths.temporary, paths.primary) == FR_OK && diskWriter->seal()) {
        calibrationSave_ = CalibrationSave::Publishing;
        calibrationRetried_ = calibrationRetryPending_ = false;
        return;
    }
    diskWriter->discard();
    close();
    calibrationSave_ = CalibrationSave::Failed;
}

bool AwgStorage::loadPwmProfile(const FactoryCalibration &factory, ScopePwmProfile &profile) {
    if (!factory.hasScale(0) || !factory.hasScale(1)) return false;
    char data[ScopePwmProfile::MaxFileBytes];
    const auto size = readStartupFile("/openosc/CALIBRATION/scope_pwm.json", data, sizeof data);
    return profile.load(data, size, factory);
}

bool AwgStorage::loadZeroProfile(const FactoryCalibration &factory, ScopeZeroProfile &profile) {
    return loadCalibrationProfile(CalibrationFile::Zero, factory, profile);
}

bool AwgStorage::preferenceSlots(uint32_t (&addresses)[2]) {
    if (!mountStartupFile()) return false;
    constexpr unsigned Block = NorPreferences::BlockBytes;
    constexpr const char *Names[] = {"/openosc/SETTINGS/CARLP0.BIN", "/openosc/SETTINGS/CARLP1.BIN"};
    const auto clusterBytes = uint32_t(volume_.csize) * sectorBytes;
    bool isolated = clusterBytes >= Block && !(clusterBytes % Block);
    auto result = FR_OK;
    for (unsigned i = 0; isolated && i < 2; ++i) {
        FIL slot{};
        result = f_open(&slot, Names[i], FA_READ);
        if (result != FR_OK) { isolated = false; break; }
        const uint32_t cluster = slot.obj.sclust;
        const uint64_t offset = uint64_t(volume_.database) * sectorBytes + uint64_t(cluster - 2) * clusterBytes;
        isolated = f_size(&slot) == Block && cluster >= 2 && cluster < volume_.n_fatent &&
                   !(offset % Block) && offset + Block <= diskBytes;
        result = f_close(&slot);
        if (result != FR_OK) isolated = false;
        if (isolated) addresses[i] = uint32_t(offset);
    }
    finishStartupFile(result);
    return isolated && addresses[0] != addresses[1];
}

bool AwgStorage::failLogBatch() {
    if (diskWriter) diskWriter->discard();
    // Unmount without syncing the speculative file or filesystem window.
    open_ = false;
    close();
    logState_ = LogState::Failed;
    return false;
}

bool AwgStorage::finishLogBatch() {
    if (!diskWriter->seal()) return failLogBatch();
    logState_ = LogState::Busy;
    return true;
}

// All file data and metadata are staged before the verified NOR writer starts.
bool AwgStorage::stageCrashLog(NorWriteBatch &writer, const char *line, unsigned size, volatile uint32_t &offset) {
    if (diskRead || directoryOpen_ || open_ || diskInUse() || writer.state() != NorWriteBatch::State::Idle) return false;
    char previous[256];
    if (!size || size > sizeof previous || !mount(&writer)) return failLogBatch();
    const auto directory = makeDataDirectory("/openosc/LOGS");
    if (directory != FR_OK && directory != FR_EXIST) return failLogBatch();
    if (f_open(&file_, "/openosc/LOGS/CRASH.LOG", FA_READ | FA_WRITE | FA_OPEN_ALWAYS) != FR_OK) return failLogBatch();
    open_ = true;
    const auto end = f_size(&file_);
    uint32_t at = offset;
    // A reset can occur after sectors reach flash but before the RAM completion
    // flag is set. Resume the same line if the saved position and prefix agree.
    if (at > end || end - at > size) at = end;
    if (at < end) {
        UINT got = 0;
        if (f_lseek(&file_, at) != FR_OK || f_read(&file_, previous, end - at, &got) != FR_OK || got != end - at)
            return failLogBatch();
        if (std::memcmp(previous, line, got)) at = end;
    }
    if (at > UINT32_MAX - size || f_lseek(&file_, at) != FR_OK) return failLogBatch();
    offset = at;
    UINT wrote = 0;
    if (f_write(&file_, line, size, &wrote) != FR_OK || wrote != size || f_close(&file_) != FR_OK)
        return failLogBatch();
    open_ = false;
    finalizing_ = true;
    return finishLogBatch();
}

bool AwgStorage::openLog(NorWriteBatch &writer, unsigned number) {
    return openExportFile(writer, number, "/openosc/LOGS", "/openosc/LOGS/CARL0000.TMP");
}

bool AwgStorage::openExport(NorWriteBatch &writer, unsigned number, ExportFolder folder, bool gzip) {
    switch (folder) {
        case ExportFolder::Waveform: return openExportFile(writer, number, CaptureFolder, "/openosc/CAPTURES/CARL0000.TMP",
                                                            gzip ? "CSV.GZ" : "CSV");
        case ExportFolder::Decoder: return openExportFile(writer, number, "/openosc/DECODE", "/openosc/DECODE/CARL0000.TMP");
        case ExportFolder::Sweep: return openExportFile(writer, number, "/openosc/FRA", "/openosc/FRA/CARL0000.TMP");
        case ExportFolder::WaveformRaw: return openExportFile(writer, number, CaptureFolder, "/openosc/CAPTURES/CARL0000.TMP",
                                                               gzip ? "RAW.GZ" : "RAW");
        case ExportFolder::Screenshot: return openExportFile(writer, number, "/openosc/SCREENSHOTS",
                                                             "/openosc/SCREENSHOTS/SHOT0000.TMP", "PNG");
    }
    return false;
}

bool AwgStorage::openExportFile(NorWriteBatch &writer, unsigned number, const char *directory,
                                const char *name, const char *extension) {
    if (diskInUse() || directoryOpen_ || open_ || number > 9999) return false;
    if (!mount(&writer)) return failLogBatch();
    const auto mkdir = makeDataDirectory(directory);
    if (mkdir != FR_OK && mkdir != FR_EXIST) return failLogBatch();
    const auto length = std::strlen(name);
    std::memcpy(temporaryLog_, name, length + 1);
    auto *digit = temporaryLog_ + length - 4;
    for (unsigned i = 0; i < 4; ++i) {
        *--digit = char('0' + number % 10);
        number /= 10;
    }
    std::memcpy(completedLog_, temporaryLog_, length + 1);
    std::strcpy(completedLog_ + length - 3, extension);
    const auto existing = f_stat(completedLog_, nullptr);
    const auto opened = existing == FR_NO_FILE ? f_open(&file_, temporaryLog_, FA_WRITE | FA_CREATE_NEW) : existing;
    if (existing == FR_OK || opened == FR_EXIST) {
        failLogBatch();
        logState_ = LogState::NameTaken;
        return false;
    }
    if (opened != FR_OK) return failLogBatch();
    open_ = true;
    finalizing_ = false;
    if (f_sync(&file_) != FR_OK) return failLogBatch();
    return finishLogBatch();
}

bool AwgStorage::appendLog(const char *text, unsigned size) {
    constexpr uint32_t Limit = 4 * 1024 * 1024;
    if (logState_ != LogState::Ready || !text || !size || size > NorWriteBatch::BlockBytes ||
        size > Limit - f_size(&file_)) return false;
    if (!diskWriter->begin(diskBytes)) return false;
    UINT wrote = 0;
    if (f_write(&file_, text, size, &wrote) != FR_OK || wrote != size || f_sync(&file_) != FR_OK)
        return failLogBatch();
    return finishLogBatch();
}

bool AwgStorage::finalizeLog() {
    if (logState_ != LogState::Ready || !diskWriter->begin(diskBytes)) return false;
    if (f_close(&file_) != FR_OK) return failLogBatch();
    open_ = false;
    if (f_rename(temporaryLog_, completedLog_) != FR_OK) return failLogBatch();
    finalizing_ = true;
    return finishLogBatch();
}

void AwgStorage::leaveLog() {
    if (logState_ != LogState::Ready || !diskWriter) return;
    close();
    logState_ = LogState::Idle;
}

void AwgStorage::serviceLog(uint32_t now) {
    if (logState_ != LogState::Busy) return;
    diskWriter->service(now);
    if (diskWriter->state() == NorWriteBatch::State::Failed) {
        logState_ = LogState::Failed;
        return;
    }
    if (diskWriter->state() != NorWriteBatch::State::Complete) return;
    diskWriter->discard();
    if (finalizing_) close();
    logState_ = finalizing_ ? LogState::Complete : LogState::Ready;
}

bool AwgStorage::retryLog() {
    if (logState_ != LogState::Failed || !diskWriter || !diskWriter->retry()) return false;
    logState_ = LogState::Busy;
    return true;
}

bool AwgStorage::logOwnsDisk() const { return diskWriter != nullptr; }

bool AwgStorage::beginList(const char *path) {
    if (diskInUse() || directoryOpen_ || open_ || readingLogs_ || readingCaptures_) return false;
    if (!mount()) { close(); return false; }
    const auto result = f_opendir(&directory_, path);
    if (result != FR_OK && result != FR_NO_PATH) { close(); return false; }
    directoryOpen_ = result == FR_OK;
    return true;
}

const char *AwgStorage::dataFolderName(DataFolder folder) {
    constexpr const char *Names[]{"SCREENSHOTS", "LOGS", "CAPTURES", "DECODE", "FRA"};
    return Names[unsigned(folder)];
}

int16_t AwgStorage::beginRemoteCatalog(DataFolder folder) {
    if (diskInUse() || directoryOpen_ || open_ || readingLogs_ || readingCaptures_) return -200;
    char path[sizeof "/openosc/SCREENSHOTS"] = "/openosc/";
    std::strcpy(path + sizeof "/openosc/" - 1, dataFolderName(folder));
    if (!beginList(path)) return -250;
    readingRemote_ = RemoteRead::Catalog;
    return 0;
}

AwgStorage::SavedRead AwgStorage::nextRemoteCatalog(const char *&name, uint32_t &bytes) {
    name = nullptr;
    if (readingRemote_ != RemoteRead::Catalog) return SavedRead::Error;
    if (!directoryOpen_) return SavedRead::End;
    if (f_readdir(&directory_, &entry_) != FR_OK) return SavedRead::Error;
    if (!entry_.fname[0]) return SavedRead::End;
    if (entry_.fattrib & (AM_DIR | AM_HID | AM_SYS)) return SavedRead::Item;
    if (temporaryFile(entry_.fname)) return SavedRead::Item;
    name = entry_.fname;
    bytes = entry_.fsize;
    return SavedRead::Item;
}

int16_t AwgStorage::locateRemoteFile(DataFolder folder, const char *name, NorWriteBatch *writer) {
    if (diskInUse() || directoryOpen_ || open_ || readingLogs_ || readingCaptures_) return -200;
    const auto length = std::strlen(name);
    if (!length || length > sizeof completedLog_ - sizeof "/openosc/SCREENSHOTS/" ||
        name[length - 1] == '.' || name[length - 1] == ' ' ||
        std::strpbrk(name, "/\\:*?\"<>|")) return -257;
    const auto readable = [&](const char *filename) {
        if (!temporaryFile(filename)) return true;
        unsigned order;
        bool temporary;
        return !writer && folder == DataFolder::Logs && savedLogName(filename, order, temporary) && temporary;
    };
    if (!readable(name)) return -256;
    if (!mount(writer)) {
        if (diskWriter) diskWriter->discard();
        close();
        return -250;
    }
    std::strcpy(completedLog_, "/openosc/");
    auto *at = std::strcpy(completedLog_ + sizeof "/openosc/" - 1, dataFolderName(folder));
    at += std::strlen(at);
    *at++ = '/';
    std::memcpy(at, name, length + 1);
    const auto stat = f_stat(completedLog_, &entry_);
    int16_t error = 0;
    if (stat == FR_OK) {
        if (entry_.fattrib & (AM_DIR | AM_HID | AM_SYS) || !readable(entry_.fname)) error = -256;
        else if (writer && (entry_.fattrib & AM_RDO)) error = -250;
    } else error = stat == FR_NO_FILE || stat == FR_NO_PATH ? -256 : stat == FR_INVALID_NAME ? -257 : -250;
    if (error) {
        if (writer) writer->discard();
        close();
    }
    return error;
}

int16_t AwgStorage::openRemoteFile(DataFolder folder, const char *name, uint32_t &bytes) {
    if (const auto error = locateRemoteFile(folder, name)) return error;
    if (f_open(&file_, completedLog_, FA_READ) != FR_OK) { close(); return -250; }
    open_ = true;
    readingRemote_ = RemoteRead::File;
    bytes = f_size(&file_);
    return 0;
}

unsigned AwgStorage::readRemoteFile(uint8_t *out, unsigned bytes) {
    UINT read = 0;
    if (readingRemote_ != RemoteRead::File || f_read(&file_, out, bytes, &read) != FR_OK) return 0;
    return read;
}

bool AwgStorage::seekRemoteFile(uint32_t offset) {
    return readingRemote_ == RemoteRead::File && offset <= f_size(&file_) && f_lseek(&file_, offset) == FR_OK;
}

bool AwgStorage::beginSavedLogs() {
    if (!beginList("/openosc/LOGS")) return false;
    readingLogs_ = true;
    return true;
}

bool AwgStorage::beginCaptureList() {
    if (!beginList(CaptureFolder)) return false;
    readingCaptures_ = true;
    return true;
}

AwgStorage::SavedRead AwgStorage::nextCapture(char (&name)[CaptureNameBytes], uint32_t &size) {
    if (!readingCaptures_) return SavedRead::Error;
    if (!directoryOpen_) return SavedRead::End;
    if (f_readdir(&directory_, &entry_) != FR_OK) return SavedRead::Error;
    if (!entry_.fname[0]) return SavedRead::End;
    name[0] = 0;
    if (!(entry_.fattrib & (AM_DIR | AM_HID | AM_SYS)) && captureName(entry_.fname)) {
        std::strcpy(name, entry_.fname);
        size = entry_.fsize;
    }
    return SavedRead::Item;
}

AwgStorage::SavedRead AwgStorage::nextSavedLog(char (&name)[13]) {
    if (!readingLogs_) return SavedRead::Error;
    if (!directoryOpen_) return SavedRead::End;
    if (f_readdir(&directory_, &entry_) != FR_OK) return SavedRead::Error;
    if (!entry_.fname[0]) return SavedRead::End;
    const auto length = std::strlen(entry_.fname);
    name[0] = 0;
    if (!(entry_.fattrib & (AM_DIR | AM_HID | AM_SYS)) && length < sizeof name)
        std::memcpy(name, entry_.fname, length + 1);
    return SavedRead::Item;
}

bool AwgStorage::openSavedLog(const char *name, uint32_t &bytes) {
    unsigned order;
    bool temporary;
    if (!readingLogs_ || !savedLogName(name, order, temporary)) return false;
    closeFile();
    if (directoryOpen_) { f_closedir(&directory_); directoryOpen_ = false; }
    char path[LogPathBytes];
    logPath(path, name);
    open_ = f_open(&file_, path, FA_READ) == FR_OK;
    if (open_) bytes = f_size(&file_);
    return open_;
}

bool AwgStorage::seekSavedLog(uint32_t offset) {
    return readingLogs_ && open_ && offset <= f_size(&file_) && f_lseek(&file_, offset) == FR_OK;
}

bool AwgStorage::readSavedLog(uint8_t *data, unsigned limit, unsigned &used, bool &end) {
    UINT count = 0;
    if (!readingLogs_ || !open_ || f_read(&file_, data, limit, &count) != FR_OK) return false;
    used = count;
    end = f_eof(&file_);
    return true;
}

void AwgStorage::closeSavedLogs() { if (readingLogs_) close(); }

bool AwgStorage::savedLogName(const char *name, unsigned &order, bool &temporary) {
    if (!name || std::strlen(name) != 12 || name[8] != '.') return false;
    const bool carl = logPrefix(name, "CARL");
    if (!carl && !logPrefix(name, "SES")) return false;
    temporary = logPrefix(name + 9, "TMP");
    if (!temporary && !logPrefix(name + 9, "CSV")) return false;
    unsigned number = 0;
    for (unsigned i = carl ? 4 : 3; i < 8; ++i) {
        if (name[i] < '0' || name[i] > '9') return false;
        number = number * 10 + unsigned(name[i] - '0');
    }
    order = number * 4 + unsigned(carl) * 2 + unsigned(!temporary);
    return true;
}

bool AwgStorage::beginDelete(NorWriteBatch &writer, const char *name) {
    unsigned order;
    bool temporary;
    if (diskInUse() || directoryOpen_ || open_ || !savedLogName(name, order, temporary)) return false;
    logPath(completedLog_, name);
    return beginDeletePath(writer);
}

bool AwgStorage::beginCaptureDelete(NorWriteBatch &writer, const char *name) {
    if (diskInUse() || directoryOpen_ || open_ || !captureName(name)) return false;
    std::memcpy(completedLog_, CaptureFolder, sizeof CaptureFolder - 1);
    completedLog_[sizeof CaptureFolder - 1] = '/';
    std::strcpy(completedLog_ + sizeof CaptureFolder, name);
    return beginDeletePath(writer);
}

bool AwgStorage::beginCaptureExportCleanup(NorWriteBatch &writer) {
    constexpr char Prefix[] = "/openosc/CAPTURES/CARL";
    if (diskInUse() || directoryOpen_ || open_ ||
        std::strncmp(temporaryLog_, Prefix, sizeof Prefix - 1) != 0) return false;
    std::strcpy(completedLog_, temporaryLog_);
    return beginDeletePath(writer);
}

bool AwgStorage::screenshotName(const char *name) {
    if (!name) return false;
    const auto size = std::strlen(name);
    if (size <= 4 || size >= RemoteArgumentBytes) return false;
    const auto *extension = name + size - 4;
    return logPrefix(extension, ".PNG") || logPrefix(extension, ".BMP");
}

bool AwgStorage::beginScreenshotDelete(NorWriteBatch &writer, const char *name) {
    if (!screenshotName(name) || locateRemoteFile(DataFolder::Screenshots, name, &writer)) return false;
    startDelete(false);
    return true;
}

bool AwgStorage::beginDeletePath(NorWriteBatch &writer) {
    if (!mount(&writer)) { failDelete(); return false; }
    if (f_stat(completedLog_, &entry_) != FR_OK || (entry_.fattrib & (AM_DIR | AM_RDO | AM_HID | AM_SYS))) {
        failDelete();
        return false;
    }
    startDelete(false);
    return true;
}

int16_t AwgStorage::beginRemoteDelete(NorWriteBatch &writer, DataFolder folder, const char *name) {
    if (const auto error = locateRemoteFile(folder, name, &writer)) return error;
    startDelete(true);
    return 0;
}

void AwgStorage::startDelete(bool remote) {
    truncateClusters_ = 0;
    deleteStaging_ = true;
    deleteLast_ = deleteRetried_ = deleteRetryPending_ = false;
    deleteState_ = DeleteState::Busy;
    deletingRemote_ = remote;
    if (remote) remoteDeleteState_ = DeleteState::Busy;
}

void AwgStorage::failDelete() {
    if (!diskWriter || diskWriter->state() != NorWriteBatch::State::Failed) {
        if (diskWriter) diskWriter->discard();
        // The incomplete staged operation must never be synced by f_close.
        open_ = false;
        close();
    }
    deleteState_ = DeleteState::Failed;
    if (deletingRemote_) remoteDeleteState_ = DeleteState::Failed;
    deletingRemote_ = false;
}

bool AwgStorage::restartDeleteStage() {
    open_ = false;
    f_mount(nullptr, "", 0);
    diskWriter->discard();
    return diskWriter->begin(diskBytes) && f_mount(&volume_, "", 1) == FR_OK;
}

bool AwgStorage::stageDelete() {
    if (f_stat(completedLog_, &entry_) != FR_OK) return false;
    const unsigned clusterBytes = unsigned(volume_.csize) * sectorBytes;
    deleteLast_ = !truncateClusters_ || !entry_.fsize;
    FRESULT result;
    if (deleteLast_) result = f_unlink(completedLog_);
    else {
        result = f_open(&file_, completedLog_, FA_WRITE);
        if (result == FR_OK) {
            open_ = true;
            const auto clusters = (f_size(&file_) - 1) / clusterBytes + 1;
            const auto target = clusters > truncateClusters_ ? (clusters - truncateClusters_) * clusterBytes : 0;
            result = f_lseek(&file_, target);
            if (result == FR_OK) result = f_truncate(&file_);
            if (result == FR_OK) { result = f_close(&file_); open_ = false; }
        }
    }
    if (result == FR_OK && diskWriter->seal()) {
        deleteStaging_ = false;
        deleteRetried_ = deleteRetryPending_ = false;
        return true;
    }
    // A fragmented chain can span more FAT erase blocks than fit in the batch.
    // Discard the untouched trial and free a smaller suffix in the next slice.
    if (!diskWriter->stagingFull() || truncateClusters_ == 1 || !entry_.fsize) return false;
    truncateClusters_ = truncateClusters_ ? truncateClusters_ / 2 : 1 + (16384 - 1) / clusterBytes;
    return restartDeleteStage();
}

void AwgStorage::serviceDelete(uint32_t now) {
    using Media = NorWriteBatch::State;
    if (deleteState_ != DeleteState::Busy) return;
    if (deleteStaging_) { if (!stageDelete()) failDelete(); return; }
    diskWriter->service(now);
    if (diskWriter->state() == Media::Failed) {
        if (!deleteRetryPending_) { deleteRetryAt_ = now; deleteRetryPending_ = true; }
        if (!deleteRetried_ && diskWriter->retry()) deleteRetried_ = true;
        else if (deleteRetried_ || now - deleteRetryAt_ >= 3000) failDelete();
        return;
    }
    if (diskWriter->state() != Media::Complete) return;
    diskWriter->discard();
    if (deleteLast_) {
        close();
        deleteState_ = DeleteState::Complete;
        if (deletingRemote_) remoteDeleteState_ = DeleteState::Complete;
        deletingRemote_ = false;
    } else if (diskWriter->begin(diskBytes)) deleteStaging_ = true;
    else failDelete();
}

namespace {
constexpr char AwgDirectory[] = "/openosc/AWG";

bool isCsv(const FILINFO &entry) {
    if (entry.fattrib & (AM_DIR | AM_HID | AM_SYS)) return false;
    const auto length = std::strlen(entry.fname);
    if (length <= 4 || std::strpbrk(entry.fname, "/\\:")) return false;
    const auto *ext = entry.fname + length - 4;
    return ext[0] == '.' && (ext[1] == 'C' || ext[1] == 'c') &&
           (ext[2] == 'S' || ext[2] == 's') && (ext[3] == 'V' || ext[3] == 'v');
}
}

void AwgStorage::closeFile() {
    if (open_) f_close(&file_);
    open_ = false;
}

void AwgStorage::close() {
    closeFile();
    if (directoryOpen_) f_closedir(&directory_);
    directoryOpen_ = pendingEntry_ = false;
    f_mount(nullptr, "", 0);
    diskRead = nullptr;
    diskWriter = nullptr;
    if (startup_ == Startup::Mounted) startup_ = Startup::Pending;
    readingLogs_ = readingCaptures_ = false;
    readingRemote_ = RemoteRead::None;
}

void AwgStorage::list(Generator &generator) {
    const unsigned first = generator.awgPage() * Generator::AwgPageSize;
    // Keep the directory cursor and one lookahead entry for the next page.
    for (unsigned step = 0; step < 8; ++step) {
        if (!pendingEntry_) {
            if (f_readdir(&directory_, &entry_) != FR_OK) {
                close();
                generator.showAwgPage(0, false);
                generator.setAwgStatus(Generator::AwgFile::ReadError);
                return;
            }
            if (!entry_.fname[0]) {
                generator.showAwgPage(pageEntries_, false);
                return;
            }
            if (!isCsv(entry_)) continue;
        }
        if (pageEntries_ == Generator::AwgPageSize) {
            pendingEntry_ = true;
            generator.showAwgPage(pageEntries_, true);
            return;
        }
        pendingEntry_ = false;
        if (nextEntry_++ < first) continue;
        std::strcpy(filenames_[pageEntries_], entry_.fname);
        generator.setAwgLabel(pageEntries_++, entry_.fname);
    }
}

Generator::AwgCsvError AwgStorage::endLine() {
    using Error = Generator::AwgCsvError;
    unsigned first = 0, last = lineLength_;
    lineLength_ = 0;
    while (first < last && (line_[first] == ' ' || line_[first] == '\t')) ++first;
    while (first < last && (line_[last - 1] == ' ' || line_[last - 1] == '\t')) --last;
    if (first == last || line_[first] == '#') return Error::None;
    const char c = line_[first];
    if (!count_ && !header_ && ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z'))) {
        header_ = true;
        return Error::None;
    }
    if (last - first > 5) return Error::Syntax;
    unsigned code = 0;
    for (unsigned i = first; i < last; ++i) {
        if (line_[i] < '0' || line_[i] > '9') return Error::Syntax;
        code = code * 10 + unsigned(line_[i] - '0');
    }
    if (code > 4095) return Error::Range;
    if (count_ == Generator::MaxPoints) return Error::TooMany;
    codes_[count_++] = uint16_t(code);
    return Error::None;
}

Generator::AwgCsvError AwgStorage::consume(const uint8_t *data, unsigned size) {
    using Error = Generator::AwgCsvError;
    constexpr uint8_t Bom[] = {0xef, 0xbb, 0xbf};
    for (unsigned i = 0; i < size; ++i) {
        const unsigned at = bytes_++;
        if (bytes_ > MaximumBytes) return Error::FileSize;
        const auto c = data[i];
        if (at < sizeof Bom && c == Bom[at] && (!at || bom_)) { bom_ = true; continue; }
        if ((at < sizeof Bom && bom_) || (carriage_ && c != '\n')) return Error::NotText;
        carriage_ = c == '\r';
        if (carriage_) continue;
        if (c == '\n') {
            const auto error = endLine();
            if (error != Error::None) return error;
            ++lineNumber_;
            continue;
        }
        if ((c < 0x20 && c != '\t') || c >= 0x7f) return Error::NotText;
        if (lineLength_ == sizeof line_) return Error::LineLength;
        line_[lineLength_++] = char(c);
    }
    return Error::None;
}

void AwgStorage::serviceAwgDirectory(Generator &generator, uint32_t now) {
    using Media = NorWriteBatch::State;
    using State = Generator::AwgFile;
    if (!creatingAwgDirectory_) return;
    diskWriter->service(now);
    const auto state = diskWriter->state();
    if (state == Media::Failed) {
        if (!directoryRetryPending_) {
            directoryRetryAt_ = now;
            directoryRetryPending_ = true;
        }
        if (!directoryRetried_) {
            if (diskWriter->retry()) { directoryRetried_ = true; return; }
            if (now - directoryRetryAt_ < 3000) return;
        }
    } else if (state != Media::Complete) return;
    diskWriter->discard();
    close();
    creatingAwgDirectory_ = false;
    if (generator.awgBrowser() && (generator.awgFile() == State::CreatingFolder || generator.awgFile() == State::Requested))
        generator.setAwgStatus(state == Media::Complete ? State::Empty : State::FolderError);
}

void AwgStorage::service(Generator &generator, NorWriteBatch *directoryWriter) {
    using State = Generator::AwgFile;
    using Error = Generator::AwgCsvError;
    if (diskInUse() || readingLogs_ || readingCaptures_) return;
    if (!generator.awgBrowser()) {
        if (directoryOpen_ || open_) close();
        return;
    }
    switch (generator.awgFile()) {
    case State::Requested: {
        close();
        if (!mount()) {
            close();
            generator.setAwgStatus(State::NoStorage);
            return;
        }
        const auto result = f_opendir(&directory_, AwgDirectory);
        if (result != FR_OK) {
            close();
            if (result != FR_NO_PATH || !directoryWriter) {
                generator.setAwgStatus(result == FR_NO_PATH ? State::Empty : State::ReadError);
                return;
            }
            if (directoryWriter->state() == NorWriteBatch::State::Idle) {
                if (mount(directoryWriter) && makeDataDirectory(AwgDirectory) == FR_OK && directoryWriter->seal()) {
                    creatingAwgDirectory_ = true;
                    directoryRetried_ = directoryRetryPending_ = false;
                    generator.setAwgStatus(State::CreatingFolder);
                    return;
                }
                directoryWriter->discard();
                close();
            }
            generator.setAwgStatus(State::FolderError);
            return;
        }
        directoryOpen_ = true;
        nextEntry_ = pageEntries_ = 0;
        generator.setAwgStatus(State::Listing);
        return;
    }
    case State::PageRequested: {
        const unsigned first = generator.awgPage() * Generator::AwgPageSize;
        if (first < nextEntry_) {
            if (f_rewinddir(&directory_) != FR_OK) {
                close();
                generator.showAwgPage(0, false);
                generator.setAwgStatus(State::ReadError);
                return;
            }
            nextEntry_ = 0;
            pendingEntry_ = false;
        }
        pageEntries_ = 0;
        generator.setAwgStatus(State::Listing);
        return;
    }
    case State::Listing:
        list(generator);
        return;
    case State::OpenRequested: {
        char path[sizeof AwgDirectory + FF_LFN_BUF + 1];
        std::memcpy(path, AwgDirectory, sizeof AwgDirectory - 1);
        path[sizeof AwgDirectory - 1] = '/';
        std::strcpy(path + sizeof AwgDirectory, filenames_[generator.awgSelection()]);
        if (f_open(&file_, path, FA_READ) != FR_OK) {
            generator.setAwgStatus(State::ReadError);
            return;
        }
        open_ = true;
        if (f_size(&file_) > MaximumBytes) {
            closeFile();
            generator.setAwgStatus(State::Invalid, Error::FileSize);
            return;
        }
        count_ = lineLength_ = bytes_ = 0;
        lineNumber_ = 1;
        header_ = bom_ = carriage_ = false;
        generator.setAwgStatus(State::Reading);
        return;
    }
    case State::Reading:
        break;
    default:
        return;
    }

    const auto fail = [&](State reason) {
        closeFile();
        generator.setAwgStatus(reason);
    };
    uint8_t chunk[256];
    UINT read = 0;
    if (f_read(&file_, chunk, sizeof chunk, &read) != FR_OK) return fail(State::ReadError);
    const auto invalid = [&](Error error, unsigned line) {
        closeFile();
        generator.setAwgStatus(State::Invalid, error, line);
    };
    const auto error = consume(chunk, read);
    if (error != Error::None) return invalid(error, error == Error::FileSize ? 0u : lineNumber_);
    if (!f_eof(&file_)) {
        if (!read) fail(State::ReadError);
        return;
    }
    if (carriage_ || (bom_ && bytes_ < 3)) return invalid(Error::NotText, lineNumber_);
    const auto last = endLine();
    if (last != Error::None) return invalid(last, lineNumber_);
    if (count_ < 2) return invalid(Error::TooFew, 0);
    close();
    generator.loadAwgFile(codes_, count_);
}
}
