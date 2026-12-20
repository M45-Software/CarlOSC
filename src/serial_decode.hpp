// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "adc_record.hpp"
#include "scope_trigger.hpp"

namespace carl {
enum class SerialProtocol : uint8_t { Uart, I2c, Spi, Rs232, Rs485, Dmx, Lin, Can, Count };
constexpr bool uartFraming(SerialProtocol protocol) {
    return protocol == SerialProtocol::Uart || protocol == SerialProtocol::Rs232 || protocol == SerialProtocol::Rs485;
}
constexpr bool rs485Line(SerialProtocol protocol) {
    return protocol == SerialProtocol::Rs485 || protocol == SerialProtocol::Dmx;
}
enum class SerialParity : uint8_t { None, Even, Odd, Mark, Space, Count };
enum class SerialEvent : uint8_t {
    Uart, Start, Restart, Stop, Address, AddressPrefix, Data, Cut, SpiWord, SpiCut,
    DmxFragment, DmxBreak, DmxStartCode, DmxSlot, DmxCut,
    LinFragment, LinBreak, LinSync, LinPid, LinData, LinChecksum, LinCut,
    CanFrame, CanExtended, CanRemote, CanRemoteExtended, CanControl, CanData, CanCut, CanStuff,
    CanFd, CanFdBrs, CanFdControl, CanError, CanOverload, Count
};
enum SerialFlag : uint8_t {
    ParityError = 1, FrameError = 2, Nack = 4, Read = 8, TimingUncertain = 16, Partial = 32, ChecksumError = 64, NotChecked = 128
};
// CAN FD ID rows store ESI above the 13 high bits of the identifier.
inline constexpr uint16_t CanFdEsi = 0x8000;

struct SerialSettings {
    static constexpr unsigned BaudCount = 13, ThresholdCount = 8;
    static constexpr unsigned SpiGapCount = 20;
    static constexpr uint32_t LinRates[] = {2400, 4800, 9600, 10417, 19200, 20000};
    static constexpr uint32_t CanRates[] = {10000, 20000, 50000, 83333, 100000, 125000, 250000, 500000, 1000000};
    static constexpr uint32_t CanDataRates[] = {125000, 250000, 500000, 1000000, 2000000, 4000000, 5000000, 8000000};
    SerialProtocol protocol = SerialProtocol::Uart;
    SerialParity parity = SerialParity::None;
    uint8_t channel = 0, baudIndex = 6, bits = 8, stopHalves = 2, threshold[2]{};
    uint32_t customBaud = 0;
    int32_t hysteresisMv = -1; // Total width at the probe tip, or -1 for Auto.
    uint32_t minPulseNs = 0;
    bool inverted = false, msb = false, swap = false;
    uint32_t spiStart = 0;
    uint8_t spiMode = 0, spiBits = 8, spiGapIndex = 4;
    bool spiMsb = true, spiSwap = false, spiManual = false;
    int16_t rs232ThresholdMv = 0, rs485ThresholdMv = 0;
    enum class Rs485Input : uint8_t { Pair, Receiver1, Receiver2, Count };
    Rs485Input rs485Input = Rs485Input::Pair;
    bool rs485Inverted = false;
    uint8_t linBaudIndex = 4, linId = 0, linLengths[64]{};
    bool linEnhanced = true;
    uint8_t canBaudIndex = 5, canDataBaudIndex = 2;
    uint16_t canSamplePermille = 750, canDataSamplePermille = 750;
    int16_t canThresholdMv = 700;
    bool canInverted = false, canDifferential = false;

    SerialSettings() { linLengths[0x3c] = linLengths[0x3d] = 8; }
    bool differentialInput() const {
        return protocol == SerialProtocol::Can ? canDifferential : rs485Line(protocol) && rs485Input == Rs485Input::Pair;
    }
};

struct SerialInput {
    static constexpr unsigned MaximumSamples = 131072;
    const int32_t *samples[2]{};
    unsigned count = 0;
    SamplePeriod period;
    bool volts[2]{};
    bool ac[2]{};
    int probe[2]{1, 1};
    PackedAdcRecord packed{};
    unsigned packedChannels = 0;
    bool hasChannel(unsigned channel) const {
        return packed ? (packedChannels & (1u << channel)) != 0 : samples[channel] != nullptr;
    }
};

struct SerialLevels {
    struct Line {
        int64_t threshold = 0;
        uint64_t hysteresis = 0; // Total width in mV at the probe tip, or in ADC counts.
        enum class Unit : uint8_t { Unknown, Millivolts, Counts } unit = Unit::Unknown;
    };
    Line line[2]{}; // Physical channel order. Differential levels are stored in line[0].
    unsigned glitches = 0;
};

struct SerialEvents {
    enum class Limit : uint8_t { Page, CountOnly };
    static constexpr unsigned Capacity = 96;
    struct Event {
        uint32_t sample : 17;
        SerialEvent kind : 7;
        uint8_t flags;
        uint16_t value, detail;
    };
    static_assert(SerialInput::MaximumSamples <= (1u << 17) && unsigned(SerialEvent::Count) <= (1u << 7));
    static_assert(sizeof(Event) == 8);
    Event events[Capacity]{};
    unsigned count = 0;
    bool slow = false, truncated = false, missingInput = false, needsCalibration = false, needsDc = false;
    SerialLevels levels;
    void add(unsigned sample, SerialEvent kind, unsigned value = 0, unsigned flags = 0, unsigned detail = 0);
    unsigned firstSample = 0, endSample = UINT32_MAX, eventsToSkip = 0;
    unsigned uartResumeSample = 0;
    Limit limit = Limit::Page;
    unsigned counted = 0;
    unsigned totalCount() const { return count + counted; }
};

class SerialUartPages {
public:
    static constexpr unsigned MaximumSamples = 73728;
    bool begin(const SerialInput &input, const SerialSettings &settings);
    void rewind() { next_ = 1; }
    void read(SerialEvents &out, const SerialSettings &settings, SerialEvents::Limit limit = SerialEvents::Limit::Page);

private:
    // Only USB export holds classified pages across service calls.
    uint32_t words_[MaximumSamples / 32]{};
    uint64_t bitTime_ = 0;
    unsigned count_ = 0, next_ = 0;
    SerialLevels levels_;
};

const char *serialProtocolName(SerialProtocol protocol);
unsigned serialBaud(const SerialSettings &settings);
void stepSerialBaud(SerialSettings &settings, int direction);
enum class BaudIssue : uint8_t { None, ShortCapture, Ambiguous };
uint32_t detectUartBaud(const SerialInput &input, const SerialSettings &settings, BaudIssue *issue = nullptr);
uint32_t spiGapNs(const SerialSettings &settings);
int serialThreshold(unsigned index, bool volts);
// uartStart is either 1 or a uartResumeSample from this input and these settings.
void decodeSerial(SerialEvents &out, const SerialInput &input, const SerialSettings &settings,
                  unsigned firstSample = 0, unsigned endSample = UINT32_MAX, unsigned firstEvent = 0,
                  SerialEvents::Limit limit = SerialEvents::Limit::Page, unsigned uartStart = 1);
}
