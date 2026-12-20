// SPDX-License-Identifier: MPL-2.0
#include "fixtures.hpp"
#include "instrument_navigation.hpp"
#include "screen.hpp"
#include "meter_log_view.hpp"
#include "meter_session.hpp"
#include "screenshot_viewer.hpp"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <string>

using namespace carl;
uint16_t pixels[Width * Height];
constexpr BatteryState PreviewBattery{3920, 65, true};

void previewScope(uint16_t *frame, const Scope &scope, TraceAverage *average = nullptr, UiColors colors = {}) {
    drawScope(frame, scope, average, colors, PreviewBattery);
}

void previewGenerator(uint16_t *frame, const Generator &generator) {
    drawGenerator(frame, generator, PreviewBattery);
}

bool writeShot(const std::string &path) {
    auto *file = std::fopen(path.c_str(), "wb");
    if (!file) return false;
    std::fprintf(file, "P6\n%d %d\n255\n", Width, Height);
    for (uint16_t p : pixels) {
        std::fputc((p >> 11) * 255 / 31, file);
        std::fputc(((p >> 5) & 63) * 255 / 63, file);
        std::fputc((p & 31) * 255 / 31, file);
    }
    return !std::fclose(file);
}

bool shot(const std::string &path, const Meter &meter, uint32_t now) {
    draw(pixels, meter, now, PreviewBattery);
    return writeShot(path);
}

bool meterFunctionPreviews(const std::string &dir) {
    struct Example {
        const char *name;
        Function function;
        Unit unit;
        int32_t counts;
        uint8_t decimals;
        bool ac = false;
    };
    // The existing README hero preview covers DC volts.
    constexpr Example Examples[]{
        {"ac-v", Function::Ac, Unit::Volt, 12010, 2, true},
        {"dc-mv", Function::MillivoltsDc, Unit::Millivolt, 12845, 3},
        {"ac-mv", Function::MillivoltsAc, Unit::Millivolt, 6428, 3, true},
        {"ohms", Function::Resistance, Unit::Kiloohm, 10009, 3},
        {"ohms-markings", Function::Resistance, Unit::Ohm, 820, 2},
        {"continuity", Function::Continuity, Unit::Ohm, 38, 2},
        {"diode", Function::Diode, Unit::Volt, 642, 3},
        {"dc-a", Function::CurrentDc, Unit::Amp, 3250, 3},
        {"ac-a", Function::CurrentAc, Unit::Amp, 8460, 4, true},
        {"dc-ma", Function::MilliampsDc, Unit::Milliamp, 18425, 3},
        {"ac-ma", Function::MilliampsAc, Unit::Milliamp, 6012, 3, true},
        {"farad", Function::Capacitance, Unit::Microfarad, 5227, 2},
        {"type-k", Function::Temperature, Unit::Millivolt, 3096, 3},
    };
    // The separate DC volts preview replaces the additional resistance example in the count.
    static_assert(std::size(Examples) == unsigned(Function::Other));
    for (const auto &example : Examples) {
        Meter meter;
        meter.restoreSelection({example.function}, 0);
        const auto source = example.function == Function::Temperature ? Function::MillivoltsDc : example.function;
        Reading reading{source, example.unit, ReadingState::Number, example.counts, {}, example.decimals};
        reading.autoRange = meterRangeCount(source) != 0;
        if (example.ac) reading.frequency = {600, 1, false};
        meter.receive(reading, 250);
        meter.receive(reading, 625);
        meter.receive(reading, 1000);
        const auto displayed = meter.display(1000);
        if (displayed.function != example.function || displayed.state != ReadingState::Number ||
            !shot(dir + "readme-meter-" + example.name + ".ppm", meter, 1000)) return false;
    }
    Meter meter;
    meter.openInstrumentTool(InstrumentScreen::ComponentCodes);
    if (meter.setupPage() != Meter::SetupPage::ComponentCodes) return false;
    meter.key(Key::Down, 1000);
    for (unsigned i = 0; i < 3; ++i) meter.key(Key::Right, 1000);
    return shot(dir + "readme-meter-component-codes.ppm", meter, 1000);
}

bool readmePreviews(const std::string &dir) {
    constexpr uint32_t Now = 1000;
    Meter meter;
    meter.setPowerSaverAvailable(true);
    Scope scope;
    Generator generator(200000000);
    Display display;
    const auto save = [&](const char *screen) {
        display.invalidate();
        return display.update(pixels, 0, meter, scope, Now, &generator, nullptr, PowerWarning::None, PreviewBattery) &&
               writeShot(dir + "readme-" + screen + ".ppm");
    };
    const auto openMeterItem = [&](Meter::SetupItem item) {
        meter.showReading();
        fixture::openMeterSetup(meter, Now);
        fixture::openMeterSetupItem(meter, item, Now);
    };
    const auto instrumentKey = [&](Key key, bool held = false) {
        return instrumentPanelKey(key, held, meter, scope, generator, Now);
    };

    Reading voltage{Function::Dc, Unit::Volt, ReadingState::Number, 9184, {}, 3};
    voltage.autoRange = true;
    meter.receive(voltage, Now - 750);
    meter.receive(voltage, Now - 375);
    meter.receive(voltage, Now);
    if (!save("meter")) return false;

    fixture::openMeterSetup(meter, Now);
    if (!save("setup")) return false;
    fixture::openMeterSetupItem(meter, Meter::SetupItem::Controls, Now);
    meter.key(Key::Down, Now); // Large Readout.
    if (!save("meter-setup")) return false;
    openMeterItem(Meter::SetupItem::Power);
    fixture::openPowerGroup(meter, Meter::PowerGroup::DisplayIdle, Now);
    if (!save("display")) return false;
    openMeterItem(Meter::SetupItem::Power);
    fixture::openPowerGroup(meter, Meter::PowerGroup::Battery, Now);
    if (!save("battery")) return false;
    openMeterItem(Meter::SetupItem::Colors);
    meter.key(Key::Down, Now);
    if (!save("theme")) return false;
    openMeterItem(Meter::SetupItem::Help);
    if (!save("help")) return false;
    openMeterItem(Meter::SetupItem::FormatStorage);
    if (!meter.storageFormatOpen() || !save("format-storage")) return false;

    meter.showReading();
    if (!selectInstrument(InstrumentScreen::Scope, scope, generator)) return false;
    constexpr uint32_t SampleNs = 13021;
    constexpr double CycleNs = 1000000.0, TwoPi = 6.283185307179586;
    uint32_t samples[Scope::Capacity];
    for (unsigned i = 0; i < std::size(samples); ++i) {
        const double phase = i * SampleNs * TwoPi / CycleNs;
        const auto sine = uint8_t(int(std::lround(56 * std::sin(phase))));
        const auto square = uint8_t(std::cos(phase) > 0 ? 32 : -32);
        samples[i] = uint32_t(sine) | (uint32_t(square) << 8);
    }
    scope.setAdcGains(120, 132);
    scope.captureAdc(samples, SampleNs);
    if (!save("scope")) return false;
    if (!instrumentKey(Key::F4) || scope.panelPage() != Scope::PanelPage::Analyze || !save("scope-analyze")) return false;
    if (!instrumentKey(Key::F4) || !instrumentKey(Key::F4, true) ||
        scope.panelPage() != Scope::PanelPage::Setup || !save("scope-setup")) return false;
    if (!instrumentKey(Key::F4)) return false;

    if (!selectInstrument(InstrumentScreen::Generator, scope, generator) ||
        !generator.configureOutput(true) || !save("generator")) return false;
    if (!instrumentKey(Key::F1, true) || !generator.wavePicker()) return false;
    generator.key(Key::Down);
    generator.key(Key::Down);
    if (!save("generator-waveforms")) return false;
    generator.key(Key::F4);
    if (!instrumentKey(Key::F3, true) || !generator.levelsMenu() || !save("generator-levels")) return false;
    generator.key(Key::F4);
    return instrumentKey(Key::Menu) && instrumentKey(Key::Menu) && generator.setupMenu() && save("generator-tools");
}

bool voltageToolPreviews(const std::string &dir) {
    constexpr uint32_t Now = 1000;
    Meter battery;
    battery.openInstrumentTool(InstrumentScreen::BatteryEstimate);
    battery.receive({Function::Dc, Unit::Volt, ReadingState::Number, 1300, {}, 3}, Now);
    if (!shot(dir + "readme-meter-battery-estimate.ppm", battery, Now)) return false;
    Meter reference;
    reference.openInstrumentTool(InstrumentScreen::VoltageReference);
    reference.key(Key::Right, Now);
    reference.key(Key::Menu, Now);
    reference.receive({Function::Ac, Unit::Volt, ReadingState::Number, 11760, {600, 1, false}, 2}, Now);
    return shot(dir + "readme-meter-voltage-reference.ppm", reference, Now);
}

bool impedancePreviews(const std::string &dir) {
    using Field = Scope::ImpedanceSetting;
    using State = Scope::SweepState;
    Scope scope;
    Generator generator(200000000);
    scope.setSweepLimit(generator.sweepMaximumMilliHz());
    scope.setAdcGains(120, 120);
    if (!scope.openImpedanceMode(false)) return false;
    const auto save = [&](const char *name) {
        previewScope(pixels, scope);
        return writeShot(dir + "readme-impedance-" + name + ".ppm");
    };
    const auto select = [&](Field field) {
        while (scope.impedanceSetting() != field) {
            const auto previous = scope.impedanceSetting();
            scope.key(previous < field ? Key::Down : Key::Up);
            if (scope.impedanceSetting() == previous) return false;
        }
        return true;
    };
    if (!select(Field::Wiring)) return false;
    scope.key(Key::Menu);
    if (!scope.impedanceWiring() || !save("wiring")) return false;
    scope.key(Key::F4);
    if (!select(Field::Advanced)) return false;
    scope.key(Key::Menu);
    scope.key(Key::Right); // PWM excitation.
    if (!scope.impedanceAdvanced() || !scope.impedancePwm() || !save("advanced")) return false;
    scope.key(Key::F4);
    if (!select(Field::Frequency)) return false;
    for (unsigned i = 0; i < 3; ++i) scope.key(Key::Right); // 10 kHz through 100 kHz.

    uint32_t now = 0;
    uint32_t adc[Scope::Capacity];
    const auto sweep = [&] {
        const bool calibrating = scope.impedanceCalibrating();
        scope.key(Key::Menu);
        for (unsigned pass = 0; pass < 400 && scope.sweepRunning(); ++pass) {
            scope.serviceSweep(generator, now += 100);
            if (scope.sweepState() != State::Capturing) continue;
            const auto plan = generator.plan();
            const auto frequency = plan.actualMilliHz;
            if (!frequency) return false;
            const double baseHz = frequency / 1000.0;
            const auto periodNs = uint32_t(std::lround(1e9 / (96 * baseHz)));
            constexpr double TwoPi = 6.283185307179586;
            std::complex<double> response[8];
            const unsigned bins = plan.pwm() ? std::size(response) : 1;
            const std::complex<double> probeMismatch{.99, .015};
            const double reference = scope.impedanceReferenceMilliohms() / 1000.0;
            for (unsigned bin = 0; bin < bins; ++bin) {
                const double hz = baseHz * (2 * bin + 1);
                const double inductance = .090 / (1 + hz / 600000);
                const std::complex<double> coil{900 + .003 * hz, TwoPi * hz * inductance};
                response[bin] = (calibrating ? std::complex<double>{1, 0} : coil / (reference + coil)) * probeMismatch;
            }
            const double input = 80000.0 / ScopeVoltageRanges[scope.acquisitionRange(0)];
            const double part = 80000.0 / ScopeVoltageRanges[scope.acquisitionRange(1)];
            const auto code = [](double sample) { return uint8_t(std::clamp(std::lround(sample), -128l, 127l)); };
            for (unsigned i = 0; i < Scope::Capacity; ++i) {
                const double phase = i * double(periodNs) * baseHz * TwoPi / 1e9;
                double a = 0, b = 0;
                for (unsigned bin = 0; bin < bins; ++bin) {
                    const double harmonic = 2 * bin + 1;
                    const double sine = std::sin(phase * harmonic), cosine = std::cos(phase * harmonic);
                    const double weight = plan.pwm() ? (8 / TwoPi) / harmonic : 1;
                    a += weight * sine;
                    b += weight * (response[bin].real() * sine + response[bin].imag() * cosine);
                }
                adc[i] = code(input * a) | (uint32_t(code(part * b)) << 8);
            }
            scope.captureAdc(adc, periodNs);
        }
        return scope.sweepState() == State::Done;
    };

    if (!select(Field::Measure) || !sweep() || !scope.impedanceMeasured()) return false;
    if (!select(Field::Advanced)) return false;
    scope.key(Key::Menu);
    if (!select(Field::Calibrate)) return false;
    scope.key(Key::Menu);
    if (!scope.impedanceCalibrating() || !sweep() || !scope.impedanceCalibrationCount(false) ||
        !scope.impedanceCalibrationCount(true) || !save("calibration")) return false;
    scope.key(Key::F4);
    scope.key(Key::F4);
    if (!select(Field::Measure) || !sweep() || scope.impedanceMeasured() < 3) return false;
    while (scope.impedanceResultFrequency() < 50000 && scope.impedanceResultIndex() + 1 < scope.impedanceMeasured())
        scope.key(Key::Right);
    if (!save("sweep")) return false;

    ImpedanceReferenceProfiles profiles;
    profiles.milliohms = {999820, 9937000, 10009200, 0};
    profiles.selected = 2;
    scope.restoreImpedanceReferenceProfiles(profiles);
    if (!select(Field::Reference)) return false;
    scope.key(Key::Menu);
    return scope.impedanceReferencePicker() && save("references");
}

bool bodePreviews(const std::string &dir) {
    Scope scope;
    Generator generator(64000000);
    scope.key(Key::Mode);
    scope.setAdcGains(120, 120);
    uint32_t raw[Scope::Capacity];
    const auto capture = [&](uint32_t period, uint32_t milliHz) {
        const double ratio = milliHz / 1000000.0;
        const double input = 60000.0 / ScopeVoltageRanges[scope.acquisitionRange(0)];
        const double output = 60000.0 / ScopeVoltageRanges[scope.acquisitionRange(1)] / std::sqrt(1 + ratio * ratio);
        const auto code = [](double sample) { return uint8_t(std::clamp(std::lround(sample), -127l, 127l)); };
        for (unsigned i = 0; i < Scope::Capacity; ++i) {
            const double phase = i * double(period) * milliHz * 6.283185307179586 / 1e12;
            const auto a = code(input * std::cos(phase));
            const auto b = code(output * std::cos(phase - std::atan(ratio)));
            raw[i] = a | (uint32_t(b) << 8);
        }
        scope.captureAdc(raw, period);
    };
    const auto save = [&](const char *name) { previewScope(pixels, scope); return writeShot(dir + name); };
    capture(10000, 1000000);
    scope.key(Key::Hold);
    scope.key(Key::F4);
    for (unsigned i = 0; i < Scope::ViewRow; ++i) scope.key(Key::Down);
    scope.key(Key::Power);
    for (uint32_t now = 0; now < 16; ++now) scope.serviceTransfer();
    if (!scope.transferPanel() || !save("scope-transfer.ppm")) return false;
    scope.key(Key::F2);
    scope.key(Key::F3);
    if (!save("scope-bode-setup.ppm")) return false;
    scope.key(Key::F1);
    uint32_t now = 1;
    scope.serviceSweep(generator, now);
    for (unsigned pass = 0; pass < 512 && scope.sweepRunning(); ++pass) {
        using State = Scope::SweepState;
        if (scope.sweepState() == State::Capturing)
            capture(uint32_t(uint64_t(scope.microsecondsPerDiv()) * 10000 / 384), generator.plan().actualMilliHz);
        now += scope.sweepState() == State::Settling ? 60 : 1;
        scope.serviceSweep(generator, now);
    }
    if (scope.sweepState() != Scope::SweepState::Done || !save("scope-bode-plot.ppm")) return false;
    for (unsigned view = 0; view < 3; ++view) scope.key(Key::Menu);
    if (!save("scope-bode-table.ppm")) return false;
    scope.key(Key::F2);
    return scope.sweepResultsPage() && save("scope-bode-results.ppm");
}

bool filePreviews(const std::string &dir) {
    // A small read-only Recovery FAT12 volume shared by the three file pickers.
    constexpr unsigned Sector = 512;
    static uint8_t disk[128 * Sector];
    const auto put16 = [](uint8_t *p, unsigned n) { p[0] = uint8_t(n); p[1] = uint8_t(n >> 8); };
    const auto entry = [&](uint8_t *row, const char *name, unsigned attr, unsigned cluster, unsigned size) {
        std::memcpy(row, name, 11);
        row[11] = uint8_t(attr);
        put16(row + 26, cluster);
        put16(row + 28, size);
        put16(row + 30, size >> 16);
    };
    disk[0] = 0xeb;
    disk[2] = 0x90;
    put16(disk + 11, Sector);
    disk[13] = disk[16] = 1;
    put16(disk + 14, 1);
    put16(disk + 17, 16);
    put16(disk + 19, sizeof disk / Sector);
    disk[21] = 0xf8;
    put16(disk + 22, 1);
    disk[38] = 0x29;
    std::memcpy(disk + 54, "FAT12   ", 8);
    put16(disk + 510, 0xaa55);
    std::memset(disk + Sector, 0xff, 12);
    disk[Sector] = 0xf8;
    const auto cluster = [&](unsigned n) { return disk + (n + 1) * Sector; };
    entry(disk + 2 * Sector, "OPENOSC    ", 0x10, 2, 0);
    entry(cluster(2), "CAPTURES   ", 0x10, 3, 0);
    entry(cluster(2) + 32, "LOGS       ", 0x10, 4, 0);
    auto *const longName = cluster(2) + 64;
    constexpr char Alias[] = "SCREEN~1   ", Folder[] = "SCREENSHOTS";
    constexpr unsigned Positions[] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};
    longName[0] = 0x41;
    longName[11] = 0x0f;
    for (unsigned i = 0; i < 11; ++i) longName[13] = uint8_t((longName[13] >> 1) + (longName[13] << 7) + Alias[i]);
    for (unsigned i = 0; i < std::size(Positions); ++i)
        put16(longName + Positions[i], i < sizeof Folder ? uint8_t(Folder[i]) : 0xffff);
    entry(longName + 32, Alias, 0x10, 5, 0);
    entry(cluster(3), "CARL0000RAW", 0x20, 0, 32812);
    entry(cluster(3) + 32, "CARL0001CSV", 0x20, 0, 141804);
    entry(cluster(5), "SHOT0000PNG", 0x20, 0, 18688);
    entry(cluster(5) + 32, "SHOT0001BMP", 0x20, 0, ScreenSnapshot::FileBytes);
    const auto log = std::string("# CarlOSC DMM session 1\n# function=DC VOLTAGE,quantity=voltage,unit=V\n") + MeterSessionColumns +
        "\n0,0,2,ok,,8,2,3,2,3,2.5,0\n1,2,4,ok,,8,3.1,4,3.1,4,3.6,0\n"
        "2,4,6,ok,,8,4,5,4,5,4.5,0\n3,6,8,ok,,8,3.5,4,3.5,4,3.7,0\n# end=manual,elapsed_s=8,records=4\n";
    if (log.size() > Sector) return false;
    entry(cluster(4), "CARL0000CSV", 0x20, 6, unsigned(log.size()));
    std::memcpy(cluster(6), log.data(), log.size());
    AwgStorage storage([](uint32_t address, uint8_t *out, unsigned size) {
        if (address > sizeof disk || size > sizeof disk - address) return false;
        std::memcpy(out, disk + address, size);
        return true;
    }, [] { return uint32_t(sizeof disk); });
    Scope scope;
    scope.key(Key::Mode);
    scope.key(Key::F4);
    for (unsigned i = 0; i < Scope::ViewRow; ++i) scope.key(Key::Down);
    scope.key(Key::F2);
    scope.key(Key::F3);
    scope.key(Key::F3);
    for (unsigned i = 0; i < 16; ++i) scope.serviceCaptureBrowser(storage, true, nullptr);
    previewScope(pixels, scope);
    if (scope.captureBrowser().count() != 2 || !writeShot(dir + "scope-saved-waveforms.ppm")) return false;
    scope.key(Key::F4);
    scope.serviceCaptureBrowser(storage, true, nullptr);
    static uint8_t head[ScreenSnapshot::HeadBytes], tail[ScreenSnapshot::PixelBytes - ScreenSnapshot::HeadBytes];
    ScreenSnapshot snapshot(head, tail);
    static ZlibWorkspace workspace;
    ScreenshotViewer shots(snapshot, workspace);
    shots.open();
    for (unsigned i = 0; i < 16; ++i) shots.service(storage, true);
    drawScreenshotViewer(pixels, shots, {}, {}, PreviewBattery);
    if (shots.count() != 2 || !writeShot(dir + "screenshot-browser.ppm")) return false;
    shots.key(Key::F4);
    shots.service(storage, true);
    Meter meter;
    MeterLogView logs;
    meter.attachLogView(logs);
    fixture::openMeterSetup(meter, 0);
    fixture::openMeterSetupItem(meter, Meter::SetupItem::Log, 0);
    meter.key(Key::F2, 0);
    for (unsigned i = 0; i < 16; ++i) logs.service(storage, true);
    if (!logs.count() || !shot(dir + "meter-saved-sessions.ppm", meter, 0)) return false;
    meter.key(Key::F1, 0);
    for (unsigned i = 0; i < 32; ++i) logs.service(storage, true);
    return logs.state() == MeterLogView::State::Plot && shot(dir + "meter-saved-session-plot.ppm", meter, 0);
}

int main(int argc, char **argv) {
    if (argc != 2) return 2;
    const std::string dir = std::string(argv[1]) + '/';
    drawStartupSplash(pixels);
    if (!writeShot(dir + "boot-splash.ppm")) return 2;
    if (!readmePreviews(dir)) { std::fputs("README screenshot preview failed\n", stderr); return 2; }
    if (!meterFunctionPreviews(dir)) { std::fputs("Meter function screenshot preview failed\n", stderr); return 2; }
    if (!voltageToolPreviews(dir)) { std::fputs("Voltage tool screenshot preview failed\n", stderr); return 2; }
    if (!impedancePreviews(dir)) { std::fputs("Impedance screenshot preview failed\n", stderr); return 2; }
    Meter meter;
    PacketStream wire;
    Reading reading;
    Meter thermocouple;
    thermocouple.key(Key::Left, 0);
    if (!fixture::push(wire, fixture::dcMillivolts("03096", 3), reading)) return 2;
    thermocouple.receive(reading, 1);
    if (!shot(dir + "temperature.ppm", thermocouple, 1)) return 2;
    fixture::openMeterSetup(thermocouple, 2);
    fixture::openMeterSetupItem(thermocouple, Meter::SetupItem::Controls, 2);
    if (!shot(dir + "temperature-setup.ppm", thermocouple, 2)) return 2;
    Meter trend;
    if (!fixture::push(wire, fixture::packet(Function::Dc, "05000", 3), reading)) return 2;
    for (unsigned i = 0; i < 80; ++i) {
        reading.counts = 5000 + int(550 * std::sin(i / 6.0) + 100 * std::sin(i / 2.0));
        trend.receive(reading, i * 333);
    }
    trend.key(Key::Down, 27001);
    if (!shot(dir + "meter-trend.ppm", trend, 27001)) return 2;
    trend.key(Key::Down, 27002);
    if (!shot(dir + "meter-dial.ppm", trend, 27002)) return 2;
    trend.key(Key::Down, 27003);
    if (!fixture::push(wire, fixture::packet(Function::Dc, "12345", 4), reading)) return 2;
    trend.receive(reading, 27004);
    trend.receive(reading, 27304);
    if (!shot(dir + "meter-bar.ppm", trend, 27304)) return 2;
    trend.key(Key::Down, 27305);
    fixture::openMeterSetup(trend, 27305);
    if (!trend.largeReadout())
        fixture::editMeterReadout(trend, Meter::ControlField::LargeReadout, 27305);
    else
        fixture::openMeterSetupItem(trend, Meter::SetupItem::Controls, 27305);
    trend.key(Key::F4, 27305);
    trend.key(Key::F4, 27305);
    if (!fixture::push(wire, fixture::packet(Function::Dc, "10240", 3), reading)) return 2;
    trend.receive(reading, 27305);
    trend.receive(reading, 27605);
    {
        Display display;
        Scope idleScope;
        if (!display.update(pixels, 0, trend, idleScope, 27605, nullptr, nullptr, PowerWarning::None,
                            {3920, 65, true}) || !writeShot(dir + "meter-large-readout.ppm")) return 2;
    }
    if (!fixture::push(wire, fixture::packet(Function::Dc, "12345", 3, true), reading)) return 2;
    meter.receive(reading, 50);
    if (!shot(dir + "voltage-estimate-aa.ppm", meter, 50)) return 2;
    meter.receive(reading, 380);
    if (!shot(dir + "voltage-aa.ppm", meter, 380)) return 2;
    {
        Meter relative;
        auto input = reading;
        relative.receive(input, 50);
        relative.receive(input, 380);
        relative.key(Key::Power, 381);
        input.counts += 125;
        relative.receive(input, 710);
        if (!relative.relative() || !shot(dir + "voltage-relative.ppm", relative, 710)) return 2;
    }
    {
        Meter favorite;
        favorite.editFavorite(Key::F3);
        favorite.key(Key::Down, 1);
        if (!shot(dir + "meter-favorite.ppm", favorite, 1)) return 2;
    }
    {
        Meter picker;
        picker.key(Key::Down, 3);
        fixture::openMeterSetup(picker, 4);
        fixture::editMeterReadout(picker, Meter::ControlField::ClearHistory, 4);
        if (!picker.clearHistoryPending() || !shot(dir + "meter-clear-history.ppm", picker, 4)) return 2;
    }
    {
        Meter log;
        Reading live{Function::Dc, Unit::Volt, ReadingState::Number, 12345, {}, 3};
        log.receive(live, 50);
        log.receive(live, 380);
        fixture::openMeterSetup(log, 380);
        fixture::openMeterSetupItem(log, Meter::SetupItem::Log, 380);
        if (!shot(dir + "meter-session-setup.ppm", log, 380)) return 2;
        log.setLogState(MeterLogState::Recording);
        log.key(Key::F4, 380);
        log.key(Key::F4, 380);
        log.key(Key::F4, 380);
        if (log.info() || !shot(dir + "meter-session-recording.ppm", log, 380)) return 2;
    }
    {
        Meter hold;
        hold.receive(reading, 0);
        fixture::openMeterSetup(hold, 1);
        fixture::openMeterSetupItem(hold, Meter::SetupItem::Hold, 1);
        hold.key(Key::Down, 1);
        if (!shot(dir + "meter-hold-setup.ppm", hold, 1)) return 2;
        hold.key(Key::F4, 2);
        hold.key(Key::F4, 2);
        hold.key(Key::Hold, 3);
        hold.receive(reading, 100);
        hold.receive(reading, 600);
        hold.receive(reading, 1100);
        if (!hold.held() || !shot(dir + "meter-auto-hold.ppm", hold, 1100)) return 2;
    }
    meter.key(Key::F2, 400);
    if (!fixture::push(wire, fixture::packet(Function::Resistance, "04712", 3), reading)) return 2;
    meter.receive(reading, 600);
    meter.receive(reading, 930);
    if (!shot(dir + "resistance-aa.ppm", meter, 930)) return 2;
    fixture::openMeterSetup(meter, 950);
    if (!shot(dir + "meter-setup.ppm", meter, 950)) return 2;
    {
        Meter help;
        fixture::openMeterSetup(help, 950);
        fixture::openMeterSetupItem(help, Meter::SetupItem::Help, 950);
        if (!shot(dir + "setup-help.ppm", help, 950)) return 2;
    }
    {
        Meter readout;
        fixture::openMeterSetup(readout, 950);
        fixture::openMeterSetupItem(readout, Meter::SetupItem::Controls, 950);
        while (readout.controlField(readout.controlRow()) != Meter::ControlField::Precision) readout.key(Key::Down, 950);
        if (!shot(dir + "meter-readout-setup.ppm", readout, 950)) return 2;
    }
    {
        Meter colors;
        fixture::openMeterSetup(colors, 950);
        fixture::openMeterSetupItem(colors, Meter::SetupItem::Colors, 950);
        colors.key(Key::Left, 950); // Custom
        colors.key(Key::Menu, 950);
        for (unsigned row = 0; row < unsigned(ThemeRgbColor::Border); ++row) colors.key(Key::Down, 950);
        if (!shot(dir + "custom-colors.ppm", colors, 950)) return 2;
        colors.key(Key::F4, 950);
        for (unsigned row = 0; row < Meter::ThemeBackgroundRow; ++row) colors.key(Key::Down, 950);
        colors.key(Key::Menu, 950);
        colors.key(Key::Right, 950);
        colors.key(Key::Right, 950);
        colors.key(Key::Down, 950);
        colors.key(Key::Right, 950, 5);
        colors.key(Key::Right, 950, 5);
        colors.key(Key::Down, 950);
        colors.key(Key::Right, 950, 5);
        colors.key(Key::Right, 950, 5);
        colors.key(Key::Up, 950);
        if (!shot(dir + "custom-background.ppm", colors, 950)) return 2;
        colors.key(Key::Menu, 950);
        colors.key(Key::Down, 950);
        for (const auto steps : {2, 3, 7, 0, 4, 9, 6}) {
            for (int n = 0; n < steps; ++n) colors.key(Key::Right, 950);
            colors.key(Key::Down, 950);
        }
        if (!shot(dir + "ui-colors.ppm", colors, 950)) return 2;
        colors.key(Key::Menu, 950);
        if (!shot(dir + "alternate-row-color.ppm", colors, 950)) return 2;
        colors.key(Key::F4, 950);
        auto prefs = colors.uiPreferences();
        prefs.uiColors.background = 0xffff;
        colors.restoreUiPreferences(prefs);
        if (!shot(dir + "ui-colors-light.ppm", colors, 950)) return 2;
    }
    fixture::openMeterSetupItem(meter, Meter::SetupItem::Controls, 950);
    if (!shot(dir + "controls-aa.ppm", meter, 950)) return 2;
    meter.key(Key::Down, 960);
    if (!shot(dir + "controls.ppm", meter, 960)) return 2;
    meter.key(Key::F4, 970);
    meter.key(Key::F4, 970);
    if (!shot(dir + "resistance.ppm", meter, 970)) return 2;
    meter.key(Key::F1, 990);
    if (!fixture::push(wire, fixture::packet(Function::Dc, "12345", 3, true), reading)) return 2;
    meter.receive(reading, 1200);
    if (!shot(dir + "voltage-estimate.ppm", meter, 1200)) return 2;
    meter.receive(reading, 1530);
    if (!shot(dir + "voltage.ppm", meter, 1530)) return 2;
    {
        Meter current;
        current.restoreSelection({Function::MilliampsAc}, 0);
        auto ac = fixture::packet(Function::Ac, "06012", 3);
        ac[16] = 9; // Milliamps.
        ac[9] = 0xeb;
        ac[8] = 0xc7;
        ac[7] = 0xeb | 0x10;
        ac[6] = 0xeb;
        fixture::seal(ac);
        if (!fixture::push(wire, ac, reading)) return 2;
        current.receive(reading, 0);
        current.receive(reading, 331);
        if (!shot(dir + "ac-milliamps.ppm", current, 331)) return 2;
        Meter charge;
        charge.restoreSelection({Function::MilliampsDc}, 0);
        ac[11] = 0x14; // DC, Auto.
        fixture::seal(ac);
        if (!fixture::push(wire, ac, reading)) return 2;
        for (uint32_t at = 0; at <= 180000; at += 1000) charge.receive(reading, at);
        if (!shot(dir + "meter-charge.ppm", charge, 180000)) return 2;
        current.key(Key::F4, 332);
        auto cap = fixture::packet(Function::Resistance, "04712", 2);
        cap[15] = 0x80;
        cap[16] = 4;
        fixture::seal(cap);
        if (!fixture::push(wire, cap, reading)) return 2;
        current.receive(reading, 333);
        current.receive(reading, 664);
        if (!shot(dir + "capacitance.ppm", current, 664)) return 2;
        reading.counts = 3754;
        current.receive(reading, 995);
        reading.counts = 5227;
        current.receive(reading, 1326);
        current.receive(reading, 1657);
        current.receive(reading, 1988);
        auto readout = current.uiPreferences();
        readout.largeReadout = false;
        current.restoreUiPreferences(readout);
        if (!shot(dir + "meter-statistics.ppm", current, 1990)) return 2;
    }
    static Scope scope;
    scope.key(Key::Mode);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope.ppm")) return 2;
    int16_t samples[Scope::Capacity];
    for (unsigned i = 0; i < Scope::Capacity; ++i)
        samples[i] = int16_t(std::sin(i * 0.0981747704) * 2450);
    scope.capture(samples, Scope::Capacity, 12000, true);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-demo.ppm")) return 2;
    scope.setAdcGains(120, 132);
    uint32_t packed[Scope::Capacity];
    for (unsigned i = 0; i < Scope::Capacity; ++i) {
        const auto ch1 = uint8_t(int(std::sin(i * 0.071) * 65));
        const auto ch2 = uint8_t(int(std::sin(i * 0.113 + 0.9) * 48));
        packed[i] = uint32_t(ch1) | (uint32_t(ch2) << 8);
    }
    scope.captureAdc(packed, 13031, true);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-dual-demo.ppm")) return 2;
    {
        static Scope readings;
        ScopePreferences config;
        config.readouts.twoRows = true;
        for (auto &slots : config.readouts.slots) {
            slots[2] = Measurement::Rms;
            slots[3] = Measurement::Maximum;
        }
        readings.setAdcGains(120, 132);
        if (!readings.restoreAcquisitionPreferences(config) || !readings.selectScreen(true)) return 2;
        readings.captureAdc(packed, 13031, true);
        previewScope(pixels, readings);
        if (!writeShot(dir + "scope-eight-readings.ppm")) return 2;

        auto input = readings.channelSettings(1);
        input.probe = 10;
        if (!readings.configureChannel(1, input)) return 2;
        readings.key(Key::F1);
        readings.captureAdc(packed, 13031, true);
        Generator source(64000000);
        source.show(true);
        source.key(Key::F4);
        source.show(false);
        Display display;
        if (!display.update(pixels, 0, meter, readings, 0, &source, nullptr, PowerWarning::None, PreviewBattery) ||
            !writeShot(dir + "scope-source.ppm")) return 2;
    }
    scope.key(Key::F1);
    scope.key(Key::F2);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-channel-select.ppm")) return 2;
    scope.key(Key::F3);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-trigger-controls.ppm")) return 2;
    scope.key(Key::F2);
    scope.key(Key::F2);
    scope.key(Key::F1);
    {
        static Scope adjustment;
        adjustment.selectScreen(true);
        adjustment.setAdcGains(120, 132);
        adjustment.captureAdc(packed, 13031, true);
        Display feedbackDisplay;
        PanelFeedback feedback;
        feedback.scopeKey(adjustment, Key::F1, 0, 80);
        feedback.scopeKey(adjustment, Key::Up, 0, 90);
        auto *notice = feedback.scopeHint(adjustment, true, 90);
        if (!notice || !feedbackDisplay.update(pixels, 0, meter, adjustment, 90, nullptr, nullptr,
                                               PowerWarning::None, PreviewBattery, notice) ||
            !writeShot(dir + "scope-adjustment.ppm")) return 2;
    }
    const FactoryCalibration analogFactory;
    const ScopePwmProfile analogPwm;
    scope.bindAnalogCalibration(analogFactory, analogPwm);
    scope.key(Key::Menu);
    fixture::selectChannelSetting(scope, Scope::ChannelSetting::Offset);
    scope.key(Key::Menu);
    scope.key(Key::Right);
    scope.key(Key::Down);
    scope.key(Key::Right);
    scope.key(Key::Up);
    scope.key(Key::Right);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-analog-offset.ppm")) return 2;
    scope.key(Key::Down);
    scope.key(Key::Down);
    scope.key(Key::Menu);
    scope.key(Key::F4);
    scope.key(Key::F4);
    scope.key(Key::F4);
    for (unsigned row = 0; row < Scope::WaveformRow; ++row) scope.key(Key::Down);
    scope.key(Key::Right);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-waveform-aa-setting.ppm")) return 2;
    scope.key(Key::F4);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-dual-aa-demo.ppm")) return 2;
    static Scope zoom;
    zoom.configureWaveformAa(false);
    zoom.key(Key::Mode);
    const int16_t sparse[] = {0, -1000, -2000, -1000, 1000, 2000, 1000, 0};
    zoom.capture(sparse, 8, 625000, true);
    previewScope(pixels, zoom);
    if (!writeShot(dir + "scope-zoom-crisp.ppm")) return 2;
    zoom.key(Key::F4);
    for (unsigned row = 0; row < Scope::WaveformRow; ++row) zoom.key(Key::Down);
    zoom.key(Key::Right);
    zoom.key(Key::F4);
    previewScope(pixels, zoom);
    if (!writeShot(dir + "scope-zoom-aa.ppm")) return 2;
    zoom.key(Key::F4);
    zoom.key(Key::F2);
    zoom.key(Key::F4);
    previewScope(pixels, zoom);
    if (!writeShot(dir + "scope-style-points.ppm")) return 2;
    zoom.key(Key::F4);
    zoom.key(Key::F2);
    zoom.key(Key::F4);
    previewScope(pixels, zoom);
    if (!writeShot(dir + "scope-style-envelope.ppm")) return 2;
    zoom.key(Key::F4);
    zoom.key(Key::F2); // Back to Vectors.
    zoom.key(Key::F4);
    int16_t coarse[20];
    for (unsigned i = 0; i < std::size(coarse); ++i) coarse[i] = int16_t(2700 * std::cos(i * 1.2566370614));
    zoom.capture(coarse, std::size(coarse), 250000, true);
    zoom.key(Key::Hold);
    for (const char *name : {"scope-linear.ppm", "scope-spline.ppm", "scope-sinc.ppm"}) {
        previewScope(pixels, zoom);
        if (!writeShot(dir + name)) return 2;
        zoom.key(Key::F4);
        zoom.key(Key::F1);
        zoom.key(Key::F4);
    }
    {
        static Scope averaged;
        TraceAverage average;
        averaged.key(Key::Mode);
        const auto open = [&] {
            averaged.key(Key::F4);
            while (averaged.analyzeRow() < Scope::ViewRow) averaged.key(Key::Down);
            averaged.key(Key::F2);
            while (averaged.acquisitionRow() < 2) averaged.key(Key::Down);
        };
        const auto close = [&] { averaged.key(Key::F4); averaged.key(Key::F4); };
        open();
        averaged.key(Key::Right);
        averaged.key(Key::Right);
        close();
        uint32_t noise = 137;
        for (unsigned frame = 0; frame < 48; ++frame) {
            for (unsigned i = 0; i < Scope::Capacity; ++i) {
                noise = noise * 1664525u + 1013904223u;
                samples[i] = int16_t(2200 * std::sin(i * 0.05) + (int(noise >> 24) - 128) * 8);
            }
            averaged.capture(samples, Scope::Capacity, 10000, true);
            previewScope(pixels, averaged, &average);
        }
        averaged.key(Key::Hold);
        previewScope(pixels, averaged, &average);
        if (!writeShot(dir + "scope-averaged.ppm")) return 2;
        open();
        averaged.key(Key::Left);
        averaged.key(Key::Left);
        close();
        previewScope(pixels, averaged);
        if (!writeShot(dir + "scope-noisy.ppm")) return 2;
    }
    static Scope overview;
    overview.key(Key::Mode);
    static int16_t overviewTrace[Scope::MaximumDepth];
    for (unsigned i = 0; i < Scope::MaximumDepth; ++i) {
        const double amplitude = (i < 8192 ? 1200 : i < 20480 ? 2800 : i < 26624 ? 700 : 2000);
        overviewTrace[i] = int16_t(amplitude * std::sin(i * 0.011));
    }
    overview.capture(overviewTrace, Scope::MaximumDepth, 13031, true);
    overview.key(Key::Hold);
    overview.rangeKey(true);
    overview.key(Key::Down);
    overview.key(Key::Right);
    overview.key(Key::Right);
    previewScope(pixels, overview);
    if (!writeShot(dir + "scope-record-overview.ppm")) return 2;
    static Scope reference;
    reference.key(Key::Mode);
    int16_t compare[Scope::Capacity];
    for (unsigned i = 0; i < Scope::Capacity; ++i)
        compare[i] = int16_t(2400 * std::sin(i * 0.051));
    reference.capture(compare, Scope::Capacity, 13031, true);
    reference.key(Key::F4);
    for (unsigned row = 0; row < Scope::ReferenceRow; ++row) reference.key(Key::Down);
    reference.key(Key::F2);
    previewScope(pixels, reference);
    if (!writeShot(dir + "scope-reference-menu.ppm")) return 2;
    reference.key(Key::F4);
    for (unsigned i = 0; i < Scope::Capacity; ++i)
        compare[i] = int16_t(1200 * std::sin(i * 0.051 - 0.78));
    reference.capture(compare, Scope::Capacity, 13031, true);
    previewScope(pixels, reference);
    if (!writeShot(dir + "scope-reference-demo.ppm")) return 2;
    scope.key(Key::F4);
    for (unsigned row = Scope::WaveformRow; row < Scope::MathRow; ++row) scope.key(Key::Down);
    scope.key(Key::Left);
    scope.key(Key::F4);
    scope.key(Key::F1);
    scope.key(Key::F1);
    scope.key(Key::Down);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-math-demo.ppm")) return 2;
    scope.key(Key::Menu);
    scope.key(Key::Right);
    for (unsigned row = 0; row < Scope::MathRow; ++row) scope.key(Key::Up);
    scope.key(Key::F1);
    scope.key(Key::Down);
    scope.key(Key::Down);
    for (unsigned i = 0; i < unsigned(Measurement::Rms); ++i) scope.key(Key::Right);
    scope.key(Key::Down);
    for (unsigned i = 0; i < unsigned(Measurement::Duty); ++i) scope.key(Key::Right);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-measurements-demo.ppm")) return 2;
    scope.key(Key::F3);
    scope.key(Key::Left);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-cursor-editor.ppm")) return 2;
    scope.key(Key::F4);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-cursors-demo.ppm")) return 2;
    scope.key(Key::Menu);
    scope.key(Key::F3);
    scope.key(Key::Right);
    scope.key(Key::F4);
    fixture::selectTriggerMode(scope, Scope::TriggerMode::Single);
    for (unsigned i = 0; i < 20; ++i) scope.key(Key::Left);
    for (unsigned i = 0; i < Scope::Capacity; ++i) {
        const unsigned ch1 = i < 196 ? 198 : 58;
        const auto ch2 = uint8_t(int(std::sin(i * 0.09) * 48));
        packed[i] = ch1 | (uint32_t(ch2) << 8);
    }
    if (scope.ingestAdc(packed, Scope::Capacity, 13031)) return 2;
    for (unsigned i = 0; i < Scope::DmaBlock; ++i) {
        const auto ch2 = uint8_t(int(std::sin((i + Scope::Capacity) * 0.09) * 48));
        packed[i] = 58 | (uint32_t(ch2) << 8);
    }
    if (scope.ingestAdc(packed, Scope::DmaBlock, 13031) != 1) return 2;
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-single-demo.ppm")) return 2;
    scope.key(Key::Menu);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-trigger-settings.ppm")) return 2;
    fixture::selectTriggerField(scope, Scope::TriggerField::Type);
    scope.key(Key::Right);
    for (unsigned i = 0; i < 7; ++i) scope.key(Key::Down);
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-qualified-settings.ppm")) return 2;
    scope.key(Key::F4);
    if (!scope.triggerPending()) return 2;
    previewScope(pixels, scope);
    if (!writeShot(dir + "scope-trigger-next.ppm")) return 2;

    static Scope roll;
    roll.key(Key::Mode);
    for (unsigned i = 0; i < 8; ++i) roll.key(Key::Right);
    roll.setAdcGains(120, 132);
    constexpr uint32_t TimerHz = 64000000;
    const auto plan = Scope::adcPlan(TimerHz, roll.microsecondsPerDiv());
    uint32_t block[4];
    for (unsigned i = 0; i < 700; ++i) {
        for (unsigned j = 0; j < 4; ++j) {
            const unsigned n = i * 4 + j;
            const auto a = uint8_t(int(std::sin(n * 0.0071) * 65));
            const auto b = uint8_t(int(std::sin(n * 0.0113 + 0.9) * 48));
            block[j] = uint32_t(a) | (uint32_t(b) << 8);
        }
        roll.ingestAdc(block, 4, {plan.ticks, TimerHz}, plan.decimation);
    }
    previewScope(pixels, roll);
    if (!writeShot(dir + "scope-roll-demo.ppm")) return 2;
    roll.key(Key::Hold);
    roll.key(Key::Range);
    previewScope(pixels, roll);
    if (!writeShot(dir + "scope-auto-setup.ppm")) return 2;

    static Scope xy;
    xy.key(Key::Mode);
    xy.setAdcGains(120, 132);
    for (unsigned i = 0; i < Scope::Capacity; ++i) {
        const double phase = i * 6.28318530718 / 128;
        const auto x = uint8_t(int(std::sin(phase * 2) * 80));
        const auto y = uint8_t(int(std::sin(phase * 3 + 0.3) * 80));
        packed[i] = uint32_t(x) | (uint32_t(y) << 8);
    }
    xy.captureAdc(packed, 13031, true);
    xy.key(Key::F4);
    for (unsigned i = 0; i < Scope::WaveformRow; ++i) xy.key(Key::Down);
    xy.key(Key::Right);
    for (unsigned i = Scope::WaveformRow; i < Scope::ViewRow; ++i) xy.key(Key::Down);
    xy.key(Key::Right);
    xy.key(Key::F4);
    previewScope(pixels, xy);
    if (!writeShot(dir + "scope-xy-demo.ppm")) return 2;
    xy.key(Key::F4);
    xy.key(Key::Right);
    xy.key(Key::Right);
    xy.key(Key::F4);
    for (unsigned i = 0; i < Scope::Capacity; ++i) {
        const double phase = i * 6.28318530718 / 128;
        const auto x = uint8_t(int(std::sin(phase * 8) * 75 + std::sin(phase * 38) * 14 + std::sin(phase * 52) * 5));
        packed[i] = x;
    }
    xy.captureAdc(packed, 13031, true);
    xy.softkeyHold(Key::F2);
    xy.key(Key::Up);
    xy.key(Key::Up);
    xy.key(Key::Right);
    previewScope(pixels, xy);
    if (!writeShot(dir + "scope-fft-demo.ppm")) return 2;
    xy.softkeyHold(Key::F2);
    xy.key(Key::F2);
    fixture::openScopeCursors(xy);
    xy.key(Key::Right);
    xy.key(Key::Right);
    xy.key(Key::F2);
    xy.key(Key::F4);
    previewScope(pixels, xy);
    if (!writeShot(dir + "scope-fft-level-cursors.ppm")) return 2;
    static Scope deepFft;
    deepFft.key(Key::Mode);
    static int16_t fftSamples[Scope::MaximumDepth];
    for (unsigned i = 0; i < Scope::MaximumDepth; ++i) {
        const double phase = i * 6.28318530718 / Scope::MaximumDepth;
        fftSamples[i] = int16_t(2200 * std::sin(phase * 317) + 900 * std::sin(phase * 329) + 1800 * std::sin(phase * 8192));
    }
    deepFft.capture(fftSamples, Scope::MaximumDepth, 10000, true);
    deepFft.key(Key::Hold);
    deepFft.key(Key::F4);
    for (unsigned i = 0; i < Scope::ViewRow; ++i) deepFft.key(Key::Down);
    deepFft.key(Key::Left);
    deepFft.key(Key::F4);
    previewScope(pixels, deepFft);
    if (!writeShot(dir + "scope-fft-deep.ppm")) return 2;
    deepFft.key(Key::F4);
    while (deepFft.analyzeRow() < Scope::SpectrumRow) deepFft.key(Key::Down);
    deepFft.key(Key::Right);
    deepFft.key(Key::F4);
    previewScope(pixels, deepFft);
    if (!writeShot(dir + "scope-fft-full-rate.ppm")) return 2;
    deepFft.key(Key::F4);
    deepFft.key(Key::Left);
    while (deepFft.analyzeRow() > Scope::ViewRow) deepFft.key(Key::Up);
    deepFft.key(Key::Left);
    deepFft.key(Key::F4);
    previewScope(pixels, deepFft);
    if (!writeShot(dir + "scope-fft-overlay.ppm")) return 2;
    static Scope protocol;
    protocol.selectScreen(true);
    fixture::i2cRead(packed);
    protocol.captureAdc(packed, 13031, true);
    protocol.openPanel(Scope::PanelPage::Analyze, 3); // Decoders
    protocol.panelKey(Key::Menu, 0, 0);
    protocol.key(Key::F1);
    if (!protocol.decoderView() || protocol.serialSettings().protocol != SerialProtocol::I2c || !protocol.decoded().count) return 2;
    previewScope(pixels, protocol);
    if (!writeShot(dir + "scope-i2c-demo.ppm")) return 2;
    fixture::spiWords(packed, 0x96);
    protocol.captureAdc(packed, 2000, true);
    protocol.key(Key::F1);
    if (protocol.serialSettings().protocol != SerialProtocol::Spi || !protocol.decoded().count) return 2;
    previewScope(pixels, protocol);
    if (!writeShot(dir + "scope-spi-demo.ppm")) return 2;
    for (unsigned i = unsigned(SerialProtocol::Spi); i < unsigned(SerialProtocol::Count); ++i) protocol.key(Key::F1);
    fixture::uartWords(packed, 500000, 57600);
    protocol.captureAdc(packed, 2000, true);
    protocol.key(Key::Hold);
    protocol.key(Key::F2);
    protocol.key(Key::F3);
    if (!protocol.decoderSettings() || protocol.serialSettings().protocol != SerialProtocol::Uart) return 2;
    previewScope(pixels, protocol);
    if (!writeShot(dir + "scope-uart-detect.ppm")) return 2;
    static Scope annotations;
    annotations.key(Key::Mode);
    for (unsigned i = 0; i < 3; ++i) annotations.key(Key::Left);
    uint32_t uart[Scope::Capacity];
    fixture::uartWords(uart, 400000, 57600);
    annotations.captureAdc(uart, 2500, true);
    annotations.key(Key::Hold);
    annotations.key(Key::F4);
    for (unsigned row = 0; row < Scope::ViewRow; ++row) annotations.key(Key::Down);
    annotations.key(Key::F3);
    annotations.key(Key::F2);
    annotations.key(Key::Down);
    annotations.key(Key::Down);
    for (unsigned i = 0; i < 4; ++i) annotations.key(Key::Right);
    annotations.key(Key::F2);
    annotations.key(Key::Menu);
    previewScope(pixels, annotations);
    if (!writeShot(dir + "scope-decoder-split.ppm")) return 2;
    annotations.openDecoderDetail();
    if (!annotations.decoderDetail()) return 2;
    previewScope(pixels, annotations);
    if (!writeShot(dir + "scope-decoder-event-detail.ppm")) return 2;
    annotations.key(Key::F4);
    annotations.key(Key::Menu);
    annotations.key(Key::F3);
    previewScope(pixels, annotations);
    if (!writeShot(dir + "scope-uart-annotations.ppm")) return 2;
    static Scope rs485;
    rs485.key(Key::Mode);
    rs485.setAdcGains(128, 128);
    for (auto &sample : packed) {
        const bool mark = sample & 255;
        sample = (mark ? 80u : 60u) | ((mark ? 60u : 80u) << 8);
    }
    rs485.captureAdc(packed, 2000, true);
    rs485.key(Key::Hold);
    rs485.key(Key::F4);
    for (unsigned i = 0; i < Scope::ViewRow; ++i) rs485.key(Key::Down);
    rs485.key(Key::F3);
    for (unsigned i = 0; i < unsigned(SerialProtocol::Rs485); ++i) rs485.key(Key::F1);
    rs485.key(Key::F2);
    rs485.key(Key::F3);
    rs485.key(Key::F3);
    rs485.key(Key::F2);
    previewScope(pixels, rs485);
    if (!writeShot(dir + "scope-rs485-demo.ppm")) return 2;
    static Scope dmx;
    dmx.key(Key::Mode);
    for (unsigned i = 0; i < 4; ++i) dmx.key(Key::Left);
    uint32_t dmxCapture[Scope::Capacity];
    fixture::dmx512(dmxCapture);
    dmx.captureAdc(dmxCapture, 500, true);
    dmx.key(Key::Hold);
    dmx.key(Key::F4);
    for (unsigned row = 0; row < Scope::ViewRow; ++row) dmx.key(Key::Down);
    dmx.key(Key::F3);
    for (unsigned i = 0; i < unsigned(SerialProtocol::Dmx); ++i) dmx.key(Key::F1);
    dmx.key(Key::F2);
    dmx.key(Key::Down);
    dmx.key(Key::Right);
    dmx.key(Key::F2);
    previewScope(pixels, dmx);
    if (!writeShot(dir + "scope-dmx-demo.ppm")) return 2;
    static Scope lin;
    lin.key(Key::Mode);
    uint32_t linCapture[Scope::Capacity];
    const unsigned linWords[] = {0x92, 0xf0, 0x12, 0x6a};
    fixture::linFrame(linCapture, linWords);
    lin.captureAdc(linCapture, 8681, true);
    lin.key(Key::Hold);
    lin.key(Key::F4);
    for (unsigned row = 0; row < Scope::ViewRow; ++row) lin.key(Key::Down);
    lin.key(Key::F3);
    lin.key(Key::F2);
    for (unsigned i = 0; i < unsigned(SerialProtocol::Lin); ++i) lin.key(Key::Right);
    for (unsigned row = 0; row < 4; ++row) lin.key(Key::Down);
    for (unsigned id = 0; id < 0x12; ++id) lin.key(Key::Right);
    lin.key(Key::Down);
    lin.key(Key::Right);
    lin.key(Key::Right);
    lin.key(Key::F2);
    previewScope(pixels, lin);
    if (!writeShot(dir + "scope-lin-demo.ppm")) return 2;
    static Scope can;
    can.key(Key::Mode);
    for (unsigned i = 0; i < 3; ++i) can.key(Key::Left);
    uint32_t canCapture[Scope::Capacity];
    const uint8_t canData[] = {0x00, 0xff, 0x10};
    fixture::canFrame(canCapture, 0x123, false, false, 3, canData);
    can.captureAdc(canCapture, 1333, true);
    can.key(Key::Hold);
    can.key(Key::F4);
    for (unsigned row = 0; row < Scope::ViewRow; ++row) can.key(Key::Down);
    can.key(Key::F3);
    can.key(Key::F2);
    can.key(Key::Left);
    can.key(Key::F2);
    previewScope(pixels, can);
    if (!writeShot(dir + "scope-can-demo.ppm")) return 2;
    can.key(Key::F2);
    for (unsigned row = 0; row < 3; ++row) can.key(Key::Down);
    can.key(Key::Left); // 250 kbit/s data rate.
    can.key(Key::F2);
    can.key(Key::Hold);
    fixture::canFdFrame(canCapture, 0x75a, false, 3, canData, 8, 4);
    can.captureAdc(canCapture, 1000, true);
    can.key(Key::Hold);
    previewScope(pixels, can);
    if (!writeShot(dir + "scope-can-fd-demo.ppm")) return 2;
    can.key(Key::F2);
    can.key(Key::Down);
    can.key(Key::Down);
    can.key(Key::Right);
    previewScope(pixels, can);
    if (!writeShot(dir + "scope-can-timing.ppm")) return 2;
    static Scope coupling;
    coupling.key(Key::Mode);
    coupling.captureAdc(packed, 2000, true);
    coupling.key(Key::Hold);
    coupling.key(Key::Menu);
    fixture::selectChannelSetting(coupling, Scope::ChannelSetting::SwitchChannel);
    coupling.key(Key::Menu);
    fixture::selectChannelSetting(coupling, Scope::ChannelSetting::Polarity);
    coupling.key(Key::Right);
    fixture::selectChannelSetting(coupling, Scope::ChannelSetting::Probe);
    coupling.key(Key::Right);
    fixture::selectChannelSetting(coupling, Scope::ChannelSetting::Enable);
    coupling.key(Key::Left);
    fixture::selectChannelSetting(coupling, Scope::ChannelSetting::Coupling);
    coupling.key(Key::Right);
    previewScope(pixels, coupling);
    if (!writeShot(dir + "scope-coupling.ppm")) return 2;
    coupling.key(Key::F4);
    coupling.key(Key::F4);
    for (unsigned i = 0; i < Scope::ViewRow; ++i) coupling.key(Key::Down);
    coupling.key(Key::F2);
    coupling.key(Key::Right);
    coupling.key(Key::Right);
    previewScope(pixels, coupling);
    if (!writeShot(dir + "scope-acquisition.ppm")) return 2;
    coupling.key(Key::F2);
    previewScope(pixels, coupling);
    if (!writeShot(dir + "scope-acquisition-controls.ppm")) return 2;
    coupling.key(Key::F3);
    coupling.key(Key::Hold);
    coupling.captureAdc(packed, 2000);
    if (!coupling.running() || !coupling.count()) return 2;
    previewScope(pixels, coupling);
    if (!writeShot(dir + "scope-acquisition-files.ppm")) return 2;
    {
        static Scope bench(true);
        bench.key(Key::Mode);
        bench.key(Key::F4);
        while (bench.analyzeRow() < Scope::ViewRow) bench.key(Key::Down);
        bench.key(Key::F2);
        while (bench.acquisitionRow() < 3) bench.key(Key::Down);
        bench.key(Key::Right);
        previewScope(pixels, bench);
        if (!writeShot(dir + "scope-burst-settings.ppm")) return 2;
        bench.key(Key::F4);
        bench.key(Key::F4);
        for (unsigned i = 0; i < 16; ++i) bench.key(Key::Left);
        for (unsigned i = 0; i < Scope::Capacity; ++i) samples[i] = int16_t(2750 * std::cos(i * 0.6283185307));
        bench.capture(samples, Scope::Capacity, 20, true);
        previewScope(pixels, bench);
        if (!writeShot(dir + "scope-burst-100ns.ppm")) return 2;
        bench.key(Key::F4);
        bench.key(Key::F2);
        bench.key(Key::Right);
        previewScope(pixels, bench);
        if (!writeShot(dir + "scope-burst-100msps-settings.ppm")) return 2;
        bench.key(Key::F4);
        bench.key(Key::F4);
        for (unsigned i = 0; i < 3; ++i) bench.key(Key::Left);
        for (unsigned i = 0; i < Scope::Capacity; ++i) samples[i] = int16_t(2750 * std::cos(i * 1.2566370614));
        bench.capture(samples, Scope::Capacity, 10, true);
        previewScope(pixels, bench);
        if (!writeShot(dir + "scope-burst-10ns.ppm")) return 2;
        bench.setAdcGains(0, 0);
        auto ch2 = bench.channelSettings(1);
        ch2.enabled = false;
        if (!bench.configureChannel(1, ch2) || !bench.configureTimebase(25)) return 2;
        bench.key(Key::F4);
        bench.key(Key::F2);
        while (bench.acquisitionRow() < Scope::InterleaveRow) bench.key(Key::Down);
        bench.key(Key::Right);
        bench.beginAdcBurst({1, 200000000});
        previewScope(pixels, bench);
        if (!writeShot(dir + "scope-interleave-settings.ppm")) return 2;
    }
    static Scope counter;
    counter.key(Key::Mode);
    counter.setAdcGains(120, 132);
    constexpr uint32_t CounterSampleNs = 13031;
    for (unsigned i = 0; i < Scope::Capacity; ++i) {
        const auto ch1 = uint8_t(int(std::sin(i * 6.283185307 / 59) * 39));
        const auto ch2 = uint8_t(i % 256 < 128 ? 26 : -26);
        packed[i] = uint32_t(ch1) | (uint32_t(ch2) << 8);
    }
    counter.captureAdc(packed, CounterSampleNs);
    counter.key(Key::Hold);
    counter.key(Key::F4);
    counter.key(Key::Left);
    counter.key(Key::Left);
    counter.key(Key::F1);
    counter.key(Key::Left);
    counter.key(Key::Left);
    for (unsigned row = 0; row < Scope::ViewRow; ++row) counter.key(Key::Down);
    counter.key(Key::F1);
    counter.key(Key::Left);
    for (unsigned row = 0; row < 3; ++row) counter.key(Key::Down);
    counter.key(Key::Right);
    previewScope(pixels, counter);
    if (!writeShot(dir + "scope-counter-method.ppm")) return 2;
    counter.key(Key::F4);
    counter.key(Key::F4);
    counter.setCounterReading(0, {1000000000000ull / (CounterSampleNs * 59), CounterStatus::Timed});
    counter.setCounterReading(1, {1000000000000ull / (CounterSampleNs * 256), CounterStatus::Approximate});
    previewScope(pixels, counter);
    if (!writeShot(dir + "scope-counter-demo.ppm")) return 2;
    counter.rangeKey(true);
    counter.key(Key::Up);
    counter.key(Key::Right);
    previewScope(pixels, counter);
    if (!writeShot(dir + "scope-zoom-pan.ppm")) return 2;
    counter.softkeyHold(Key::F1);
    fixture::selectChannelSetting(counter, Scope::ChannelSetting::Probe);
    counter.key(Key::Right);
    previewScope(pixels, counter);
    if (!writeShot(dir + "scope-probe-ratio.ppm")) return 2;
    Generator generator(64000000);
    generator.show(true);
    previewGenerator(pixels, generator);
    if (!writeShot(dir + "generator-demo.ppm")) return 2;
    generator.key(Key::F4);
    previewGenerator(pixels, generator);
    if (!writeShot(dir + "generator-output-on.ppm")) return 2;
    generator.openWavePicker();
    generator.key(Key::Down);
    generator.key(Key::Down);
    previewGenerator(pixels, generator);
    if (!writeShot(dir + "generator-wave-picker.ppm")) return 2;
    generator.key(Key::F4);
    generator.key(Key::F4);
    {
        Meter shared;
        Display display;
        generator.key(Key::F2);
        previewGenerator(pixels, generator);
        if (!writeShot(dir + "generator-editing.ppm")) return 2;
        instrumentPanelKey(Key::Menu, false, shared, scope, generator, 1);
        if (!display.update(pixels, 0, shared, scope, 1, &generator, nullptr, PowerWarning::None, PreviewBattery) ||
            !writeShot(dir + "generator-shared-setup.ppm")) return 2;
        instrumentPanelKey(Key::F4, false, shared, scope, generator, 2);
        instrumentPanelKey(Key::Menu, false, shared, scope, generator, 3);
        instrumentPanelKey(Key::Menu, false, shared, scope, generator, 4);
        previewGenerator(pixels, generator);
        if (!writeShot(dir + "generator-tools.ppm")) return 2;
        generator.key(Key::F4);
        instrumentPanelKey(Key::F4, false, shared, scope, generator, 5);
    }
    generator.key(Key::Power);
    generator.key(Key::Down);
    generator.key(Key::Down);
    generator.key(Key::Left);
    generator.key(Key::Left);
    previewGenerator(pixels, generator);
    if (!writeShot(dir + "generator-layout-editor.ppm")) return 2;
    generator.key(Key::F4);
    previewGenerator(pixels, generator);
    if (!writeShot(dir + "generator-layout.ppm")) return 2;
    Generator arbitrary(200000000);
    arbitrary.show(true);
    for (unsigned i = 0; i < unsigned(GeneratorWave::Arbitrary); ++i) arbitrary.key(Key::F1);
    previewGenerator(pixels, arbitrary);
    if (!writeShot(dir + "generator-arbitrary-empty.ppm")) return 2;
    arbitrary.key(Key::Up);
    previewGenerator(pixels, arbitrary);
    if (!writeShot(dir + "generator-arbitrary.ppm")) return 2;
    arbitrary.openTools();
    arbitrary.setAwgLabel(0, "Calibration ramp.csv");
    arbitrary.setAwgLabel(1, "Burst_envelope.csv");
    arbitrary.setAwgLabel(2, "Stepped sine 64 points.csv");
    arbitrary.showAwgPage(3, false);
    arbitrary.key(Key::Down);
    previewGenerator(pixels, arbitrary);
    if (!writeShot(dir + "generator-awg-files.ppm")) return 2;
    Meter cycles;
    cycles.openInstrumentPicker(InstrumentScreen::Meter);
    if (!shot(dir + "instrument-picker.ppm", cycles, 0)) return 2;
    cycles.closeRotations();
    cycles.openRotations();
    cycles.key(Key::Down, 0);
    cycles.key(Key::F1, 0);
    draw(pixels, cycles, 0, PreviewBattery);
    if (!writeShot(dir + "meter-function-cycle.ppm")) return 2;
    cycles.key(Key::F2, 0);
    draw(pixels, cycles, 0, PreviewBattery);
    if (!writeShot(dir + "instrument-mode-cycle.ppm")) return 2;

    Meter hybrid;
    auto meterStyle = hybrid.uiPreferences();
    meterStyle.uiColors.theme = UiTheme::Custom;
    meterStyle.hybrid = true;
    meterStyle.view = MeterView::Analog;
    hybrid.restoreUiPreferences(meterStyle);
    hybrid.receive({Function::Dc, Unit::Volt, ReadingState::Number, 2123, {}, 3}, 1);
    if (!shot(dir + "meter-hybrid.ppm", hybrid, 1)) return 2;
    {
        Display display;
        Scope idleScope;
        const StartupNotice warning{"CARLOSC RESTARTED AFTER A CRASH.", "FILE STORAGE NOT READY AFTER 3 SECONDS."};
        if (!display.update(pixels, 0, hybrid, idleScope, 0, nullptr, nullptr, PowerWarning::None, PreviewBattery, nullptr, 0, warning) ||
            !writeShot(dir + "startup-notice.ppm")) return 2;
        display.invalidate();
        if (!display.update(pixels, 0, hybrid, idleScope, 0, nullptr, nullptr, PowerWarning::None, PreviewBattery, nullptr, 0, {}, false, true) ||
            !writeShot(dir + "battery-overvoltage.ppm")) return 2;
        display.invalidate();
        const auto step = PowerHold::progress(440, PowerHold::DefaultMs);
        if (!display.update(pixels, 0, hybrid, idleScope, 1750, nullptr, nullptr, PowerWarning::None, PreviewBattery, nullptr, step) ||
            !writeShot(dir + "power-off-hold.ppm")) return 2;
    }
    fixture::openMeterSetup(hybrid, 1);
    fixture::openMeterSetupItem(hybrid, Meter::SetupItem::Power, 1);
    if (!shot(dir + "power-setup.ppm", hybrid, 1)) return 2;
    fixture::openPowerGroup(hybrid, Meter::PowerGroup::DisplayIdle, 1);
    if (!shot(dir + "display-setup.ppm", hybrid, 1)) return 2;
    fixture::openPowerGroup(hybrid, Meter::PowerGroup::Battery, 1);
    for (unsigned row = Meter::BatteryDisplayRow; row < Meter::PowerSaverRow; ++row) hybrid.key(Key::Down, 1);
    if (!shot(dir + "battery-setup.ppm", hybrid, 1)) return 2;

    Scope colors;
    colors.key(Key::Mode);
    colors.setAdcGains(120, 132);
    colors.captureAdc(packed, 13031);
    const auto panelShot = [&](Scope &model, Scope::PanelPage page, const char *file, unsigned row = 0) {
        model.openPanel(page,row);
        previewScope(pixels,model);
        return writeShot(dir + file);
    };
    using Page = Scope::PanelPage;
    colors.openPanel(Page::Info, 2);
    colors.panelKey(Key::Menu, 0, 0);
    for (unsigned i = unsigned(Measurement::PeakToPeak); i < unsigned(Measurement::Duty); ++i)
        colors.panelKey(Key::Down, 0, 0);
    if (colors.panelPage() != Page::Reading || colors.panelSelection() != unsigned(Measurement::Duty)) return 2;
    previewScope(pixels, colors);
    if (!writeShot(dir + "scope-reading-list.ppm")) return 2;
    if (!panelShot(colors,Page::Analyze,"scope-analyze.ppm") ||
        !panelShot(colors,Page::Info,"scope-info-display.ppm",2) ||
        !panelShot(colors,Page::Display,"scope-analyze-display.ppm") ||
        !panelShot(colors,Page::Display,"scope-waveform-aa-setting.ppm",6) ||
        !panelShot(colors,Page::Math,"scope-analysis-math.ppm",3) ||
        !panelShot(colors,Page::Files,"scope-load-save.ppm")) return 2;
    if (!colors.configureAutoRecordDepth(ScopePreferences::DefaultExtraHistory) ||
        !panelShot(colors,Page::Capture,"scope-acquisition.ppm",1) ||
        !panelShot(colors,Page::Controls,"scope-acquisition-controls.ppm")) return 2;

    {
        Meter light;
        MeterPreferences appearance;
        appearance.uiColors.theme = UiTheme::Light;
        light.restoreUiPreferences(appearance);
        light.receive({Function::Dc, Unit::Volt, ReadingState::Number, 12345, {}, 3}, 1);
        for (const auto theme : {UiTheme::Slate, UiTheme::Nixie}) {
            appearance.uiColors.theme = theme;
            light.restoreUiPreferences(appearance);
            if (!shot(dir + (theme == UiTheme::Slate ? "theme-slate.ppm" : "theme-nixie.ppm"), light, 1)) return 2;
        }
        appearance.uiColors.theme = UiTheme::Light;
        light.restoreUiPreferences(appearance);
        if (!shot(dir + "meter-light.ppm", light, 1)) return 2;
        Scope scope;
        scope.selectScreen(true);
        scope.setAdcGains(120, 132);
        for (unsigned i = 0; i < Scope::Capacity; ++i) {
            const auto sine = uint8_t(int(std::lround(54 * std::sin(i * 6.283185307179586 / 68))));
            const auto square = uint8_t(i % 92 < 46 ? 30 : -30);
            packed[i] = unsigned(sine) | (unsigned(square) << 8);
        }
        scope.captureAdc(packed, 13031);
        Display display;
        if (!display.update(pixels, 0, light, scope, 1, nullptr, nullptr, PowerWarning::None, PreviewBattery, nullptr, 0, {}, true) ||
            !writeShot(dir + "scope-light.ppm")) return 2;
        Generator generator(64000000);
        generator.show(true);
        if (!display.update(pixels, 1, light, scope, 1, &generator, nullptr, PowerWarning::None, PreviewBattery) || !writeShot(dir + "generator-light.ppm")) return 2;
        const char *const slugs[]{"dark", "light", "slate", nullptr, "graphite", "teal-crt", "pocket-lcd",
                                  "amber-crt-dark", "amber-crt-light", "vfd", "blue-lcd", "red-led", "nixie"};
        static_assert(std::size(slugs) == unsigned(UiTheme::Count));
        generator.configureOutput(true);
        Meter analog;
        analog.receive({Function::Dc, Unit::Volt, ReadingState::Number, 20000, {}, 3}, 1);
        for (const auto theme : ThemeMenuOrder) {
            if (theme == UiTheme::Custom) continue;
            appearance.uiColors.theme = theme;
            light.restoreUiPreferences(appearance);
            const auto path = dir + "palette-" + slugs[unsigned(theme)];
            if (!shot(path + "-meter.ppm", light, 1)) return 2;
            auto dial = appearance;
            dial.view = MeterView::Analog;
            analog.restoreUiPreferences(dial);
            if (!shot(path + "-dial.ppm", analog, 1)) return 2;
            display.invalidate();
            if (!display.update(pixels, 0, light, scope, 1, nullptr, nullptr, PowerWarning::None, PreviewBattery) || !writeShot(path + "-scope.ppm")) return 2;
            if (!display.update(pixels, 1, light, scope, 1, &generator, nullptr, PowerWarning::None, PreviewBattery) || !writeShot(path + "-gen.ppm")) return 2;
        }
    }

    if (!bodePreviews(dir)) { std::fputs("Bode preview failed\n", stderr); return 2; }
    if (!filePreviews(dir)) { std::fputs("Recovery file preview failed\n", stderr); return 2; }
}
