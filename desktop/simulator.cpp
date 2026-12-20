// SPDX-License-Identifier: MPL-2.0
// POSIX and the firmware FAT filesystem both export a DIR typedef. Keep the
// POSIX alias private to system headers in this desktop translation unit.
#define DIR PosixDirectory
#include <dirent.h>
#undef DIR
#include "instrument_navigation.hpp"
#include "arrow_pad.hpp"
#include "signals.hpp"
#include <gtk/gtk.h>
#include <string>
#include <vector>

namespace {
using namespace carl;

struct Button {
    Key key;
    const char *label, *shortcut;
    guint keysym;
    int column, row;
};
constexpr Button Panel[] = {
    {Key::F1, "F1", "F1", GDK_KEY_F1, 0, 0}, {Key::F2, "F2", "F2", GDK_KEY_F2, 1, 0},
    {Key::F3, "F3", "F3", GDK_KEY_F3, 2, 0}, {Key::F4, "F4", "F4", GDK_KEY_F4, 3, 0},
    {Key::Mode, "MODE", "M", GDK_KEY_m, 0, 1}, {Key::Hold, "HOLD / SAVE", "Space", GDK_KEY_space, 1, 1},
    {Key::Range, "AUTO / RANGE", "A", GDK_KEY_a, 0, 2}, {Key::Power, "Relative / Power", "R", GDK_KEY_r, 1, 2},
    {Key::Up, "↑", "Up", GDK_KEY_Up, 3, 1}, {Key::Left, "←", "Left", GDK_KEY_Left, 2, 2},
    {Key::Menu, "MENU", "Enter", GDK_KEY_Return, 3, 2}, {Key::Right, "→", "Right", GDK_KEY_Right, 4, 2},
    {Key::Down, "↓", "Down", GDK_KEY_Down, 3, 3},
};

constexpr uint32_t ScopeClockHz = sim::ClockHz;
constexpr const char *WindowTitle = "CarlOSC · ZT703S simulator";
Scope scope;
Meter meter;
Generator generator(sim::ClockHz);
Display display;
PanelFeedback feedback;
sim::MeterSource meterSource;
sim::ScopeSource scopeSource;
uint16_t pixels[2][Width * Height]{};
unsigned visible = 0;
GtkWidget *window, *lcd, *inputStack, *inputLabel, *input;
std::string savedPath, savedNotice;
uint32_t savedAt;
GtkWidget *buttons[unsigned(Key::Count)]{};
struct Press {
    uint32_t start = 0;
    bool down = false, handled = false;
};
Press pressed[unsigned(Key::Count)]{};
ArrowPad arrows;
unsigned arrowMask = 0;
double meterInputs[unsigned(Function::Other)];
int inputMode = -1;
bool configuring = false;
uint32_t lastSample;
uint32_t nowMs() {
    static const auto start = g_get_monotonic_time();
    return uint32_t((g_get_monotonic_time() - start) / 1000);
}

bool sendMeter(uint8_t command) { meterSource.command(command); return true; }

void syncInput() {
    const auto instrument = currentInstrument(scope, generator);
    const bool meterVisible = instrument == InstrumentScreen::Meter;
    const int mode = meterVisible ? int(meter.selected()) : int(Function::Other) + int(instrument);
    if (mode == inputMode) return;
    inputMode = mode;
    gtk_stack_set_visible_child_name(GTK_STACK(inputStack),
        meterVisible ? "meter" : instrument == InstrumentScreen::Generator ? "generator" : "scope");
    if (!meterVisible) return;
    configuring = true;
    const auto spec = sim::meterInput(meter.selected());
    gtk_label_set_text(GTK_LABEL(inputLabel), spec.label);
    auto *spin = GTK_SPIN_BUTTON(input);
    gtk_spin_button_set_digits(spin, spec.digits);
    gtk_spin_button_set_range(spin, spec.minimum, spec.maximum);
    gtk_spin_button_set_increments(spin, spec.step, spec.step * 10);
    gtk_spin_button_set_value(spin, meterInputs[unsigned(meter.selected())]);
    configuring = false;
}

void openScreenshot(const char *path = nullptr) {
    if (!path) {
        auto *chooser = gtk_file_chooser_dialog_new("Saved screenshots", GTK_WINDOW(window),
            GTK_FILE_CHOOSER_ACTION_OPEN, "_Back", GTK_RESPONSE_CANCEL, "_Open", GTK_RESPONSE_ACCEPT, nullptr);
        if (!savedPath.empty()) gtk_file_chooser_set_filename(GTK_FILE_CHOOSER(chooser), savedPath.c_str());
        auto *filter = gtk_file_filter_new();
        gtk_file_filter_set_name(filter, "PNG screenshots");
        gtk_file_filter_add_mime_type(filter, "image/png");
        gtk_file_chooser_add_filter(GTK_FILE_CHOOSER(chooser), filter);
        if (gtk_dialog_run(GTK_DIALOG(chooser)) == GTK_RESPONSE_ACCEPT) {
            auto *selected = gtk_file_chooser_get_filename(GTK_FILE_CHOOSER(chooser));
            gtk_widget_destroy(chooser);
            openScreenshot(selected);
            g_free(selected);
            return;
        }
        gtk_widget_destroy(chooser);
        return;
    }
    auto *preview = gtk_dialog_new_with_buttons("Screenshot", GTK_WINDOW(window), GTK_DIALOG_MODAL,
                                               "_Back", GTK_RESPONSE_CLOSE, nullptr);
    auto *image = gtk_image_new_from_file(path);
    gtk_container_add(GTK_CONTAINER(gtk_dialog_get_content_area(GTK_DIALOG(preview))), image);
    gtk_widget_show_all(preview);
    gtk_dialog_run(GTK_DIALOG(preview));
    gtk_widget_destroy(preview);
}

void dispatch(Key key, uint32_t held, uint32_t now, unsigned repeats = 0) {
    const auto resetRevision = meter.settingsResetRevision();
    const bool longPress = held >= PanelFeedback::holdDuration(key, meter.powerSettings());
    if (exitMenusOnHold(key, longPress, meter, scope, generator, now)) {
        // Keep the hold separate from the ordinary MENU tap.
    } else if (!scope.active() && !generator.active() && meter.favoriteKey() != Key::Count) {
        meter.key(key, now, repeats);
    } else if (meter.instrumentPicker()) {
        carl::instrumentPickerKey(key, meter, scope, generator, now);
    } else if (meter.rotationMenu()) {
        if (key != Key::Menu) { meter.rotationKey(key); return; }
        const auto row = meter.rotationRow();
        const auto &rotations = meter.rotations();
        if (meter.editingScreens()) {
            const auto target = InstrumentScreen(rotations.screens.order[row]);
            selectInstrument(target, meter, scope, generator, now);
        } else if (!meter.functionLockedByHold(now) && selectInstrument(InstrumentScreen::Meter, scope, generator) &&
                   meter.configureFunction(Function(rotations.functions.order[row]), now)) meter.showReading();
    } else if (settingsResetKey(key, longPress, meter, scope, generator, now)) {
        if (meter.settingsResetRevision() != resetRevision) {
            const auto power = meter.powerSettings();
            const auto ui = meter.uiPreferences();
            meter = Meter{};
            meter.restoreDisplayPreferences(power);
            meter.restoreUiPreferences(ui);
            selectInstrument(InstrumentScreen::Meter, scope, generator);
            meterSource = sim::MeterSource();
            feedback = {};
            display.invalidate();
            inputMode = -1;
        }
        return;
    } else if (instrumentPanelKey(key, longPress, meter, scope, generator, now, repeats)) {
        if (meter.takeScreenCapsRequest()) openScreenshot();
        if (meter.storageFormatRequested()) meter.blockStorageFormat("NO DEVICE STORAGE IN SIMULATOR.");
    } else if (key == Key::Mode && longPress) meter.openInstrumentPicker(currentInstrument(meter, scope, generator));
    else if (key == Key::Mode && meter.instrumentTool() == carl::InstrumentScreen::Meter && (meter.info() || meter.clearHistoryPending()) &&
             !generator.active() && !scope.active()) meter.key(Key::F4, now);
    else if (key == Key::Mode && scope.active() && !generator.active() && !scope.impedanceMode() &&
             (!scope.plotView() || scope.decoderView() || scope.recordOverview() || scope.captureBrowser().active()))
        scope.key(key, 0, now);
    else if (key == Key::Mode) {
        if (cycleInstrument(meter, scope, generator, now)) feedback.instrumentSwitched(now);
    }
    else if (generator.active()) generator.key(key);
    else if (scope.active()) {
        if (key == Key::Range) feedback.scopeRange(scope, held >= 2000);
        else if (longPress && key <= Key::F4 && scope.softkeyHoldAvailable(key)) scope.softkeyHold(key);
        else if (held >= 1000 && key == Key::Menu && scope.decoderDetailAvailable()) scope.openDecoderDetail();
        else feedback.scopeKey(scope, key, repeats, now);
    } else if (longPress && meter.favoriteHoldAvailable(key)) meter.editFavorite(key);
    else if (key == Key::Range) {
        meter.rangeKey(held >= Meter::RangeHoldMs ? RangeGesture::Hold :
                       held < Meter::RangeTapMs ? RangeGesture::TapRelease : RangeGesture::LateRelease, now);
    } else {
        meter.key(key, now, repeats);
        if (meter.takeScreenCapsRequest()) openScreenshot();
    }
}

void saveScreen() {
    // The GTK save dialog keeps processing timer events and live captures.
    std::vector<uint16_t> snapshot(pixels[visible], pixels[visible] + Width * Height);
    auto *dialog = gtk_file_chooser_dialog_new("Save simulator display", GTK_WINDOW(window),
        GTK_FILE_CHOOSER_ACTION_SAVE, "_Cancel", GTK_RESPONSE_CANCEL, "_Save", GTK_RESPONSE_ACCEPT, nullptr);
    gtk_file_chooser_set_current_name(GTK_FILE_CHOOSER(dialog), "CarlOSC.png");
    gtk_file_chooser_set_do_overwrite_confirmation(GTK_FILE_CHOOSER(dialog), TRUE);
    if (gtk_dialog_run(GTK_DIALOG(dialog)) == GTK_RESPONSE_ACCEPT) {
        auto *path = gtk_file_chooser_get_filename(GTK_FILE_CHOOSER(dialog));
        auto *surface = cairo_image_surface_create_for_data(reinterpret_cast<unsigned char *>(snapshot.data()),
            CAIRO_FORMAT_RGB16_565, Width, Height, Width * 2);
        const auto status = cairo_surface_write_to_png(surface, path);
        cairo_surface_destroy(surface);
        if (status != CAIRO_STATUS_SUCCESS) {
            auto *error = gtk_message_dialog_new(GTK_WINDOW(dialog), GTK_DIALOG_MODAL, GTK_MESSAGE_ERROR,
                GTK_BUTTONS_CLOSE, "Could not save %s: %s", path, cairo_status_to_string(status));
            gtk_dialog_run(GTK_DIALOG(error));
            gtk_widget_destroy(error);
        } else {
            savedPath = path;
            auto *base = g_path_get_basename(path);
            savedNotice = std::string("SAVED ") + base;
            g_free(base);
            savedAt = nowMs();
        }
        g_free(path);
    }
    gtk_widget_destroy(dialog);
}

void pollArrows(uint32_t now) {
    const bool setup = sharedSetupVisible(meter, scope, &generator);
    const bool scopeVisible = scope.active() && !generator.active() && !meter.rotationMenu() && !setup;
    unsigned repeatable = 0;
    if (meter.favoriteKey() != Key::Count || scopeVisible || meter.rotationMenu() || meter.holdSetup() ||
        meter.powerSetup() || meter.logSetup()) repeatable = ArrowPad::Mask;
    else if (meter.info() && (!generator.active() || setup)) {
        repeatable = ArrowPad::Vertical;
        if (meter.repeatTemperatureArrow()) repeatable |= ArrowPad::Horizontal;
    }
    repeatable |= generatorRepeatingArrows(meter, scope, generator);
    const auto action = arrows.poll(arrowMask, repeatable, now);
    if (action.toggleOutdoor) meter.toggleOutdoorMode(now);
    else if (action.key != Key::Count) dispatch(action.key, 0, now, action.repeats);
}

void contact(Key key, bool down) {
    auto &p = pressed[unsigned(key)];
    if (p.down == down) return;
    const uint32_t now = nowMs();
    auto *style = gtk_widget_get_style_context(buttons[unsigned(key)]);
    if (key >= Key::Up && key <= Key::Right) {
        p.down = down;
        if (down) {
            arrowMask |= ArrowPad::bit(key);
            gtk_style_context_add_class(style, "held");
        } else {
            arrowMask &= ~ArrowPad::bit(key);
            gtk_style_context_remove_class(style, "held");
        }
        pollArrows(now);
        return;
    }
    if (down) {
        p = {now, true, false};
        gtk_style_context_add_class(style, "held");
        if (meter.favoriteKey() != Key::Count && key != Key::Power && key != Key::Menu && key < Key::Up) {
            dispatch(key, 0, now);
            p.handled = true;
            return;
        }
        if (key == Key::Range && !scope.active() && !generator.active() && !meter.rotationMenu()) {
            meter.rangeKey(RangeGesture::Press, now);
            meter.service(now, sendMeter);
        }
    } else {
        p.down = false;
        gtk_style_context_remove_class(style, "held");
        if (p.handled) return;
        const uint32_t duration = now - p.start;
        if (key == Key::Power) {
            const auto step = PowerHold::progress(duration, meter.powerSettings().powerHoldMs());
            if (!step) dispatch(key, duration, now);
        }
        else if (key == Key::Hold && duration >= 700) saveScreen();
        else dispatch(key, duration, now);
    }
}

gboolean keyboard(GtkWidget *, GdkEventKey *event, gpointer) {
    const bool down = event->type == GDK_KEY_PRESS;
    auto *focus = gtk_window_get_focus(GTK_WINDOW(window));
    if (GTK_IS_SPIN_BUTTON(focus)) {
        if (event->keyval == GDK_KEY_Escape || event->keyval == GDK_KEY_Return) {
            if (down) {
                gtk_spin_button_update(GTK_SPIN_BUTTON(focus));
                gtk_widget_grab_focus(lcd);
            }
            return TRUE;
        }
        return FALSE;
    }
    for (const auto &button : Panel) {
        if (button.keysym != gdk_keyval_to_lower(event->keyval)) continue;
        contact(button.key, down);
        return TRUE;
    }
    return FALSE;
}

gboolean tick(gpointer) {
    uint32_t now = nowMs();
    auto &range = pressed[unsigned(Key::Range)];
    if (range.down && !range.handled && now - range.start >= Meter::RangeHoldMs &&
        !generator.active() && !meter.rotationMenu()) {
        range.handled = true;
        dispatch(Key::Range, Meter::RangeHoldMs, now);
    }
    HoldPrompt holdPrompt;
    for (auto key : {Key::F1, Key::F2, Key::F3, Key::F4, Key::Mode, Key::Menu}) {
        auto &button = pressed[unsigned(key)];
        if (!button.down || button.handled) continue;
        const auto *action = panelHoldAction(key, meter, scope, generator);
        if (!action) continue;
        const auto elapsed = now - button.start;
        const auto duration = PanelFeedback::holdDuration(key, meter.powerSettings());
        if (elapsed >= duration && key != Key::Mode) {
            button.handled = true;
            dispatch(key, elapsed, now);
        } else if (!holdPrompt) holdPrompt = HoldPrompt::preview(key, action, elapsed, duration);
    }
    const bool sharedSetup = sharedSetupVisible(meter, scope, &generator);
    const bool scopeVisible = scope.active() && !generator.active() && !meter.rotationMenu() && !sharedSetup;
    pollArrows(now);
    auto &power = pressed[unsigned(Key::Power)];
    const unsigned powerStep = power.down ? PowerHold::progress(now - power.start, meter.powerSettings().powerHoldMs()) : 0;
    if (powerStep == PowerHold::Steps) { gtk_widget_destroy(window); return G_SOURCE_REMOVE; }
    syncInput();
    meter.setActive((!generator.active() && !scope.active()) || sharedSetup);
    if (!generator.active() && scope.active()) {
        scope.serviceSweep(generator, now);
        scopeSource.advance(scope, now, ScopeClockHz);
        scope.serviceTransfer();
    }
    if (now - lastSample >= 100) {
        lastSample = now;
        meter.receive(meterSource.sample(meter.selected(), meterInputs[unsigned(meter.selected())]), now);
    }
    meter.service(now, sendMeter);
    const unsigned back = visible ^ 1;
    const char *notice = feedback.scopeHint(scope, scopeVisible, now);
    if (!notice && !meter.rotationMenu()) notice = feedback.instrumentTip(now);
    if (const auto *outdoor = meter.outdoorNotice(now)) notice = outdoor;
    if (!savedNotice.empty() && now - savedAt < 4000) notice = savedNotice.c_str();
    if (display.update(pixels[back], back, meter, scope, now, &generator, nullptr,
                       PowerWarning::None, BatteryState{3920, 65, true}, notice, powerStep, {}, generator.referenceActive(scope.active() && !scope.generatorSweep()),
                       false, false, false, holdPrompt)) {
        visible = back;
        gtk_widget_queue_draw(lcd);
    }
    static bool testingDim = false;
    if (testingDim != meter.dimTest(now)) {
        testingDim = meter.dimTest(now);
        gtk_widget_queue_draw(lcd);
    }
    return G_SOURCE_CONTINUE;
}

gboolean drawLcd(GtkWidget *area, cairo_t *cr, gpointer) {
    const double w = gtk_widget_get_allocated_width(area), h = gtk_widget_get_allocated_height(area);
    const double scale = std::min(w / Width, h / Height);
    cairo_set_source_rgb(cr, .025, .03, .04);
    cairo_paint(cr);
    cairo_translate(cr, (w - Width * scale) / 2, (h - Height * scale) / 2);
    cairo_scale(cr, scale, scale);
    auto *surface = cairo_image_surface_create_for_data(reinterpret_cast<unsigned char *>(pixels[visible]),
        CAIRO_FORMAT_RGB16_565, Width, Height, Width * 2);
    cairo_set_source_surface(cr, surface, 0, 0);
    cairo_pattern_set_filter(cairo_get_source(cr), CAIRO_FILTER_NEAREST);
    cairo_rectangle(cr, 0, 0, Width, Height);
    cairo_fill(cr);
    if (meter.dimTest(nowMs())) {
        const auto settings = meter.displayPowerSettings();
        const double dim = 1.0 - double(settings.dimmedBrightness()) / settings.brightness;
        cairo_set_source_rgba(cr, 0, 0, 0, std::clamp(dim, 0.0, 1.0));
        cairo_rectangle(cr, 0, 0, Width, Height);
        cairo_fill(cr);
    }
    cairo_surface_destroy(surface);
    return FALSE;
}

void buildPanel(GtkWidget *box) {
    auto *soft = gtk_grid_new(), *pad = gtk_grid_new();
    for (auto *grid : {soft, pad}) {
        gtk_grid_set_column_homogeneous(GTK_GRID(grid), TRUE);
        gtk_grid_set_column_spacing(GTK_GRID(grid), 6);
        gtk_grid_set_row_spacing(GTK_GRID(grid), 4);
        gtk_box_pack_start(GTK_BOX(box), grid, FALSE, FALSE, 0);
    }
    for (const auto &b : Panel) {
        auto *button = gtk_button_new_with_label(b.label);
        buttons[unsigned(b.key)] = button;
        gtk_widget_set_can_focus(button, FALSE);
        std::string hint = std::string(b.label) + "  ·  " + b.shortcut;
        if (b.key == Key::Mode) hint += "\nTap to switch instruments. Hold to open the instrument picker.";
        if (b.key == Key::Hold) hint += "\nTap to hold. Hold 0.7 s and release to save the display.";
        gtk_widget_set_tooltip_text(button, hint.c_str());
        const auto key = GUINT_TO_POINTER(unsigned(b.key));
        g_signal_connect(button, "pressed", G_CALLBACK(+[](GtkButton *, gpointer k) {
            gtk_widget_grab_focus(lcd);
            contact(Key(GPOINTER_TO_UINT(k)), true);
        }), key);
        g_signal_connect(button, "released", G_CALLBACK(+[](GtkButton *, gpointer k) {
            contact(Key(GPOINTER_TO_UINT(k)), false);
        }), key);
        gtk_grid_attach(GTK_GRID(b.row ? pad : soft), button, b.column, b.row ? b.row - 1 : 0, 1, 1);
    }
}
}

int main(int argc, char **argv) {
    scope.configureAutoRecordDepth(ScopePreferences::DefaultExtraHistory);
    gtk_init(&argc, &argv);
    g_object_set(gtk_settings_get_default(), "gtk-application-prefer-dark-theme", TRUE, nullptr);
    auto *css = gtk_css_provider_new();
    gtk_css_provider_load_from_data(css, "button.held { background: #286583; color: white; }", -1, nullptr);
    gtk_style_context_add_provider_for_screen(gdk_screen_get_default(), GTK_STYLE_PROVIDER(css),
                                              GTK_STYLE_PROVIDER_PRIORITY_APPLICATION);
    g_object_unref(css);
    window = gtk_window_new(GTK_WINDOW_TOPLEVEL);
    gtk_window_set_title(GTK_WINDOW(window), WindowTitle);
    gtk_window_set_default_size(GTK_WINDOW(window), 664, 716);
    gtk_container_set_border_width(GTK_CONTAINER(window), 12);
    auto *box = gtk_box_new(GTK_ORIENTATION_VERTICAL, 6);
    gtk_container_add(GTK_CONTAINER(window), box);
    lcd = gtk_drawing_area_new();
    gtk_widget_set_can_focus(lcd, TRUE);
    gtk_widget_set_size_request(lcd, Width, Height);
    gtk_box_pack_start(GTK_BOX(box), lcd, TRUE, TRUE, 0);
    g_signal_connect(lcd, "draw", G_CALLBACK(drawLcd), nullptr);
    buildPanel(box);
    inputStack = gtk_stack_new();
    gtk_stack_set_homogeneous(GTK_STACK(inputStack), TRUE);
    gtk_box_pack_start(GTK_BOX(box), inputStack, FALSE, FALSE, 0);
    auto *inputRow = gtk_box_new(GTK_ORIENTATION_HORIZONTAL, 10);
    gtk_widget_set_valign(inputRow, GTK_ALIGN_END);
    inputLabel = gtk_label_new("");
    input = gtk_spin_button_new_with_range(-1100, 1100, .1);
    gtk_box_pack_start(GTK_BOX(inputRow), inputLabel, FALSE, FALSE, 0);
    gtk_box_pack_start(GTK_BOX(inputRow), input, FALSE, FALSE, 0);
    gtk_stack_add_named(GTK_STACK(inputStack), inputRow, "meter");
    g_signal_connect(input, "value-changed", G_CALLBACK(+[](GtkSpinButton *spin, gpointer) {
        if (configuring) return;
        meterInputs[unsigned(meter.selected())] = gtk_spin_button_get_value(spin);
    }), nullptr);
    auto *scopeInputs = gtk_grid_new();
    gtk_grid_set_row_spacing(GTK_GRID(scopeInputs), 4);
    gtk_grid_set_column_spacing(GTK_GRID(scopeInputs), 8);
    gtk_stack_add_named(GTK_STACK(inputStack), scopeInputs, "scope");
    gtk_stack_add_named(GTK_STACK(inputStack), gtk_box_new(GTK_ORIENTATION_VERTICAL, 0), "generator");
    constexpr const char *names[]{"Frequency (Hz)", "Amplitude (V peak)", "Offset (V)"};
    for (unsigned col = 0; col < 3; ++col)
        gtk_grid_attach(GTK_GRID(scopeInputs), gtk_label_new(names[col]), col + 1, 0, 1, 1);
    for (unsigned ch = 0; ch < 2; ++ch) {
        gtk_grid_attach(GTK_GRID(scopeInputs), gtk_label_new(ch == 0 ? "CH1 Sine" : "CH2 Square"), 0, ch + 1, 1, 1);
        for (unsigned col = 0; col < 3; ++col) {
            auto *spin = gtk_spin_button_new_with_range(col == 2 ? -80 : col == 0 ? 1 : 0, col == 0 ? 100000 : 80,
                                                       col == 0 ? 100 : .1);
            gtk_spin_button_set_value(GTK_SPIN_BUTTON(spin), scopeSource.inputs[ch][col]);
            gtk_grid_attach(GTK_GRID(scopeInputs), spin, col + 1, ch + 1, 1, 1);
            g_signal_connect(spin, "value-changed", G_CALLBACK(+[](GtkSpinButton *control, gpointer data) {
                *static_cast<double *>(data) = gtk_spin_button_get_value(control);
            }), &scopeSource.inputs[ch][col]);
        }
    }
    g_signal_connect(window, "key-press-event", G_CALLBACK(keyboard), nullptr);
    g_signal_connect(window, "key-release-event", G_CALLBACK(keyboard), nullptr);
    g_signal_connect(window, "focus-out-event", G_CALLBACK(+[](GtkWidget *, GdkEventFocus *, gpointer) -> gboolean {
        arrows = {};
        arrowMask = 0;
        for (const auto &b : Panel) {
            pressed[unsigned(b.key)] = {};
            gtk_style_context_remove_class(gtk_widget_get_style_context(buttons[unsigned(b.key)]), "held");
        }
        return FALSE;
    }), nullptr);
    g_signal_connect(window, "destroy", G_CALLBACK(gtk_main_quit), nullptr);
    for (unsigned i = 0; i < unsigned(Function::Other); ++i) meterInputs[i] = sim::meterInput(Function(i)).initial;
    scope.setAdcGains(120, 120);
    scope.allowSerialExport(true);
    gtk_widget_show_all(window);
    gtk_widget_grab_focus(lcd);
    lastSample = nowMs() - 100;
    tick(nullptr);
    g_timeout_add(25, tick, nullptr);
    gtk_main();
}
