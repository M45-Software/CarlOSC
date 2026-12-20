// SPDX-License-Identifier: MPL-2.0
#include "screen.hpp"
#include "help.hpp"
#include "version.hpp"
#include "instrument_navigation.hpp"
#include "screenshot_viewer.hpp"
#include "meter_log_view.hpp"
#include "meter_session.hpp"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <new>
#include <type_traits>

namespace carl {
namespace {
constexpr uint16_t color(unsigned r, unsigned g, unsigned b) {
    return uint16_t((r >> 3) << 11 | (g >> 2) << 5 | b >> 3);
}
constexpr uint16_t shade565(uint16_t ink, uint16_t paper, unsigned coverage) {
    const auto pack = [](uint16_t rgb) {
        return (uint32_t(rgb & 0xf800) << 9) | (uint32_t(rgb & 0x07e0) << 5) | (rgb & 31);
    };
    // Divide three ten-bit lanes by 15 with the same round-to-nearest bias.
    // The largest intermediate value is 1015, so no lane can carry into its neighbor.
    constexpr uint32_t Lane = (1u << 20) | (1u << 10) | 1u;
    auto lanes = pack(ink) * coverage + pack(paper) * (15 - coverage) + 8 * Lane;
    lanes += (lanes >> 4) & (63 * Lane);
    lanes += (lanes >> 8) & (3 * Lane);
    lanes >>= 4;
    return uint16_t(((lanes & (31u << 20)) >> 9) | ((lanes & (63u << 10)) >> 5) | (lanes & 31));
}

// Round the square-light blend to the nearest component code. The midpoint
// between codes n and n + 1 is (n + .5)^2. Folding that quarter into the
// integer division maps the threshold to n * (n + 1) + 1.
constexpr auto LightCodeSeeds = [] {
    std::array<uint8_t, 64 + (64 * 64) / 16> seeds{};
    unsigned code = 0;
    for (unsigned i = 0; i < 64; ++i) {
        if (i > code * (code + 1)) ++code;
        seeds[i] = uint8_t(code);
    }
    code = 0;
    for (unsigned i = 0; i < (64 * 64) / 16; ++i) {
        while (i * 16 > code * (code + 1)) ++code;
        seeds[i + 64] = uint8_t(code);
    }
    return seeds;
}();

constexpr unsigned lightCode(unsigned light) {
    if (light < 64) return LightCodeSeeds[light];
    // Above 64, consecutive thresholds are more than 16 units apart.
    const unsigned seed = LightCodeSeeds[64 + light / 16];
    return seed + unsigned(light > seed * (seed + 1));
}

static_assert([] {
    unsigned code = 0;
    for (unsigned light = 0; light <= 63 * 63; ++light) {
        if (light > code * (code + 1)) ++code;
        if (lightCode(light) != code) return false;
    }
    return true;
}());

constexpr uint16_t waveformShade(uint16_t ink, uint16_t paper, unsigned coverage) {
    if (!coverage || ink == paper) return paper;
    if (coverage == 15) return ink;
    const auto component = [=](unsigned shift, unsigned mask) {
        const unsigned a = (ink >> shift) & mask, b = (paper >> shift) & mask;
        const unsigned weightedSquares = coverage * a * a + (15 - coverage) * b * b;
        return lightCode((weightedSquares + 11) / 15) << shift;
    };
    return uint16_t(component(11, 31) | component(5, 63) | component(0, 31));
}

constexpr uint16_t Background = 0, Panel = Background;
constexpr auto Border = color(47, 65, 79);
constexpr auto Ink = color(235, 243, 246), Muted = color(159, 181, 197);
constexpr auto Green = color(93, 232, 170), Blue = color(115, 197, 255), Yellow = color(255, 197, 89);
constexpr auto Orange = color(255, 156, 52);
constexpr auto EstimateRed = color(255, 121, 111);
constexpr auto AmberReading = color(255, 192, 64), Silver = color(192, 192, 192), Gray = color(134, 144, 151);
constexpr auto ControlHint = color(198, 150, 255);
constexpr auto Cyan = color(0, 224, 229), White = color(241, 246, 248);
constexpr uint16_t LightPaper = color(228, 238, 239);
using ThemeInks = std::array<uint16_t, 16>;
struct ThemePalette {
    ThemeInks inks{};
    uint16_t alternateRow = 0, panel = 0, focus = 0;
};
constexpr uint16_t rgb565(uint32_t rgb) {
    return color(rgb >> 16, (rgb >> 8) & 255, rgb & 255);
}
constexpr ThemePalette palette(const uint32_t (&colors)[16], uint32_t alternateRow, uint32_t panel = 0, uint32_t focus = 0) {
    ThemePalette result{};
    for (unsigned i = 0; i < result.inks.size(); ++i) result.inks[i] = rgb565(colors[i]);
    result.alternateRow = rgb565(alternateRow);
    result.panel = rgb565(panel);
    result.focus = rgb565(focus);
    return result;
}
// Rows use the same semantic inks as Dark. Panel and focus are optional overrides.
constexpr ThemePalette Themes[]{
    {{Background, Ink, Muted, Border,
      Green, Blue, Yellow, EstimateRed,
      AmberReading, Gray, Silver, White,
      Orange, Cyan, ControlHint, color(238, 129, 150)}, rgb565(0x10161c)},
    palette({0xe4eeef, 0x16242b, 0x3e535e, 0x859aa2,   // Light
             0x00772e, 0x0045ce, 0x8c5d00, 0xac241e,
             0x8b3e01, 0x425159, 0x2d3c44, 0x16242b,
             0xc13700, 0x006983, 0x6721b8, 0xac0075}, 0xd2e0e2),
    palette({0x28333c, 0xcbd5d3, 0x97abb4, 0x546875,   // Slate
             0x84c3a3, 0x8eb8d6, 0xdcc082, 0xe5958a,
             0xd4b077, 0x8e9ea4, 0xb1bec2, 0xd1dbd8,
             0xd8a070, 0x81c4c4, 0xbaa7d4, 0xd39db4}, 0x333f49),
    {}, // Custom resolves to its base.
    palette({0x080c18, 0xc5eff2, 0xaac5d3, 0x405c70,   // Graphite
             0x74dfb3, 0x67e0ee, 0xeadab5, 0xff8989,
             0xfabc81, 0x94adb9, 0xc0d4dc, 0xe3f8f9,
             0xe2c9b8, 0x73e7df, 0xb4d8e9, 0xf0a2c2}, 0x142336, 0x101c29, 0xff9058),
    palette({0x086974, 0xe3ffff, 0xc1e7e8, 0x073842,   // Teal CRT
             0xb6ffe1, 0xe1ffff, 0xffe294, 0xffccbd,
             0xffe0a7, 0xb6dcdd, 0xd4eded, 0xf3ffff,
             0xffdfbf, 0x9ef9ff, 0xcae8fa, 0xffc8df}, 0x095760, 0x0b5360, 0xf1ffff),
    palette({0xdae3c6, 0x202e23, 0x435448, 0x839477,   // Pocket LCD
             0x25613e, 0x263f76, 0x803a18, 0x942738,
             0x77400d, 0x4f5d4d, 0x3c4e44, 0x16251c,
             0x714025, 0x185a5d, 0x583f65, 0x783d5c}, 0xcbd6b9, 0xcdd6bb, 0x36582b),
    palette({0x0a0c0e, 0xffca76, 0xc9bda9, 0x53575a,   // Amber CRT Dark
             0x9fd3a2, 0xffa332, 0xffeeca, 0xff8882,
             0xffbd59, 0xb79b7e, 0xdec2a1, 0xffefd7,
             0xf0ab8e, 0x89d6cb, 0xe8c9a5, 0xf7a8c2}, 0x211b16, 0x191c20, 0xffd887),
    palette({0xf3f5f4, 0x885000, 0x555b60, 0x929b9e,   // Amber CRT Light
             0x315d3a, 0x955100, 0x353f49, 0x9b2336,
             0x704000, 0x695946, 0x554330, 0x301d09,
             0x793751, 0x215b62, 0x5e445e, 0x813d61}, 0xe3e8e8, 0xe1e5e6, 0x703e00),
    palette({0x081b20, 0x91ffe5, 0x93c6be, 0x406a6c,   // VFD
             0xadf5b9, 0x6fffe4, 0xffbc68, 0xff9485,
             0xf4d491, 0x85aaa9, 0xbcdfd8, 0xd6fff3,
             0xf8b29a, 0x7be4ff, 0xaed8ef, 0xe4aed6}, 0x132d31, 0x10292e, 0xbcfff0),
    palette({0x122d71, 0xf1f4ff, 0xc0d3ef, 0x5879a9,   // Blue LCD
             0x9ae9c2, 0xf6faff, 0xffdd69, 0xffa29c,
             0xffc47b, 0xadbfdf, 0xd2e1f7, 0xffffff,
             0xffbeab, 0x93edfc, 0xc7dcff, 0xfcb1dc}, 0x203a80, 0x1d3e85, 0xe5efff),
    palette({0x20090c, 0xff654e, 0xd8a59d, 0x79454a,   // Red LED
             0xff8d73, 0xff735a, 0xffe3db, 0xffe59c,
             0xffb276, 0xc39893, 0xe6c2bc, 0xfff0eb,
             0xf3beca, 0xa8d8d7, 0xf1c6b4, 0xf6a6c8}, 0x321119, 0x331317, 0xffad99),
    palette({0x0e1016, 0xff873d, 0xc6bbc9, 0x536074,   // Nixie
             0xffb476, 0xff8135, 0xffd5ab, 0xff9e9c,
             0xffac55, 0xb1a6b7, 0xe0d4cc, 0xffead9,
             0xf7b1ae, 0x92dbef, 0xc6b4ee, 0xecacd5}, 0x211c24, 0x1b1c25, 0xffb379),
};
static_assert(std::size(Themes) == unsigned(UiTheme::Count));
constexpr const auto &DarkInks = Themes[unsigned(UiTheme::Dark)].inks;
constexpr const auto &LightInks = Themes[unsigned(UiTheme::Light)].inks;

// Index both the source RGB565 colors and the already resolved colors used by the scope palette.
struct LightColorEntry { uint16_t ink; uint8_t index; };
constexpr unsigned LightColorSlots = 64;
constexpr unsigned lightColorSlot(uint16_t ink) {
    return (ink ^ (ink >> 6) ^ (ink >> 12)) & (LightColorSlots - 1);
}
constexpr auto lightColorEntries = [] {
    std::array<LightColorEntry, LightColorSlots> entries{};
    for (unsigned i = 0; i < 2 * DarkInks.size(); ++i) {
        const unsigned index = i % DarkInks.size();
        const auto ink = i < DarkInks.size() ? DarkInks[index] : LightInks[index];
        auto slot = lightColorSlot(ink);
        while (entries[slot].index && entries[slot].ink != ink) slot = (slot + 1) & (LightColorSlots - 1);
        if (!entries[slot].index) entries[slot] = {ink, uint8_t(index + 1)};
    }
    return entries;
}();
static_assert(2 * DarkInks.size() < LightColorSlots);

unsigned lightColorIndex(uint16_t ink) {
    auto slot = lightColorSlot(ink);
    while (lightColorEntries[slot].index) {
        if (lightColorEntries[slot].ink == ink) return lightColorEntries[slot].index;
        slot = (slot + 1) & (LightColorSlots - 1);
    }
    return 0;
}

// Firmware and simulator render synchronously. Nested preview helpers inherit the active palette.
struct UiSwatch { const char *name; uint16_t ink; };
constexpr UiSwatch UiSwatches[]{
    {"THEME", 0}, {"NEUTRAL", Ink}, {"BLUE", Blue}, {"GREEN", Green}, {"CYAN", Cyan},
    {"YELLOW", Yellow}, {"ORANGE", Orange}, {"LAVENDER", ControlHint}, {"PINK", color(238, 129, 150)}, {"RED", EstimateRed}
};
static_assert(std::size(UiSwatches) == UiColors::Choices);
constexpr UiSwatch ScopeBadgeSwatches[]{
    {"THEME", 0}, {"YELLOW", Yellow}, {"GREEN", Green}, {"BLUE", Blue},
    {"ORANGE", Orange}, {"LAVENDER", ControlHint}, {"RED", EstimateRed}, {"NEUTRAL", Ink}
};
constexpr const char *ThemeRgbLabels[]{
    "BACKGROUND", "ALTERNATE ROW", "CH1", "CH2", "BORDERS", "SECONDARY TEXT", "HOLD ACTION FILL"
};
static_assert(std::size(ThemeRgbLabels) == unsigned(ThemeRgbColor::Count));
constexpr const char *ScopeBadgeLabels[] = {"WAIT", "TRIG", "AUTO", "HOLD", "ROLL"};
constexpr uint16_t ScopeBadgeDefaults[] = {Yellow, Green, Muted, Orange, Blue};
static_assert(std::size(ScopeBadgeSwatches) == UiColors::BadgeChoices &&
              std::size(ScopeBadgeLabels) == unsigned(ScopeBadgeColor::Count) &&
              std::size(ScopeBadgeDefaults) == unsigned(ScopeBadgeColor::Count));
UiColors renderingColors{};
UiTheme renderingTheme = DefaultUiTheme;
bool lightBackground(uint16_t rgb) {
    const unsigned r = (rgb >> 11) * 2, g = (rgb >> 5) & 63, b = (rgb & 31) * 2;
    return 54 * r * r + 183 * g * g + 19 * b * b >= 256 * 28 * 28;
}
UiTheme inkTheme(UiColors colors) {
    const auto base = colors.palette();
    if (!colors.hasBackground()) return base;
    const bool light = lightBackground(uint16_t(colors.background));
    if (light == lightBackground(Themes[unsigned(base)].inks[0])) return base;
    return light ? UiTheme::Light : UiTheme::Dark;
}
uint16_t roleInk(UiRole role, uint16_t fallback) {
    const unsigned choice = renderingColors.choice(role);
    if (renderingColors.custom() && choice) return UiSwatches[choice].ink;
    const auto &base = Themes[unsigned(renderingTheme)];
    return role == UiRole::Highlight && base.focus ? base.focus : fallback;
}
uint16_t scopeBadgeInk(ScopeBadgeColor badge, uint16_t fallback) {
    const unsigned choice = renderingColors.custom() ? renderingColors.badgeChoice(badge) : 0;
    return choice ? ScopeBadgeSwatches[choice].ink : fallback;
}
uint16_t helpInk(uint16_t fallback = ControlHint) { return roleInk(UiRole::Help, fallback); }
uint16_t importantInk(uint16_t fallback = EstimateRed) { return roleInk(UiRole::Important, fallback); }
uint16_t backInk() { return roleInk(UiRole::Back, Orange); }
uint16_t highlightInk(uint16_t fallback = Green) { return roleInk(UiRole::Highlight, fallback); }
uint16_t defaultInk() { return roleInk(UiRole::Default, Ink); }

uint16_t actionInk(const char *action, uint16_t fallback) {
    if (!std::strcmp(action, "BACK") || !std::strcmp(action, "EXIT") || !std::strcmp(action, "CANCEL"))
        return backInk();
    return fallback;
}

bool renderingLight = false;
bool renderingAlternatingRows = true;
struct RenderTheme {
    explicit RenderTheme(UiColors colors, bool alternatingRows = true)
        : previous(renderingTheme), previousColors(renderingColors), previousRows(renderingAlternatingRows) {
        renderingAlternatingRows = alternatingRows;
        renderingColors = colors;
        renderingTheme = inkTheme(colors);
        renderingLight = renderingTheme == UiTheme::Light;
    }
    ~RenderTheme() {
        renderingTheme = previous;
        renderingLight = previous == UiTheme::Light;
        renderingColors = previousColors;
        renderingAlternatingRows = previousRows;
    }
    UiTheme previous;
    UiColors previousColors;
    bool previousRows;
};

uint16_t uiInk(uint16_t ink) {
    if (ink == Background && renderingColors.hasBackground()) return uint16_t(renderingColors.background);
    if (renderingColors.custom() && (ink == Border || ink == Muted)) {
        const auto rgb = renderingColors.rgbOverride(ink == Border ? ThemeRgbColor::Border : ThemeRgbColor::Secondary);
        if (rgb != UiColors::InheritedBackground) return uint16_t(rgb);
    }
    const auto theme = renderingTheme;
    if (theme != UiTheme::Dark) {
        if (const auto index = lightColorIndex(ink)) return Themes[unsigned(theme)].inks[index - 1];
    }
    return ink;
}

using PixelPair [[gnu::may_alias]] = uint32_t;

#if defined(__ARM_ARCH_7EM__)
[[gnu::noinline]] void fillWide(PixelPair *first, PixelPair *end, uint32_t value) {
    asm volatile("mov r2, %[value]\n\t"
                 "mov r3, %[value]\n\t"
                 "mov r4, %[value]\n\t"
                 "mov r5, %[value]\n\t"
                 "mov r6, %[value]\n\t"
                 "mov r7, %[value]\n\t"
                 "mov r8, %[value]\n\t"
                 "mov r9, %[value]\n\t"
                 "1: stmia %[first]!, {r2-r9}\n\t"
                 "cmp %[first], %[end]\n\t"
                 "bne 1b"
                 : [first] "+&r"(first)
                 : [value] "r"(value), [end] "r"(end)
                 : "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "cc", "memory");
}
#endif

// RGB565 rows and framebuffers are usually word aligned. Keep the halfword edges
// for callers whose plot or panel begins on an odd pixel.
[[gnu::noinline]] void fillPixels(uint16_t *pixels, unsigned count, uint16_t color, unsigned rows = 1) {
    static_assert(Width % 2 == 0, "The leading halfword is the same on each row");
    if (!count) return;
    const unsigned leading = (reinterpret_cast<uintptr_t>(pixels) & 2) != 0;
    const uint32_t value = uint32_t(color) * 0x10001;
    const auto words = (count - leading) / 2;
    const bool trailing = (count - leading) & 1;
    for (unsigned row = 0; row < rows; ++row) {
        auto *const first = pixels + row * Width;
        if (leading) *first = color;
        auto *pairs = reinterpret_cast<PixelPair *>(first + leading);
        auto *const bulkEnd = pairs + (words & ~3u);
        auto *const end = pairs + words;
#if defined(__ARM_ARCH_7EM__)
        if (words >= 32) {
            // The leading halfword above aligns these multiple stores.
            auto *const wideEnd = pairs + (words & ~7u);
            fillWide(pairs, wideEnd, value);
            pairs = wideEnd;
        }
#endif
        for (; pairs != bulkEnd; pairs += 4) pairs[0] = pairs[1] = pairs[2] = pairs[3] = value;
        std::fill(pairs, end, value);
        if (trailing) first[count - 1] = color;
    }
}

constexpr MeterAppearance HybridMeter{
    MeterAppearance::AllColors,
    {Background, AmberReading, AmberReading, White, White, White, White, color(255, 155, 62), Gray,
     Silver, Silver, Silver, Gray, Silver, color(121, 199, 255), Gray, AmberReading, Cyan, Gray, Silver, Cyan},
    uint8_t(MeterAppearance::lineBit(MeterColor::Needle))
};
using PlotColor = Scope::PlotColor;
using PlotOverrides = ScopePreferences::PlotOverrides;

struct MaskGlyph {
    char value;
    int8_t x, y;
    uint8_t width, height;
    uint16_t offset;
};

struct FontRom {
    static constexpr unsigned First = 32, Limit = 127;
    template <unsigned Size>
    constexpr FontRom(const MaskGlyph (&glyphTable)[Size], const uint8_t *pixels)
        : glyphs(glyphTable), coverage(pixels) {
        static_assert(Size < 256);
        for (unsigned i = 0; i < Size; ++i) index[unsigned(glyphTable[i].value) - First] = uint8_t(i + 1);
        // Missing lowercase labels share their native capital. Unit glyphs keep their own entry.
        for (unsigned ch = 'a'; ch <= 'z'; ++ch)
            if (!index[ch - First]) index[ch - First] = index[ch - 'a' + 'A' - First];
    }

    const MaskGlyph *glyphs;
    const uint8_t *coverage;
    uint8_t index[Limit - First]{};

    const MaskGlyph *find(char value) const {
        const unsigned slot = unsigned(value) - First;
        const unsigned entry = slot < sizeof index ? index[slot] : 0;
        return entry ? glyphs + (entry - 1) : nullptr;
    }
};

#include "text_rom.inc"

struct TextShades {
    uint16_t values[16]{};

    constexpr TextShades(uint16_t ink = 0, uint16_t paper = 0) {
        for (unsigned i = 1; i < 16; ++i) values[i] = shade565(ink, paper, i);
    }
};

struct TextShadeEntry {
    uint32_t key = 0;
    TextShades shades;
};

#if defined(__ARM_ARCH_7EM__)
__attribute__((section(".cpu_itcm"))) TextShadeEntry textShadeCache[16]{};
#else
thread_local TextShadeEntry textShadeCache[16]{};
#endif

const TextShades &textShadeRamp(uint16_t ink, uint16_t paper) {
    const uint32_t key = (uint32_t(ink) << 16) | paper;
    // Mix both colors before selecting a slot. A zero-initialized slot is black on black.
    const unsigned slot = ((key ^ (key >> 16)) * 2654435761u) >> 28;
    auto &entry = textShadeCache[slot];
    if (entry.key != key) {
        entry.shades = TextShades(ink, paper);
        entry.key = key;
    }
    return entry.shades;
}

constexpr TextShades textShades[] = {
    TextShades(Ink), TextShades(Muted), TextShades(Green),
    TextShades(Blue), TextShades(Yellow), TextShades(EstimateRed),
};
constexpr auto lightTextShades = [] {
    std::array<TextShades, DarkInks.size()> shades{};
    for (unsigned i = 0; i < shades.size(); ++i) shades[i] = TextShades(LightInks[i], LightPaper);
    return shades;
}();

const uint16_t *shadesFor(uint16_t ink) {
    for (const auto &shades : textShades)
        if (shades.values[15] == ink) return shades.values;
    return nullptr;
}

const FontRom *fontForScale(int scale) {
    switch (scale) {
    case 1: return &Rom1;
    case 2: return &Rom2;
    case 3: return &Rom3;
    default: return nullptr;
    }
}

int width(const char *s, int scale) {
    int total = 0;
    while (*s) total += (*s++ == '.' ? 3 : 6) * scale;
    return total ? total - scale : 0;
}

template<size_t N>
const char *withSignCell(const char *value, char (&aligned)[N]) {
    const unsigned prefix = *value == '<' || *value == '>' || *value == '?';
    if (value[prefix] < '0' || value[prefix] > '9' || std::strlen(value) >= N - 1) return value;
    if (prefix) aligned[0] = value[0];
    aligned[prefix] = ' ';
    std::strcpy(aligned + prefix + 1, value + prefix);
    return aligned;
}

constexpr int KeyWidth = 75, KeyHeight = 29, KeyGap = 4;
constexpr int KeyTop = Height - KeyHeight;
constexpr int KeyHintY = KeyTop + 5;
constexpr int SettingSwitchWidth = 100;
constexpr int InstrumentInfoY = KeyTop - 17;
constexpr int KeySecondRow = KeyTop + (KeyHeight + 1) / 2;
constexpr int KeyLowerHeight = Height - 1 - KeySecondRow;

constexpr int largeAdvance(char ch) {
    if (ch == '-' || ch == ' ') return LargeMinusAdvance;
    return ch == '.' ? LargePointAdvance : LargeDigitAdvance;
}

constexpr int LargeGlyphY = 171 - 98, LargeDigitsTop = LargeGlyphY - 1, LargeDigitsBottom = LargeGlyphY + 100;
static_assert([] {
    for (const auto &glyph : Glyphs14)
        if (glyph.x < 0 || glyph.x + glyph.width > largeAdvance(glyph.value) ||
            LargeGlyphY + glyph.y < LargeDigitsTop || LargeGlyphY + glyph.y + glyph.height > LargeDigitsBottom)
            return false;
    return true;
}(), "Large glyphs must fit their incremental redraw cells");

void packedGlyph(uint16_t *pixels, int x, int y, const MaskGlyph &glyph,
                 const uint8_t *mask, const uint16_t *shades) {
    const int firstCol = std::max(0, -x), lastCol = std::min(int(glyph.width), Width - x);
    if (firstCol >= lastCol) return;
    const int firstRow = std::max(0, -y), lastRow = std::min(int(glyph.height), Height - y);
    for (int row = firstRow; row < lastRow; ++row) {
        auto *pixel = pixels + (y + row) * Width + (x + firstCol);
        const unsigned pos = row * glyph.width + firstCol;
        const auto *coverage = mask + pos / 2;
        int remaining = lastCol - firstCol;
        // The glyph's rows share a packed stream, so odd-width rows alternate nibble alignment.
        if (pos & 1) {
            if (const unsigned shade = *coverage++ >> 4) *pixel = shades[shade];
            ++pixel;
            --remaining;
        }
        for (; remaining >= 2; remaining -= 2, pixel += 2) {
            const auto byte = *coverage++;
            if (const unsigned shade = byte & 15) pixel[0] = shades[shade];
            if (const unsigned shade = byte >> 4) pixel[1] = shades[shade];
        }
        if (remaining) {
            if (const unsigned shade = *coverage & 15) *pixel = shades[shade];
        }
    }
}

template<bool Clip>
void runGlyphRows(uint16_t *pixels, int x, int y, const MaskGlyph &glyph,
                  const uint8_t *mask, const uint16_t *shades) {
    if constexpr (!Clip) {
        for (int row = y; row < y + glyph.height; ++row) {
            auto *pixel = pixels + row * Width + x;
            const auto *const last = pixel + glyph.width;
            while (pixel < last) {
                const unsigned run = *mask++;
                auto *const end = pixel + (run & 15) + 1;
                const unsigned shade = run >> 4;
                if (shade) std::fill(pixel, end, shades[shade]);
                pixel = end;
            }
        }
        return;
    }
    const int lastRow = std::min(y + glyph.height, Height);
    const int lastCol = x + glyph.width;
    for (int row = y; row < lastRow; ++row) {
        for (int col = x; col < lastCol;) {
            const unsigned run = *mask++;
            const int end = col + int(run & 15) + 1;
            const unsigned shade = run >> 4;
            if (shade && row >= 0) {
                const int left = std::max(col, 0), right = std::min(end, Width);
                if (left < right) {
                    auto *line = pixels + row * Width;
                    std::fill(line + left, line + right, shades[shade]);
                }
            }
            col = end;
        }
    }
}
[[gnu::noinline]] void runText(uint16_t *pixels, int x, int y, const char *s, const uint16_t *shades) {
    for (; *s; ++s) {
        if (const auto *glyph = Rom6.find(*s)) {
            const int gx = x + glyph->x, gy = y + glyph->y;
            const auto *mask = Rom6.coverage + glyph->offset;
            if (gx >= 0 && gy >= 0 && gx + glyph->width <= Width && gy + glyph->height <= Height)
                runGlyphRows<false>(pixels, gx, gy, *glyph, mask, shades);
            else
                runGlyphRows<true>(pixels, gx, gy, *glyph, mask, shades);
        }
        x += (*s == '.' ? 3 : 6) * 6;
    }
}
[[gnu::noinline]] void reducedDigits(uint16_t *pixels, int x, int y, const char *s, const uint16_t *shades) {
    constexpr int scale = 4;
    // Scale the existing digit font directly into the framebuffer, one run at a time.
    for (; *s; ++s) {
        if (const auto *glyph = Rom6.find(*s)) {
            const auto *mask = Rom6.coverage + glyph->offset;
            const int gx = x + glyph->x * scale / 6, gy = y + glyph->y * scale / 6;
            for (int row = 0; row < glyph->height; ++row) {
                const int top = std::max(0, gy + row * scale / 6);
                const int bottom = std::min(Height, gy + (row + 1) * scale / 6);
                for (int col = 0; col < glyph->width;) {
                    const unsigned run = *mask++;
                    const int end = col + int(run & 15) + 1;
                    const unsigned shade = run >> 4;
                    if (top < bottom && shade) {
                        const int left = std::max(0, gx + col * scale / 6);
                        const int right = std::min(Width, gx + end * scale / 6);
                        if (left < right)
                            for (int line = top; line < bottom; ++line)
                                std::fill_n(pixels + line * Width + left, right - left, shades[shade]);
                    }
                    col = end;
                }
            }
        }
        x += (*s == '.' ? 3 : 6) * scale;
    }
}

void textWithShades(uint16_t *pixels, int x, int y, const char *s, int scale, const uint16_t *shades) {
    const auto *font = fontForScale(scale);
    for (; *s; ++s) {
        if (const auto *glyph = font ? font->find(*s) : nullptr) {
            const auto *mask = font->coverage + glyph->offset;
            packedGlyph(pixels, x + glyph->x, y + glyph->y, *glyph, mask, shades);
        }
        x += (*s == '.' ? 3 : 6) * scale;
    }
}

class Canvas {
public:
    Canvas(uint16_t *pixels, int offset = 0, const PlotOverrides *overrides = nullptr, uint16_t paper = 0,
           const MeterAppearance *appearance = nullptr)
        : pixels_(pixels), offset_(offset), overrides_(overrides), appearance_(appearance), paper_(paper) {}
    uint16_t paper() const { return paper_; }
    uint16_t ink() const { return themed(PlotColor::Text, defaultInk()); }
    uint16_t muted() const { return themed(PlotColor::Secondary, Muted); }
    uint16_t border() const { return themed(PlotColor::Grid, Border); }
    uint16_t selection(uint16_t fallback) const { return themed(PlotColor::Selection, highlightInk(fallback)); }
    uint16_t readout() const { return themed(PlotColor::Readout, ink()); }
    uint16_t readout(uint16_t fallback) const { return themed(PlotColor::Readout, fallback); }
    uint16_t grid() const { return themed(PlotColor::Grid, color(38, 56, 67)); }
    uint16_t meterColor(MeterColor role, uint16_t fallback) const {
        return appearance_ ? appearance_->get(role, fallback) : fallback;
    }
    bool meterBold(MeterColor role) const { return appearance_ && (appearance_->bold & MeterAppearance::lineBit(role)); }
    void tag(int x, int y, const char *s, uint16_t fill) {
        const auto *theme = overrides_;
        if (!theme || !theme->has(PlotColor::TagText)) {
            text(x, y, s, 1, fill);
            return;
        }
        box(x, y - 1, width(s, 1) + 1, 8, fill);
        const auto ink = uiInk(theme->values[unsigned(PlotColor::TagText)]);
        const auto &shades = textShadeRamp(ink, uiInk(fill));
        textWithShades(pixels_, x, y + offset_, s, 1, shades.values);
    }
    void clear() {
        const auto background = uiInk(paper());
        if (background) fillPixels(pixels_, Width * Height, background);
        else std::memset(pixels_, 0, Width * Height * sizeof *pixels_);
    }
    uint16_t *pixelAt(int x, int y) { return pixels_ + (y + offset_) * Width + x; }
    void outline(int x, int y, int w, int h, uint16_t ink) {
        box(x, y, w, 1, ink);
        box(x, y + h - 1, w, 1, ink);
        box(x, y + 1, 1, h - 2, ink);
        box(x + w - 1, y + 1, 1, h - 2, ink);
    }
    void box(int x, int y, int w, int h, uint16_t ink) {
        ink = uiInk(ink);
        y += offset_;
        if (w >= 16) {
            if (h > 0) fillPixels(pixels_ + y * Width + x, unsigned(w), ink, unsigned(h));
            return;
        }
        if (w == 1) {
            for (int row = y; row < y + h; ++row) pixels_[row * Width + x] = ink;
            return;
        }
        const uint32_t pair = uint32_t(ink) * 0x10001;
        for (int row = y; row < y + h; ++row) {
            auto *pixel = pixels_ + row * Width + x;
            auto *end = pixel + w;
            if (pixel != end && (reinterpret_cast<uintptr_t>(pixel) & 2)) *pixel++ = ink;
            for (; end - pixel >= 2; pixel += 2) *reinterpret_cast<PixelPair *>(pixel) = pair;
            if (pixel != end) *pixel = ink;
        }
    }
    class RowPaper {
    public:
        RowPaper(Canvas &canvas, uint32_t fill, int x, int y, int w, int h)
            : canvas_(canvas), previous_(canvas.rowPaper_), fill_(fill) {
            if (fill != UiColors::InheritedBackground) {
                fillPixels(canvas.pixelAt(x, y), w, uint16_t(fill), h);
                canvas.rowPaper_ = fill;
            }
        }
        RowPaper(const RowPaper &) = delete;
        RowPaper &operator=(const RowPaper &) = delete;
        ~RowPaper() { canvas_.rowPaper_ = previous_; }

        uint16_t foreground() const { return lightBackground(uint16_t(fill_)) ? 0 : 0xffff; }

        void text(int x, int y, const char *label, int scale, uint16_t ink) const {
            if (fill_ == UiColors::InheritedBackground) {
                canvas_.text(x, y, label, scale, ink);
            } else {
                const auto &shades = textShadeRamp(foreground(), uint16_t(fill_));
                textWithShades(canvas_.pixels_, x, y + canvas_.offset_, label, scale, shades.values);
            }
        }
    private:
        Canvas &canvas_;
        uint32_t previous_, fill_;
    };

    [[nodiscard]] RowPaper settingsStripe(unsigned index, int x, int y, int w, int h) {
        const uint32_t fill = renderingAlternatingRows && (index & 1) ? renderingColors.alternateRowColor()
                                                                     : UiColors::InheritedBackground;
        return RowPaper(*this, fill, x, y, w, h);
    }

    [[nodiscard]] RowPaper selectionFill(bool selected, int x, int y, int w, int h, uint16_t ink) {
        return RowPaper(*this, selected ? uiInk(ink) : UiColors::InheritedBackground, x, y, w, h);
    }

    void filledLabel(int x, int y, int w, int h, const char *label, uint16_t background, int scale = 1) {
        const auto fill = uiInk(background);
        const auto &shades = textShadeRamp(lightBackground(fill) ? 0 : 0xffff, fill);
        fillPixels(pixelAt(x, y), w, fill, h);
        const int lineHeight = scale == 2 ? 15 : 7;
        textWithShades(pixels_, x + (w - width(label, scale)) / 2, y + (h - lineHeight) / 2 + offset_,
                       label, scale, shades.values);
    }

    void tintedLabel(int x, int y, int w, int h, const char *label, uint16_t ink, uint16_t tint, int scale = 1) {
        const auto fill = shade565(textInk(tint), uiInk(paper()), 2);
        const auto &shades = textShadeRamp(textInk(ink), fill);
        fillPixels(pixelAt(x, y), w, fill, h);
        const int lineHeight = scale == 2 ? 15 : 7;
        textWithShades(pixels_, x + (w - width(label, scale)) / 2, y + (h - lineHeight) / 2 + offset_,
                       label, scale, shades.values);
    }

    void holdRow(int left, int right, const char *action) {
        const uint16_t hint = uiInk(helpInk());
        const auto custom = renderingColors.rgbOverride(ThemeRgbColor::HoldFill);
        const uint16_t fill = renderingColors.custom() && custom != UiColors::InheritedBackground
            ? uint16_t(custom) : shade565(hint, textPaper(KeySecondRow), 5);
        // Pick legible text even for a custom help color or scope background.
        const unsigned luma = 54 * ((fill >> 11) * 2) + 183 * ((fill >> 5) & 63) + 19 * ((fill & 31) * 2);
        const auto &shades = textShadeRamp(luma < 32 * 256 ? 0xffff : 0, fill);
        const int y = KeySecondRow + offset_;
        fillPixels(pixels_ + y * Width + left, right - left, fill, KeyLowerHeight);
        const int x = (left + right - width(action, 1)) / 2;
        textWithShades(pixels_, x, y + (KeyLowerHeight - 7) / 2, action, 1, shades.values);
    }
    void holdBadge(int x, int y) {
        y += offset_;
        constexpr uint16_t Light = 0xffff, Dark = 0;
        const uint16_t fill = renderingLight ? Dark : Light;
        const auto &shades = textShadeRamp(renderingLight ? Light : Dark, fill);
        fillPixels(pixels_ + (y - 1) * Width + x - 1, 25, fill, 9);
        textWithShades(pixels_, x, y, "HOLD", 1, shades.values);
    }
    void toggleSwitch(int x, int y, bool on, const char *left = "OFF", const char *right = "ON") {
        constexpr int Width = SettingSwitchWidth, Half = (Width - 2) / 2, Height = 15;
        const auto paper = textPaper(y);
        const auto ink = textInk(this->ink());
        const auto track = shade565(ink, paper, 2);
        const auto active = on ? uiInk(selection(Green)) : shade565(ink, track, 8);
        const auto capsule = [&](int left, int top, int w, int h, uint16_t color) {
            fillPixels(pixelAt(left + 2, top), w - 4, color);
            fillPixels(pixelAt(left + 1, top + 1), w - 2, color);
            fillPixels(pixelAt(left, top + 2), w, color, h - 4);
            fillPixels(pixelAt(left + 1, top + h - 2), w - 2, color);
            fillPixels(pixelAt(left + 2, top + h - 1), w - 4, color);
        };
        capsule(x, y, Width, Height, uiInk(this->border()));
        capsule(x + 1, y + 1, Width - 2, Height - 2, track);
        capsule(x + 1 + (on ? Half : 0), y + 1, Half, Height - 2, active);
        const auto label = [&](int start, const char *text, bool selected) {
            constexpr int Advance = 9;
            char shortText[(Half - 4) / Advance + 1]{};
            const auto count = std::min(std::strlen(text), sizeof shortText - 1);
            std::memcpy(shortText, text, count);
            const int span = int(count) * Advance;
            const auto foreground = selected ? (lightBackground(active) ? uint16_t(0) : uint16_t(0xffff))
                                             : shade565(uiInk(this->muted()), track, 10);
            const auto &shades = textShadeRamp(foreground, selected ? active : track);
            menuTextWithShades(start + (Half - span) / 2, y + 2, shortText, shades);
        };
        label(x + 1, left, !on);
        label(x + 1 + Half, right, on);
    }
    void text(int x, int y, const char *s, int scale, uint16_t ink) {
        textWithShades(pixels_, x, y + offset_, s, scale, textColors(y, ink));
    }
    void digitsText(int x, int y, const char *s, int scale, uint16_t ink) {
        const auto *shades = textColors(y, ink);
        y += offset_;
        if (scale == 6) runText(pixels_, x, y, s, shades);
        else if (scale == 4) reducedDigits(pixels_, x, y, s, shades);
        else textWithShades(pixels_, x, y, s, scale, shades);
    }
    void menuText(int x, int y, const char *label, uint16_t ink) {
        const auto &shades = textShadeRamp(textInk(ink), textPaper(y));
        menuTextWithShades(x, y, label, shades);
    }
    void keyInterior(int x, int span) {
        clearKeyArea(KeyTop, x + 1, KeyTop + 1, span - 2, KeyHeight - 2);
    }
    void clearKeyArea(int keyTop, int x, int y, int w, int h) {
        keyTop_ = keyTop;
        fillPixels(pixelAt(x, y), w, textPaper(y), h);
    }
    void largeNumber(const char *label, uint16_t ink, int left, int available, const char *previous = nullptr) {
        int span = 0;
        for (const char *p = label; *p; ++p) span += largeAdvance(*p);
        if (!span) return;
        if (previous) {
            size_t i = 0;
            while (previous[i] && label[i] && largeAdvance(previous[i]) == largeAdvance(label[i])) ++i;
            if (previous[i] || label[i] || span > available) {
                box(left, LargeDigitsTop, available, LargeDigitsBottom - LargeDigitsTop, paper());
                previous = nullptr;
            }
        }
        if (span > available) {
            const int scale = width(label, 6) <= available ? 6 : width(label, 4) <= available ? 4 : 2;
            digitsText(left + (available - width(label, scale)) / 2, scale == 6 ? 99 : 109, label, scale, ink);
            return;
        }
        left += (available - span) / 2;
        const int top = LargeGlyphY + offset_;
        const auto &shades = textShadeRamp(uiInk(ink), uiInk(paper()));
        int cell = 0;
        for (size_t i = 0; label[i]; ++i) {
            const char value = label[i];
            const int x = left + cell;
            cell += largeAdvance(value);
            if (previous) {
                if (previous[i] == value) continue;
                if (const auto *old = Rom14.find(previous[i]))
                    box(x + old->x, LargeGlyphY + old->y, old->width, old->height, paper());
            }
            if (const auto *glyph = Rom14.find(value)) {
                const auto *mask = Rom14.coverage + glyph->offset;
                const int gx = x + glyph->x, gy = top + glyph->y;
                if (gx >= 0 && gx + glyph->width <= Width && gy >= 0 && gy + glyph->height <= Height)
                    runGlyphRows<false>(pixels_, gx, gy, *glyph, mask, shades.values);
                else
                    runGlyphRows<true>(pixels_, gx, gy, *glyph, mask, shades.values);
            }
        }
    }
    void centered(int y, const char *s, int scale, uint16_t ink) { text((Width - width(s, scale)) / 2, y, s, scale, ink); }
    template<int Scale>
    void digit(int x, int y, char value, uint16_t ink) {
        static_assert(Scale == 1 || Scale == 4 || Scale == 6);
        const char label[]{value, 0};
        if constexpr (Scale == 1) text(x, y, label, Scale, ink);
        else digitsText(x, y, label, Scale, ink);
    }
private:
    void menuTextWithShades(int x, int y, const char *label, const TextShades &shades) {
        for (; *label; ++label, x += 9) {
            if (const auto *glyph = RomMenu.find(*label))
                packedGlyph(pixels_, x + glyph->x, y + offset_ + glyph->y, *glyph, RomMenu.coverage + glyph->offset, shades.values);
        }
    }

    const uint16_t *textColors(int y, uint16_t ink) const {
        if (rowPaper_ != UiColors::InheritedBackground)
            return textShadeRamp(textInk(ink), uint16_t(rowPaper_)).values;
        if (renderingLight) {
            const unsigned index = lightColorIndex(ink);
            if (index) ink = LightInks[index - 1];
            const auto background = uiInk(paper());
            if (index && background == LightPaper) return lightTextShades[index - 1].values;
            return textShadeRamp(ink, background).values;
        }
        if (renderingTheme != UiTheme::Dark || renderingColors.hasBackground())
            return textShadeRamp(uiInk(ink), textPaper(y)).values;
        const auto *shades = shadesFor(ink);
        return paper() || !shades ? textShadeRamp(ink, paper()).values : shades;
    }

    uint16_t textInk(uint16_t ink) const {
        if (rowPaper_ != UiColors::InheritedBackground) {
            const auto fill = uint16_t(rowPaper_);
            if (lightBackground(fill) != lightBackground(uiInk(paper()))) {
                if (const auto index = lightColorIndex(ink))
                    return (lightBackground(fill) ? LightInks : DarkInks)[index - 1];
            }
        }
        return uiInk(ink);
    }
    uint16_t textPaper(int y) const {
        if (rowPaper_ != UiColors::InheritedBackground) return uint16_t(rowPaper_);
        const auto background = uiInk(paper());
        if (unsigned(y - keyTop_ - 1) < KeyHeight - 2) {
            const auto &preset = Themes[unsigned(renderingTheme)];
            const auto *overrides = overrides_;
            if (preset.panel && background == preset.inks[0] && !(overrides && overrides->has(PlotColor::Panel)))
                return preset.panel;
        }
        return background;
    }
    uint16_t themed(PlotColor role, uint16_t fallback) const {
        const auto *theme = overrides_;
        return theme ? theme->get(role, fallback) : fallback;
    }
    uint16_t *pixels_;
    int offset_;
    const PlotOverrides *overrides_;
    const MeterAppearance *appearance_;
    uint16_t paper_;
    int keyTop_ = Height * 2;
    uint32_t rowPaper_ = UiColors::InheritedBackground;
};

const char *symbol(Unit unit) {
    constexpr const char *symbols[] = {"V", "mV", "@", "k@", "M@", "A", "mA", "uA", "F", "mF", "uF", "nF", "uV",
                                       "DEG C", "DEG F", "pF", "K"};
    static_assert(std::size(symbols) == unsigned(Unit::Kelvin) + 1);
    return symbols[unsigned(unit)];
}

constexpr int keyX(unsigned slot) { return 4 + (KeyWidth + KeyGap) * int(slot); }
constexpr int keySpan(unsigned slots) { return int(slots) * (KeyWidth + KeyGap) - KeyGap; }

void keyFrame(Canvas &c, unsigned slot, bool active, uint16_t accent,
              bool back = false, unsigned slots = 1) {
    const int x = keyX(slot), span = keySpan(slots);
    c.box(x, KeyTop, span, KeyHeight, back ? backInk() : active ? c.selection(accent) : c.border());
    c.keyInterior(x, span);
}

int keyTextX(int x, const char *label, int scale) {
    return (2 * x + KeyWidth - width(label, scale)) / 2;
}

constexpr int HoldActionOffset = 28;

void holdHint(Canvas &c, int x, int y, const char *action) {
    c.holdBadge(x, y);
    c.text(x + HoldActionOffset, y, action, 1, helpInk());
}

void tapHoldKey(Canvas &c, int x, const char *tap, const char *hold, uint16_t ink) {
    const int left = x + 1, right = x + KeyWidth - 1;
    c.text(keyTextX(x, tap, 1), KeyHintY, tap, 1, ink);
    c.holdRow(left, right, hold);
}

void menuKeyLabel(Canvas &c, int x, const char *label, uint16_t ink, bool withHint = false,
                  int maxScale = 2) {
    const int scale = width(label, maxScale) <= KeyWidth - 4 ? maxScale : 1;
    const int y = withHint ? KeySecondRow + (KeyLowerHeight - 7 * scale) / 2
                           : KeyTop + (KeyHeight - 7 * scale) / 2;
    c.text(keyTextX(x, label, scale), y, label, scale, actionInk(label, ink));
}

void drawFooterKey(Canvas &c, unsigned slot, const char *label, uint16_t ink = defaultInk(),
                   bool active = false, bool back = false, int maxScale = 2) {
    if (!label || !*label) return;
    keyFrame(c, slot, active, ink, back);
    menuKeyLabel(c, keyX(slot), label, back ? backInk() : ink, false, maxScale);
}

void fileLabel(Canvas &c, int x, int y, const char *name, int scale, uint16_t ink) {
    char label[Width / 6 + 2];
    unsigned i = 0;
    for (; name[i] && i < sizeof label - 1; ++i) {
        const char ch = name[i];
        label[i] = ch >= 'a' && ch <= 'z' ? char(ch - 'a' + 'A') : ch;
    }
    label[i] = 0;
    c.text(x, y, label, scale, ink);
}

void menuRowText(Canvas &c, int x, int y, const char *label, int available, uint16_t ink) {
    const bool large = width(label, 2) <= available;
    c.text(x, y - (large ? 3 : 0), label, large ? 2 : 1, ink);
}

const char *shortFunctionName(Function fn, TemperatureUnit unit = TemperatureUnit::Celsius) {
    constexpr const char *labels[] = {"DC V", "AC V", "OHMS", "CONT", "DIODE", "FARADS", "DC mV", "AC mV",
                                      "DC A", "AC A", "DC mA", "AC mA"};
    static_assert(std::size(labels) == unsigned(Function::Temperature));
    return fn == Function::Temperature ? temperatureKeyLabel(unit) : labels[unsigned(fn)];
}

const char *meterFunctionLabel(Function function) {
    return function == Function::Dc || function == Function::Ac ? shortFunctionName(function) : functionName(function);
}

void keys(Canvas &c, const Meter &meter, uint16_t accent, bool backOnly) {
    const auto selected = meter.selected();
    for (unsigned i = 0; i < 4; ++i) {
        if (backOnly && i != 3) continue;
        const int x = keyX(i);
        const bool active = backOnly || Key(i) == meter.activeFavorite();
        keyFrame(c, i, active, c.meterColor(MeterColor::CardSelection, accent), backOnly);
        const auto role = active ? MeterColor::CardActive : MeterColor::CardInactive;
        const auto ink = c.meterColor(role, active ? accent : defaultInk());
        if (backOnly) menuKeyLabel(c, x, "BACK", ink);
        else {
            const auto next = meter.favoriteTapTarget(Key(i));
            char cycle[16] = "NEXT ";
            const char *tap = meter.favoriteLabel(i);
            if (active && next != selected) {
                std::strcat(cycle, shortFunctionName(next, meter.temperatureUnit()));
                tap = cycle;
            }
            if (meter.favoriteHoldAvailable(Key(i))) tapHoldKey(c, x, tap, "ASSIGN", ink);
            else menuKeyLabel(c, x, tap, ink);
        }
    }
}

void junctionText(const Meter &meter, char (&text)[14]) {
    Reading reading;
    const int value = meter.displayedJunctionDeciC();
    if (value != Meter::NoJunction) {
        reading.state = ReadingState::Number;
        reading.decimals = meter.junctionSource() != JunctionSource::Manual || value % 10 != 0;
        reading.counts = reading.decimals ? value : value / 10;
    }
    numberText(reading, text, true);
}

// Both directions use the same double-headed arrow, rotated in its square slot.
template<int Size = 12>
int drawArrowHint(Canvas &c, int x, int top, bool horizontal, const char *label, uint16_t ink, bool forwardOnly = false) {
    constexpr int Steps = (Size + 1) / 3, Center = Size / 2 - 1;
    const auto rect = [&](int along, int across, int length, int breadth) {
        if (horizontal) c.box(x + along, top + across, length, breadth, ink);
        else c.box(x + across, top + along, breadth, length, ink);
    };
    rect(forwardOnly ? 0 : Steps, Center, Size - (forwardOnly ? Steps : 2 * Steps), 2);
    for (int step = 0; step < Steps; ++step) {
        if (!forwardOnly) rect(step, Center - step, 1, 2 + 2 * step);
        rect(Size - 1 - step, Center - step, 1, 2 + 2 * step);
    }
    c.text(x + Size + 3, top + 1, label, 1, ink);
    return x + Size + 9 + width(label, 1);
}

constexpr int PanelTop = 36, MeterPanelHeight = 154;
constexpr int ModeHelpLeft = 84, ModeHelpRight = 216;
constexpr int ModeArrowTop = 12, ModeButtonTop = 21, ModeArrowSize = 8;
enum class HelpIcon { None, Horizontal, Vertical };

struct ModeHint {
    const char *text;
    HelpIcon icon = HelpIcon::None;
};

constexpr unsigned HelpKeyLimit = 12;
constexpr int BadgePadding = 6, HelpBadgeHeight = 9;

unsigned helpKeyLength(const char *text) {
    if (*text != '[') return 0;
    unsigned length = 0;
    for (; length < HelpKeyLimit; ++length) {
        const char ch = text[length + 1];
        if ((ch < 'A' || ch > 'Z') && (ch < '0' || ch > '9') && ch != '/') break;
    }
    return text[length + 1] == ']' ? length : 0;
}

int helpWidth(const char *text) {
    int advance = 0;
    while (*text) {
        const auto key = helpKeyLength(text);
        if (key) {
            advance += 6 * int(key) + BadgePadding;
            text += key + 2;
        } else advance += *text++ == '.' ? 3 : 6;
    }
    return advance ? advance - 1 : 0;
}

void drawHelpText(Canvas &c, int x, int y, const char *text, uint16_t ink) {
    while (*text) {
        if (const auto length = helpKeyLength(text)) {
            char key[HelpKeyLimit + 1];
            std::memcpy(key, text + 1, length);
            key[length] = 0;
            const int span = width(key, 1) + BadgePadding;
            const int height = std::strchr(key, '/') ? HelpBadgeHeight + 2 : HelpBadgeHeight;
            c.filledLabel(x, y - 1, span, height, key, ink);
            x += span + 1;
            text += length + 2;
        } else {
            char label[128];
            unsigned run = 0;
            do label[run++] = *text++;
            while (*text && !helpKeyLength(text) && run < sizeof label - 1);
            label[run] = 0;
            c.text(x, y, label, 1, ink);
            x += width(label, 1) + 1;
        }
    }
}

// Both rows share a left edge. Callers list the most important controls first.
void drawPanelHelp(Canvas &c, std::initializer_list<ModeHint> arrows,
                   std::initializer_list<ModeHint> buttons, int buttonRight = 240,
                   int left = ModeHelpLeft, int arrowRight = ModeHelpRight) {
    const auto drawLine = [&](int y, int right, std::initializer_list<ModeHint> hints) {
        int x = left;
        for (const auto &hint : hints) {
            if (!hint.text || !*hint.text) continue;
            const bool arrow = hint.icon != HelpIcon::None;
            const int iconSpan = arrow ? ModeArrowSize + 3 : 0;
            const int span = helpWidth(hint.text) + iconSpan;
            if (x + span > right) continue;
            if (arrow) drawArrowHint<ModeArrowSize>(c, x, y, hint.icon == HelpIcon::Horizontal, "", helpInk());
            drawHelpText(c, x + iconSpan, y + int(arrow), hint.text, helpInk());
            x += span + 8;
        }
    };
    drawLine(ModeArrowTop, arrowRight, arrows);
    drawLine(ModeButtonTop, buttonRight, buttons);
}

// Smaller numbers are placed first at the right edge. Skip a status if it cannot fit.
enum class StatusPriority {
    Power = 0, Low = 1, Usb = 2, Probe = 3, Output = 4, Recording = 5, Notice = 6, Help = 7,
    CaptureRate = 8, DisplayRate = 9, Average = 10, Peak = 11, FftAverage = 12, Window = 13, Count
};

class StatusStrip {
public:
    static constexpr int Right = 315;
    void text(StatusPriority priority, const char *label, uint16_t ink, bool badge = false) {
        if (!label || !*label) return;
        const auto length = std::strlen(label);
        auto &entry = entries[unsigned(priority)];
        if (length >= sizeof entry.label) return;
        std::memcpy(entry.label, label, length + 1);
        entry.ink = ink;
        entry.badge = badge;
        entry.span = width(label, 1) + (badge ? BadgePadding : 0);
    }

    // A verbose notice can be replaced by a shorter status when the strip fills.
    void noticeFallback(const char *label, uint16_t ink) {
        text(StatusPriority::Help, label, ink);
        helpOnlyIfNoticeSkipped = true;
    }

    // Upgrade a short badge only if the other primary statuses still fit.
    void expandBadge(StatusPriority priority, const char *label, int right, StatusPriority through) {
        for (unsigned i = 0; i <= unsigned(through); ++i)
            if (i != unsigned(priority) && entries[i].span &&
                !(helpOnlyIfNoticeSkipped && i == unsigned(StatusPriority::Help))) right -= entries[i].span + 8;
        if (right - width(label, 1) - BadgePadding >= 4)
            text(priority, label, entries[unsigned(priority)].ink, true);
    }

    void window(int first, int shown, int total, uint16_t ink, uint16_t track) {
        if (shown <= 0 || shown >= total) return;
        first = std::clamp(first, 0, total - shown);
        auto &entry = entries[unsigned(StatusPriority::Window)];
        entry.span = 104;
        entry.ink = ink;
        entry.track = track;
        entry.start = int(int64_t(first) * entry.span / total);
        entry.end = std::clamp(int((int64_t(first + shown) * entry.span + total - 1) / total),
                               entry.start + 1, entry.span);
    }

    void draw(Canvas &canvas, int right = Right) const {
        bool noticeDrawn = false;
        for (unsigned i = 0; i < std::size(entries); ++i) {
            const auto &entry = entries[i];
            if (helpOnlyIfNoticeSkipped && noticeDrawn && i == unsigned(StatusPriority::Help)) continue;
            if (!entry.span || right - entry.span < 4) continue;
            if (i == unsigned(StatusPriority::Notice)) noticeDrawn = true;
            const int x = right - entry.span;
            if (entry.end) {
                canvas.box(x, 4, entry.span, 3, entry.track);
                canvas.box(x + entry.start, 4, entry.end - entry.start, 3, entry.ink);
            } else if (entry.badge) canvas.filledLabel(x, 1, entry.span, 10, entry.label, entry.ink);
            else canvas.text(x, 2, entry.label, 1, entry.ink);
            right = x - 8;
        }
    }

private:
    struct Entry {
        char label[56]{};
        int span = 0, start = 0, end = 0;
        uint16_t ink = 0, track = 0;
        bool badge = false;
    };
    Entry entries[unsigned(StatusPriority::Count)]{};
    bool helpOnlyIfNoticeSkipped = false;
};

void paintStatusStrip(Canvas &canvas, uint16_t paper, StatusStrip strip = {},
                      const BatteryState &battery = {}, const PowerSettings &settings = {},
                      bool usb = false, bool low = false, const Generator *source = nullptr);

const char *powerStatus(PowerWarning warning) {
    return warning == PowerWarning::LowBattery ? "LOW BATTERY - POWER OFF" :
           warning == PowerWarning::Idle ? "AUTO POWER OFF" : nullptr;
}

void drawPanelHeader(Canvas &c, const char *title, std::initializer_list<ModeHint> arrows = {},
                     std::initializer_list<ModeHint> buttons = {}, bool large = true,
                     int arrowRight = 305, int buttonRight = 305, const char *overline = nullptr) {
    const int scale = large && width(title, 2) <= 168 ? 2 : 1;
    int helpLeft = std::max(ModeHelpLeft, 21 + width(title, scale));
    if (overline) {
        c.text(13, 11, overline, 1, c.muted());
        helpLeft = std::max(helpLeft, 21 + width(overline, 1));
    }
    c.text(13, (scale == 2 ? 13 : 16) + (overline ? 7 : 0), title, scale, c.ink());
    drawPanelHelp(c, arrows, buttons, buttonRight, helpLeft, arrowRight);
}

// Menus share the area between the header and the softkeys. Live views own
// their content geometry and only use the shared header and footer.
struct MenuRows {
    unsigned first, end;

    static MenuRows openingAt(unsigned count, unsigned visible, unsigned first) {
        first = std::min(first, count > visible ? count - visible : 0);
        return {first, std::min(count, first + visible)};
    }

    static MenuRows following(unsigned count, unsigned visible, unsigned selected) {
        return openingAt(count, visible, selected >= visible ? selected - visible + 1 : 0);
    }
};

class MenuPage {
public:
    static constexpr int Left = 12, Right = Width - Left - 1;
    static constexpr int Top = PanelTop, Bottom = KeyTop - 4;
    static constexpr int RowTop = Top + 24, RowPitch = 19;
    static constexpr int ContentLeft = Left + 1, ContentRight = Right - 8;

    explicit MenuPage(Canvas &canvas) : canvas_(canvas) {
        canvas_.outline(Left, Top, Right - Left + 1, Bottom - Top + 1, canvas_.border());
    }

    MenuRows follow(unsigned count, unsigned visible, unsigned selected) const {
        const auto rows = MenuRows::following(count, visible, selected);
        scroll(count, rows);
        return rows;
    }

    void scroll(unsigned count, MenuRows rows) const {
        const auto visible = rows.end - rows.first;
        if (!visible || visible >= count) return;
        const int thumb = std::max(4, TrackHeight * int(visible) / int(count));
        const int offset = (TrackHeight - thumb) * int(rows.first) / int(count - visible);
        scrollbar(offset, thumb, rows.first != 0, rows.end < count);
    }

    // Directory readers report adjacent pages without counting every file.
    void paged(bool previous, bool next) const {
        if (!previous && !next) return;
        constexpr int thumb = TrackHeight / 3;
        scrollbar(!previous ? 0 : !next ? TrackHeight - thumb : (TrackHeight - thumb) / 2,
                  thumb, previous, next);
    }

    [[nodiscard]] auto stripe(unsigned row, int top, int height) const {
        return canvas_.settingsStripe(row, ContentLeft, top, ContentRight - ContentLeft, height);
    }

private:
    static constexpr int TrackX = Right - 5, TrackY = Top + 8, TrackHeight = Bottom - Top - 15;
    void scrollbar(int offset, int height, bool previous, bool next) const {
        canvas_.box(TrackX, TrackY, 2, TrackHeight, canvas_.border());
        canvas_.box(TrackX, TrackY + offset, 2, height, canvas_.muted());
        for (int row = 0; row < 3; ++row) {
            if (previous) canvas_.box(TrackX - row, TrackY - 6 + row, 2 + 2 * row, 1, helpInk());
            if (next) canvas_.box(TrackX - row, TrackY + TrackHeight + 5 - row, 2 + 2 * row, 1, helpInk());
        }
    }

    Canvas &canvas_;
};

MenuPage drawMenuPage(Canvas &canvas, const char *title, std::initializer_list<ModeHint> arrows = {},
                         std::initializer_list<ModeHint> buttons = {}) {
    drawPanelHeader(canvas, title, arrows, buttons);
    return MenuPage(canvas);
}

void setupHelp(Canvas &c, const char *line1, const char *line2 = "", const char *back = "BACK");

void drawHoldSetup(Canvas &c, const Meter &meter) {
    constexpr const char *modes[] = {"MANUAL", "DELAYED", "STABLE", "AUTO"};
    const unsigned mode = unsigned(meter.holdMode());
    constexpr const char *descriptions[][2] = {
        {"FREEZE THE READING ON SCREEN.", "PRESS HOLD AGAIN TO RETURN TO LIVE READINGS."},
        {"PRESS HOLD, THEN POSITION THE PROBES.", "CAPTURE ONE READING WHEN THE TIMER ENDS."},
        {"PRESS HOLD AND WAIT FOR THE READING TO SETTLE.", "KEEP THAT READING UNTIL YOU PRESS HOLD AGAIN."},
        {"PRESS HOLD ONCE, THEN MOVE BETWEEN TEST POINTS.", "KEEP EACH READING UNTIL THE NEXT ONE SETTLES."}
    };
    constexpr const char *labels[] = {
        "HOLD MODE", "CAPTURE AFTER", "STEADY FOR", "ALLOWED VARIATION", "CHANGE TO CAPTURE AGAIN", "MINIMUM SAMPLES", "IGNORE NEAR ZERO"
    };
    constexpr const char *units[] = {"SEC", "ms", "DIGITS", "DIGITS", "", "DIGITS"};
    constexpr const char *modeHelp[] = {
        "PRESS HOLD WHEN YOU SEE THE VALUE YOU WANT.",
        "SET THE TIMER BELOW BEFORE PRESSING HOLD.",
        "USE THIS TO CAPTURE A SINGLE SETTLED VALUE.",
        "USE THIS FOR A SERIES OF TEST POINTS."
    };
    constexpr const char *help[][2] = {
        {"WAIT THIS LONG AFTER PRESSING HOLD.", ""},
        {"HOW LONG THE READING MUST STAY WITHIN THE SELECTED VARIATION.", ""},
        {"LARGEST SPREAD WHILE SETTLING.", "AT 3.131 V, ONE DIGIT IS 0.001 V."},
        {"REARM AFTER A CHANGE THIS LARGE.", "AT 3.131 V, ONE DIGIT IS 0.001 V."},
        {"MINIMUM NUMBER OF SAMPLES THAT MUST AGREE WHILE SETTLING.", ""},
        {"IGNORE NEAR-ZERO VOLTS, AMPS AND CAPACITANCE.", ""}
    };
    static_assert(std::size(help) + 1 == std::size(labels) && std::size(units) == Meter::HoldSettingCount);
    const auto menu = drawMenuPage(c, "HOLD", {{"SELECT", HelpIcon::Horizontal}, {"EDIT", HelpIcon::Vertical}});
    const unsigned selected = meter.holdField();
    if (!selected) c.box(19, 46, 2, 11, highlightInk());
    c.text(25, 48, labels[0], 1, selected ? Muted : highlightInk());
    c.text(176, 48, modes[mode], 1, selected ? defaultInk() : highlightInk());
    c.text(25, 65, descriptions[mode][0], 1, defaultInk());
    c.text(25, 79, descriptions[mode][1], 1, defaultInk());
    c.box(19, 94, 282, 1, Border);

    int y = 101;
    unsigned visibleRow = 0;
    for (unsigned row = 1; row <= Meter::HoldSettingCount; ++row) {
        if (!meter.holdRowVisible(row)) continue;
        const auto stripe = menu.stripe(visibleRow++, y - 4, 17);
        const auto ink = selected == row ? highlightInk() : defaultInk();
        if (selected == row) c.box(19, y - 2, 2, 11, highlightInk());
        c.text(25, y, labels[row], 1, ink);
        Reading value;
        value.state = ReadingState::Number;
        value.counts = int32_t(meter.holdSetting(row - 1));
        char text[14];
        numberText(value, text);
        c.text(176, y, text, 1, ink);
        c.text(182 + width(text, 1), y, units[row - 1], 1, ink);
        y += 17;
    }

    if (!selected) setupHelp(c, modeHelp[mode]);
    else setupHelp(c, help[selected - 1][0], help[selected - 1][1]);
}

void drawLogSetup(Canvas &c, const Meter &meter) {
    const auto &settings = meter.logSettings();
    const auto menu = drawMenuPage(c, "SESSION LOG", {{"SELECT", HelpIcon::Vertical}, {"EDIT", HelpIcon::Horizontal}});
    const char *labels[] = {"MODE", settings.event ? "EVENT BAND" : "INTERVAL", "DURATION"};
    for (unsigned row = 0; row < 3; ++row) {
        const int y = 55 + 30 * int(row);
        const auto stripe = menu.stripe(row, y - 7, 30);
        const bool selected = meter.logField() == row;
        if (selected) c.box(19, y - 3, 2, 13, highlightInk());
        menuRowText(c, 25, y, labels[row], 140, selected ? highlightInk() : Muted);
        if (!row) menuRowText(c, 170, y, settings.event ? "EVENT" : "INTERVAL", 132, defaultInk());
        else {
            Reading value;
            value.state = ReadingState::Number;
            const bool band = row == 1 && settings.event;
            value.counts = int32_t(row == 2 ? settings.duration() : band ? settings.band() : settings.interval());
            value.decimals = band;
            const char *unit = band ? "%" : "SEC";
            if (!band && value.counts % 86400 == 0) { value.counts /= 86400; unit = "DAYS"; }
            else if (!band && value.counts % 3600 == 0) { value.counts /= 3600; unit = "HR"; }
            else if (!band && value.counts % 60 == 0) { value.counts /= 60; unit = "MIN"; }
            char text[14];
            numberText(value, text);
            c.text(170, y - 3, text, 2, defaultInk());
            c.text(175 + width(text, 2), y, unit, 1, Muted);
        }
    }
    constexpr const char *Status[] = {"READY", "WAIT FOR A READING", "RECOVERY DISK UNAVAILABLE", "OPENING LOG",
                                      "RECORDING", "SAVING", "SAVED TO RECOVERY DISK", "DISK WRITE ERROR"};
    menuRowText(c, 19, 153, Status[unsigned(meter.logState())], 280,
                meter.logState() == MeterLogState::Error || meter.logState() == MeterLogState::NoDisk ? importantInk() : defaultInk());
    c.text(19, 174, "ARROWS SELECT / EDIT", 1, helpInk(Muted));
}

void drawSavedLog(Canvas &c, const MeterLogView &view) {
    using State = MeterLogView::State;
    const auto state = view.state();
    if (state == State::ConfirmDelete || state == State::Deleting || state == State::DeleteError) {
        drawMenuPage(c, "SESSION", {}, {{state == State::ConfirmDelete ? "[F1] DELETE" : nullptr}});
        c.text(19, 51, state == State::ConfirmDelete ? "DELETE SESSION?" :
               state == State::Deleting ? "DELETING SESSION" : "DELETE FAILED", 2, state == State::DeleteError ? importantInk() : defaultInk());
        fileLabel(c, 19, 89, view.selected().name, 1, state == State::DeleteError ? importantInk() : importantInk(Yellow));
        if (state == State::ConfirmDelete) c.text(19, 113, "THIS REMOVES THE FILE FROM THE DISK", 1, Muted);
        return;
    }
    if (state == State::Listing || state == State::List || state == State::DiskError) {
        if (state == State::List && view.count())
            drawPanelHeader(c, "SESSIONS", {{"SELECT", HelpIcon::Vertical},
                            {view.hasNewer() || view.hasOlder() ? "PAGE" : nullptr, HelpIcon::Horizontal}}, {{"[MENU] OPEN"}});
        else drawPanelHeader(c, "SESSIONS");
        const MenuPage page(c);
        if (state == State::Listing) c.text(19, 84, "READING DIRECTORY", 1, Muted);
        else if (state == State::DiskError) c.text(19, 84, "RECOVERY DISK READ ERROR", 1, importantInk());
        else if (!view.count()) c.text(19, 84, "NO SAVED SESSIONS", 1, Muted);
        else {
            page.paged(view.hasNewer(), view.hasOlder());
            for (unsigned i = 0; i < view.count(); ++i) {
                const int y = 51 + 18 * int(i);
                const auto stripe = page.stripe(i, y - 4, 18);
                const auto &item = view.item(i);
                const bool selected = i == view.selection();
                if (selected) c.box(19, y, 2, 8, highlightInk());
                fileLabel(c, 26, y, item.name, 1, selected ? highlightInk() : defaultInk());
                if (item.temporary) c.text(169, y, "UNFINISHED", 1, Yellow);
            }
        }
        return;
    }
    if (state == State::Plot || state == State::Plotting)
        drawPanelHeader(c, "SESSION TREND", {{"CURSOR", HelpIcon::Horizontal}, {"ZOOM", HelpIcon::Vertical}});
    else drawMenuPage(c, "SESSION");
    fileLabel(c, 19, 49, view.selected().name, 1, defaultInk());
    if (state == State::Indexing || state == State::Invalid) {
        c.text(19, 84, state == State::Indexing ? "INDEXING SESSION" : "EMPTY OR INVALID SESSION", 1, Muted);
        return;
    }
    c.text(98, 49, view.function(), 1, defaultInk());
    c.text(234, 49, view.event() ? "EVENT" : "INTERVAL", 1, Muted);
    if (view.unfinished()) c.text(19, 61, "UNFINISHED", 1, Yellow);
    if (state == State::Plotting) {
        c.text(19, 84, "READING TREND", 1, Muted);
        return;
    }
    char text[32];
    if (view.corrupt()) {
        auto *end = meterSessionDecimal(text, view.corrupt());
        std::memcpy(end, " SKIPPED", sizeof " SKIPPED");
        c.text(117, 61, text, 1, Yellow);
    }
    auto *end = meterSessionDecimal(text, view.rows());
    std::memcpy(end, " ROWS", sizeof " ROWS");
    c.text(225, 61, text, 1, Muted);
    constexpr int Left = 39, Top = 72, Bottom = 137;
    constexpr int PlotWidth = int(MeterLogView::Columns);
    c.outline(Left - 1, Top - 1, PlotWidth + 2, Bottom - Top + 3, Border);
    const auto extent = view.maximum() - view.minimum();
    const auto vertical = [&](int64_t value) {
        return extent ? Bottom - int((value - view.minimum()) * (Bottom - Top) / extent) : (Bottom + Top) / 2;
    };
    for (unsigned i = 0; i < MeterLogView::Columns; ++i) {
        const auto &col = view.column(i);
        const int x = Left + int(i);
        if (col.readings) {
            const int top = vertical(col.maximum), bottom = vertical(col.minimum);
            c.box(x, top, 1, bottom - top + 1, Blue);
        }
        if (col.gap) c.box(x, Bottom - 1, 1, 2, Muted);
        if (col.overload) c.box(x, Top, 1, 3, EstimateRed);
    }
    const int x = Left + int(view.cursorColumn());
    for (int y = Top; y <= Bottom; y += 4) c.box(x, y, 1, 2, Yellow);
    const auto time = [&](int x0, int y, uint32_t ms) {
        auto *end = meterSessionDecimal(text, ms, 3);
        *end++ = ' ';
        *end++ = 'S';
        *end = 0;
        c.text(x0, y, text, 1, Muted);
    };
    time(Left, 143, view.windowStart());
    time(Left + 167, 143, view.windowStart() + view.windowSpan());
    if (view.duration()) {
        const auto bar = [&](uint32_t ms) { return int(uint64_t(ms) * PlotWidth / view.duration()); };
        c.box(Left, 153, PlotWidth, 2, Border);
        c.box(Left + bar(view.windowStart()), 153,
              std::max(1, bar(view.windowStart() + view.windowSpan()) - bar(view.windowStart())), 2, Blue);
    }
    c.text(19, 162, "CURSOR", 1, Yellow);
    time(63, 162, view.cursor());
    const auto &cursor = view.column(view.cursorColumn());
    if (!cursor.readings) {
        c.text(139, 162, cursor.overload ? "OVERLOAD" : "NO READING", 1, Muted);
        return;
    }
    c.text(139, 162, view.unit(), 1, Muted);
    constexpr const char *Labels[] = {"MIN", "MAX", "AVG"};
    const int64_t values[] = {cursor.minimum, cursor.maximum, cursor.average};
    for (unsigned i = 0; i < 3; ++i) {
        const int column = 19 + 96 * int(i);
        c.text(column, 174, Labels[i], 1, Muted);
        *meterSessionDecimal(text, values[i], unsigned(-view.exponent())) = 0;
        char aligned[sizeof text + 1];
        c.text(column, 184, withSignCell(text, aligned), 1, defaultInk());
    }
}

void drawLogKeys(Canvas &c, const Meter &meter, uint16_t accent) {
    const auto *view = meter.logView();
    const char *labels[4]{nullptr, nullptr, nullptr, "BACK"};
    if (view && view->active()) {
        using State = MeterLogView::State;
        const auto state = view->state();
        if (state == State::List && view->count()) {
            labels[0] = "OPEN";
            if (view->deletionAllowed()) labels[2] = "DELETE";
        }
        if (state == State::ConfirmDelete) { labels[0] = "DELETE"; labels[3] = "CANCEL"; }
        if (state == State::Deleting) labels[3] = nullptr;
        if (state == State::Plot || state == State::Plotting) {
            labels[0] = "ZOOM+";
            labels[1] = "ZOOM-";
            labels[2] = "WHOLE";
        }
    } else {
        const auto state = meter.logState();
        const bool active = state == MeterLogState::Starting || state == MeterLogState::Recording;
        if (state != MeterLogState::Saving) labels[0] = active ? "STOP" : "START";
        if (view && !active && state != MeterLogState::Saving) labels[1] = "SAVED";
    }
    for (unsigned i = 0; i < 4; ++i) {
        if (!labels[i]) continue;
        const int x = keyX(i);
        keyFrame(c, i, i == 3, accent, i == 3);
        menuKeyLabel(c, x, labels[i], defaultInk());
    }
}

void setupHelp(Canvas &c, const char *line1, const char *line2, const char *back) {
    constexpr int left = keyX(0) + 7;
    constexpr int right = keyX(3) - KeyGap - 7;
    constexpr int available = right - left;
    char text[128];
    const auto length = std::min(std::strlen(line1), sizeof text - 2);
    std::memcpy(text, line1, length);
    text[length] = 0;
    if (*line2) {
        text[length] = ' ';
        const auto second = std::min(std::strlen(line2), sizeof text - length - 2);
        std::memcpy(text + length + 1, line2, second);
        text[length + 1 + second] = 0;
    }
    keyFrame(c, 0, false, Green, false, 3);
    constexpr unsigned Rows = 3;
    constexpr int Pitch = 9;
    constexpr int TextTop = KeyTop + (KeyHeight - ((Rows - 1) * Pitch + 7)) / 2;
    const char *remaining = text;
    for (unsigned row = 0; row < Rows && *remaining; ++row) {
        char line[sizeof text + 3];
        const bool last = row + 1 == Rows;
        unsigned take = 0, wordEnd = 0;
        int extent = 0;
        const int budget = available - (last && helpWidth(remaining) > available ? width("...", 1) + 1 : 0);
        while (remaining[take] && take < sizeof line - 4) {
            const auto key = helpKeyLength(remaining + take);
            const int advance = key ? 6 * int(key) + BadgePadding : remaining[take] == '.' ? 3 : 6;
            if (extent + advance > budget + 1) break;
            if (remaining[take] == ' ') wordEnd = take;
            extent += advance;
            take += key ? key + 2 : 1;
        }
        if (remaining[take] && remaining[take] != ' ' && wordEnd) take = wordEnd;
        std::memcpy(line, remaining, take);
        remaining += take;
        while (*remaining == ' ') ++remaining;
        if (last && *remaining) std::strcpy(line + take, "...");
        else line[take] = 0;
        drawHelpText(c, left, TextTop + Pitch * int(row), line, helpInk(Cyan));
    }
    drawFooterKey(c, 3, back, backInk(), false, true);
}

enum class SettingAction { Edit, EditList, MenuOpen, Apply, ReadOnly };
enum class SectionIcon { Power, Hold, Log, View, Help, Controls, Reset, None };
void sectionIcon(Canvas &c, int x, int y, SectionIcon icon, uint16_t ink);

constexpr unsigned SettingsRowsVisible = 7;

struct SettingsListLayout {
    unsigned visible = SettingsRowsVisible;
    int inset = MenuPage::RowTop - PanelTop;
    int pitch = MenuPage::RowPitch;
    const char *overline = nullptr;
    const char *sectionHeading = nullptr;
    unsigned sectionStart = 0;

    unsigned visibleOptions() const { return sectionHeading ? visible - 1 : visible; }
};

class SettingsRows {
    Canvas &canvas;
    MenuPage page;
    const unsigned selected;
    const SettingsListLayout layout;

public:
    const unsigned first, end;

    SettingsRows(Canvas &c, const char *title, unsigned count, unsigned row, SettingAction action,
                 ModeHint horizontal = {}, SettingsListLayout rows = {})
        : canvas(c), page(c), selected(row), layout(rows), first(MenuRows::following(count, rows.visibleOptions(), row).first),
          end(std::min(count, first + rows.visibleOptions())) {
        page.scroll(count, {first, end});
        const ModeHint select{"SELECT", HelpIcon::Vertical};
        if (action == SettingAction::Edit || action == SettingAction::EditList)
            drawPanelHeader(c, title, {select, {"EDIT", HelpIcon::Horizontal}},
                            {{action == SettingAction::EditList ? "[MENU] LIST" : nullptr}}, true, 305, 305, rows.overline);
        else
            drawPanelHeader(c, title, {select, horizontal}, {{action == SettingAction::MenuOpen ? "[MENU] OPEN" :
                                                  action == SettingAction::Apply ? "[MENU] APPLY" : nullptr}},
                            true, 305, 305, rows.overline);
        if (layout.sectionHeading && layout.sectionStart >= first && layout.sectionStart < end)
            canvas.menuText(LabelX, rowY(layout.sectionStart) - layout.pitch, layout.sectionHeading, helpInk());
        if (count > layout.visibleOptions()) {
            char position[24];
            auto *slash = meterSessionDecimal(position, row + 1);
            *slash++ = '/';
            *meterSessionDecimal(slash, count) = 0;
            c.text(MenuPage::ContentRight - 5 - width(position, 1), PanelTop + 5, position, 1, helpInk());
        }
    }

    void row(unsigned index, const char *label, const char *value = nullptr, bool enabled = true,
             SectionIcon icon = SectionIcon::None) const {
        if (index < first || index >= end) return;
        const int y = rowY(index);
        const auto stripe = page.stripe(index, y - 4, layout.pitch);
        rowLabel(index, y, label, value != nullptr, enabled, icon);
        if (value) cell(ValueX, y, Right, value, enabled ? defaultInk() : uiInk(Gray));
    }

    void toggle(unsigned index, const char *label, bool on, const char *left = "OFF", const char *right = "ON") const {
        if (index < first || index >= end) return;
        const int y = rowY(index);
        const auto stripe = page.stripe(index, y - 4, layout.pitch);
        rowLabel(index, y, label, true, true, SectionIcon::None);
        canvas.toggleSwitch(ValueX, y - 2, on, left, right);
    }

    void swatch(unsigned index, const char *label, const char *value, uint16_t ink, bool resolved = false) const {
        if (index < first || index >= end) return;
        const int y = rowY(index);
        const auto stripe = page.stripe(index, y - 4, layout.pitch);
        rowLabel(index, y, label, true, true, SectionIcon::None);
        constexpr int Size = 12, SwatchX = Right - Size;
        cell(ValueX, y, SwatchX - 3, value, defaultInk());
        fillPixels(canvas.pixelAt(SwatchX, y), Size, resolved ? ink : uiInk(ink), 11);
        canvas.outline(SwatchX, y, Size, 11, canvas.muted());
    }

    int rowY(unsigned index) const {
        const bool belowHeading = layout.sectionHeading && layout.sectionStart >= first && index >= layout.sectionStart;
        return PanelTop + layout.inset + layout.pitch * int(index - first + belowHeading);
    }

private:
    static constexpr int LabelX = 26, Right = MenuPage::ContentRight;
    static constexpr int ValueX = Right - SettingSwitchWidth;

    void rowLabel(unsigned index, int y, const char *label, bool hasValue, bool enabled, SectionIcon icon) const {
        if (index == selected) {
            const auto marker = highlightInk();
            for (int column = 0; column < 5; ++column)
                canvas.box(17 + column, y + 1 + column, 1, 9 - 2 * column, marker);
        }
        const auto ink = !enabled ? uiInk(Gray) : index == selected ? highlightInk() : defaultInk();
        if (icon != SectionIcon::None) sectionIcon(canvas, LabelX, y + 2, icon, ink);
        const int x = icon == SectionIcon::None ? LabelX : LabelX + 14;
        cell(x, y, hasValue ? ValueX - 3 : Right, label, ink);
    }

    void cell(int x, int y, int limit, const char *text, uint16_t ink) const {
        constexpr int Advance = 9;
        const auto capacity = unsigned((limit - x) / Advance);
        if (std::strlen(text) <= capacity) {
            canvas.menuText(x, y, text, ink);
            return;
        }
        char clipped[Width / Advance + 1];
        std::memcpy(clipped, text, capacity - 3);
        std::strcpy(clipped + capacity - 3, "...");
        canvas.menuText(x, y, clipped, ink);
    }
};

// A settings list provides its rows and contextual description. Its footer
// is always painted here, with Back in F4 and no page-specific key actions.
class SettingsPage : public SettingsRows {
public:
    SettingsPage(Canvas &canvas, const char *title, unsigned count, unsigned row, SettingAction action,
                 SettingsListLayout rows = {})
        : SettingsRows(canvas, title, count, row, action, {}, rows), canvas_(canvas) {}
    ~SettingsPage() { setupHelp(canvas_, firstLine_, secondLine_); }

    void describe(const char *first, const char *second = "") {
        firstLine_ = first;
        secondLine_ = second;
    }

private:
    Canvas &canvas_;
    const char *firstLine_ = "", *secondLine_ = "";
};


void sectionIcon(Canvas &c, int x, int y, SectionIcon icon, uint16_t ink) {
    // Eight LCD rows, most significant bit on the left.
    static constexpr uint8_t rows[][8]{
        {0x18,0x18,0x5a,0x99,0x81,0x42,0x3c,0},     // power
        {0,0x66,0x66,0x66,0x66,0x66,0x66,0},        // pause
        {0x7e,0x42,0x5a,0x42,0x5a,0x42,0x7e,0},     // log sheet
        {0,0xff,0x81,0x81,0x81,0xff,0x18,0x3c},     // display
        {0x3c,0x42,0x02,0x0c,0x10,0,0x10,0},        // help
        {0,0x22,0x72,0x22,0x27,0x22,0x22,0},        // sliders
        {0x10,0x38,0x78,0x10,0x52,0x42,0x3c,0},     // reset arrow
    };
    for (int row = 0; row < 8; ++row)
        for (int col = 0; col < 8; ++col)
            if (rows[unsigned(icon)][row] & (0x80u >> col)) c.box(x + col, y + row, 1, 1, ink);
}

void backgroundHex(char (&label)[8], uint16_t rgb) {
    constexpr char digits[] = "0123456789ABCDEF";
    const unsigned r = rgb >> 11, g = (rgb >> 5) & 63, b = rgb & 31;
    const unsigned values[]{(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)};
    label[0] = '#';
    for (unsigned i = 0; i < 3; ++i) {
        label[1 + 2 * i] = digits[values[i] >> 4];
        label[2 + 2 * i] = digits[values[i] & 15];
    }
    label[7] = 0;
}

void drawComponentCodes(Canvas &c, const ComponentCodes &codes);
void drawVoltageTool(Canvas &c, const Meter &meter, uint32_t now);

void drawSettingShortcuts(Canvas &c, const Meter &meter) {
    int right = 304;
    constexpr const char *Keys[]{"[F1] ", "[F2] ", "[F3] "};
    for (int slot = 2; slot >= 0; --slot) {
        const auto *action = meter.settingShortcut(Key(unsigned(Key::F1) + slot));
        if (!action) continue;
        char label[24];
        std::strcpy(std::strcpy(label, Keys[slot]) + 5, action);
        right -= helpWidth(label);
        drawHelpText(c, right, 27, label, helpInk());
        right -= 10;
    }
}

void drawMeterSetup(Canvas &c, const Meter &meter, uint32_t now) {
    if (meter.usbDebugConfirm()) {
        drawMenuPage(c, "ENABLE SERIAL DEBUG?", {}, {});
        c.text(16, 51, "SEPARATED EXTRA-LOW VOLTAGE", 1, importantInk(Yellow));
        c.text(16, 63, "DC CIRCUITS ONLY.", 1, importantInk(Yellow));
        c.text(16, 81, "SERIAL DEBUG CAN TIE INSTRUMENT", 1, c.ink());
        c.text(16, 93, "AND COMPUTER GROUNDS TOGETHER.", 1, c.ink());
        c.text(16, 111, "THE TEST CIRCUIT MUST BE ISOLATED FROM", 1, c.ink());
        c.text(16, 123, "MAINS, EARTH AND OTHER EQUIPMENT.", 1, c.ink());
        c.text(16, 135, "VOLTAGE MUST STAY EXTRA-LOW IN A FAULT.", 1, c.ink());
        c.text(16, 151, "RISK OF SHOCK, FIRE OR EQUIPMENT DAMAGE.", 1, importantInk(Yellow));
        c.text(16, 164, "GALVANIC ISOLATION IS RECOMMENDED.", 1, c.ink());
        c.text(16, 177, "IF UNSURE, DISCONNECT ALL TEST LEADS.", 1, c.ink());
        c.text(16, 190, "AS IS. USE AT YOUR OWN RISK.", 1, c.ink());
        drawFooterKey(c, 0, "ENABLE");
        drawFooterKey(c, 3, "CANCEL", backInk(), false, true);
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::DebugConnection) {
        using Controller = PowerSettings::UsbController;
        const auto mode = meter.powerSettings().usbController;
        const bool serial = meter.usbDebugSetup();
        SettingsPage list(c, serial ? "SERIAL DEBUG" : "DEBUG LINK", 1, 0, SettingAction::Edit);
        if (serial) {
            list.toggle(0, "CONNECTION", mode == Controller::Enabled);
            list.describe("CONNECT TO CARLOSC DEBUG ON A PC.", "TURNS OFF AT RESTART.");
        } else {
            constexpr const char *Modes[]{"ON", "OFF", "AUTO"};
            static_assert(std::size(Modes) == unsigned(Controller::Count));
            list.row(0, "CONNECTION", Modes[unsigned(mode)]);
            list.describe("CHOOSE WHEN THE PC LINK STARTS.");
        }
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::ThemePreview) {
        drawMenuPage(c, "THEME PREVIEW");
        c.text(24, 49, "SAMPLE DC VOLTS", 2, uiInk(Green));
        c.largeNumber(" 4.0960", defaultInk(), 16, 240);
        c.text(270, 116, "V", 3, uiInk(Green));
        setupHelp(c, "BACK RETURNS TO THE THEME SETTINGS.");
        return;
    }
    if (meter.voltageToolOpen()) {
        drawVoltageTool(c, meter, now);
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::ComponentCodes) {
        drawComponentCodes(c, meter.componentCodes());
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::ThemeRgb) {
        const auto colors = meter.uiColors();
        SettingsPage list(c, "CUSTOM COLORS", std::size(ThemeRgbLabels), unsigned(meter.themeRgbColor()), SettingAction::MenuOpen);
        for (unsigned i = list.first; i < list.end; ++i) {
            const auto role = ThemeRgbColor(i);
            const auto rgb = colors.rgbColor(role);
            char hex[8];
            backgroundHex(hex, rgb);
            list.swatch(i, ThemeRgbLabels[i], hex, rgb, true);
        }
        list.describe("MENU OPENS THE RGB EDITOR.");
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::Background) {
        const char *title = ThemeRgbLabels[unsigned(meter.themeRgbColor())];
        drawMenuPage(c, title, {{"SELECT", HelpIcon::Vertical}, {"EDIT", HelpIcon::Horizontal}},
                     {{"[MENU] APPLY"}});
        const uint16_t rgb = meter.draftBackground();
        c.outline(16, 43, 288, 59, c.border());
        fillPixels(c.pixelAt(17, 44), 286, rgb, 57);
        char hex[8];
        backgroundHex(hex, rgb);
        c.text(17, 113, "#", 1, defaultInk());
        c.menuText(25, 111, hex + 1, defaultInk());
        const char *const names[]{"RED", "GREEN", "BLUE"};
        const unsigned values[]{unsigned(rgb >> 11), (rgb >> 5) & 63u, rgb & 31u};
        for (unsigned i = 0; i < 3; ++i) {
            const int y = 132 + 20 * int(i);
            const bool active = meter.backgroundComponent() == i;
            const auto ink = active ? highlightInk() : defaultInk();
            if (active) c.box(16, y, 2, 12, ink);
            c.menuText(24, y, names[i], ink);
            char value[10];
            auto *end = meterSessionDecimal(value, values[i]);
            *end++ = '/';
            const unsigned limit = i == 1 ? 63 : 31;
            *meterSessionDecimal(end, limit) = 0;
            c.menuText(91, y, value, ink);
            c.outline(150, y + 2, 150, 7, c.border());
            if (values[i]) c.box(151, y + 3, int(values[i] * 148 / limit), 5, ink);
        }
        setupHelp(c, "[MENU] APPLY  [F3] USE THEME", "HOLD AN ARROW FOR LARGER STEPS.", "CANCEL");
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::Help) {
        const auto &topic = help::Topics[meter.helpTopic()];
        const unsigned first = meter.helpFirst();
        drawPanelHeader(c, "HELP", {{"SCROLL", HelpIcon::Vertical}, {"TOPIC", HelpIcon::Horizontal}});
        c.text(21, PanelTop + 4, topic.title, 1, helpInk());
        char position[16];
        auto *end = meterSessionDecimal(position, meter.helpTopic() + 1);
        *end++ = '/';
        *meterSessionDecimal(end, std::size(help::Topics)) = 0;
        c.text(295 - width(position, 1), PanelTop + 4, position, 1, helpInk());
        const MenuPage page(c);
        const auto rows = MenuRows::openingAt(topic.count, help::Visible, first);
        page.scroll(topic.count, rows);
        for (unsigned i = rows.first; i < rows.end; ++i) {
            const auto &entry = topic.entries[i];
            const int y = PanelTop + 17 + 45 * int(i - rows.first);
            c.menuText(21, y, entry.title, defaultInk());
            drawHelpText(c, 21, y + 16, entry.first, helpInk());
            drawHelpText(c, 21, y + 28, entry.second, helpInk());
        }
        drawFooterKey(c, 3, "BACK", backInk(), false, true);
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::Session) {
        constexpr const char *labels[]{"MODE", "METER", "SCOPE", "GENERATOR"};
        constexpr const char *help[][2]{
            {"OPEN THE LAST INSTRUMENT AT BOOT.", ""},
            {"SAVE METER FUNCTION, RANGE AND", "READOUT WHEN POWERING OFF."},
            {"SAVE TIMEBASE, CHANNELS AND", "TRIGGER WHEN POWERING OFF."},
            {"SAVE THE WAVEFORM AND FREQUENCY.", "OUTPUT STARTS OFF."},
        };
        static_assert(std::size(labels) == SessionOptions::Count && std::size(help) == SessionOptions::Count);
        const auto row = meter.sessionRow();
        const auto options = meter.sessionOptions();
        SettingsListLayout layout;
        layout.sectionHeading = "RESTORE SETTINGS:";
        layout.sectionStart = SessionOptions::Meter;
        SettingsPage list(c, "RESTORE", std::size(labels), row, SettingAction::Edit, layout);
        for (unsigned i = 0; i < std::size(labels); ++i)
            list.toggle(i, labels[i], options.saves(SessionOptions::Item(i)));
        list.describe(help[row][0], help[row][1]);
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::Restarting) {
        drawMenuPage(c, "RESET SETTINGS");
        c.centered(80, "RESTARTING", 2, defaultInk());
        c.centered(116, "SAVING DEFAULT SETTINGS", 1, helpInk());
        c.centered(137, "RELEASE F1 TO ALLOW NORMAL STARTUP", 1, defaultInk());
        return;
    }
    if (meter.storageFormatOpen()) {
        drawMenuPage(c, "FORMAT STORAGE?");
        c.centered(60, "ERASE ALL STORED FILES?", 2, importantInk());
        c.centered(90, "DELETES CAPTURES, LOGS AND SAVED SESSIONS.", 1, defaultInk());
        c.centered(104, "DELETES CALIBRATION AND SETTINGS ON FILE STORAGE.", 1, defaultInk());
        c.centered(122, "KEEPS FIRMWARE AND FACTORY CALIBRATION.", 1, defaultInk());
        if (const auto *issue = meter.storageFormatIssue()) {
            c.centered(150, "FORMAT UNAVAILABLE", 2, importantInk());
            c.centered(174, issue, 1, importantInk());
        } else if (meter.storageFormatRequested()) {
            c.centered(157, "PREPARING TO FORMAT", 1, helpInk());
        } else c.centered(157, "HOLD F1 TO FORMAT", 1, importantInk());
        const auto warning = importantInk();
        keyFrame(c, 0, true, warning);
        menuKeyLabel(c, keyX(0), "FORMAT", warning);
        drawFooterKey(c, 3, "CANCEL", backInk(), false, true);
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::SettingsReset) {
        drawMenuPage(c, "RESET SETTINGS");
        c.centered(65, "RESET AND RESTART?", 2, importantInk());
        c.centered(101, "RESTORES DEFAULTS AND REBOOTS THE METER", 1, defaultInk());
        c.centered(117, "CALIBRATION AND SAVED FILES ARE KEPT", 1, defaultInk());
        c.centered(133, "GENERATOR OUTPUT WILL TURN OFF", 1, defaultInk());
        if (meter.settingsResetIssue())
            c.centered(162, meter.settingsResetIssue(), 1, importantInk());
        const int reset = keyX(0), cancel = keyX(3);
        keyFrame(c, 0, true, importantInk());
        menuKeyLabel(c, reset, "RESET", importantInk());
        keyFrame(c, 3, true, backInk(), true);
        menuKeyLabel(c, cancel, "CANCEL", backInk());
        return;
    }
    if (meter.logSetup()) {
        const auto *view = meter.logView();
        if (view && view->active()) drawSavedLog(c, *view);
        else drawLogSetup(c, meter);
        return;
    }
    if (meter.holdSetup()) { drawHoldSetup(c, meter); return; }
    if (meter.powerSetup()) {
        const auto &settings = meter.powerSettings();
        char number[14];
        const auto numeric = [&](int32_t counts, uint8_t decimals, const char *unit) {
            Reading value;
            value.state = ReadingState::Number;
            value.counts = counts;
            value.decimals = decimals;
            numberText(value, number);
            if (*unit != '%') std::strcat(number, " ");
            std::strcat(number, unit);
            return number;
        };
        if (meter.batteryTrim()) {
            const bool gain = meter.powerField() == 0;
            SettingsPage list(c, "BATTERY TRIM", 2, meter.powerField(), SettingAction::Edit);
            list.row(0, "VOLTAGE GAIN", numeric(settings.batteryGainPermille, 1, "%"));
            list.row(1, "VOLTAGE OFFSET", numeric(settings.batteryOffsetMv, 0, "mV"));
            list.describe(gain ? "SCALE THE VOLTAGE READING TO MATCH" : "SHIFT THE BATTERY VOLTAGE READING",
                      gain ? "AN EXTERNAL METER." : "BY A FIXED NUMBER OF MILLIVOLTS.");
            return;
        }
        constexpr const char *groups[] = {"DISPLAY", "BATTERY", "RESTORE LAST SESSION", "BUTTONS"};
        constexpr const char *descriptions[] = {"BRIGHTNESS AND IDLE DISPLAY TIMERS.",
            "BATTERY LIMITS, TRIM AND CPU SAVER.",
            "CHOOSE WHAT TO RESTORE AT THE NEXT START.",
            "SET THE POWER BUTTON AND FUNCTION KEY HOLD TIMES."};
        static_assert(std::size(groups) == unsigned(Meter::PowerGroup::Count) && std::size(groups) == std::size(descriptions));
        const unsigned group = unsigned(meter.powerGroup());
        if (meter.powerCategories()) {
            SettingsPage list(c, "POWER", meter.powerGroupCount(), group, SettingAction::MenuOpen);
            for (unsigned i = list.first; i < list.end; ++i) list.row(i, groups[i]);
            list.describe(descriptions[group]);
            return;
        }
        const unsigned values[] = {settings.brightness, PowerSettings::DimSeconds[settings.dimDelay],
                                   settings.idleDim, PowerSettings::SleepMinutes[settings.sleepDelay],
                                   PowerSettings::OffMinutes[settings.offDelay]};
        constexpr const char *Labels[] = {"BRIGHTNESS", "DIM AFTER", "DIM BY", "DISPLAY SLEEP", "POWER OFF AFTER",
                                          "WAKE ON INPUT", "SHOW BATTERY", "BATTERY COLOR", "LOW BATTERY MODE",
                                          "CPU POWER SAVER", "BATTERY OVERVOLT",
                                          "LOW VOLT SHUTDOWN", "BATTERY TRIM",
                                          "RESTORE LAST SESSION",
                                          "POWER BUTTON HOLD", "F-KEY HOLD TIME"};
        constexpr const char *Help[][2] = {
            {"ADJUST THE WORKING BRIGHTNESS.", "HOLD UP + DOWN FOR OUTDOOR MODE."}, {"TIME BEFORE THE DISPLAY DIMS.", ""},
            {"HIGHER VALUES DIM THE SCREEN MORE.", "100% TURNS THE BACKLIGHT OFF."},
            {"BLANKS THE DISPLAY WHILE IDLE.", "PRESS A KEY TO WAKE IT."}, {"TIME BEFORE IDLE SHUTDOWN.", ""},
            {"RESTORES BRIGHTNESS FROM DIM OR SLEEP.", "CHOOSE METER, SCOPE, OR BOTH."},
            {"SHOW PERCENT OR VOLTAGE", "BESIDE THE BATTERY ICON."},
            {"COLOR THE ICON BY CHARGE LEVEL.", "GREEN 50%+, AMBER 21-49%, RED 0-20%."},
            {"AT 20%, DIMS AND USES LIGHT THEME.", "LIVE DISPLAY REFRESHES UP TO 5/S."},
            {"SLOW THE CPU WHEN WORK IS LIGHT.", "BOOST FOR FAST SCOPE AND OUTPUT."},
            {"WARN AFTER 30 SECONDS ABOVE", "THE SELECTED VOLTAGE."},
            {"SHUT DOWN AFTER 40 SECONDS LOW.", "2.50 V FLOOR SKIPS THE COUNTDOWN."},
            {"MATCH THE BATTERY VOLTAGE READING", "TO AN EXTERNAL METER."},
            {"CHOOSE WHAT TO SAVE AT POWER OFF", "AND RESTORE AT THE NEXT START."},
            {"TIME TO HOLD THE POWER BUTTON", "BEFORE SHUTDOWN."},
            {"HOLD TIME FOR F1-F4, MENU AND MODE.", ""}};
        static_assert(std::size(Help) == Meter::PowerRowCount && std::size(Labels) == std::size(Help));
        constexpr const char *Units[] = {"%", "SEC", "%", "MIN", "MIN"};
        constexpr const char *Wake[] = {"OFF", "METER", "SCOPE", "BOTH"};
        const unsigned row = meter.powerField();
        const bool open = row == Meter::BatteryTrimRow || row == Meter::RestoreSessionRow;
        const unsigned start = Meter::PowerGroupStarts[group];
        const unsigned count = Meter::PowerGroupStarts[group + 1] - start;
        const bool clockUnavailable = row == Meter::PowerSaverRow && !meter.powerSaverAvailable();
        SettingsPage list(c, groups[group], count, row - start, open ? SettingAction::MenuOpen : SettingAction::Edit);
        drawSettingShortcuts(c, meter);
        for (unsigned index = list.first; index < list.end; ++index) {
            const unsigned i = start + index;
            if (i == Meter::PowerSaverRow && meter.powerSaverAvailable()) {
                list.toggle(index, Labels[i], settings.powerSaver);
                continue;
            }
            if (i == Meter::LowBatteryModeRow) {
                list.toggle(index, Labels[i], settings.lowBatteryMode, "OFF", "AUTO");
                continue;
            }
            const char *value = nullptr;
            if (i == Meter::DimAfterRow && values[i] >= 60) {
                const bool halfMinute = values[i] % 60 != 0;
                value = numeric(int32_t(values[i] / (halfMinute ? 6 : 60)), halfMinute ? 1 : 0, "MIN");
            } else if (i < std::size(values))
                value = !values[i] && (i == Meter::DimAfterRow || i == Meter::DisplaySleepRow || i == Meter::PowerOffRow)
                    ? "OFF" : numeric(int32_t(values[i]), 0, Units[i]);
            else if (i == Meter::WakeOnInputRow) value = Wake[unsigned(settings.wake)];
            else if (i == Meter::PowerSaverRow) value = "UNAVAILABLE";
            else if (i == Meter::PowerHoldRow) value = numeric(int32_t(settings.powerHoldMs() / 10), 2, "SEC");
            else if (i == Meter::FkeyHoldRow) value = numeric(int32_t(settings.fkeyHoldMs() / 10), 2, "SEC");
            else if (i == Meter::BatteryDisplayRow) value = settings.batteryPercent ? "PERCENT" : "VOLTAGE";
            else if (i == Meter::BatteryColorRow) value = settings.batteryColorByPercent ? "BY PERCENT" : "DEFAULT";
            else if (i == Meter::OvervoltRow || i == Meter::LowShutdownRow) {
                const auto &limits = settings.batteryLimits;
                const unsigned mv = i == Meter::LowShutdownRow ? limits.lowMv() : limits.highMv();
                value = mv ? numeric(int(mv / 10), 2, "V") : "OFF";
            }
            list.row(index, Labels[i], value);
        }
        if (clockUnavailable) list.describe("THE CPU USES A FIXED CLOCK.");
        else list.describe(Help[row][0], Help[row][1]);
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::Colors) {
        drawSettingShortcuts(c, meter);
        struct Entry { const char *label, *help; uint16_t fallback; };
        constexpr Entry rows[]{
            {"CH1", "CHANNEL 1 TRACE AND LABELS.", Blue}, {"CH2", "CHANNEL 2 TRACE AND LABELS.", Yellow},
            {"HELP TEXT", "BUTTON HINTS AND CONTEXTUAL HELP.", ControlHint}, {"DEFAULT TEXT", "ORDINARY MENU LABELS AND VALUES.", Ink},
            {"HIGHLIGHT", "THE SELECTED ROW OR CONTROL.", Green}, {"IMPORTANT", "WARNINGS AND ERROR MESSAGES.", EstimateRed},
            {"BACK", "BACK, EXIT, AND CANCEL ACTIONS.", Orange}
        };
        static_assert(std::size(rows) == unsigned(UiRole::Count));
        constexpr const char *names[] = {"DARK", "LIGHT", "SLATE", "CUSTOM", "GRAPHITE", "TEAL CRT", "POCKET LCD",
                                         "AMBER CRT DARK", "AMBER CRT LIGHT", "VFD", "BLUE LCD", "RED LED", "NIXIE"};
        static_assert(std::size(names) == unsigned(UiTheme::Count));
        const auto &colors = meter.uiColors();
        const unsigned selected = colors.custom() ? meter.colorRow() : std::min(meter.colorRow(), Meter::ThemeScopeTintRow);
        if (selected >= Meter::ThemeFirstBadgeRow) {
            const unsigned active = selected - Meter::ThemeFirstBadgeRow;
            SettingsPage list(c, "STATUS COLORS", unsigned(ScopeBadgeColor::Count), active, SettingAction::Edit);
            for (unsigned i = list.first; i < list.end; ++i) {
                const auto state = ScopeBadgeColor(i);
                list.swatch(i, ScopeBadgeLabels[i], ScopeBadgeSwatches[colors.badgeChoice(state)].name,
                            scopeBadgeInk(state, ScopeBadgeDefaults[i]));
            }
            list.describe("UP FROM WAIT RETURNS TO THEME.", "THEME USES THE DEFAULT COLOR.");
            return;
        }
        const bool rgbEditor = selected == Meter::ThemeBackgroundRow || selected == Meter::ThemeAlternateRow;
        const bool customMenu = !selected && colors.custom();
        drawPanelHeader(c, "THEME", {{"SELECT", HelpIcon::Vertical},
                                     {rgbEditor ? nullptr : "CHANGE", HelpIcon::Horizontal}},
                        {{rgbEditor ? "[MENU] EDIT" : customMenu ? "[MENU] COLORS" : nullptr}});
        const MenuPage page(c);
        if (!selected) c.box(17, 43, 2, 11, highlightInk());
        c.menuText(24, 43, "THEME", selected ? defaultInk() : highlightInk());
        c.menuText(159, 43, names[unsigned(colors.theme)], defaultInk());
        const auto drawSwitch = [&](unsigned row, const char *label, bool enabled) {
            const int y = 57 + 18 * int(row - Meter::ThemeAlternatingRows);
            const auto stripe = page.stripe(row, y, 18);
            if (selected == row) c.box(17, y + 4, 2, 11, highlightInk());
            c.menuText(24, y + 4, label, selected == row ? highlightInk() : defaultInk());
            c.toggleSwitch(MenuPage::ContentRight - SettingSwitchWidth, y + 2, enabled);
        };
        drawSwitch(Meter::ThemeAlternatingRows, "ALTERNATING ROWS", meter.powerSettings().alternatingRows);
        drawSwitch(Meter::ThemeScopeTintRow, "SCOPE STATUS TINT", meter.powerSettings().scopeStatusTint);
        const auto swatch = [&](int x, int y, uint16_t rgb) {
            c.outline(x, y, 13, 9, c.muted());
            fillPixels(c.pixelAt(x + 1, y + 1), 11, rgb, 7);
        };
        constexpr unsigned last = Meter::ThemeAlternateRow, leftCount = 5;
        constexpr int firstY = 96, pitch = 22;
        c.box(159, firstY, 1, leftCount * pitch, c.border());
        for (unsigned index = Meter::ThemeBackgroundRow; index <= last; ++index) {
            const unsigned cell = index - Meter::ThemeBackgroundRow;
            const bool right = cell >= leftCount;
            const int x = right ? 161 : 13;
            const auto line = right ? cell - leftCount : cell;
            const int y = firstY + pitch * int(line);
            const auto stripe = c.settingsStripe(line, x, y, 146, pitch);
            if (selected == index) c.box(x + 4, y + 3, 2, 11, highlightInk());

            const char *label;
            const char *value;
            uint16_t rgb;
            char hex[8];
            if (index == Meter::ThemeBackgroundRow || index == last) {
                const bool alternate = index == last;
                label = alternate ? "ALTERNATE ROW" : "BACKGROUND";
                rgb = alternate ? colors.alternateRowColor() : colors.backgroundColor();
                backgroundHex(hex, rgb);
                value = hex;
            } else {
                const unsigned i = index - Meter::ThemeFirstRoleRow;
                const auto role = UiRole(i);
                label = rows[i].label;
                value = UiSwatches[colors.choice(role)].name;
                rgb = uiInk(roleInk(role, rows[i].fallback));
                if (role <= UiRole::Channel2 && colors.custom()) {
                    const auto channel = ThemeRgbColor(unsigned(ThemeRgbColor::Channel1) + i);
                    if (colors.rgbOverride(channel) != UiColors::InheritedBackground) {
                        rgb = colors.rgbColor(channel);
                        backgroundHex(hex, rgb);
                        value = hex;
                    }
                }
            }
            c.menuText(x + 11, y + 2, label, selected == index ? highlightInk() : defaultInk());
            swatch(x + 130, y + 6, rgb);
            if (colors.custom()) c.text(x + 11, y + 14, value, 1, defaultInk());
        }
        if (selected == Meter::ThemeAlternatingRows) setupHelp(c, "SHADE EVERY OTHER ROW", "IN SETTINGS LISTS.");
        else if (selected == Meter::ThemeScopeTintRow) setupHelp(c, "TINT THE SCOPE PLOT IN HOLD OR WAIT.");
        else if (!colors.custom()) setupHelp(c, "CHOOSE CUSTOM TO EDIT COLORS.");
        else if (!selected) setupHelp(c, "MENU OPENS CUSTOM RGB COLORS.", "USE ARROWS ON A ROLE FOR SWATCHES.");
        else if (selected == Meter::ThemeBackgroundRow) setupHelp(c, "[MENU] EDIT RGB BACKGROUND.");
        else if (selected == last) setupHelp(c, "[MENU] EDIT RGB FOR ALTERNATE ROWS.", "DOWN FOR SCOPE STATUS COLORS.");
        else setupHelp(c, rows[selected - Meter::ThemeFirstRoleRow].help, "THEME USES THE DEFAULT COLOR.");
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::Menu) {
        using Item = Meter::SetupItem;
        struct Entry { const char *label, *line1, *line2; };
        const bool meterMode = meter.setupInstrument() == InstrumentScreen::Meter;
        const bool scopeMode = meter.setupInstrument() == InstrumentScreen::Scope;
        const Entry mode = {meterMode ? "METER" : scopeMode ? "SCOPE" : "GENERATOR",
                            meterMode ? "SET METER CONTROLS AND READOUT." :
                            scopeMode ? "SET CAPTURE, DISPLAY AND CONTROLS." : "OPEN THE SIGNAL GENERATOR TOOLS.",
                            "SOFTKEYS: TOP = TAP, BOTTOM = HOLD"};
        constexpr Entry items[]{
            {}, {"HOLD", "CHOOSE WHEN HOLD CAPTURES A READING", "AND HOW LONG IT WAITS."},
            {"POWER", "ADJUST BRIGHTNESS, IDLE TIMERS,", "AND BATTERY SETTINGS."},
            {"BUTTONS", "SET HOLD TIMES FOR THE POWER", "BUTTON AND FUNCTION KEYS."},
            {"THEME", "CHOOSE A COLOR THEME OR EDIT", "YOUR CUSTOM PALETTE."},
            {"FILES & LOGS", "BROWSE SAVED SCREENSHOTS AND", "RECORD METER SESSIONS."},
            {"MISC", "RESET SETTINGS OR OPEN DEBUG TOOLS.", ""},
            {"HELP", "FIND BUTTON SHORTCUTS AND TIPS", "FOR EACH INSTRUMENT."},
            {"SESSION LOG", "RECORD METER READINGS OR BROWSE", "SAVED MEASUREMENT SESSIONS."},
            {"GEN JACK SERIAL", "SEND READINGS AS LOGIC-LEVEL UART", "THROUGH THE GENERATOR OUTPUT JACK."},
            {"SCREEN CAPS", "BROWSE SAVED SCREEN CAPTURES.", ""},
            {"FORMAT STORAGE", "ERASE FILE STORAGE AND CREATE", "A NEW VOLUME AFTER CONFIRMATION."},
            {"RESET SETTINGS", "RESTORE DEFAULTS AND RESTART.", "KEEPS CALIBRATION AND SAVED FILES."},
            {"SERIAL DEBUG", "CONNECT TO CARLOSC DEBUG ON A PC.", "STARTS OFF AFTER EACH RESTART."},
        };
        const Entry files = {"FILES & LOGS", "BROWSE SAVED SCREEN CAPTURES.", ""};
        const Entry benchDebug = {"DEBUG LINK", "CHOOSE WHEN THE PC LINK STARTS.", ""};
        const Entry miscWithoutDebug = {"MISC", "RESTORE FACTORY SETTINGS.", ""};
        const auto entry = [&](Item item) -> const Entry & {
            if (item == Item::Controls) return mode;
            if (item == Item::Misc && !meter.usbControllerSetup()) return miscWithoutDebug;
            if (item == Item::DebugConnection && !meter.usbDebugSetup()) return benchDebug;
            if (item == Item::FilesOutput && !meterMode) return files;
            return items[unsigned(item)];
        };
        static_assert(std::size(items) == unsigned(Item::Count));
        const Item selected = Item(meter.setupRow());
        const auto parent = Meter::setupParent(selected);
        const auto list = meter.setupList(parent);
        const bool root = parent == Item::Count;
        if (!root) {
            SettingsPage filesList(c, entry(parent).label, list.size(), list.index(selected),
                                   Meter::setupToggle(selected) ? SettingAction::Edit : SettingAction::MenuOpen);
            for (unsigned i = filesList.first; i < filesList.end; ++i) {
                const Item item = list.item(i);
                const auto *label = entry(item).label;
                if (item != Item::Serial) filesList.row(i, label);
                else if (meter.serialOutput() && meter.serialBlocked()) filesList.row(i, label, "BUSY");
                else filesList.toggle(i, label, meter.serialOutput());
            }
            filesList.describe(entry(selected).line1, entry(selected).line2);
            return;
        }
        const bool toggle = Meter::setupToggle(selected);
        char version[32] = "v";
        std::strcat(version, FirmwareVersion);
        std::strcat(version, "-");
        auto *end = meterSessionDecimal(version + std::strlen(version), FirmwareBuild);
        if (*FirmwareRevision) {
            *end++ = ' ';
            end = std::strcpy(end, FirmwareRevision) + sizeof(FirmwareRevision) - 1;
        }
        *end = 0;
        SettingsListLayout layout;
        layout.overline = version;
        SettingsPage rootPage(c, "SETUP", list.size(), list.index(selected),
                              toggle ? SettingAction::Edit : SettingAction::MenuOpen, layout);
        for (unsigned i = rootPage.first; i < rootPage.end; ++i) {
            const Item item = list.item(i);
            auto icon = SectionIcon::None;
            switch (item) {
            case Item::Power: icon = SectionIcon::Power; break;
            case Item::Hold: icon = SectionIcon::Hold; break;
            case Item::Colors: icon = SectionIcon::View; break;
            case Item::Controls: case Item::Buttons: icon = SectionIcon::Controls; break;
            case Item::FilesOutput: icon = SectionIcon::Log; break;
            case Item::Help: icon = SectionIcon::Help; break;
            case Item::Misc: icon = SectionIcon::Controls; break;
            default: break;
            }
            rootPage.row(i, entry(item).label, nullptr, true, icon);
        }
        rootPage.describe(entry(selected).line1, entry(selected).line2);
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::ProbeZero) {
        drawMenuPage(c, "OHMS LEAD ZERO");
        if (meter.selected() != Function::Resistance) {
            c.text(19, 60, "DISCONNECT PROBES", 2, importantInk());
            c.text(19, 81, "FROM THE CIRCUIT.", 2, importantInk());
            c.text(19, 113, "F2 SWITCHES THE METER TO OHMS.", 1, helpInk());
            if (meter.functionLockedByHold(now))
                c.text(19, 134, "GO BACK AND RELEASE HOLD FIRST.", 1, helpInk());
            return;
        }
        c.text(19, 52, "HOLD PROBE TIPS TOGETHER FOR ABOUT 15 SECONDS.", 1, helpInk(Cyan));
        c.text(19, 68, "PRESS F1 SAVE WHEN THE READING IS STEADY.", 1, helpInk(Cyan));
        const int raw = meter.probeZeroCandidate(now);
        const auto field = [&](int y, const char *label, int value, const char *empty) {
            c.text(19, y, label, 1, defaultInk());
            if (value < 0) c.text(162, y, empty, 1, Muted);
            else {
                Reading r{Function::Resistance, Unit::Ohm, ReadingState::Number, value, {}, 2};
                char text[14];
                numberText(r, text);
                c.text(162, y, text, 1, highlightInk());
                c.text(168 + width(text, 1), y, "OHMS", 1, defaultInk());
            }
        };
        field(119, "LEADS NOW", raw, "WAITING");
        field(140, "LEAD OFFSET", meter.probeZero(), "NONE");
        c.text(19, 171, meter.functionLockedByHold(now) || meter.relative() || meter.display(now).chipRelative ?
               "EXIT AND RELEASE HOLD OR REL FIRST." : raw < 0 ? "USE THE 250 OHM RANGE, 0 TO 10 OHMS." :
               "APPLIED TO OHMS AFTER EACH POWER-UP.", 1, helpInk(Cyan));
        return;
    }
    if (meter.setupPage() == Meter::SetupPage::TypeKCalibration) {
        const auto &profiles = meter.typeKProfiles();
        const auto &probe = profiles.probes[profiles.active - 1];
        const bool second = meter.typeKSecondPoint();
        char title[] = "PROBE 0   POINT 1";
        title[6] += profiles.active;
        title[sizeof title - 2] += second;
        drawMenuPage(c, title, {{"0.1 C", HelpIcon::Horizontal}, {"1 C", HelpIcon::Vertical}});
        const auto field = [&](int y, const char *label, int value, const char *empty) {
            c.text(20, y, label, 1, defaultInk());
            if (value == TypeKProfiles::Unset) c.text(145, y, empty, 1, Muted);
            else {
                char text[14];
                Reading reading{Function::Temperature, Unit::Celsius, ReadingState::Number, value, {}, 1};
                numberText(reading, text, true);
                std::strcat(text, " C");
                c.text(145, y, text, 1, highlightInk());
            }
        };
        const int raw = meter.typeKCandidate(now);
        field(47, "PROBE NOW (RAW)", raw, "WAITING");
        field(63, "KNOWN REFERENCE", meter.typeKReference(), "");
        field(79, "SAVED REFERENCE", probe.reference(second), "NONE");
        c.text(20, 119, "ICE: PACK CRUSHED ICE WITH DISTILLED WATER.", 1, defaultInk());
        c.text(20, 131, "STIR SLURRY. USE 0.0 C WHEN STEADY.", 1, defaultInk());
        c.text(20, 148, "STEAM: USE THE LOCAL BOILING POINT FOR", 1, defaultInk());
        c.text(20, 160, "YOUR ELEVATION AND CURRENT PRESSURE.", 1, defaultInk());
        auto candidate = probe;
        const bool canSave = candidate.capture(second, raw, meter.typeKReference());
        c.text(20, 178, raw == TypeKProfiles::Unset ? "A LIVE ABSOLUTE READING IS REQUIRED." :
               !canSave ? "POINTS MUST BE ORDERED AND 10 C APART." :
               probe.firstRaw == TypeKProfiles::Unset ? "SAVE WHEN STEADY TO ENABLE POINT 2." :
               "SAVE WHEN THE READING IS STEADY.", 1, helpInk());
        const int save = keyX(0), change = keyX(1), clear = keyX(2), back = keyX(3);
        keyFrame(c, 0, false, Orange);
        menuKeyLabel(c, save, "SAVE", canSave ? defaultInk() : Muted);
        keyFrame(c, 1, false, Orange);
        menuKeyLabel(c, change, second ? "POINT 1" : "POINT 2", probe.firstRaw == TypeKProfiles::Unset ? Muted : defaultInk());
        if (second && probe.secondRaw != TypeKProfiles::Unset) {
            keyFrame(c, 2, false, Orange);
            menuKeyLabel(c, clear, "REMOVE 2", defaultInk());
        }
        keyFrame(c, 3, true, Orange, true);
        menuKeyLabel(c, back, "BACK", backInk());
        return;
    }
    using Field = Meter::ControlField;
    const bool typeK = meter.selected() == Function::Temperature;
    const auto field = meter.controlField(meter.controlRow());
    const auto action = field == Field::Precision && meter.largeReadout() ? SettingAction::ReadOnly : field == Field::Calibrate ? (meter.typeKProfiles().active ? SettingAction::MenuOpen : SettingAction::ReadOnly) :
                        (field == Field::ClearHistory || field == Field::ProbeZero) ? SettingAction::MenuOpen :
                        field == Field::Junction && !meter.editingManualJunction() ? SettingAction::ReadOnly : SettingAction::Edit;
    SettingsPage list(c, typeK ? "TYPE K" : "METER SETUP", meter.controlCount(), meter.controlRow(), action);
    drawSettingShortcuts(c, meter);
    const char *help1 = "", *help2 = "";
    for (unsigned row = list.first; row < list.end; ++row) {
        const char *label = "", *value = nullptr, *line1 = "", *line2 = "";
        const auto rowField = meter.controlField(row);
        bool toggle = false, on = false;
        char junction[14];
        switch (rowField) {
        case Field::LargeReadout:
            label = "LARGE READOUT"; on = meter.largeReadout(); toggle = true;
            line1 = "USE LARGE DIGITS FOR THE READING."; break;
        case Field::Precision:
            label = "DIGITS"; value = meter.largeReadout() || meter.highDetail() ? "FULL" : "STANDARD";
            line1 = meter.largeReadout() ? "LARGE READOUT USES ALL RANGE DIGITS." : "STANDARD: TWO DECIMALS FOR VOLTS/AMPS.";
            line2 = meter.largeReadout() ? "TURN IT OFF TO CHANGE DIGITS." : "FULL: SHOW ALL AVAILABLE RANGE DIGITS.";
            break;
        case Field::TrimZeros:
            label = "HIDE ZEROS"; on = meter.hideTrailingZeros(); toggle = true;
            line1 = "HIDE UNUSED ZEROS AFTER THE DECIMAL.";
            line2 = "FOR EXAMPLE, 9.0000 BECOMES 9.";
            break;
        case Field::ProbeZero:
            label = "OHMS LEAD ZERO"; line1 = "SAVE THE RESISTANCE OF SHORTED";
            line2 = "PROBE LEADS FOR OHMS READINGS."; break;
        case Field::ClearHistory:
            label = "CLEAR HISTORY"; line1 = "RESET STATISTICS AND TREND SAMPLES.";
            line2 = "YOU CAN CONFIRM OR CANCEL."; break;
        case Field::BarUnit:
            label = "BAR SCALE UNIT"; on = meter.barScaleUnit(); toggle = true;
            line1 = "SHOW THE UNIT BESIDE THE BAR SCALE.";
            break;
        case Field::Serial:
            label = "GEN JACK SERIAL";
            on = meter.serialOutput();
            if (on && meter.serialBlocked()) value = "BUSY";
            else toggle = true;
            line1 = "SEND READINGS AS LOGIC-LEVEL UART";
            line2 = "THROUGH THE GENERATOR OUTPUT JACK.";
            break;
        case Field::Source:
            label = "JUNCTION SOURCE"; value = meter.junctionSource() == JunctionSource::Manual ? "MANUAL" :
                meter.junctionSource() == JunctionSource::McuStartup ? "MCU AT STARTUP" : "MCU LIVE";
            line1 = "CHOOSE A MANUAL JACK TEMPERATURE";
            line2 = "OR USE THE PROCESSOR SENSOR.";
            break;
        case Field::Junction:
            label = "JUNCTION TEMP"; value = "WAITING";
            if (meter.displayedJunctionDeciC() != Meter::NoJunction) {
                junctionText(meter, junction);
                std::strcat(junction, " C");
                value = junction;
            }
            line1 = meter.junctionSource() == JunctionSource::Manual ? "SET THE JACK TEMPERATURE IN CELSIUS." :
                                                                     "READ FROM THE PROCESSOR SENSOR.";
            line2 = meter.junctionSource() == JunctionSource::Manual ? "" : "SELECT MANUAL SOURCE TO EDIT.";
            break;
        case Field::Profile: {
            const auto &profiles = meter.typeKProfiles();
            label = "PROBE PROFILE";
            if (profiles.active) {
                junction[0] = char('0' + profiles.active);
                junction[1] = 0;
                value = junction;
            } else value = "OFF";
            line1 = "MATCH THE NUMBER ON YOUR PROBE.";
            line2 = "OFF USES THE UNCORRECTED READING.";
            break;
        }
        case Field::Calibrate:
            label = "CALIBRATE PROBE";
            line1 = meter.typeKProfiles().active ? "SAVE ONE OR TWO KNOWN TEMPERATURES." : "SELECT A PROBE PROFILE FIRST.";
            break;
        case Field::Unit: {
            constexpr const char *Units[]{"CELSIUS", "FAHRENHEIT", "KELVIN"};
            label = "DISPLAY UNIT"; value = Units[unsigned(meter.temperatureUnit())];
            line1 = "CHOOSE THE UNIT FOR TYPE K READINGS.";
            break;
        }
        }
        const bool selected = row == meter.controlRow();
        if (toggle) list.toggle(row, label, on);
        else list.row(row, label, value, rowField != Field::Precision || !meter.largeReadout());
        if (selected) { help1 = line1; help2 = line2; }
    }
    list.describe(help1, help2);
}
constexpr unsigned Status = 1, Digits = 2, UnitLabel = 4, Relative = 8, MeterFrequencyLabel = 16;
constexpr unsigned MinimumLabel = 32, AllStatistics = MinimumLabel | (MinimumLabel << 1) | (MinimumLabel << 2);
constexpr unsigned TrendGraph = 256, Gauge = 512;
constexpr unsigned AllReadout = Status | Digits | UnitLabel | Relative | MeterFrequencyLabel;

bool usesDisplayFormat(Function function) {
    return function == Function::Dc || function == Function::Ac || function == Function::CurrentDc ||
           function == Function::CurrentAc || function == Function::Resistance || function == Function::Capacitance;
}

Statistic displayedNumber(const Reading &value, bool highDetail, bool hideTrailingZeros) {
    const Statistic raw{value.counts, value.decimals, value.unit};
    return value.state == ReadingState::Number ? meterDisplayValue(value.function, raw, highDetail, hideTrailingZeros) : raw;
}

Reading withDisplayNumber(Reading value, const Statistic &number) {
    value.counts = number.counts;
    value.decimals = number.decimals;
    value.unit = number.unit;
    return value;
}

static_assert([] {
    for (const auto &glyph : Glyphs6)
        if (glyph.x < 0 || glyph.x + glyph.width > (glyph.value == '.' ? 18 : 36) ||
            glyph.y < -2 || glyph.y + glyph.height > 44) return false;
    return true;
}(), "Incremental digit redraws require each glyph to fit its cell");

template<int Scale>
bool patchDigits(Canvas &c, int left, int y, const char *before, const char *digits, uint16_t ink, bool recolor) {
    constexpr const auto &Font = Scale == 1 ? Rom1 : Rom6;
    constexpr int FontScale = Scale == 1 ? 1 : 6;
    unsigned i = 0;
    while (before[i] && digits[i] && (before[i] == '.') == (digits[i] == '.')) ++i;
    if (before[i] || digits[i] || left < Scale) return false;
    int x = left;
    for (i = 0; digits[i]; ++i) {
        if (before[i] != digits[i]) {
            if (const auto *glyph = Font.find(before[i]))
                c.box(x + glyph->x * Scale / FontScale, y + glyph->y * Scale / FontScale,
                      glyph->width * Scale / FontScale, glyph->height * Scale / FontScale, c.paper());
            if (!recolor) c.digit<Scale>(x, y, digits[i], ink);
        }
        x += (digits[i] == '.' ? 3 : 6) * Scale;
    }
    if (recolor) c.digitsText(left, y, digits, Scale, ink);
    return true;
}

// OL describes a measurement limit. The packet contains no component-fault diagnosis.
const char *meterValueLabel(const Reading &value, bool relative) {
    if (value.state == ReadingState::Number) return symbol(value.unit);
    if (value.state != ReadingState::Overload) return "";
    if (relative || value.chipRelative) return "REL OVER RANGE";
    switch (value.function) {
    case Function::Dc: case Function::Ac:
    case Function::MillivoltsDc: case Function::MillivoltsAc: return "OVER RANGE";
    case Function::CurrentDc: case Function::CurrentAc:
    case Function::MilliampsDc: case Function::MilliampsAc: return "AMPS OVER RANGE";
    case Function::Resistance: return value.autoRange ? "OPEN CIRCUIT" : "OHMS OVER RANGE";
    case Function::Continuity: return "NO CONTINUITY";
    case Function::Diode: return "OPEN CIRCUIT";
    case Function::Capacitance:
    case Function::Temperature:
    default: return "OUT OF RANGE";
    }
}

constexpr int MeterDigitsLeft = 16, MeterUnitLeft = 250, MeterUnitRight = 302;
constexpr int MeterDigitsWidth = MeterUnitLeft - MeterDigitsLeft;
static_assert(5 * LargeDigitAdvance + LargePointAdvance + LargeMinusAdvance <= MeterDigitsWidth);

void componentCode(char (&text)[5], unsigned digits, int multiplier, bool fourDigit) {
    const unsigned length = fourDigit ? 3 : 2;
    const int point = int(length) + multiplier;
    unsigned out = length + 1;
    text[out] = 0;
    if (multiplier >= 0) text[--out] = char('0' + multiplier);
    for (unsigned i = length; i; --i) {
        text[--out] = char('0' + digits % 10);
        digits /= 10;
        if (int(i) == point + 1 && multiplier < 0) text[--out] = 'R';
    }
}

constexpr const char *BandNames[]{"BLACK", "BROWN", "RED", "ORANGE", "YELLOW", "GREEN",
                                  "BLUE", "VIOLET", "GRAY", "WHITE", "GOLD", "SILVER"};

unsigned multiplierBand(int exponent) { return unsigned(exponent < 0 ? 9 - exponent : exponent); }

int drawComponentBands(Canvas &c, int x, int y, const char *title, const unsigned *bands, unsigned count, uint16_t ink) {
    c.text(x, y, title, 1, ink);
    x += width(title, 1) + 4;
    constexpr uint16_t Bands[]{color(22, 19, 17), color(119, 62, 33), color(220, 37, 36), color(247, 127, 29),
                               color(247, 224, 55), color(41, 161, 70), color(32, 102, 228), color(166, 86, 208),
                               color(100, 100, 100), color(252, 250, 244)};
    constexpr uint16_t MetalBase[]{color(160, 106, 25), color(201, 207, 219)};
    constexpr uint16_t MetalHighlight[]{color(255, 232, 148), color(255, 255, 255)};
    constexpr unsigned Shine[]{3, 7, 13, 15, 11, 7, 3};
    constexpr int Pitch = 6;
    c.box(x, y, int(count) * Pitch + 2, std::size(Shine), color(172, 172, 172));
    for (unsigned i = 0; i < count; ++i) {
        const auto band = bands[i];
        if (band < std::size(Bands)) c.box(x + 1, y, 4, std::size(Shine), Bands[band]);
        else {
            const auto metal = band - std::size(Bands);
            for (unsigned row = 0; row < std::size(Shine); ++row)
                c.box(x + 1, y + int(row), 4, 1, shade565(MetalHighlight[metal], MetalBase[metal], Shine[row]));
        }
        x += Pitch;
    }
    return x + 10;
}

char *componentValueText(char *out, PreferredPart part, ComponentKind kind) {
    const int decade = part.exponent + 2;
    const char *suffix;
    int exponent;
    if (kind == ComponentKind::Inductor) {
        exponent = decade >= 0 ? 0 : decade >= -3 ? -3 : decade >= -6 ? -6 : -9;
        suffix = exponent == 0 ? "H" : exponent == -3 ? "mH" : exponent == -6 ? "uH" : "nH";
    } else {
        const Unit unit = kind == ComponentKind::Resistor ?
                         (decade >= 6 ? Unit::Megaohm : decade >= 3 ? Unit::Kiloohm : Unit::Ohm) :
                         decade >= 0 ? Unit::Farad : decade >= -3 ? Unit::Millifarad : decade >= -6 ? Unit::Microfarad :
                         decade >= -9 ? Unit::Nanofarad : Unit::Picofarad;
        exponent = meterUnitExponent(unit);
        suffix = symbol(unit);
    }
    const int shift = part.exponent - exponent;
    int64_t value = part.significand;
    for (int i = 0; i < shift; ++i) value *= 10;
    out = meterSessionDecimal(out, value, std::max(0, -shift));
    *out++ = ' ';
    return std::strcpy(out, suffix) + std::strlen(suffix);
}

bool capacitorCode(char (&code)[5], unsigned digits, int multiplier) {
    if (multiplier < -2 || multiplier > 7) return false;
    componentCode(code, digits, (multiplier + 10) % 10, false);
    return true;
}

void drawComponentMarkings(Canvas &c, PreferredPart part, ComponentKind kind, int x, int y, uint16_t ink,
                           unsigned tolerance = 0) {
    const unsigned sig = part.significand;
    const unsigned first = sig / 100, second = sig / 10 % 10, third = sig % 10;
    if (kind == ComponentKind::Capacitor) {
        char code[5];
        if (!third && capacitorCode(code, sig / 10, part.exponent + 13)) {
            char smd[16];
            std::strcpy(std::strcpy(smd, "pF CODE ") + 8, code);
            c.text(x, y, smd, 1, ink);
        }
        return;
    }
    if (kind == ComponentKind::Inductor) {
        const int multiplier = part.exponent + 7;
        if (third || multiplier < -2 || multiplier > 7) return;
        if (multiplier <= 3 && tolerance != ComponentCodes::TwentyPercent) {
            const unsigned bands[]{first, second, multiplierBand(multiplier), tolerance ? tolerance : 11u};
            x = drawComponentBands(c, x, y, "4-BAND", bands, std::size(bands), ink);
        }
        char code[5], smd[16];
        componentCode(code, sig / 10, multiplier, false);
        std::strcpy(std::strcpy(smd, "SMD ") + 4, code);
        c.text(x, y, smd, 1, ink);
        return;
    }
    if (part.exponent < -3 || part.exponent > 8) return;
    char smd3[5]{}, smd4[5]{};
    if (!third) {
        const unsigned bands[]{first, second, multiplierBand(part.exponent + 1), tolerance ? tolerance : 10u};
        x = drawComponentBands(c, x, y, "4-BAND", bands, std::size(bands), ink);
        componentCode(smd3, sig / 10, part.exponent + 1, false);
    }
    if (part.exponent >= -2) {
        const unsigned bands[]{first, second, third, multiplierBand(part.exponent), tolerance ? tolerance : 1u};
        x = drawComponentBands(c, x, y, "5-BAND", bands, std::size(bands), ink);
    }
    componentCode(smd4, sig, part.exponent, true);
    char smd[16];
    auto *out = std::strcpy(smd, "SMD ") + 4;
    if (*smd3) {
        out = std::strcpy(out, smd3) + std::strlen(smd3);
        *out++ = '/';
    }
    std::strcpy(out, smd4);
    c.text(x, y, smd, 1, ink);
}

void drawPreferredPart(Canvas &c, PreferredPart part, ComponentKind kind, int x, int y, uint16_t ink) {
    if (!part.significand) return;
    char label[40];
    auto *out = componentValueText(std::strcpy(label, "NEAR ") + 5, part, kind);
    *out++ = ' ';
    *out++ = ' ';
    if (part.deviation > 0) *out++ = '+';
    out = meterSessionDecimal(out, part.deviation, 2);
    *out++ = '%';
    *out = 0;
    c.text(x, y, label, 1, ink);
    const unsigned tolerance = kind == ComponentKind::Resistor ? measuredResistorToleranceBand(part) : 0;
    drawComponentMarkings(c, part, kind, x, y + 8, c.meterColor(MeterColor::Details, Muted), tolerance);
}

void drawComponentCodes(Canvas &c, const ComponentCodes &codes) {
    using Input = ComponentCodes::Input;
    constexpr const char *Kinds[]{"RESISTOR", "CAPACITOR", "INDUCTOR"};
    constexpr const char *Inputs[]{"VALUE", "SMD 3", "SMD 4", "4-BAND", "5-BAND"};
    constexpr const char *Live[]{"MEASURE IN OHMS FOR BANDS AND CODES.",
                                 "MEASURE IN FARADS FOR THE CAPACITOR CODE.",
                                 "MEASURE IN IMPEDANCE FOR BANDS AND CODE."};
    constexpr const char *DigitLabels[]{"FIRST", "SECOND", "THIRD"};
    const auto kind = unsigned(codes.kind);
    const bool bands = codes.bandsInput();
    const bool three = codes.threeDigits();
    const bool smd = codes.input == Input::Smd3 || codes.input == Input::Smd4;
    SettingsPage page(c, "COMPONENT CODES", codes.rowCount(), codes.row, SettingAction::Edit, {8, 8, 15});
    page.row(0, "COMPONENT", Kinds[kind]);
    page.row(1, "ENTER AS", Inputs[unsigned(codes.input)]);
    const unsigned digit[]{unsigned(codes.digits / (three ? 100 : 10)), unsigned(codes.digits / (three ? 10 : 1) % 10),
                           unsigned(codes.digits % 10)};
    for (unsigned i = 0; i < 2u + three; ++i) {
        const char number[]{char('0' + digit[i]), 0};
        page.row(2 + i, DigitLabels[i], bands ? BandNames[digit[i]] : number);
    }
    const unsigned multiplierRow = 4 + three;
    char multiplier[16];
    const char *scale = multiplier;
    if (bands) scale = BandNames[multiplierBand(codes.multiplier)];
    else if (smd && (codes.multiplier >= 0 || codes.kind == ComponentKind::Capacitor))
        *meterSessionDecimal(multiplier, (codes.multiplier + 10) % 10) = 0;
    else {
        *multiplier = 'x';
        unsigned factor = 1;
        for (int i = 0; i < codes.multiplier; ++i) factor *= 10;
        *meterSessionDecimal(multiplier + 1, factor, std::max(0, -int(codes.multiplier))) = 0;
    }
    page.row(multiplierRow, smd ? "MULTIPLIER CODE" : "MULTIPLIER", scale);
    constexpr const char *Tolerance[]{"UNSET", "1%", "2%", "", "", "0.5%", "0.25%", "0.1%", "0.05%", "", "5%", "10%", "20%"};
    static_assert(std::size(Tolerance) == ComponentCodes::TwentyPercent + 1);
    const auto *tolerance = Tolerance[codes.tolerance];
    page.row(multiplierRow + 1, "TOLERANCE", tolerance);
    char value[32];
    const auto part = codes.value();
    auto *end = componentValueText(value, part, codes.kind);
    if (codes.tolerance) std::strcpy(std::strcpy(end, " +/- ") + 5, tolerance);
    c.menuText(24, 160, value, c.ink());
    drawComponentMarkings(c, part, codes.kind, 24, 182, c.muted(), codes.tolerance);
    const char *description = codes.kind == ComponentKind::Capacitor ? "CAPACITOR CODES USE pF." :
                              codes.kind == ComponentKind::Inductor ? "BANDS AND SMD CODE USE uH." :
                              bands ? "TOLERANCE BAND IS SEPARATE FROM THE VALUE." : "RESISTOR CODES USE OHMS.";
    page.describe(Live[kind], description);
}

void drawVoltageTool(Canvas &c, const Meter &meter, uint32_t now) {
    const bool soc = meter.setupPage() == Meter::SetupPage::BatteryEstimate;
    const auto &battery = meter.batteryEstimate();
    const auto &reference = meter.voltageReference();
    const auto function = soc ? Function::Dc : reference.function();
    const auto reading = meter.voltageToolReading(function, now);
    const bool valid = reading.state == ReadingState::Number && reading.unit == Unit::Volt && reading.decimals <= 4;
    int64_t uv = reading.counts;
    for (unsigned i = reading.decimals; i < 6; ++i) uv *= 10;
    const auto nominal = reference.nominalMillivolts(valid ? uv : 0);
    SettingsPage page(c, soc ? "BATTERY ESTIMATE" : "VOLTAGE REFERENCE", soc ? 2 : 3,
                      soc ? battery.row : reference.row, SettingAction::Edit, {7, 9, 18});
    char label[32];
    using BatteryType = BatteryEstimate::Type;
    constexpr const char *Types[]{"AUTO", "LI-ION", "FLOODED", "ALKALINE", "NIMH", "9V ALK", "CR2032"};
    if (soc) {
        page.row(0, "BATTERY TYPE", Types[unsigned(battery.type)]);
        *meterSessionDecimal(label, battery.cells) = 0;
        page.row(1, "SERIES CELLS", battery.type == BatteryType::Alkaline9V ? "6 FIXED" : battery.cells ? label : "AUTO");
    } else {
        page.row(0, "INPUT", reference.ac ? "AC V" : "DC V");
        std::strcpy(meterSessionDecimal(label, nominal, 3), " V");
        page.row(1, "NOMINAL", reference.reference ? label : "AUTO");
        std::strcpy(meterSessionDecimal(label, reference.margin), "%");
        page.row(2, "MARGIN", label);
    }
    c.box(24, 109, 272, 1, c.border());
    c.text(24, 118, soc ? "PACK VOLTAGE" : reference.ac ? "READING (RMS)" : "LIVE READING", 1, c.muted());
    if (valid) std::strcpy(meterSessionDecimal(label, uv, 6), " V");
    else std::strcpy(label, reading.state == ReadingState::Overload ? "OVER RANGE" : "--");
    c.menuText(24, 130, label, c.ink());
    if (!soc && reference.ac && valid && reading.frequency.counts) {
        std::strcpy(meterSessionDecimal(label, reading.frequency.counts, reading.frequency.decimals),
                    reading.frequency.kilo ? " kHz" : " Hz");
        c.menuText(166, 130, label, c.ink());
    }
    bool aboveRested = false;
    if (valid && soc) {
        const auto mv = uv > 0 ? unsigned((uv + 500) / 1000) : 0;
        const auto result = battery.estimate(mv);
        const auto formatCharge = [&](const BatteryEstimate::Result &estimate) {
            auto *out = label;
            if (estimate.spread) {
                out = meterSessionDecimal(out, std::max(0, estimate.percent - estimate.spread));
                *out++ = '-';
                out = meterSessionDecimal(out, std::min(100, estimate.percent + estimate.spread));
            } else {
                *out++ = estimate.below ? '<' : '~';
                out = meterSessionDecimal(out, estimate.below && estimate.type == BatteryType::LiIon ? 5 : estimate.percent);
            }
            std::strcpy(out, "%");
        };
        if (result.matches == 1) {
            auto *out = std::strcpy(label, Types[unsigned(result.type)]) + std::strlen(Types[unsigned(result.type)]);
            *out++ = ' ';
            out = meterSessionDecimal(out, result.cells);
            std::strcpy(out, "S");
            c.text(24, 152, label, 1, c.muted());
            std::strcpy(meterSessionDecimal(label, result.millivoltsPerCell, 3), " V/CELL");
            c.text(24, 166, label, 1, c.muted());
            aboveRested = result.aboveRested;
            if (aboveRested) {
                c.text(153, 152, "ABOVE RESTED RANGE", 1, highlightInk());
                c.text(153, 166, "CHARGE UNKNOWN", 1, c.muted());
            } else {
                formatCharge(result);
                c.menuText(164, 154, label, c.ink());
            }
        } else {
            const auto series = battery.cells ? battery.cells : 1;
            const auto alkaline = BatteryEstimate{BatteryType::Alkaline, uint8_t(series)}.estimate(mv);
            const auto nimh = BatteryEstimate{BatteryType::NiMH, uint8_t(series)}.estimate(mv);
            if (battery.type == BatteryType::Auto && result.matches == 2 && alkaline.matches && nimh.matches) {
                c.text(24, 151, "ALKALINE", 1, c.muted());
                formatCharge(alkaline);
                c.menuText(153, 150, label, c.ink());
                c.text(24, 170, "NIMH", 1, c.muted());
                formatCharge(nimh);
                c.menuText(153, 169, label, c.ink());
            } else c.text(24, 158, result.matches ? "AMBIGUOUS. SELECT TYPE OR CELL COUNT." :
                                       "OUTSIDE SUPPORTED BATTERY VOLTAGE.", 1, highlightInk());
        }
    } else if (valid && nominal) {
        const int64_t target = int64_t(nominal) * 1000;
        const int64_t delta = uv - target;
        const auto magnitude = delta < 0 ? -delta : delta;
        const auto percent = (magnitude * 10000 + target / 2) / target;
        c.text(24, 152, reference.reference ? "REFERENCE" : "NEAREST NOMINAL", 1, c.muted());
        std::strcpy(meterSessionDecimal(label, nominal, 3), " V");
        c.menuText(24, 164, label, c.ink());
        c.text(166, 152, "DEVIATION", 1, c.muted());
        char *out = label;
        if (percent) *out++ = delta < 0 ? '-' : '+';
        std::strcpy(meterSessionDecimal(out, percent, 2), "%");
        c.menuText(166, 164, label, c.ink());
        const bool within = magnitude * 100 <= target * reference.margin;
        c.text(24, 188, within ? "WITHIN SET MARGIN" : "OUTSIDE SET MARGIN", 1, within ? c.muted() : highlightInk());
    } else if (valid) c.text(24, 158, "NO NEARBY NOMINAL. SELECT A REFERENCE.", 1, c.muted());
    const char *start = function == Function::Ac ? "[MENU] SELECT AC V." : "[MENU] SELECT DC V.";
    if (aboveRested) {
        page.describe("CHARGING OR SURFACE CHARGE.",
                      "RETEST WITH THE BATTERY RESTED.");
        return;
    }
    page.describe(!valid && meter.selected() != function ? start :
                  soc ? "MEASURE A RESTED, UNLOADED BATTERY." : "MARGIN COMPARES AGAINST NOMINAL.",
                  soc ? "ROUGH ESTIMATE. SELECT A TYPE IF UNSURE." : "DEVIATION IS FROM THE SET REFERENCE.");
}

void drawMeterUnits(Canvas &c, const Reading &value, uint16_t accent, const Reading *old) {
    constexpr Unit Ohms[]{Unit::Megaohm, Unit::Kiloohm, Unit::Ohm};
    constexpr Unit Farads[]{Unit::Farad, Unit::Millifarad, Unit::Microfarad, Unit::Nanofarad, Unit::Picofarad};
    const bool resistance = value.function == Function::Resistance;
    const bool capacitance = value.function == Function::Capacitance;
    const bool numeric = value.state == ReadingState::Number;
    const auto unitInk = value.estimate ? EstimateRed : c.meterColor(MeterColor::Unit, accent);
    constexpr int Span = MeterUnitRight - MeterUnitLeft;
    if (resistance || capacitance) {
        const auto *units = resistance ? Ohms : Farads;
        const auto count = resistance ? std::size(Ohms) : std::size(Farads);
        constexpr int Pitch = 23, RowHeight = 22, Center = 131;
        const int top = Center - (int(count) * Pitch - (Pitch - RowHeight)) / 2;
        for (unsigned i = 0; i < count; ++i) {
            const bool active = value.state != ReadingState::Waiting && value.unit == units[i];
            if (old) {
                const bool wasActive = old->state != ReadingState::Waiting && old->unit == units[i];
                if (wasActive == active && (!active || old->estimate == value.estimate)) continue;
            }
            const int y = top + int(i) * Pitch;
            const char *label = symbol(units[i]);
            if (active) c.filledLabel(MeterUnitLeft, y, Span, RowHeight, label, unitInk, 2);
            else c.tintedLabel(MeterUnitLeft, y, Span, RowHeight, label,
                               c.meterColor(MeterColor::Details, Muted), accent, 2);
        }
        return;
    }
    if (old && old->state == value.state && old->unit == value.unit && old->estimate == value.estimate) return;
    if (old) c.box(MeterUnitLeft, 111, Span, 31, c.paper());
    if (!numeric) return;
    const char *label = value.unit == Unit::Celsius ? "^C" : value.unit == Unit::Fahrenheit ? "^F" : symbol(value.unit);
    constexpr int Scale = 3;
    c.text(MeterUnitLeft + (Span - width(label, Scale)) / 2, 116, label, Scale, unitInk);
}

void drawDigitalReading(Canvas &c, const Reading &value, uint16_t accent, const Reading *old,
                        bool large, bool relative, bool shortHint) {
    char digits[14];
    numberText(value, digits, true);
    const bool numeric = value.state == ReadingState::Number;
    const bool estimate = value.estimate && numeric;
    const auto ink = estimate ? EstimateRed : value.state == ReadingState::Overload ? Yellow : c.meterColor(MeterColor::Reading, defaultInk());
    if (large) {
        char before[14];
        if (old) numberText(*old, before, true);
        c.largeNumber(digits, ink, MeterDigitsLeft, MeterDigitsWidth, old ? before : nullptr);
    } else {
        const int scale = width(digits, 6) <= MeterDigitsWidth ? 6 : width(digits, 4) <= MeterDigitsWidth ? 4 : 2;
        const int y = scale == 6 ? 87 : scale == 4 ? 95 : 103;
        const int x = MeterDigitsLeft + (MeterDigitsWidth - width(digits, scale)) / 2;
        bool patched = false;
        if (old) {
            char before[14];
            numberText(*old, before, true);
            if (numeric && old->state == ReadingState::Number) {
                const bool recolor = old->estimate != estimate;
                const bool sameSize = width(before, scale) == width(digits, scale);
                if (sameSize && scale == 6) patched = patchDigits<6>(c, x, y, before, digits, ink, recolor);
                if (sameSize && scale == 4) patched = patchDigits<4>(c, x, y, before, digits, ink, recolor);
            }
            if (!patched) c.box(MeterDigitsLeft, 85, MeterDigitsWidth, 47, c.paper());
            c.box(MeterDigitsLeft, 134, MeterDigitsWidth, 17, c.paper());
        }
        if (!patched) c.digitsText(x, y, digits, scale, ink);
    }
    if (value.state == ReadingState::Overload || shortHint) {
        const char *label = shortHint ? "SHORTED?" : meterValueLabel(value, relative);
        const int scale = large ? 1 : 2;
        int center = MeterDigitsLeft + MeterDigitsWidth / 2;
        if (value.state == ReadingState::Overload) {
            const auto &font = large ? Rom14 : Rom6;
            const int advance = large ? LargeDigitAdvance : 36;
            const int sign = large ? LargeMinusAdvance : advance;
            const int span = large ? sign + 2 * advance : width(digits, 6);
            const auto &o = *font.find('O');
            const auto &l = *font.find('L');
            center = MeterDigitsLeft + (MeterDigitsWidth - span) / 2 + sign +
                     (o.x + advance + l.x + l.width) / 2;
        }
        c.text(center - width(label, scale) / 2, large ? 176 : 136, label, scale, Yellow);
    }
    drawMeterUnits(c, value, accent, old);
}

void drawRelative(Canvas &c, bool active, int y, bool compactCharge, bool incremental) {
    // Compact current views share this line with the charge counter.
    const char *label = compactCharge ? "REL" : "RELATIVE";
    const int scale = compactCharge ? 1 : 2;
    const int span = width(label, scale) + scale;
    const int x = 296 - span;
    if (incremental) c.box(x, y - 1, span, 7 * scale + 2, c.paper());
    if (active) c.text(x, y, label, scale, c.meterColor(MeterColor::Range, Yellow));
}

constexpr int MeterTitleY = 38, MeterResistanceHintY = 54;
constexpr int MeterRangeTop = 61, MeterRangeHeight = 11;

void drawMeterRanges(Canvas &c, Function function, int current, uint16_t accent, bool incremental) {
    constexpr int Left = 19, Right = 306;
    const auto count = meterRangeCount(function);
    if (!count) return;
    constexpr int Padding = 3, Gap = 5;
    const auto inactive = c.meterColor(MeterColor::Details, Muted);
    const auto active = c.meterColor(MeterColor::Range, accent);
    if (incremental) c.box(Left, MeterRangeTop, Right - Left, MeterRangeHeight, c.paper());
    int x = Left;
    for (unsigned i = 0; i < count; ++i) {
        auto scale = meterRangeFullScale(function, i);
        if (scale.unit == Unit::Ohm && scale.counts >= 1000) {
            scale.unit = scale.counts >= 1000000 ? Unit::Megaohm : Unit::Kiloohm;
            scale.decimals = scale.unit == Unit::Megaohm ? 6 : 3;
        }
        int divisor = 1;
        for (unsigned decimal = 0; decimal < scale.decimals; ++decimal) divisor *= 10;
        // Show a whole-number ceiling. The reported range still follows the meter's exact limits.
        Reading fullScale;
        fullScale.state = ReadingState::Number;
        fullScale.counts = (scale.counts + divisor - 1) / divisor;
        if (fullScale.counts == 1000 && (scale.unit == Unit::Nanofarad || scale.unit == Unit::Microfarad)) {
            fullScale.counts = 1;
            scale.unit = scale.unit == Unit::Nanofarad ? Unit::Microfarad : Unit::Millifarad;
        }
        char label[14];
        numberText(fullScale, label);
        std::strcpy(label + std::strlen(label), symbol(scale.unit));
        const int span = width(label, 1) + 2 * Padding;
        if (int(i) == current) c.filledLabel(x, MeterRangeTop, span, MeterRangeHeight, label, active);
        else c.tintedLabel(x, MeterRangeTop, span, MeterRangeHeight, label, inactive, accent);
        x += span + Gap;
    }
}

void drawReadout(Canvas &c, const Meter &meter, const Reading &value, uint32_t now,
                 uint16_t accent, unsigned regions, const Reading *old, bool shortHint = false) {
    const bool estimate = value.estimate && value.state == ReadingState::Number;
    const bool large = meter.largeReadout() && meter.view() == MeterView::Digits;
    if (regions & Status) {
        // The Type K heading extends a few pixels past the other function names.
        const int StatusLeft = value.function == Function::Temperature ? 181 : 178;
        constexpr int StatusRight = 297;
        if (old) c.box(StatusLeft, 38, StatusRight - StatusLeft, MeterRangeTop - 38, c.paper());
        const bool held = meter.functionLockedByHold(now);
        const bool automatic = meter.holdMode() == MeterHoldMode::Auto;
        if (value.function == Function::Temperature && meter.typeKProfiles().active) {
            const auto &profiles = meter.typeKProfiles();
            char label[] = "PROBE 0 (UNCAL)";
            label[6] += profiles.active;
            if (profiles.probes[profiles.active - 1].offset != TypeKProfiles::Unset) label[7] = 0;
            c.text(25, 53, label, 1, c.meterColor(MeterColor::Details, Muted));
        }
        const auto currentRange = meterReportedRange(value);
        if (value.function == Function::Resistance) {
            if (old) c.box(24, MeterResistanceHintY, StatusLeft - 24, MeterRangeTop - MeterResistanceHintY, c.paper());
            const char *hint = meter.relative() || value.chipRelative ? "TAP REL TO CLEAR ZERO" :
                               held ? "RESUME TO ZERO LEADS" : meter.probeZero() >= 0 ? "OHMS LEAD ZERO ON" : "METER > OHMS LEAD ZERO";
            c.text(25, MeterResistanceHintY, hint, 1, Cyan);
        }
        if (held) {
            const char *label = automatic && meter.held() && meter.holdPhase() != MeterHoldPhase::Idle ? "AUTO HOLD" :
                                estimate ? "HOLD EST" : "HOLD";
            const bool blocked = meter.showBlockedFunction(now);
            const char *hint = blocked ? "TO CHANGE FUNCTION" : "TAP HOLD TO RESUME";
            const int center = (StatusLeft + StatusRight) / 2;
            c.outline(StatusLeft + 2, 38, StatusRight - StatusLeft - 4, 14, Yellow);
            const auto *badge = blocked ? "RELEASE HOLD" :
                                lowContinuityResistance(value, meter.relative()) ?
                                    (automatic ? "AUTO HOLD <10 OHM" : "HOLD LOW R <10 OHM") : label;
            c.text(center - width(badge, 1) / 2, 42, badge, 1, Yellow);
            c.text(center - width(hint, 1) / 2, 53, hint, 1, c.ink());
        } else {
            char delay[] = "DELAY 00";
            const unsigned seconds = meter.holdSeconds(now);
            delay[6] = seconds < 10 ? char('0' + seconds) : char('0' + seconds / 10);
            delay[7] = seconds < 10 ? 0 : char('0' + seconds % 10);
            constexpr char Selecting[] = "SELECTING", Waiting[] = "WAITING";
            const char *state = meter.holdPhase() == MeterHoldPhase::Delay ? (seconds ? delay : "HOLD WAIT") :
                                meter.holdPhase() != MeterHoldPhase::Idle && automatic ? "A-WAIT" :
                                meter.holdPhase() == MeterHoldPhase::Waiting ? "HOLD WAIT" :
                                meter.rangeStepping() ? (estimate ? "ESTIMATING" : "RANGE WAIT") :
                                estimate ? "ESTIMATING" : meter.failed() ? "CHECK METER" :
                                meter.changing() ? Selecting : !meter.live(now) ? "NO DATA" :
                                value.state == ReadingState::Waiting ? Waiting : value.diodeBeeper ? "BEEPER" : "";
            const bool rangeMode = meter.live(now) && !meter.changing() && !meter.failed() &&
                                   value.state != ReadingState::Waiting && hasRanges(value.function);
            const auto stateInk = estimate ? EstimateRed : c.meterColor(MeterColor::Mode, Muted);
            if (rangeMode) {
                const char *mode = value.autoRange ? "AUTO RANGE" : "MANUAL RANGE";
                const int span = width(mode, 1) + 8;
                c.filledLabel(296 - span, 39, span, 12, mode, value.autoRange ? Green : Yellow);
                const bool unknownRange = value.state == ReadingState::Overload && currentRange < 0;
                const char *hint = *state ? state : unknownRange ? "RANGE UNKNOWN" :
                                   value.autoRange ? "" : "HOLD RANGE FOR AUTO";
                c.text(292 - width(hint, 1), 53, hint, 1, stateInk);
            } else if (!*state && lowContinuityResistance(value, meter.relative())) {
                c.filledLabel(205, 39, 91, 12, "LOW R <10 OHM", Green);
            } else if (state == Selecting || state == Waiting) {
                const int span = width(state, 1) + 8;
                c.filledLabel(296 - span, 39, span, 12, state, helpInk());
            } else c.text(292 - width(state, 1), 43, state, 1, stateInk);
        }
        drawMeterRanges(c, value.function, currentRange, accent, old != nullptr);
    }
    if (regions & (Digits | UnitLabel))
        drawDigitalReading(c, value, accent, old, large, meter.relative(), shortHint);
    if (regions & MeterFrequencyLabel) {
        const int y = large ? 180 : 152;
        if (old) c.box(204, y - 2, 93, 15, c.paper());
        if (value.function == Function::Temperature) {
            char text[14];
            junctionText(meter, text);
            const int unitX = 292 - width("C", 1);
            const int valueX = unitX - 4 - width(text, 1);
            const auto *source = meter.junctionSource() == JunctionSource::Manual ? "CJ" : "CJ MCU";
            const auto ink = c.meterColor(MeterColor::Secondary, Muted);
            c.text(valueX - 6 - width(source, 1), y, source, 1, ink);
            c.text(valueX, y, text, 1, ink);
            c.text(unitX, y, "C", 1, ink);
        } else if (value.frequency.counts) {
            char text[14];
            Reading frequency;
            frequency.state = ReadingState::Number;
            frequency.counts = value.frequency.counts;
            frequency.decimals = value.frequency.decimals;
            numberText(frequency, text);
            const char *unit = value.frequency.kilo ? "kHz" : "Hz";
            const int unitX = 292 - width(unit, 1);
            const auto ink = c.meterColor(MeterColor::Secondary, accent);
            c.text(unitX - 5 - width(text, 1), y, text, 1, ink);
            c.text(unitX, y, unit, 1, ink);
        }
    }
    if (regions & Relative) {
        constexpr int x = 71, y = 174;
        if (old) c.box(25, y - 1, 40, 11, c.paper());
        if (meter.relative() || value.chipRelative)
            c.text(25, y, "REL", 1, c.meterColor(MeterColor::Range, Yellow));
        if (old) c.box(x, y - 1, 198 - x, 11, c.paper());
        if (const auto *reference = meter.relativeReference();
            reference && !value.chipRelative && (!large || value.state == ReadingState::Number)) {
            char text[14];
            numberText(*reference, text, true);
            const char *unit = symbol(reference->unit);
            const int n = width(text, 1);
            const char *label = width("REFERENCE", 1) + n + width(unit, 1) + 8 <= 198 - x ? "REFERENCE" : "ZERO";
            const int valueX = x + width(label, 1) + 4;
            c.text(x, y, label, 1, c.muted());
            c.text(valueX, y, text, 1, c.ink());
            c.text(valueX + n + 3, y, unit, 1, c.ink());
        }
    }
}

void drawMeterCharge(Canvas &c, const Statistic &charge, MeterView view, bool incremental, bool large = false) {
    const bool compact = view != MeterView::Digits;
    const int y = view == MeterView::Trend ? 94 : compact ? 82 : large ? 180 : 152;
    const int right = view == MeterView::Trend ? 114 : compact ? 260 : 292;
    if (incremental) c.box(right - 87, y - 2, 89, 12, c.paper());
    Reading reading;
    reading.state = ReadingState::Number;
    reading.counts = charge.counts;
    reading.decimals = charge.decimals;
    char text[14];
    numberText(reading, text, true);
    const auto *unit = charge.unit == Unit::Amp ? "Ah" : "mAh";
    const int unitX = right - width(unit, 1);
    const auto ink = c.meterColor(MeterColor::Secondary, Muted);
    c.text(unitX - 4 - width(text, 1), y, text, 1, ink);
    c.text(unitX, y, unit, 1, ink);
}

MeterStatistics displayStatistics(Function function, MeterStatistics statistics, bool highDetail, bool hideTrailingZeros) {
    if (statistics.count)
        for (auto &value : statistics.values) value = meterDisplayValue(function, value, highDetail, hideTrailingZeros);
    return statistics;
}

bool statisticsUseOneUnit(const MeterStatistics &statistics) {
    if (!statistics.count) return false;
    const auto unit = statistics.values[0].unit;
    return statistics.values[1].unit == unit && (!statistics.averageReady || statistics.values[2].unit == unit);
}

bool sharedStatisticsUnit(const MeterStatistics &statistics, const Reading &reading) {
    return reading.state == ReadingState::Number && statisticsUseOneUnit(statistics) &&
           reading.unit == statistics.values[0].unit;
}

void drawStatistics(Canvas &c, const MeterStatistics &statistics, bool sharedUnit, unsigned regions,
                    const MeterStatistics *old = nullptr) {
    constexpr const char *Labels[] = {"MIN", "MAX", "AVG"};
    constexpr int ValueOffset = 22;
    for (unsigned i = 0; i < std::size(Labels); ++i) {
        if (!(regions & (MinimumLabel << i))) continue;
        const int x = keyX(i);
        const int valueX = x + ValueOffset;
        const auto ink = c.meterColor(MeterColor(unsigned(MeterColor::Minimum) + i), Ink);
        if (old) c.box(valueX, InstrumentInfoY - 2, KeyWidth - ValueOffset, 12, c.paper());
        else c.text(x, InstrumentInfoY, Labels[i], 1, c.meterColor(MeterColor::StatNames, Muted));
        if (!statistics.count || (i == 2 && !statistics.averageReady)) {
            c.text(valueX, InstrumentInfoY, "--", 1, c.muted());
            continue;
        }
        const auto &value = statistics.values[i];
        const char *unit = sharedUnit ? "" : value.unit == Unit::Celsius ? "C" :
                           value.unit == Unit::Fahrenheit ? "F" : symbol(value.unit);
        const int unitWidth = *unit ? 2 + width(unit, 1) : 0;
        const int valueRoom = KeyWidth - ValueOffset - unitWidth;
        Reading reading;
        reading.state = ReadingState::Number;
        reading.counts = value.counts;
        reading.decimals = value.decimals;
        char text[14];
        numberText(reading, text, true);
        int divisor = 1;
        while (width(text, 1) > valueRoom && reading.decimals && divisor <= 100000000) {
            divisor *= 10;
            const auto counts = int64_t(value.counts);
            reading.counts = int32_t((counts + (counts < 0 ? -divisor / 2 : divisor / 2)) / divisor);
            --reading.decimals;
            numberText(reading, text, true);
        }
        if (width(text, 1) > valueRoom) std::strcpy(text, "...");
        c.text(valueX, InstrumentInfoY, text, 1, ink);
        if (*unit) c.text(valueX + width(text, 1) + 2, InstrumentInfoY, unit, 1, c.meterColor(MeterColor::Unit, Muted));
    }
}

static_assert([] {
    for (const auto &glyph : Glyphs1)
        if (glyph.x < 0 || glyph.x + glyph.width > (glyph.value == '.' ? 3 : 6) ||
            glyph.y < -2 || glyph.y + glyph.height > 10) return false;
    for (const auto &glyph : Glyphs2)
        if (glyph.x < 0 || glyph.x + glyph.width > (glyph.value == '.' ? 6 : 12) ||
            glyph.y < -5 || glyph.y + glyph.height > 19) return false;
    return true;
}(), "Compact readout redraw bounds must cover the glyph cells");

void drawCompactMeterValue(Canvas &c, const Meter &meter, const Reading &value, uint16_t accent, bool shortHint,
                           const Reading *old = nullptr, unsigned regions = Digits | UnitLabel | Relative) {
    if (meter.view() == MeterView::Trend) {
        if (old && !(regions & (Digits | UnitLabel | Relative))) return;
        constexpr int Left = 25, Right = 294;
        c.box(Left, 73, Right - Left + 1, 31, c.paper());
        drawHelpText(c, Left, 77, "HOLD [MENU] TO CLEAR", helpInk());
        if (meter.relative() || value.chipRelative)
            c.text(Left, 86, "REL", 1, c.meterColor(MeterColor::Range, Yellow));
        char text[14];
        numberText(value, text, true);
        const auto *label = meterValueLabel(value, meter.relative());
        const auto *shortLabel = shortHint ? " SHORTED?" : "";
        const int shortWidth = width(shortLabel, 1);
        const int labelX = Right - width(label, 1) - shortWidth;
        const int digitRight = labelX - (*label ? 5 : 0);
        constexpr int ReadingLeft = 143;
        const int scale = width(text, 4) <= digitRight - ReadingLeft ? 4 : 2;
        const auto ink = value.estimate ? EstimateRed : value.state == ReadingState::Overload ? Yellow :
                         c.meterColor(MeterColor::Reading, defaultInk());
        c.digitsText(digitRight - width(text, scale), scale == 4 ? 73 : 81, text, scale, ink);
        if (*label) c.text(labelX, 87, label, 1,
                           value.state == ReadingState::Overload ? Yellow : c.meterColor(MeterColor::Unit, accent));
        if (shortHint) c.text(Right - shortWidth, 87, shortLabel, 1, Yellow);
        return;
    }
    if (!old) c.box(25, 75, 270, 22, c.paper());
    if (!old || (regions & (Digits | UnitLabel))) {
        if (old) {
            char previous[14];
            numberText(*old, previous, true);
            const int digitsWidth = width(previous, 2);
            // Include the final glyph's full advance. The label is to the right of the digits.
            const int oldWidth = old->state == ReadingState::Overload ? 148 : old->state == ReadingState::Waiting ? digitsWidth + 2 :
                                 digitsWidth + 6 + width(symbol(old->unit), 1) + (shortHint ? 6 + width("SHORTED?", 1) : 0);
            c.box(25, 75, oldWidth, 22, c.paper());
        }
        char text[14];
        numberText(value, text, true);
        const auto ink = value.estimate ? EstimateRed : value.state == ReadingState::Overload ? Yellow : c.meterColor(MeterColor::Reading, defaultInk());
        c.text(25, 78, text, 2, ink);
        const char *label = meterValueLabel(value, meter.relative());
        if (*label) c.text(30 + width(text, 2), 82, label, 1, value.state == ReadingState::Overload ? Yellow : c.meterColor(MeterColor::Unit, accent));
        if (shortHint) c.text(36 + width(text, 2) + width(label, 1), 82, "SHORTED?", 1, Yellow);
    }
    if (!old || (regions & Relative)) {
        const bool charge = MeterCharge::supported(meter.selected());
        drawRelative(c, meter.relative() || value.chipRelative, charge ? 82 : 78, charge, old != nullptr);
    }
}

void drawMeterTrend(Canvas &c, const Meter &meter, uint16_t accent, MeterTrendCache *cache,
                    MeterTrendProjection *projection, bool incremental = false) {
    constexpr int Left = 25, Top = 105, Right = Left + MeterTrendColumns - 1, Bottom = 171;
    constexpr int Middle = (Top + Bottom) / 2;
    static_assert(Bottom <= UINT8_MAX);
    const auto traceInk = c.meterColor(MeterColor::Bar, accent);
    auto *const plot = cache ? cache->columns : nullptr;
    if (!incremental) {
        c.outline(Left - 1, Top - 1, MeterTrendColumns + 2, Bottom - Top + 3, Border);
        c.box(Left, Top, MeterTrendColumns, Bottom - Top + 1, c.paper());
        c.box(Left, Middle, MeterTrendColumns, 1, Border);
        if (plot) std::fill_n(plot, MeterTrendColumns, 0);
    }
    const bool alreadyFlat = incremental && cache->flat;
    if (cache) cache->flat = false;
    const unsigned count = meter.trendCount();
    if (!count) {
        if (projection) projection->count = 0;
        c.box(Left, Bottom + 5, MeterTrendColumns, 12, c.paper());
        c.box(125, 129, 70, 14, c.paper());
        c.centered(133, "NO SAMPLES", 1, Muted);
        return;
    }

    const auto [low, high] = meter.trendExtrema();
    // Unsigned distances let the centered bounds extend across zero safely.
    uint64_t minimum = meter.trendValue(low), maximum = meter.trendValue(high);
    uint64_t span = maximum - minimum;
    if (span) {
        const auto minimumSpan = 32 * std::max(meter.trendSampleStep(low), meter.trendSampleStep(high));
        if (span < minimumSpan) {
            const auto padding = minimumSpan - span;
            minimum -= padding / 2;
            maximum += padding - padding / 2;
            span = minimumSpan;
        }
    }
    unsigned shift = 0;
    constexpr unsigned Height = Bottom - Top - 4;
    while (span > (UINT64_MAX - UINT64_MAX / 2) / Height) { span >>= 1; ++shift; }
    unsigned reduction = 0;
    uint64_t reduced = span;
    while (reduced > UINT32_MAX / (Height + 1)) { reduced >>= 1; ++reduction; }
    const auto reducedSpan = uint32_t(reduced);
    const auto project = [&](unsigned i) {
        const auto value = meter.trendValue(i);
        if (!reduction) {
            const uint32_t delta = uint32_t(value) - uint32_t(minimum);
            return Bottom - 2 - int((delta * Height + reducedSpan / 2) / reducedSpan);
        }
        const uint64_t delta = (uint64_t(value) - uint64_t(minimum)) >> shift;
        auto distance = (uint32_t(delta >> reduction) * Height + reducedSpan / 2) / reducedSpan;
        // The reduced span is at least 32 million when shifted. Discarding
        // low bits changes the projected row by at most one pixel.
        const uint64_t numerator = delta * Height + span / 2;
        const auto product = uint64_t(distance) * span;
        if (product > numerator) --distance;
        else if (numerator - product >= span) ++distance;
        return Bottom - 2 - int(distance);
    };
    unsigned retained = 0;
    if (projection && span && count > 1) {
        const auto revision = meter.statisticsRevision();
        const auto added = revision - projection->revision;
        const bool sameScale = minimum == projection->minimum && maximum == projection->maximum;
        // Only keep rows when the revision and length agree with appending samples.
        if (sameScale && projection->count && added <= count &&
            count == std::min<unsigned>(projection->count + added, Meter::TrendCapacity)) {
            retained = count - added;
            projection->first = projection->slot(projection->count - retained);
        } else projection->first = 0;
        projection->count = sameScale ? count : 0;
        projection->minimum = minimum;
        projection->maximum = maximum;
        projection->revision = revision;
        // A moving scale can use the direct projection without filling a throwaway cache.
        if (!sameScale) projection = nullptr;
    }
    enum class Alignment { Left, Center, Right };
    const auto label = [&](const Statistic &format, const char *title, Alignment alignment, MeterColor role) {
        char digits[14];
        Reading reading;
        reading.state = ReadingState::Number;
        reading.counts = format.counts;
        reading.decimals = format.decimals;
        numberText(reading, digits, true);
        const auto *unit = symbol(format.unit);
        const int labelWidth = width(title, 1) + width(digits, 1) + width(unit, 1) + 8;
        const int x = alignment == Alignment::Left ? Left :
                      alignment == Alignment::Right ? Right - labelWidth : (Left + Right - labelWidth) / 2;
        c.text(x, Bottom + 9, title, 1, c.meterColor(MeterColor::StatNames, Muted));
        c.text(x + width(title, 1) + 4, Bottom + 9, digits, 1,
               c.meterColor(role, Ink));
        c.text(x + width(title, 1) + width(digits, 1) + 8, Bottom + 9, unit, 1, c.meterColor(MeterColor::Unit, Muted));
    };
    const auto lowLabel = meter.trendLabel(low), average = meter.trendAverage({low, high}), highLabel = meter.trendLabel(high);
    if (!incremental || cache->minimum != lowLabel || cache->average != average || cache->maximum != highLabel) {
        c.box(Left, Bottom + 5, MeterTrendColumns, 12, c.paper());
        label(lowLabel, "MIN", Alignment::Left, MeterColor::Minimum);
        label(average, "AVG", Alignment::Center, MeterColor::Average);
        label(highLabel, "MAX", Alignment::Right, MeterColor::Maximum);
        if (cache) {
            cache->minimum = lowLabel;
            cache->average = average;
            cache->maximum = highLabel;
        }
    }

    const auto column = [&](int x, int first, int last) {
        // Store absolute rows. Zero denotes an empty column.
        const uint16_t span = uint16_t(first | (last << 8));
        const auto old = incremental ? plot[x - Left] : 0;
        if (old == span) return;
        if (old) {
            const int oldFirst = old & 255, oldLast = old >> 8;
            const auto erase = [&](int from, int to) {
                if (from > to) return;
                c.box(x, from, 1, to - from + 1, c.paper());
                if (from <= Middle && to >= Middle) c.box(x, Middle, 1, 1, Border);
            };
            if (!span) erase(oldFirst, oldLast);
            else {
                erase(oldFirst, std::min(oldLast, first - 1));
                erase(std::max(oldFirst, last + 1), oldLast);
                // Shared rows already contain the trace color.
                const int tail = std::max(first, oldLast + 1);
                c.box(x, first, 1, std::min(last, oldFirst - 1) - first + 1, traceInk);
                c.box(x, tail, 1, last - tail + 1, traceInk);
            }
        } else if (span) c.box(x, first, 1, last - first + 1, traceInk);
        if (plot) plot[x - Left] = span;
    };
    if (count == 1) {
        constexpr int Center = (Left + Right) / 2;
        for (int x = Left; x <= Right; ++x) {
            if (std::abs(x - Center) <= 1) column(x, Middle - 1, Middle + 1);
            else if (incremental) column(x, 0, 0);
        }
        return;
    }
    const int segments = int(count - 1);
    const int step = (Right - Left) / segments, remainder = (Right - Left) % segments;
    const auto drawColumns = [&](auto rowAt) {
        int previousX = Left, previousY = rowAt(0);
        column(previousX, previousY, previousY);
        if (count == Meter::TrendCapacity) {
            constexpr int Segments = Meter::TrendCapacity - 1;
            constexpr int Gaps = Right - Left - Segments;
            static_assert(Gaps > 0 && Gaps < Segments);
            int point = 1;
            const auto drawRun = [&](int end) {
                while (point < end) {
                    const int y = rowAt(point++);
                    column(++previousX, std::min(previousY, y), std::max(previousY, y));
                    previousY = y;
                }
            };
            // At full history the few extra columns occur at fixed positions.
            for (int gap = 1; gap <= Gaps; ++gap) {
                drawRun((gap * Segments + Gaps - 1) / Gaps);
                const int y = rowAt(point++);
                const int middle = previousY + (y - previousY) / 2;
                column(++previousX, std::min(previousY, middle), std::max(previousY, middle));
                column(++previousX, std::min(middle, y), std::max(middle, y));
                previousY = y;
            }
            drawRun(count);
            return;
        }
        int carry = 0;
        for (unsigned i = 1; i < count; ++i) {
            int x = previousX + step;
            carry += remainder;
            if (carry >= segments) { carry -= segments; ++x; }
            const int y = rowAt(i);
            if (x == previousX + 1) column(x, std::min(previousY, y), std::max(previousY, y));
            else {
                for (int at = previousX + 1, prior = previousY; at <= x; ++at) {
                    const int row = previousY + (y - previousY) * (at - previousX) / (x - previousX);
                    column(at, std::min(prior, row), std::max(prior, row));
                    prior = row;
                }
            }
            previousX = x;
            previousY = y;
        }
    };
    if (!span) {
        if (!alreadyFlat)
            for (int x = Left; x <= Right; ++x) column(x, Middle, Middle);
        if (cache) cache->flat = true;
    }
    else if (!projection) drawColumns(project);
    else drawColumns([&](unsigned i) {
        auto &row = projection->rows[projection->slot(i)];
        if (i >= retained) row = uint8_t(project(i));
        return int(row);
    });
}


struct DialPoint { int x, y; };
// A moving-coil meter has a circular scale and equal angular divisions. Its pivot
// lies below the visible scale window. Store one half of the 92-degree sweep in Q10.
constexpr int DialX = 160, DialY = 268, DialWindowBottom = 180, DialSubpixel = 64;
constexpr int DialBaseRadius = 144, DialTipRadius = 155;
static_assert(DialWindowBottom - (DialY - DialTipRadius) + 1 <= MeterNeedleBacking::MaxRows);
constexpr uint16_t DialArc[][2] = {
    {0, 1024}, {16, 1024}, {33, 1023}, {49, 1023}, {66, 1022}, {82, 1021},
    {99, 1019}, {115, 1018}, {131, 1016}, {147, 1013}, {164, 1011}, {180, 1008},
    {196, 1005}, {212, 1002}, {228, 998}, {244, 994}, {260, 990}, {276, 986},
    {292, 982}, {308, 977}, {323, 972}, {339, 966}, {354, 961}, {370, 955},
    {385, 949}, {400, 943}, {415, 936}, {430, 929}, {445, 922}, {460, 915},
    {474, 907}, {489, 900}, {503, 892}, {518, 884}, {532, 875}, {546, 867},
    {560, 858}, {573, 849}, {587, 839}, {600, 830}, {613, 820}, {626, 810},
    {639, 800}, {652, 789}, {665, 779}, {677, 768}, {689, 757}, {701, 746},
    {713, 735}, {725, 723}, {737, 711},
};
static_assert(2 * (std::size(DialArc) - 1) == MeterDial::Steps);

// Geometry stays in 1/64-pixel coordinates until the line is rasterized.
DialPoint dialPoint(int mark, int radius) {
    const int offset = mark - MeterDial::Steps / 2;
    const auto &direction = DialArc[std::abs(offset)];
    const int x = (radius * direction[0] + 8) / 16;
    const int y = (radius * direction[1] + 8) / 16;
    return {DialX * DialSubpixel + (offset < 0 ? -x : x), DialY * DialSubpixel - y};
}

constexpr int dialPixel(int coordinate) { return (coordinate + DialSubpixel / 2) / DialSubpixel; }

// Walk one pixel at a time on the major axis, retaining fractional coverage on the other.
template<class Draw>
void dialSamples(int first, int last, int acrossFirst, int acrossLast, bool includeEnd, Draw draw) {
    const int start = dialPixel(first), end = dialPixel(last);
    const int span = last - first;
    if (span <= 0) return;
    const int gradient = (acrossLast - acrossFirst) * (DialSubpixel * DialSubpixel) / span;
    int across = acrossFirst * DialSubpixel + (start * DialSubpixel - first) * gradient / DialSubpixel;
    for (int at = start; at < end + int(includeEnd); ++at, across += gradient) {
        const int rounded = (across + DialSubpixel / 2) / DialSubpixel;
        draw(at, rounded / DialSubpixel, unsigned((rounded % DialSubpixel) * 15 + DialSubpixel / 2) / DialSubpixel);
    }
}

void dialStrokePixel(uint16_t *pixel, int stride, uint16_t ink, unsigned fraction, bool bold) {
    *pixel = shade565(ink, *pixel, 15 - fraction);
    if (bold) {
        pixel += stride;
        *pixel = ink;
    }
    if (fraction) pixel[stride] = shade565(ink, pixel[stride], fraction);
}

void dialLine(Canvas &c, DialPoint from, DialPoint to, uint16_t ink) {
    ink = uiInk(ink);
    const int run = std::abs(to.x - from.x), rise = std::abs(to.y - from.y);
    const int stepX = from.x < to.x ? 1 : -1, stepY = from.y < to.y ? Width : -Width;
    const bool shallow = run >= rise;
    const int major = shallow ? run : rise, minor = shallow ? rise : run;
    const int along = shallow ? stepX : stepY, across = shallow ? stepY : stepX;
    auto *pixel = c.pixelAt(from.x, from.y);
    // Step in the major axis every pixel. Keep the original Bresenham tie rounding.
    int error = major / 2;
    for (int step = 0; step < major; ++step) {
        *pixel = ink;
        pixel += along;
        error += minor;
        if (error >= major) {
            error -= major;
            pixel += across;
        }
    }
    *pixel = ink;
}

void meterScaleText(const MeterDial &scale, int division, char (&text)[14]) {
    Reading tick;
    tick.state = ReadingState::Number;
    tick.counts = scale.low + (scale.high - scale.low) * division / scale.divisions;
    tick.decimals = scale.decimals;
    while (tick.decimals && tick.counts % 10 == 0) { tick.counts /= 10; --tick.decimals; }
    numberText(tick, text);
}

uint16_t meterGaugeInk(const Reading &reading, uint16_t accent) {
    return reading.estimate ? EstimateRed : reading.state == ReadingState::Overload ? Yellow : accent;
}

void drawMeterDial(Canvas &c, const MeterDial &dial, const Reading &reading, uint16_t accent,
                   const MeterDial *old = nullptr, MeterNeedleBacking *backing = nullptr) {
    if (!old || !dial.sameScale(*old)) {
        c.box(17, 98, 286, 90, c.paper());
        const auto arc = uiInk(c.meterColor(MeterColor::Arc, Border));
        auto previous = dialPoint(0, DialBaseRadius);
        for (int i = 1; i <= MeterDial::Steps; ++i) {
            const auto next = dialPoint(i, DialBaseRadius);
            dialSamples(previous.x, next.x, previous.y, next.y, i == MeterDial::Steps,
                        [&](int x, int y, unsigned fraction) {
                            dialStrokePixel(c.pixelAt(x, y), Width, arc, fraction, c.meterBold(MeterColor::Arc));
                        });
            previous = next;
        }
        const auto scaleInk = c.meterColor(MeterColor::ScaleNumbers, Muted);
        for (int i = 0; i <= dial.divisions * 5; ++i) {
            const int tick = (i * MeterDial::Steps + dial.divisions * 5 / 2) / (dial.divisions * 5);
            const bool major = i % 5 == 0;
            const auto base = dialPoint(tick, DialBaseRadius);
            const auto end = dialPoint(tick, DialBaseRadius + (major ? 11 : 5));
            const auto ink = uiInk(c.meterColor(MeterColor::Ticks, major ? Ink : Muted));
            dialSamples(end.y, base.y, end.x, base.x, true, [&](int y, int x, unsigned fraction) {
                dialStrokePixel(c.pixelAt(x, y), 1, ink, fraction, c.meterBold(MeterColor::Ticks));
            });
            if (!major || !dial.scaleKnown) continue;
            char value[14];
            meterScaleText(dial, i / 5, value);
            const auto at = dialPoint(tick, DialTipRadius + 10);
            c.text(dialPixel(at.x) - width(value, 1) / 2, dialPixel(at.y) - 4, value, 1, scaleInk);
        }
        if (dial.scaleKnown) c.text(25, 177, symbol(dial.unit), 1, scaleInk);
    } else if (backing) {
        for (int i = 0; i < backing->count; ++i) {
            const auto &row = backing->rows[i];
            std::copy_n(row.pixels, 3, c.pixelAt(row.x, backing->top + i));
        }
    }
    if (backing) backing->count = 0;
    if (dial.mark < 0) return;
    const auto tip = dialPoint(dial.mark, DialTipRadius);
    const int center = DialX * DialSubpixel, bottom = DialWindowBottom * DialSubpixel;
    const int root = center + (tip.x - center) * (DialY * DialSubpixel - bottom) / (DialY * DialSubpixel - tip.y);
    const auto fallback = renderingTheme == UiTheme::Graphite ? highlightInk(accent) : accent;
    const auto ink = uiInk(meterGaugeInk(reading, c.meterColor(MeterColor::Needle, fallback)));
    if (backing) backing->top = dialPixel(tip.y);
    dialSamples(tip.y, bottom, tip.x, root, true, [&](int y, int x, unsigned fraction) {
        auto *pixel = c.pixelAt(x, y);
        if (backing) {
            auto &row = backing->rows[backing->count++];
            row.x = uint16_t(x);
            std::copy_n(pixel, 3, row.pixels);
        }
        dialStrokePixel(pixel, 1, ink, fraction, c.meterBold(MeterColor::Needle));
    });
}

void drawMeterBar(Canvas &c, const MeterDial &scale, const Reading &reading, uint16_t accent, bool scaleUnit,
                  const MeterDial *old = nullptr, const Reading *oldReading = nullptr) {
    constexpr int Left = 30, Top = 114, BarWidth = 260, BarHeight = 15;
    const auto fill = [](int mark) { return (std::max(mark, 0) * BarWidth + MeterDial::Steps / 2) / MeterDial::Steps; };
    const auto fillInk = c.meterColor(MeterColor::Bar, accent);
    const auto ink = meterGaugeInk(reading, fillInk);
    const int filled = fill(scale.mark);
    if (!old || !scale.sameScale(*old)) {
        c.box(24, 109, 272, 39, c.paper());
        c.outline(Left - 1, Top - 1, BarWidth + 2, BarHeight + 2, Muted);
        c.box(Left, Top, BarWidth, BarHeight, Border);
        if (filled) c.box(Left, Top, filled, BarHeight, ink);
        if (!scale.scaleKnown) return;
        for (int i = 0; i <= scale.divisions; ++i) {
            const int x = Left + (i * (BarWidth - 1) + scale.divisions / 2) / scale.divisions;
            c.box(x, Top + BarHeight + 1, 1, 5, c.meterColor(MeterColor::Ticks, Muted));
            char value[14];
            meterScaleText(scale, i, value);
            const bool last = i == scale.divisions;
            const auto *unit = last && scaleUnit ? symbol(scale.unit) : "";
            const int valueWidth = width(value, 1);
            const int total = *unit ? valueWidth + 4 + width(unit, 1) : valueWidth;
            const int start = i == 0 ? x : last ? x - total + 1 : x - total / 2;
            const auto scaleInk = c.meterColor(MeterColor::ScaleNumbers, Muted);
            c.text(start, 138, value, 1, scaleInk);
            if (*unit) c.text(start + valueWidth + 4, 138, unit, 1, c.meterColor(MeterColor::Unit, Muted));
        }
        return;
    }

    const int before = fill(old->mark);
    const int start = meterGaugeInk(*oldReading, fillInk) == ink ? before : 0;
    if (filled > start) c.box(Left + start, Top, filled - start, BarHeight, ink);
    if (filled < before) c.box(Left + filled, Top, before - filled, BarHeight, Border);
}

uint16_t meterAccent(Function fn) {
    switch (fn) {
    case Function::Resistance:
    case Function::Continuity:
    case Function::Diode: return Yellow;
    case Function::Capacitance: return color(238, 129, 150);
    case Function::CurrentDc: case Function::CurrentAc:
    case Function::MilliampsDc: case Function::MilliampsAc: return Blue;
    case Function::Temperature: return Orange;
    case Function::Other: return Muted;
    default: return Green;
    }
}

void drawMeterControlGuide(Canvas &c) {
    drawPanelHeader(c, "METER", {{"FUNCTION", HelpIcon::Horizontal}, {"VIEW", HelpIcon::Vertical}},
                    {{"[MENU] SETUP"}});
}

const char *meterJacks(Function fn) {
    switch (fn) {
    case Function::CurrentDc:
    case Function::CurrentAc: return "COM + 10A";
    case Function::MilliampsDc:
    case Function::MilliampsAc: return "COM + mA";
    default: return "";
    }
}
}

void drawRotations(Canvas &c, const Meter &meter) {
    const auto &settings = meter.rotations();
    const bool screens = meter.editingScreens();
    c.clear();
    if (meter.instrumentPicker()) {
        constexpr const char *names[] = {"METER", "SCOPE", "SIGNAL GEN", "IMPEDANCE", "COMPONENT CODES", "BATTERY ESTIMATE", "VOLTAGE REFERENCE"};
        constexpr const char *descriptions[] = {"MEASURE VOLTAGE, RESISTANCE, AND CURRENT.",
                                                "VIEW AND MEASURE WAVEFORMS.", "OUTPUT A TEST WAVEFORM.",
                                                "MEASURE ESR AND INDUCTANCE WITH A SERIES RESISTOR.",
                                                "TRANSLATE VALUES, SMD CODES AND BANDS.",
                                                "ESTIMATE CHARGE FROM BATTERY VOLTAGE.",
                                                "COMPARE AC OR DC VOLTAGE TO A NOMINAL."};
        static_assert(std::size(names) == unsigned(InstrumentScreen::Count) &&
                      std::size(descriptions) == std::size(names));
        const bool order = meter.instrumentChoice() == InstrumentScreen::Count;
        constexpr SettingsListLayout Rows{unsigned(InstrumentScreen::Count) + 1, 14, 17};
        SettingsPage list(c, "INSTRUMENTS", meter.instrumentPickerCount(),
                          meter.instrumentPickerRow(meter.instrumentChoice()), SettingAction::MenuOpen, Rows);
        list.row(0, "MODE ORDER");
        for (unsigned i = std::max(1u, list.first); i < list.end; ++i)
            list.row(i, names[unsigned(meter.instrumentPickerChoice(i))]);
        if (order) list.describe("CHANGE THE ORDER USED BY [MODE].");
        else list.describe(descriptions[unsigned(meter.instrumentChoice())]);
        return;
    }
    const auto page = drawMenuPage(c, screens ? "MODE ORDER" : "FUNCTION ORDER",
                                   {{"SELECT", HelpIcon::Vertical}, {"MOVE", HelpIcon::Horizontal}}, {{"[MENU] OPEN"}});
    constexpr const char *Instruments[] = {"MULTIMETER", "OSCILLOSCOPE", "GENERATOR", "IMPEDANCE", "COMPONENT CODES", "BATTERY ESTIMATE", "VOLTAGE REFERENCE"};
    static_assert(std::size(Instruments) == unsigned(InstrumentScreen::Count));
    const auto rows = [&](const auto &list, auto name) {
        constexpr int CompactPitch = 11, FirstRow = PanelTop + 7;
        constexpr unsigned CompactRows = (MenuPage::Bottom - FirstRow) / CompactPitch;
        const auto visible = screens ? 5u : CompactRows;
        const auto window = page.follow(std::size(list.order), visible, meter.rotationRow());
        for (unsigned row = window.first; row < window.end; ++row) {
            const auto item = list.order[row];
            const int y = screens ? 55 + 26 * int(row - window.first) : FirstRow + CompactPitch * int(row - window.first);
            const auto stripe = page.stripe(row, y - (screens ? 5 : 2), screens ? 26 : CompactPitch);
            const bool active = row == meter.rotationRow();
            const auto nameInk = active ? Green : Ink;
            const bool enabled = list.enabled(item);
            const bool available = !screens || meter.instrumentAvailable(InstrumentScreen(item));
            const char *state = !available ? "UNAVAILABLE" : enabled ? "IN CYCLE" : "SKIPPED";
            if (active) c.box(17, y - (screens ? 3 : 0), 2, screens ? 13 : 7, Green);
            if (screens) {
                menuRowText(c, 27, y, name(item), 165, nameInk);
                menuRowText(c, 197, y, state, 104, enabled ? Ink : Muted);
            } else {
                c.text(27, y, name(item), 1, nameInk);
                c.text(197, y, state, 1, enabled ? Ink : Muted);
            }
        }
        const auto item = list.order[meter.rotationRow()];
        if (screens && !meter.instrumentAvailable(InstrumentScreen(item))) return "UNAVAILABLE";
        if (!list.enabled(item)) return "INCLUDE";
        return (list.mask & (list.mask - 1)) ? "SKIP" : "KEEP ONE";
    };
    const auto toggle = screens ? rows(settings.screens, [&](unsigned i) { return Instruments[i]; }) :
                                 rows(settings.functions, [](unsigned i) { return meterFunctionLabel(Function(i)); });
    const char *actions[] = {toggle, screens ? "FUNCTIONS" : "MODES", "RESET", "DONE"};
    const bool canToggle = !std::strcmp(toggle, "SKIP") || !std::strcmp(toggle, "INCLUDE");
    for (unsigned i = 0; i < std::size(actions); ++i) {
        drawFooterKey(c, i, actions[i], !i && !canToggle ? Muted : defaultInk(), false, i == 3, 1);
    }
}

struct MeterPlacement {
    int face = 0, readout = 0, auxiliary = 0;
};

static MeterPlacement meterPlacement(MeterView view) {
    // Vertical offsets put the dial below the reading, with statistics and keys beneath it.
    return view == MeterView::Analog ? MeterPlacement{0, -3, -4} : MeterPlacement{};
}

static const MeterAppearance *effectiveMeterAppearance(const Meter &meter) {
    return renderingColors.custom() ? meter.faceAppearance() : nullptr;
}

static Canvas meterCanvas(uint16_t *pixels, int offset, const MeterAppearance *appearance) {
    const uint16_t paper = appearance ? appearance->get(MeterColor::Background, Background) : Background;
    return Canvas(pixels, offset, nullptr, paper, appearance);
}

static void drawMeterFrame(uint16_t *pixels, const Meter &meter, uint32_t now, MeterTrendCache *trend,
                           MeterTrendProjection *projection = nullptr, const MeterDial *gauge = nullptr,
                           const Reading *reading = nullptr, const Statistic *number = nullptr, MeterNeedleBacking *needleBacking = nullptr) {
    const auto *appearance = effectiveMeterAppearance(meter);
    const auto makeCanvas = [&](int offset) { return meterCanvas(pixels, offset, appearance); };
    const auto fn = meter.selected();
    auto c = makeCanvas(0);
    if (!appearance && meter.rotationMenu()) { drawRotations(c, meter); return; }
    const auto accent = meterAccent(fn);
    c.clear();
    if (meter.clearHistoryPending()) {
        drawMenuPage(c, "CLEAR HISTORY", {}, {{"[F1] CLEAR"}});
        c.centered(77, "CLEAR STATISTICS", 2, Yellow);
        c.centered(98, "AND TREND?", 2, Yellow);
        c.centered(135, "THE METER WILL KEEP SAMPLING", 1, Muted);
        keyFrame(c, 0, false, Yellow);
        menuKeyLabel(c, 4, "CLEAR", Ink);
        keyFrame(c, 3, false, Yellow);
        menuKeyLabel(c, 241, "BACK", Ink);
        return;
    }
    const auto placement = meter.info() ? MeterPlacement{} :
                           meterPlacement(meter.view());
    auto face = makeCanvas(placement.face);
    auto readout = makeCanvas(placement.readout);
    auto auxiliary = makeCanvas(placement.auxiliary);
    const auto functionInk = c.meterColor(MeterColor::Function, accent);
    const auto detailsInk = c.meterColor(MeterColor::Details, Muted);
    const int panelHeight = MeterPanelHeight;
    if (!meter.info() && meter.favoriteKey() == Key::Count)
        face.outline(12, PanelTop, 296, panelHeight, Border);
    if (meter.favoriteKey() != Key::Count) {
        char title[] = "ASSIGN F1";
        title[8] += unsigned(meter.favoriteKey());
        drawMenuPage(face, title, {{"COLUMN", HelpIcon::Horizontal}, {"BROWSE", HelpIcon::Vertical}},
                        {{"[MENU] ASSIGN"}});
        face.text(19, 43, "F1-F4: SET POSITION", 1, helpInk());
        const auto &cycle = meter.editingCycle();
        char used[] = "0/4 IN CYCLE";
        used[0] += cycle.size();
        face.text(170, 43, used, 1, Ink);
        for (unsigned i = 0; i < unsigned(Function::Other); ++i) {
            const int x = 23 + 145 * int(i / Meter::FavoriteRows), y = 64 + 18 * int(i % Meter::FavoriteRows);
            if (Function(i) == meter.functionChoice()) face.box(x - 5, y - 2, 2, 11, Green);
            const auto position = cycle.index(Function(i));
            face.outline(x, y - 2, 12, 12, position < FavoriteCycle::Limit ? Cyan : Border);
            if (position < FavoriteCycle::Limit) {
                const char number[]{char('1' + position), 0};
                face.text(x + 3, y, number, 1, Cyan);
            }
            face.text(x + 17, y, meterFunctionLabel(Function(i)), 1, meterAccent(Function(i)));
        }
        const auto position = cycle.index(meter.functionChoice());
        const char *hint = position == FavoriteCycle::Limit ? "CHOOSE A POSITION" :
                           cycle.size() == 1 ? "KEEP AT LEAST ONE FUNCTION" : "SAME POSITION: REMOVE";
        face.text(19, 191, hint, 1, helpInk());
        constexpr const char *positions[]{"SET 1ST", "SET 2ND", "SET 3RD", "SET 4TH"};
        static_assert(std::size(positions) == FavoriteCycle::Limit);
        for (unsigned i = 0; i < FavoriteCycle::Limit; ++i) {
            const int x = keyX(i);
            const auto mode = cycle.modes[i];
            keyFrame(c, i, i == position, Cyan);
            c.text(keyTextX(x, positions[i], 1), KeyHintY, positions[i], 1, helpInk());
            menuKeyLabel(c, x, mode == Function::Other ? "EMPTY" : shortFunctionName(mode, meter.temperatureUnit()),
                         mode == Function::Other ? c.muted() : c.ink(), true);
        }
        return;
    }
    if (!meter.info()) {
        drawMeterControlGuide(c);
        face.box(13, 37, 3, panelHeight - 2, functionInk);
        const char *jacks = meterJacks(fn);
        face.text(25, MeterTitleY, meterFunctionLabel(fn), 2, functionInk);
        if (*jacks) face.text(25, 53, jacks, 1, detailsInk);
    }
    if (meter.info()) {
        if (!appearance) drawMeterSetup(face, meter, now);
    }
    else if (meter.view() == MeterView::Trend || meter.view() == MeterView::Analog || meter.view() == MeterView::Bar) {
        const auto value = reading ? *reading : meter.display(now);
        const auto numeric = withDisplayNumber(value, number ? *number : displayedNumber(value, meter.fullReadoutDetail(), meter.hideTrailingZeros()));
        const bool bar = meter.view() == MeterView::Bar;
        drawReadout(face, meter, value, now, accent, Status, nullptr);
        drawCompactMeterValue(readout, meter, numeric, accent, possibleShort(value, meter.relative()));
        if (meter.view() == MeterView::Trend) drawMeterTrend(auxiliary, meter, accent, trend, projection);
        else if (bar) {
            drawMeterBar(auxiliary, gauge ? *gauge : meterDial(value), value, accent, meter.barScaleUnit());
            drawReadout(auxiliary, meter, value, now, accent, MeterFrequencyLabel, nullptr);
        } else {
            drawMeterDial(auxiliary, gauge ? *gauge : meterDial(value), value, accent, nullptr, needleBacking);
            const auto statistics = displayStatistics(fn, meter.settledStatistics(), meter.highDetail(), meter.hideTrailingZeros());
            drawStatistics(c, statistics, sharedStatisticsUnit(statistics, numeric), AllStatistics);
        }
    } else {
        const auto value = reading ? *reading : meter.display(now);
        const auto numeric = withDisplayNumber(value, number ? *number : displayedNumber(value, meter.fullReadoutDetail(), meter.hideTrailingZeros()));
        drawReadout(face, meter, value, now, accent, Status, nullptr);
        drawReadout(readout, meter, numeric, now, accent, AllReadout & ~Status, nullptr, possibleShort(value, meter.relative()));
        const auto details = readout.meterColor(MeterColor::Details, accent);
        if (value.function == Function::Diode) {
            const char *hint = "";
            switch (diodeHint(value, meter.relative())) {
            case DiodeHint::None: break;
            case DiodeHint::LowDrop: hint = "LIKELY SCHOTTKY / GERMANIUM"; break;
            case DiodeHint::Silicon: hint = "TYPICAL SILICON"; break;
            case DiodeHint::Led: hint = "POSSIBLE LED"; break;
            case DiodeHint::Unusual: hint = "POSSIBLE FAULT / IN-CIRCUIT PATH"; break;
            }
            constexpr int DiodeHintY = PanelTop + MeterPanelHeight - 10;
            readout.text(25, DiodeHintY, hint, 1, details);
        } else {
            drawPreferredPart(readout, preferredPart(value, meter.relative()),
                              value.function == Function::Resistance ? ComponentKind::Resistor : ComponentKind::Capacitor,
                              25, 173, details);
        }
        if (meter.statisticsVisible()) {
            const auto statistics = displayStatistics(fn, meter.settledStatistics(), meter.highDetail(), meter.hideTrailingZeros());
            drawStatistics(c, statistics, sharedStatisticsUnit(statistics, numeric), AllStatistics);
            drawHelpText(c, keyX(3), InstrumentInfoY, "HOLD [MENU]", helpInk());
            c.text(keyX(3), InstrumentInfoY + 8, "TO CLEAR", 1, helpInk());
        }
    }
    if (!meter.info() && MeterCharge::supported(fn))
        drawMeterCharge(readout, meter.charge(), meter.view(), false, meter.largeReadout() && meter.view() == MeterView::Digits);
    if (!appearance && meter.logSetup()) { drawLogKeys(c, meter, accent); return; }
    if (meter.storageFormatOpen() || meter.voltageToolOpen() || (meter.info() && (meter.setupPage() == Meter::SetupPage::ComponentCodes || meter.setupPage() == Meter::SetupPage::Help || meter.setupPage() == Meter::SetupPage::Restarting || meter.setupPage() == Meter::SetupPage::SettingsReset ||
                        meter.setupPage() == Meter::SetupPage::Session || meter.setupPage() == Meter::SetupPage::DebugConnection ||
                        meter.setupPage() == Meter::SetupPage::TypeKCalibration))) return;
    if (meter.info() && meter.setupPage() == Meter::SetupPage::ProbeZero) {
        const bool inOhms = meter.selected() == Function::Resistance;
        const bool canSave = inOhms && meter.probeZeroCandidate(now) >= 0;
        const bool canEnter = !inOhms && !meter.functionLockedByHold(now);
        const char *labels[]{"SAVE", inOhms ? "" : "ENTER OHMS", inOhms ? "CLEAR" : "", "BACK"};
        for (unsigned i = 0; i < std::size(labels); ++i) {
            if (!*labels[i]) continue;
            const int x = keyX(i);
            const bool disabled = (i == 0 && !canSave) || (i == 1 && !canEnter);
            const auto ink = i == 3 ? backInk() : disabled ? Muted : c.ink();
            keyFrame(c, i, i == 3, Orange, i == 3);
            menuKeyLabel(c, x, labels[i], ink);
        }
        return;
    }
    if (meter.powerSetup() || (meter.info() && (meter.setupPage() == Meter::SetupPage::Colors ||
                                                meter.setupPage() == Meter::SetupPage::ThemePreview ||
                                                meter.setupPage() == Meter::SetupPage::ThemeRgb ||
                                                meter.setupPage() == Meter::SetupPage::Background))) return;
    if (meter.info() && (meter.setupPage() == Meter::SetupPage::Menu || meter.setupPage() == Meter::SetupPage::Controls) &&
        !meter.powerSetup() && !meter.holdSetup() && !meter.logSetup()) return;
    if (!meter.holdSetup())
        keys(c, meter, accent, false);
}

uint16_t UiColors::rgbColor(ThemeRgbColor role) const {
    if (role == ThemeRgbColor::Background) return backgroundColor();
    if (role == ThemeRgbColor::AlternateRow) return alternateRowColor();
    if (custom() && rgbOverride(role) != InheritedBackground) return uint16_t(rgbOverride(role));
    const RenderTheme apply(*this, renderingAlternatingRows);
    switch (role) {
    case ThemeRgbColor::Channel1:
    case ThemeRgbColor::Channel2: {
        const bool second = role == ThemeRgbColor::Channel2;
        return uiInk(roleInk(second ? UiRole::Channel2 : UiRole::Channel1, second ? Yellow : Blue));
    }
    case ThemeRgbColor::Border: return uiInk(Border);
    case ThemeRgbColor::Secondary: return uiInk(Muted);
    case ThemeRgbColor::HoldFill: return shade565(uiInk(helpInk()), uiInk(Background), 5);
    default: return 0;
    }
}

const MeterAppearance &hybridMeterAppearance() { return HybridMeter; }

uint16_t UiColors::backgroundColor() const {
    return hasBackground() ? uint16_t(background) : Themes[unsigned(palette())].inks[0];
}

uint16_t UiColors::alternateRowColor() const {
    if (custom() && alternateRow != InheritedBackground) return uint16_t(alternateRow);
    if (hasBackground()) {
        const auto paper = uint16_t(background);
        return shade565(lightBackground(paper) ? uint16_t(0) : uint16_t(0xffff), paper, 1);
    }
    return Themes[unsigned(palette())].alternateRow;
}

void draw(uint16_t *pixels, const Meter &meter, uint32_t now, BatteryState battery) {
    const RenderTheme theme(displayUiColors(meter.uiColors(), meter.outdoorMode()), meter.powerSettings().alternatingRows);
    drawMeterFrame(pixels, meter, now, nullptr);
    Canvas canvas(pixels);
    StatusStrip strip;
    if (meter.logState() == MeterLogState::Recording) strip.text(StatusPriority::Recording, "REC", importantInk(), true);
    if (meter.historyCleared(now) && !meter.rotationMenu())
        strip.text(StatusPriority::Help, "HISTORY CLEARED", Green);
    const auto *appearance = effectiveMeterAppearance(meter);
    paintStatusStrip(canvas, appearance ? appearance->get(MeterColor::Background, Background) : Background,
                     strip, battery, meter.powerSettings());
}

template<bool Smooth>
void XYMask::sample(int x, int y, unsigned coverage) {
    const unsigned column = unsigned(x) / 8, shift = (unsigned(x) % 8) * 4;
    const uint32_t bit = 1u << (column % 32);
    auto &occupiedGroup = occupied[y][column / 32];
    auto &word = words[y][column];
    if (!(occupiedGroup & bit)) {
        word = coverage << shift;
        occupiedGroup |= bit;
    } else if constexpr (Smooth) {
        if (coverage > ((word >> shift) & 15))
            word = (word & ~(15u << shift)) | (coverage << shift);
    } else {
        word |= 15u << shift;
    }
}

namespace {
template <typename Accumulator, typename Sample, typename Feed = std::nullptr_t>
void calculateWholeSpectrum(Spectrum &data, unsigned count, unsigned step, unsigned gain, SamplePeriod period,
                            SpectrumWindow window, bool removeDc, unsigned averageShift, Sample sample, Feed feed = nullptr) {
    int32_t filtered[Spectrum::Capacity];
    Accumulator integrators[4]{}, delays[4]{};
    // The filter runs modulo the word size. Only the final comb output must fit its signed range.
    // Keep the per-sample path in the loop in the size-optimized firmware build.
    const auto push = [&](int32_t value) __attribute__((always_inline)) {
        integrators[0] += Accumulator(value);
        integrators[1] += integrators[0];
        integrators[2] += integrators[1];
        integrators[3] += integrators[2];
    };
    const auto pull = [&] {
        auto value = integrators[3];
        for (auto &delay : delays) {
            const auto input = value;
            value -= delay;
            delay = input;
        }
        return int64_t(static_cast<std::make_signed_t<Accumulator>>(value));
    };
    const auto initial = sample(0);
    for (unsigned i = 0; i < 4; ++i) {
        for (unsigned j = 0; j < step; ++j) push(initial);
        pull();
    }
    const bool powerOfTwo = (gain & (gain - 1)) == 0;
    const unsigned shift = __builtin_ctz(gain);
    unsigned source = 0;
    for (unsigned i = 0; i < count; ++i) {
        if constexpr (std::is_same_v<Feed, std::nullptr_t>) {
            for (unsigned j = 0; j < step; ++j) push(sample(source++));
        } else feed(i * step, step, push);
        const auto value = pull();
        const auto magnitude = uint64_t(value < 0 ? -value : value) + gain / 2;
        const auto rounded = int32_t(powerOfTwo ? magnitude >> shift : magnitude / gain);
        filtered[i] = value < 0 ? -rounded : rounded;
    }
    calculateSpectrum(data, filtered, count, period, window, removeDc, step, averageShift);
}
}

const Spectrum &SpectrumCache::get(const Scope &scope) {
    const bool sameSettings = channel == scope.spectrumChannel() && window == scope.spectrumWindow() &&
                              fullRate == scope.spectrumFullRate() && removeDc == scope.spectrumRemoveDc() &&
                              averageShift == scope.spectrumAverageShift() && fullScale == scope.spectrumFullScale() &&
                              stream == scope.recordStream();
    if (revision != scope.recordRevision() || !sameSettings) {
        const unsigned blendShift = sameSettings ? averageShift : 0;
        revision = scope.recordRevision();
        stream = scope.recordStream();
        channel = scope.spectrumChannel();
        fullScale = scope.spectrumFullScale();
        averageShift = scope.spectrumAverageShift();
        window = scope.spectrumWindow();
        fullRate = scope.spectrumFullRate();
        removeDc = scope.spectrumRemoveDc();
        const unsigned total = scope.count();
        const unsigned limit = std::min(total, Spectrum::Capacity);
        const unsigned count = limit ? 1u << (31 - __builtin_clz(limit)) : 0;
        const unsigned step = !fullRate && count ? total / count : 1;
        const unsigned gain = step * step * step * step;
        firstSample = 0;
        if (step == 1) {
            const unsigned last = total - count;
            if (fullRate) firstSample = scope.recordRolling() ? last :
                unsigned(std::clamp(int(scope.spectrumCenterSample()) - int(count / 2), 0, int(last)));
            if (const auto packed = scope.packedRecord())
                calculatePackedSpectrum(data, packed, channel, firstSample, count, scope.recordPeriod(), window, removeDc, blendShift);
            else
                calculateSpectrum(data, scope.channelSamples(channel, firstSample, firstSample + count) + firstSample,
                                  count, scope.recordPeriod(), window, removeDc, 1, blendShift);
        } else {
            // Each filtered point is a sum with nonnegative weights totaling step^4.
            // The ADC rails bound even the worst-case result, including the priming samples.
            const bool narrow = int64_t(scope.recordMinimumSample(channel)) * gain >= INT32_MIN &&
                                int64_t(scope.recordMaximumSample(channel)) * gain <= INT32_MAX;
            const auto filter = [&](auto... source) {
                if (narrow) calculateWholeSpectrum<uint32_t>(data, count, step, gain, scope.recordPeriod(), window, removeDc, blendShift, source...);
                else calculateWholeSpectrum<uint64_t>(data, count, step, gain, scope.recordPeriod(), window, removeDc, blendShift, source...);
            };
            if (const auto packed = scope.packedRecord()) {
                const auto *lookup = packed.lookup[channel];
                const auto code = [&](const uint16_t *at) __attribute__((always_inline)) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
                    return reinterpret_cast<const unsigned char *>(at)[channel];
#else
                    return uint8_t(*at >> (channel * 8));
#endif
                };
                const auto contiguous = [&](const uint16_t *at, unsigned length, auto push) __attribute__((always_inline)) {
                    const auto *end = at + length;
                    // Amortize the loop branch on packed captures and keep the tail for partial groups and ring wraps.
                    for (; length >= 4; at += 4, length -= 4) {
                        push(lookup[code(at)]);
                        push(lookup[code(at + 1)]);
                        push(lookup[code(at + 2)]);
                        push(lookup[code(at + 3)]);
                    }
                    for (; at != end; ++at) push(lookup[code(at)]);
                };
                const auto feed = [&](unsigned first, unsigned length, auto push) __attribute__((always_inline)) {
                    // Split at most one decimation group at the ring wrap.
                    if (first >= packed.headCount) contiguous(packed.wrap + (first - packed.headCount), length, push);
                    else {
                        const unsigned head = std::min(length, packed.headCount - first);
                        contiguous(packed.head + first, head, push);
                        if (head != length) contiguous(packed.wrap, length - head, push);
                    }
                };
                filter([&](unsigned i) __attribute__((always_inline)) { return lookup[code(packed.head + i)]; }, feed);
            } else {
                const auto *samples = scope.channelSamples(channel, 0, count * step);
                filter([&](unsigned i) __attribute__((always_inline)) { return samples[i]; });
            }
        }
    }
    return data;
}

static std::array<uint32_t, 20> scopeHistoryTransform(const Scope &scope, uint32_t revision) {
    const int span = scope.viewSamples();
    const auto period = scope.recordPeriod();
    return {
        revision, scope.traceAverageRevision(), unsigned(scope.view()), unsigned(scope.traceStyle()) | unsigned(scope.traceReduction()) << 8,
        unsigned(scope.traceInterpolation()), scope.waveformAa(), unsigned(span), unsigned(scope.viewStart(span)),
        period.ticks, period.hz, scope.displayedChannels(), unsigned(scope.unitsPerDiv(0)), unsigned(scope.unitsPerDiv(1)),
        unsigned(scope.offset(0)), unsigned(scope.offset(1)), scope.displayAnalogPosition(0), scope.displayAnalogPosition(1),
        unsigned(scope.inverted(0)) | unsigned(scope.inverted(1)) << 1,
        unsigned(scope.recordRolling()) | unsigned(scope.voltage(0)) << 1 | unsigned(scope.voltage(1)) << 2, scope.count()
    };
}

bool PeakHold::prepare(const Scope &scope) {
    const auto next = scopeHistoryTransform(scope, scope.peakHoldRevision());
    if (valid && std::equal(next.begin(), next.end(), transform)) return false;
    std::copy(next.begin(), next.end(), transform);
    std::memset(envelope, 0xff, sizeof envelope);
    valid = true;
    return true;
}

bool TracePersistence::prepare(const Scope &scope, uint32_t now) {
    const auto next = scopeHistoryTransform(scope, scope.persistenceRevision());
    if (valid && stream == scope.recordStream() && std::equal(next.begin(), next.end(), transform)) return false;
    std::copy(next.begin(), next.end(), transform);
    std::memset(ages, 0, sizeof ages);
    std::fill(std::begin(ageDirty), std::end(ageDirty), 3);
    stream = scope.recordStream();
    tickAt = now;
    running = scope.running();
    seenRecord = ghosts = false;
    valid = true;
    return true;
}

static unsigned persistenceTick(const Scope &scope) {
    const unsigned ms = ScopePreferences::PersistenceMs[unsigned(scope.persistence())];
    return (ms + 2) / 3;
}

unsigned TracePersistence::fadeSteps(const Scope &scope, uint32_t now) const {
    const auto tick = persistenceTick(scope);
    return valid && running && scope.running() && tick ? (now - tickAt) / tick : 0;
}

bool TraceDensity::prepare(const Scope &scope, unsigned enabled, uint32_t now) {
    const auto next = scopeHistoryTransform(scope, scope.persistenceRevision());
    const auto edge = uint8_t(scope.triggerChannel() | unsigned(scope.rising()) << 1);
    if (valid && mask == enabled && trigger == edge && triggerLevel == scope.triggerLevel() &&
        std::equal(next.begin(), next.end(), transform)) return false;
    std::copy(next.begin(), next.end(), transform);
    std::memset(levels, 0, sizeof levels);
    std::fill(std::begin(first), std::end(first), Scope::PlotRows + 1);
    std::fill(std::begin(last), std::end(last), 0);
    std::memset(pending, 0xff, sizeof pending);
    trigger = edge;
    triggerLevel = scope.triggerLevel();
    record = scope.recordRevision() - 1;
    densityAt = trailAt = now;
    running = scope.running();
    mask = uint8_t(enabled);
    trail = false;
    valid = true;
    return true;
}

TraceAverage::Action TraceAverage::begin(const Scope &scope, int first, int span) {
    const auto math = scope.showsMath() ? scope.math() : Scope::Math::Off;
    const bool sameWindow = valid_ && setting_ == scope.traceAverageRevision() && stream_ == scope.recordStream() &&
        first_ == first && span_ == span && edge_ == scope.edgeIndex() && count_ == scope.count() &&
        channels_ == scope.displayedChannels() && !(period_ != scope.recordPeriod()) && math_ == math &&
        interpolation_ == scope.traceInterpolation() &&
        (math == Scope::Math::Off || (mathAc_ == scope.mathRemoveDc() &&
            probe_[0] == scope.probeScale(0) && probe_[1] == scope.probeScale(1)));
    const auto action = !sameWindow ? Action::Seed : record_ == scope.recordRevision() ? Action::Reuse : Action::Add;
    if (action == Action::Reuse) return action;
    valid_ = true;
    setting_ = scope.traceAverageRevision();
    stream_ = scope.recordStream();
    record_ = scope.recordRevision();
    first_ = first;
    span_ = span;
    edge_ = scope.edgeIndex();
    count_ = scope.count();
    channels_ = scope.displayedChannels();
    period_ = scope.recordPeriod();
    math_ = math;
    interpolation_ = scope.traceInterpolation();
    mathAc_ = scope.mathRemoveDc();
    probe_[0] = scope.probeScale(0);
    probe_[1] = scope.probeScale(1);
    return action;
}

int TraceAverage::value(unsigned column, unsigned channel, Action action, int64_t sum, unsigned count, unsigned weight) {
    constexpr int64_t Word = int64_t(1) << 32;
    int64_t level = 0;
    if (action != Action::Seed)
        level = int64_t(levelHigh_[column][channel]) * Word + levelLow_[column][channel];
    if (action != Action::Reuse) {
        const int64_t scaled = sum * 256;
        const int64_t sample = scaled >= INT32_MIN && scaled <= INT32_MAX ? int32_t(scaled) / int(count) : scaled / count;
        if (action == Action::Seed) level = sample;
        else {
            const int64_t delta = sample - level;
            // The supported weights are powers of two. Round toward zero, as in division.
            level += (delta + (delta < 0 ? weight - 1 : 0)) >> __builtin_ctz(weight);
        }
        levelLow_[column][channel] = uint32_t(level);
        levelHigh_[column][channel] = int8_t(level >> 32);
    }
    return int((level + (level < 0 ? -128 : 128)) / 256);
}

namespace {
constexpr int X = 25, Y = 47, Dx = ScopeColumns / 10, Dy = Scope::PlotRows / 8, Bottom = Y + Scope::PlotRows;
constexpr int ScopeTimebaseColumn = 214;
struct ScopePlacement {
    int plot = 0, measurements = 0;
};

ScopePlacement scopePlacement(const Scope &scope) {
    if (!scope.faceLayoutOrder() || !scope.plotView() || scope.decoderView()) return {};
    constexpr int measurementsStart = Bottom + 1;
    // Keep the live readout erase below the pretrigger label's erase at y38–46.
    const int abovePlot = scope.twoReadingRows() ? Y : Y - 1;
    return {KeyTop - measurementsStart, abovePlot - measurementsStart};
}

constexpr int SplitPlotBottom = Y + Scope::PlotRows / 2, SplitTableTop = SplitPlotBottom + 6, SplitTableBottom = 201;
constexpr int AnalyzeMeasurementTop = 48, AnalyzeMeasurementPitch = 21;
constexpr auto Grid = color(38, 56, 67);
constexpr uint32_t EmptyTrace = 0xffffffffu;
constexpr int Subpixel = 16;

// Convert sixteenths of a pixel to the nearest 4-bit coverage level.
constexpr unsigned traceCoverage(unsigned subpixels) {
    return (subpixels * 15 + Subpixel / 2) / Subpixel;
}

constexpr PlotColor ChannelRoles[] = {PlotColor::Channel1, PlotColor::Channel2, PlotColor::Math};
constexpr uint16_t DensityColors[] = {0, Blue, Yellow, Green, color(247, 96, 95), color(208, 139, 255)};
static_assert(std::size(DensityColors) == ScopePreferences::DensityColors);
unsigned channelSwatch(unsigned shown) {
    if (!renderingColors.custom() || shown >= 2) return 0;
    return renderingColors.choice(shown ? UiRole::Channel2 : UiRole::Channel1);
}

uint16_t displayedChannelInk(const Scope &scope, unsigned shown) {
    if (shown < 2 && renderingColors.custom()) {
        const auto rgb = renderingColors.rgbOverride(ThemeRgbColor(unsigned(ThemeRgbColor::Channel1) + shown));
        if (rgb != UiColors::InheritedBackground) return uint16_t(rgb);
    }
    if (const unsigned choice = channelSwatch(shown)) return uiInk(UiSwatches[choice].ink);
    const auto role = ChannelRoles[shown];
    const auto ink = scope.plotColor(role);
    return scope.plotColors() == ScopePreferences::PlotColors::Current && !scope.plotOverrides().has(role) ? uiInk(ink) : ink;
}

uint16_t channelColor(const Scope &scope, unsigned input) {
    return displayedChannelInk(scope, scope.displayChannel(input));
}
uint16_t triggerColor(const Scope &scope, unsigned input) {
    return scope.plotOverrides().get(PlotColor::Trigger, channelColor(scope, input));
}
const char *channelLabel(const Scope &scope, unsigned input) { return scope.displayChannel(input) ? "CH2" : "CH1"; }
const char *channelInputLabel(const Scope &scope, unsigned input) {
    return scope.swapChannels() ? (input ? "CH1 / INPUT 2" : "CH2 / INPUT 1") : channelLabel(scope, input);
}

constexpr auto SpectrumInk = color(198, 150, 255);
constexpr int SpectrumRangeTenthsDb = 800;
constexpr auto ReferenceInk = color(238, 129, 150);
using TraceColumn = uint32_t[Scope::MathTrace + 1];

bool sameTraceColumns(const TraceColumn *a, const TraceColumn *b) {
    for (int x = 0; x < ScopeColumns; ++x)
        if ((a[x][0] ^ b[x][0]) | (a[x][1] ^ b[x][1]) | (a[x][2] ^ b[x][2])) return false;
    return true;
}
constexpr uint16_t InactiveLevelColors[] = {color(80, 132, 171), color(170, 131, 59)};
constexpr auto InactiveTimeColor = color(62, 155, 113);

using PlotColors = ScopePreferences::PlotColors;
struct PlotInks {
    uint16_t paper, grid, axes, reference;
    uint16_t channels[3];
    uint16_t fft, cursorIdle;
};
constexpr PlotInks PlotSchemes[] = {
    {Panel, Grid, Border, ReferenceInk, {Blue, Yellow, Green}, SpectrumInk, InactiveTimeColor},
    {Panel, color(74, 82, 88), color(128, 141, 151), color(255, 133, 185),
     {color(88, 243, 255), color(255, 241, 79), Green}, color(222, 177, 255), InactiveTimeColor},
    {LightPaper, color(171, 190, 197), color(140, 163, 173), color(172, 0, 117),
     {color(0, 69, 206), color(140, 93, 0), color(0, 119, 46)}, color(103, 33, 184), color(49, 127, 89)},
    {color(20, 12, 3), color(74, 49, 22), color(117, 79, 38), color(232, 151, 167),
     {color(255, 179, 67), color(255, 223, 155), Green}, color(210, 171, 255), InactiveTimeColor},
};
static_assert(std::size(PlotSchemes) == unsigned(PlotColors::Count));

PlotColors effectivePlotColors(PlotColors colors) {
    return renderingLight && colors == PlotColors::Current ? PlotColors::Daylight : colors;
}

PlotInks plotInks(const Scope &scope) {
    auto ink = PlotSchemes[unsigned(effectivePlotColors(scope.plotColors()))];
    if (scope.plotColors() == PlotColors::Current && (renderingTheme >= UiTheme::Slate || renderingColors.hasBackground())) {
        const auto paper = uiInk(Background), axes = uiInk(Border);
        ink = {paper, shade565(axes, paper, 8), axes, uiInk(color(238, 129, 150)),
               {uiInk(Blue), uiInk(Yellow), uiInk(Green)}, uiInk(ControlHint), uiInk(Muted)};
    }
    for (unsigned i = 0; i < std::size(ink.channels); ++i) ink.channels[i] = displayedChannelInk(scope, i);
    const auto &colors = scope.plotOverrides();
    if (!colors.mask) return ink;
    ink.paper = colors.get(PlotColor::Background, ink.paper);
    ink.grid = colors.get(PlotColor::Grid, ink.grid);
    ink.axes = colors.get(PlotColor::Grid, ink.axes);
    ink.reference = colors.get(PlotColor::Reference, ink.reference);
    ink.fft = colors.get(PlotColor::Fft, ink.fft);
    ink.cursorIdle = colors.get(PlotColor::Cursor, ink.cursorIdle);
    return ink;
}

const PlotOverrides *scopeTheme(const Scope &scope) {
    const auto &colors = scope.plotOverrides();
    return colors.mask && !scope.plotColorMenu() ? &colors : nullptr;
}

uint16_t scopePaper(const Scope &scope, const PlotOverrides *theme) {
    const auto role = scope.plotView() ? PlotColor::Background : PlotColor::Panel;
    return theme ? theme->get(role, Background) : Background;
}

uint16_t scopeKeyPaper(const PlotOverrides *theme, uint16_t paper) {
    return theme ? theme->get(PlotColor::Panel, paper) : paper;
}

struct VerticalScale {
    int zero, units;
    int y(int value) const { return std::clamp(zero - value * Dy / units, Y, Bottom); }

    template<bool Smooth> int traceY(int value) const {
        if constexpr (Smooth)
            return std::clamp((zero - Y) * Subpixel - value * (Dy * Subpixel) / units, 0, Scope::PlotRows * Subpixel);
        else return y(value) - Y;
    }
    template<bool Smooth> int wideTraceY(int value) const {
        constexpr int Resolution = Smooth ? Subpixel : 1;
        const auto row = (zero - Y) * Resolution - int64_t(value) * (Dy * Resolution) / units;
        return int(std::clamp<int64_t>(row, 0, Scope::PlotRows * Resolution));
    }
};

int projectionUnits(const Scope &scope, unsigned channel) {
    if (channel == Scope::MathTrace) return scope.tipUnitsPerDiv(channel);
    return scope.inverted(channel) ? -scope.unitsPerDiv(channel) : scope.unitsPerDiv(channel);
}

VerticalScale scopeScale(const Scope &scope, unsigned channel) {
    const int analog = channel == Scope::MathTrace ? 0 :
                       int(FactoryCalibration::CenterPosition) - int(scope.displayAnalogPosition(channel));
    const int rows = (analog * Dy + (analog < 0 ? -10 : 10)) / 20;
    return {Y + 4 * Dy - scope.offset(channel) * (Dy / 2) - rows, projectionUnits(scope, channel)};
}

int scopeTriggerRow(const Scope &scope) {
    const auto channel = scope.triggerChannel();
    if (!scope.showTriggerMarkers() || !scope.timeView() || !scope.plotView() || scope.decoderView() || scope.recordRolling() ||
        (scope.running() && scope.rolling()) || !(scope.displayedChannels() & (1u << channel))) return -1;
    return scopeScale(scope, channel).y(scope.triggerLevel()) - 1;
}

ScopeTriggerMark scopeTriggerMark(const Scope &scope) {
    ScopeTriggerMark mark{};
    if (!scope.showTriggerMarkers() || !scope.triggered() || !scope.timeView() || !scope.plotView() ||
        scope.decoderView() || scope.recordRolling()) return mark;
    const int span = scope.viewSamples();
    const int index = scope.edgeIndex(), offset = index - scope.viewStart(span);
    if (offset < 0 || offset >= span) return mark;
    const unsigned channel = scope.recordTriggerChannel();
    mark.column = int16_t(X + int64_t(offset) * ScopeColumns / span);
    mark.ink = uiInk(triggerColor(scope, channel));
    if (scope.displayedChannels() & (1u << channel))
        mark.row = int16_t(Y + scopeScale(scope, channel).wideTraceY<false>(scope.sample(unsigned(index), channel)));
    mark.guide = !scope.running() || scope.control() == Scope::Control::Trigger;
    return mark;
}

template<class Visit>
void visitScopeTriggerMark(const ScopeTriggerMark &mark, Visit visit) {
    if (mark.column < 0) return;
    const auto point = [&](int x, int y, bool guide = false) {
        if (x >= X && x <= X + ScopeColumns && y >= Y && y <= Bottom) visit(x, y, guide);
    };
    for (int row = 0; row <= 3; ++row)
        for (int dx = row - 3; dx <= 3 - row; ++dx)
            point(mark.column + dx, Y + row);
    if (mark.guide)
        for (int y = Y + 6; y <= Bottom; y += 6)
            if (std::abs(y - mark.row) > 3) point(mark.column, y, true);
    if (mark.row < 0) return;
    for (int dy = -3; dy <= 3; ++dy) {
        const int dx = 3 - std::abs(dy);
        point(mark.column - dx, mark.row + dy);
        if (dx) point(mark.column + dx, mark.row + dy);
    }
}

// Save the plot under the mark so incremental redraws and persistence can reuse the buffer.
void drawScopeTriggerMark(uint16_t *pixels, ScopeTriggerMark &mark, uint16_t paper) {
    auto *saved = mark.backing;
    visitScopeTriggerMark(mark, [&](int x, int y, bool) { *saved++ = pixels[y * Width + x]; });
    const auto faint = shade565(mark.ink, uiInk(paper), 7);
    visitScopeTriggerMark(mark, [&](int x, int y, bool guide) { pixels[y * Width + x] = guide ? faint : mark.ink; });
}

void restoreScopeTriggerMark(uint16_t *pixels, const ScopeTriggerMark &mark) {
    const auto *saved = mark.backing;
    visitScopeTriggerMark(mark, [&](int x, int y, bool) { pixels[y * Width + x] = *saved++; });
}

void drawScopeTriggerMarker(Canvas &c, const Scope &scope, int row, unsigned channel, int previous = -1) {
    if (row == previous) return;
    constexpr int MarkerX = X + ScopeColumns + 2;
    if (previous >= 0) c.box(MarkerX, previous, 4, 3, c.paper());
    if (row >= 0) c.box(MarkerX, row, 4, 3, triggerColor(scope, channel));
}

bool showScopePretrigger(const Scope &scope) {
    return scope.control() == Scope::Control::Trigger && scope.timeView() && scope.plotView() &&
           !scope.decoderView() && !scope.rolling() && !scope.recordRolling();
}

void drawScopePretrigger(Canvas &c, const Scope &scope, bool incremental) {
    const bool overlay = scope.spectrumOverlay();
    constexpr int CellWidth = 94;
    const int top = overlay ? KeyHintY : 39;
    char label[18] = "PRETRIGGER ";
    char *end = meterSessionDecimal(label + (overlay ? 0 : 11), scope.pretriggerPermille(), 1);
    std::strcpy(end, "%");
    const int left = overlay ? keyX(2) + 34 : ScopeTimebaseColumn;
    if (incremental) {
        if (overlay) c.clearKeyArea(KeyTop, left, top - 1, 40, 9);
        else c.box(left, top, CellWidth, 7, c.paper());
    }
    c.text(left, top, label, 1, channelColor(scope, scope.triggerChannel()));
}

bool contains(uint32_t span, int row) {
    return row >= int(span & 255) && row <= int(span >> 8);
}

constexpr unsigned ReferencePaper = 3;
using GridStyle = ScopePreferences::GridStyle;

struct PlotGrid {
    enum Kind : uint8_t { Paper, Division, Axis, Ticks, NearAxis };
    uint8_t columns[ScopeColumns + 1]{}, rows[Scope::PlotRows + 1]{};
    // 11 divisions, 40 minor ticks, four columns flanking the middle axis, and a sentinel.
    uint16_t markedColumns[56]{};

    constexpr explicit PlotGrid(GridStyle style, bool split = false) {
        markedColumns[0] = ScopeColumns + 1;
        if (style == GridStyle::None) return;
        if (style != GridStyle::Axes) {
            for (int x = 0; x <= ScopeColumns; x += Dx) columns[x] = Division;
            for (int y = 0; y <= Scope::PlotRows; y += Dy) rows[y] = Division;
        }
        if (style == GridStyle::Full) {
            for (int i = 1; i < 50; ++i)
                if (i % 5) columns[i * ScopeColumns / 50] = Ticks;
            for (int i = 1; i < 40; ++i)
                if (i % 5) rows[(i * (Scope::PlotRows >> unsigned(split)) / 40) << unsigned(split)] = Ticks;
            for (const int delta : {-2, -1, 1, 2}) {
                columns[5 * Dx + delta] = NearAxis;
                rows[4 * Dy + delta] = NearAxis;
            }
        }
        columns[5 * Dx] = rows[4 * Dy] = Axis;
        unsigned marked = 0;
        for (int x = 0; x <= ScopeColumns; ++x)
            if (columns[x] != Paper) markedColumns[marked++] = uint16_t(x);
        markedColumns[marked] = ScopeColumns + 1;
    }

    constexpr uint8_t shade(unsigned column, int y) const {
        const auto row = rows[y];
        if (row == Axis || row == Division) return row;
        if (column == Axis || column == Division) return uint8_t(column);
        return (row == Ticks && column == NearAxis) || (row == NearAxis && column == Ticks) ? Axis : Paper;
    }
};
constexpr unsigned SplitFull = unsigned(GridStyle::Count);
constexpr PlotGrid PlotGrids[]{PlotGrid(GridStyle::Major), PlotGrid(GridStyle::Full), PlotGrid(GridStyle::Axes),
                               PlotGrid(GridStyle::None), PlotGrid(GridStyle::Full, true)};
static_assert(std::size(PlotGrids) == SplitFull + 1);

// Different grid styles often shade whole columns identically. Keep only
// distinct byte tables in flash and still allow direct lookup when drawing.
using GridShadeColumn = std::array<uint8_t, Scope::PlotRows + 1>;
using GridShadeIndex = std::array<uint8_t, ScopePalette::GridKinds>;
struct GridShadeTables {
    GridShadeColumn rows[std::size(PlotGrids) * ScopePalette::GridKinds]{};
    std::array<GridShadeIndex, std::size(PlotGrids)> index{};
    unsigned used = 0;

    constexpr GridShadeTables() {
        for (unsigned grid = 0; grid < std::size(PlotGrids); ++grid)
            for (unsigned kind = 0; kind < ScopePalette::GridKinds; ++kind) {
                GridShadeColumn candidate{};
                for (unsigned y = 0; y < candidate.size(); ++y) candidate[y] = PlotGrids[grid].shade(kind, int(y));
                unsigned row = 0;
                for (; row < used; ++row) {
                    unsigned y = 0;
                    while (y < candidate.size() && candidate[y] == rows[row][y]) ++y;
                    if (y == candidate.size()) break;
                }
                if (row == used) rows[used++] = candidate;
                index[grid][kind] = uint8_t(row);
            }
    }
};
constexpr GridShadeTables GridShades{};
constexpr auto GridShadeIndexes = GridShades.index;
constexpr auto GridShadeRows = [] {
    std::array<GridShadeColumn, GridShades.used> rows{};
    for (unsigned i = 0; i < rows.size(); ++i) rows[i] = GridShades.rows[i];
    return rows;
}();

constexpr uint16_t plotBrightness(uint16_t ink, uint16_t paper, unsigned percent) {
    const auto component = [=](unsigned shift, unsigned mask) {
        const unsigned a = (ink >> shift) & mask, b = (paper >> shift) & mask;
        return (a * percent + b * (100 - percent) + 50) / 100 << shift;
    };
    return uint16_t(component(11, 31) | component(5, 63) | component(0, 31));
}

constexpr uint32_t plotPaletteKey(unsigned grid, unsigned first, unsigned second, bool swapped, PlotColors colors,
                                  GridStyle style, bool splitFull) {
    return grid | first << 8 | second << 16 | unsigned(swapped) << 24 | unsigned(colors) << 25 |
           unsigned(style) << 27 | unsigned(splitFull) << 29;
}

// Intensity levels indexed by persistence age.
constexpr unsigned EffectOpacity[]{0, 2, 4, 7};
constexpr unsigned PeakLevel = 2;

constexpr void buildScopePalette(ScopePalette &palette, unsigned grid, unsigned first, unsigned second,
                                 bool swapped = false, PlotColors colors = PlotColors::Current, GridStyle style = GridStyle::Major,
                                 bool splitFull = false, const PlotInks *custom = nullptr, uint16_t paperTint = 0) {
    const auto &ink = custom ? *custom : PlotSchemes[unsigned(colors)];
    const unsigned geometryKey = splitFull ? SplitFull : unsigned(style);
    const auto &geometry = PlotGrids[geometryKey];
    palette.key = plotPaletteKey(grid, first, second, swapped, colors, style, splitFull);
    palette.gridColumns = geometry.columns;
    palette.gridRows = geometry.rows;
    palette.markedGridColumns = geometry.markedColumns;
    palette.paperTint = paperTint;
    palette.colors[0] = paperTint ? shade565(paperTint, ink.paper, 2) : ink.paper;
    palette.colors[1] = plotBrightness(ink.grid, palette.colors[0], grid);
    palette.colors[2] = plotBrightness(ink.axes, palette.colors[0], grid);
    palette.colors[3] = ink.reference;
    palette.channels[0] = plotBrightness(ink.channels[swapped], ink.paper, first);
    palette.channels[1] = plotBrightness(ink.channels[!swapped], ink.paper, second);
    palette.channels[2] = ink.channels[2];
    for (unsigned column = 0; column < ScopePalette::GridKinds; ++column) {
        const auto &shades = GridShadeRows[GridShadeIndexes[geometryKey][column]];
        palette.gridShades[column] = shades.data();
        for (int y = 0; y <= Scope::PlotRows; ++y) palette.columns[column][y] = palette.colors[shades[y]];
    }
    for (unsigned paper = 0; paper <= ReferencePaper; ++paper)
        for (unsigned ch1 = 0; ch1 < 16; ++ch1) {
            const auto lower = waveformShade(palette.channels[0], palette.colors[paper], ch1);
            palette.trace[ch1][0][paper] = lower;
            for (unsigned ch2 = 1; ch2 < 15; ++ch2)
                palette.trace[ch1][ch2][paper] = waveformShade(palette.channels[1], lower, ch2);
            palette.trace[ch1][15][paper] = palette.channels[1];
        }
    for (unsigned paper = 0; paper <= ReferencePaper; ++paper)
        for (unsigned a = 0; a < std::size(EffectOpacity); ++a) {
            const auto lower = shade565(palette.channels[0], palette.colors[paper], EffectOpacity[a]);
            for (unsigned b = 0; b < std::size(EffectOpacity); ++b)
                palette.effects[a][b][paper] = shade565(palette.channels[1], lower, EffectOpacity[b]);
        }
}

constexpr ScopePalette defaultScopePalette(PlotColors colors) {
    ScopePalette palette{};
    buildScopePalette(palette, 100, 100, 100, false, colors);
    return palette;
}
constexpr auto FullScopePalette = defaultScopePalette(PlotColors::Current);

uint16_t scopePlotTint(const Scope &scope, ScopeCaptureBadge badge, bool enabled) {
    if (!enabled || !scope.timeView() || !scope.plotView() || scope.decoderView() || scope.recordOverview()) return 0;
    if (badge != ScopeCaptureBadge::Wait && badge != ScopeCaptureBadge::Hold) return 0;
    const unsigned index = unsigned(badge) - 1;
    return uiInk(scopeBadgeInk(ScopeBadgeColor(index), ScopeBadgeDefaults[index]));
}

const ScopePalette &paletteFor(const Scope &scope, ScopePalette &cached, uint16_t paperTint) {
    const unsigned grid = scope.gridBrightness(), first = scope.traceBrightness(0), second = scope.traceBrightness(1);
    const bool swapped = scope.swapChannels();
    const auto colors = effectivePlotColors(scope.plotColors());
    const auto style = scope.gridStyle();
    const bool splitFull = style == GridStyle::Full && scope.decoderSplit();
    const auto theme = renderingTheme;
    const uint32_t key = plotPaletteKey(grid, first, second, swapped, colors, style, splitFull);
    const auto &overrides = scope.plotOverrides();
    const unsigned choices = channelSwatch(0) | (channelSwatch(1) << 4);
    // The theme affects the native plot and any explicit system channel swatches.
    const bool themed = choices || (renderingColors.custom() && renderingColors.hasRgbDetails()) ||
                        (scope.plotColors() == PlotColors::Current &&
                                    (theme >= UiTheme::Slate || renderingColors.hasBackground()));
    const unsigned channelTheme = themed ? choices | (unsigned(theme) << 8) : 0;
    const bool builtIn = !paperTint && !themed && !(overrides.mask & PlotOverrides::PlotMask);
    if (builtIn && key == FullScopePalette.key) return FullScopePalette;
    if (cached.key != key || cached.channelTheme != channelTheme || cached.paperTint != paperTint ||
        ((overrides.mask || cached.overrides.mask) && !(cached.overrides == overrides))) {
        // Match the former built-in daylight table as well as custom plot colors.
        constexpr auto DaylightKey = plotPaletteKey(100, 100, 100, false, PlotColors::Daylight, GridStyle::Major, false);
        const auto ink = builtIn && key == DaylightKey ? PlotSchemes[unsigned(colors)] : plotInks(scope);
        buildScopePalette(cached, grid, first, second, swapped, colors, style, splitFull, &ink, paperTint);
        cached.key = key;
        cached.channelTheme = uint16_t(channelTheme);
        cached.overrides = overrides;
    }
    return cached;
}

[[gnu::noinline]] void clearScopePlot(uint16_t *pixels, const ScopePalette &palette, int top, bool split, uint16_t body) {
    const int pitch = Dy >> unsigned(split);
    const int rows = 8 * pitch + 1;
    // Build each row shape once, with the black margins included in the copy.
    alignas(4) uint16_t lines[ScopePalette::GridKinds][Width];
    unsigned built = 0;
    fillPixels(pixels, top * Width, body);
    auto *row = pixels + top * Width;
    for (int y = 0; y < rows; ++y, row += Width) {
        const int gridY = y << unsigned(split);
        const auto kind = palette.gridRows[gridY];
        auto &line = lines[kind];
        if (!(built & (1u << kind))) {
            std::fill_n(line, X, body);
            std::fill_n(line + X, ScopeColumns + 1, palette.columns[PlotGrid::Paper][gridY]);
            if (kind != PlotGrid::Axis && kind != PlotGrid::Division)
                for (const auto *column = palette.markedGridColumns; *column <= ScopeColumns; ++column) {
                    const unsigned x = *column;
                    line[X + x] = palette.columns[palette.gridColumns[x]][gridY];
                }
            std::fill(line + X + ScopeColumns + 1, line + Width, body);
            built |= 1u << kind;
        }
        // The packed ADC copy also handles RGB565 rows: both are arrays of halfwords.
        copyAdcSamples(row, line, Width);
    }
    fillPixels(row, (Height - top - rows) * Width, body);
}

struct XYPoint { int x, y; };
constexpr int XYRight = ScopeColumns * Subpixel, XYBottom = Scope::PlotRows * Subpixel;

unsigned outside(XYPoint p) {
    return (p.x < 0 ? 1u : p.x > XYRight ? 2u : 0u) |
           (p.y < 0 ? 4u : p.y > XYBottom ? 8u : 0u);
}

bool clipXY(XYPoint &a, XYPoint &b) {
    for (;;) {
        const auto first = outside(a), second = outside(b);
        if (!(first | second)) return true;
        if (first & second) return false;
        const auto edge = first ? first : second;
        auto &end = first ? a : b;
        const auto other = first ? b : a;
        if (edge & (4 | 8)) {
            const int y = edge & 4 ? 0 : XYBottom;
            end.x += int(int64_t(other.x - end.x) * (y - end.y) / (other.y - end.y));
            end.y = y;
        } else {
            const int x = edge & 1 ? 0 : XYRight;
            end.y += int(int64_t(other.y - end.y) * (x - end.x) / (other.x - end.x));
            end.x = x;
        }
    }
}

template<bool Smooth>
void xyPoint(XYMask &mask, XYPoint point) {
    if (outside(point)) return;
    if constexpr (Smooth) {
        const int x = point.x / Subpixel, y = point.y / Subpixel;
        const unsigned fx = unsigned(point.x % Subpixel), fy = unsigned(point.y % Subpixel);
        const auto paint = [&](int px, int py, unsigned area) {
            const auto coverage = traceCoverage((area + Subpixel / 2) / Subpixel);
            if (coverage) mask.sample<true>(px, py, coverage);
        };
        paint(x, y, (Subpixel - fx) * (Subpixel - fy));
        paint(x + 1, y, fx * (Subpixel - fy));
        paint(x, y + 1, (Subpixel - fx) * fy);
        paint(x + 1, y + 1, fx * fy);
    } else mask.sample<false>((point.x + Subpixel / 2) / Subpixel, (point.y + Subpixel / 2) / Subpixel, 15);
}

template<bool Smooth>
void xyLine(XYMask &mask, XYPoint a, XYPoint b) {
    if constexpr (Smooth) {
        if (a.x == b.x && a.y == b.y) {
            xyPoint<true>(mask, a);
            return;
        }
    }
    if (!clipXY(a, b)) return;
    const bool steep = std::abs(a.x - b.x) < std::abs(a.y - b.y);
    if (steep) {
        std::swap(a.x, a.y);
        std::swap(b.x, b.y);
    }
    if (a.x > b.x) std::swap(a, b);
    const int first = (a.x + Subpixel / 2) / Subpixel, last = (b.x + Subpixel / 2) / Subpixel;
    constexpr int LinePrecision = 4096;
    const int slope = b.x == a.x ? 0 : (b.y - a.y) * LinePrecision / (b.x - a.x);
    const int minorLimit = steep ? ScopeColumns : Scope::PlotRows;
    int minor = a.y * LinePrecision + slope * (first * Subpixel - a.x);
    const auto paint = [&](int major, int other, unsigned coverage) {
        if (steep) mask.sample<Smooth>(other, major, coverage);
        else mask.sample<Smooth>(major, other, coverage);
    };
    for (int major = first; major <= last; ++major, minor += slope * Subpixel) {
        const int subpixel = std::clamp((minor + LinePrecision / 2) / LinePrecision, 0, minorLimit * Subpixel);
        if constexpr (Smooth) {
            const int row = subpixel / Subpixel, fraction = subpixel % Subpixel;
            paint(major, row, traceCoverage(Subpixel - fraction));
            if (fraction) paint(major, row + 1, traceCoverage(fraction));
        } else paint(major, (subpixel + Subpixel / 2) / Subpixel, 15);
    }
}

template<bool Smooth>
[[gnu::noinline]] void rasterUniqueXYPoints(XYMask &mask, const Scope::PackedRecord &record, unsigned count,
                                           const int32_t (&x)[256], const int32_t (&y)[256], XYPointBitmap &seen) {
    // Each ADC pair has one coverage footprint, regardless of the sample's position in the record.
    std::memset(seen, 0, sizeof seen);
    unsigned clippedRows = 0;
    if (count >= 16384) {
        for (const auto row : y) clippedRows += unsigned(row) > XYBottom;
    }
    if (clippedRows >= 32) {
        // With substantial vertical clipping, group the points by Y to reject whole ADC rows.
        const auto collect = [&](const uint16_t *pairs, unsigned length) {
            for (unsigned i = 0; i < length; ++i) {
                const unsigned pair = pairs[i];
                seen[pair / 32] |= 1u << (pair % 32);
            }
        };
        collect(record.head, record.headCount);
        if (count > record.headCount) collect(record.wrap, count - record.headCount);
        constexpr unsigned WordsPerCode = 256 / 32;
        for (unsigned codeY = 0; codeY < 256; ++codeY) {
            const int row = y[codeY];
            if (unsigned(row) > XYBottom) continue;
            const auto *words = seen + codeY * WordsPerCode;
            for (unsigned word = 0; word < WordsPerCode; ++word) {
                uint32_t pairs = words[word];
                while (pairs) {
                    const unsigned codeX = word * 32 + unsigned(__builtin_ctz(pairs));
                    pairs &= pairs - 1;
                    xyPoint<Smooth>(mask, {x[codeX], row});
                }
            }
        }
        return;
    }
    const auto raster = [&](const uint16_t *pairs, unsigned length) {
        for (unsigned i = 0; i < length; ++i) {
            const unsigned pair = pairs[i];
            auto &word = seen[pair / 32];
            const uint32_t bit = 1u << (pair % 32);
            if (word & bit) continue;
            word |= bit;
            xyPoint<Smooth>(mask, {x[pair & 255], y[pair >> 8]});
        }
    };
    raster(record.head, record.headCount);
    if (count > record.headCount) raster(record.wrap, count - record.headCount);
}

template<bool Smooth>
void rasterPackedXY(XYMask &mask, const Scope::PackedRecord &record, unsigned count,
                    const int32_t (&x)[256], const int32_t (&y)[256], bool points, XYPointBitmap &seenPairs) {
    if (points && count >= 2048) {
        rasterUniqueXYPoints<Smooth>(mask, record, count, x, y, seenPairs);
        return;
    }
    const auto point = [&](uint16_t pair) { return XYPoint{x[pair & 255], y[pair >> 8]}; };
    // Identical directed segments have identical coverage. The mask keeps
    // maximum coverage, so periodic traces need only stamp each recent segment once.
    constexpr unsigned CacheBits = 7, CacheSize = 1u << CacheBits;
    uint32_t recent[CacheSize];
    bool seen[CacheSize]{};
    uint16_t previous = record.head[0];
    const auto raster = [&](const uint16_t *pairs, unsigned length) {
        for (unsigned i = 0; i < length; ++i) {
            const uint16_t current = pairs[i];
            const uint32_t key = points ? current : (uint32_t(previous) << 16) | current;
            const unsigned slot = (key * 2654435761u) >> (32 - CacheBits);
            if (!seen[slot] || recent[slot] != key) {
                seen[slot] = true;
                recent[slot] = key;
                if (points) xyPoint<Smooth>(mask, point(current));
                else xyLine<Smooth>(mask, point(previous), point(current));
            }
            previous = current;
        }
    };
    const unsigned first = points ? 0 : 1;
    raster(record.head + first, record.headCount - first);
    if (count > record.headCount) raster(record.wrap, count - record.headCount);
}

template<bool Smooth>
void rasterXY(XYMask &mask, const Scope &scope, AdcProjection &projection, XYPointBitmap &seenPairs) {
    const int analogX = int(FactoryCalibration::CenterPosition) - int(scope.displayAnalogPosition(0));
    const int analogY = int(FactoryCalibration::CenterPosition) - int(scope.displayAnalogPosition(1));
    const int zeroX = (ScopeColumns + scope.offset(0) * Dx) * Subpixel / 2 + analogX * Dx * Subpixel / 20;
    const int zeroY = (Scope::PlotRows - scope.offset(1) * Dy) * Subpixel / 2 - analogY * Dy * Subpixel / 20;
    const int scaleX = projectionUnits(scope, 0), scaleY = projectionUnits(scope, 1);
    const bool points = scope.traceStyle() == Scope::TraceStyle::Points;
    const auto record = scope.packedRecord();
    if (record && scope.count() >= 256) {
        const int zero[] = {zeroX, zeroY}, units[] = {scaleX, scaleY};
        const int span[] = {Dx * Subpixel, -Dy * Subpixel};
        for (unsigned axis = 0; axis < 2; ++axis) {
            const int gain = scope.recordAdcMultiplier(axis);
            const int adcZero = scope.recordAdcZero(axis);
            if (projection.xy[axis] && projection.zero[axis] == zero[axis] &&
                projection.units[axis] == units[axis] && projection.multiplier[axis] == gain &&
                projection.adcZero[axis] == adcZero) continue;
            projection.xy[axis] = true;
            projection.zero[axis] = zero[axis];
            projection.units[axis] = units[axis];
            projection.multiplier[axis] = gain;
            projection.adcZero[axis] = adcZero;
            for (unsigned code = 0; code < 256; ++code)
                projection.rows[axis][code] = zero[axis] + record.lookup[axis][code] * span[axis] / units[axis];
        }
        rasterPackedXY<Smooth>(mask, record, scope.count(), projection.rows[0], projection.rows[1], points, seenPairs);
        return;
    }
    const auto *samplesX = record ? nullptr : scope.channelSamples(0);
    const auto *samplesY = record ? nullptr : scope.channelSamples(1);
    const auto point = [&](unsigned i) {
        const auto pair = record ? record.raw(i) : uint16_t(0);
        const auto x = record ? record.lookup[0][pair & 255] : samplesX[i];
        const auto y = record ? record.lookup[1][pair >> 8] : samplesY[i];
        return XYPoint{zeroX + x * (Dx * Subpixel) / scaleX, zeroY - y * (Dy * Subpixel) / scaleY};
    };
    if (points) {
        for (unsigned i = 0; i < scope.count(); ++i) xyPoint<Smooth>(mask, point(i));
        return;
    }
    auto previous = point(0);
    if (scope.count() == 1) xyLine<Smooth>(mask, previous, previous);
    for (unsigned i = 1; i < scope.count(); ++i) {
        const auto current = point(i);
        xyLine<Smooth>(mask, previous, current);
        previous = current;
    }
}

unsigned packedCoverageBits(uint32_t coverage) {
    // Move the nonzero flag of each four-bit coverage into one byte.
    coverage = (coverage | coverage >> 1 | coverage >> 2 | coverage >> 3) & 0x11111111u;
    coverage = (coverage | coverage >> 3) & 0x03030303u;
    coverage = (coverage | coverage >> 6) & 0x000f000fu;
    return (coverage | coverage >> 12) & 255u;
}

void drawXY(uint16_t *pixels, const Scope &scope, AdcProjection &projection, XYPointBitmap &seenPairs, const ScopePalette &palette,
            XYMask &trace, XYFootprint *cached = nullptr, bool incremental = false) {
    std::memset(trace.occupied, 0, sizeof trace.occupied);
    const bool smooth = scope.waveformAa();
    if (smooth) rasterXY<true>(trace, scope, projection, seenPairs);
    else rasterXY<false>(trace, scope, projection, seenPairs);
    const auto solidInk = palette.channels[0];
    for (int y = 0; y < XYMask::Rows; ++y) {
        auto *const row = pixels + (Y + y) * Width + X;
        for (unsigned group = 0; group < XYMask::OccupancyWords; ++group) {
            const auto before = incremental ? cached->occupied[y][group] : 0;
            const auto after = trace.occupied[y][group];
            auto dirty = before | after;
            while (dirty) {
                const auto index = unsigned(__builtin_ctz(dirty));
                dirty &= dirty - 1;
                const auto bit = 1u << index;
                const unsigned column = group * 32 + index;
                const auto oldPixels = before & bit ? cached->pixels[y][column] : 0;
                const auto word = after & bit ? trace.words[y][column] : 0;
                const auto newPixels = packedCoverageBits(word);
                // With smoothing off, each pixel has exactly two possible colors.
                auto repaint = smooth ? unsigned(oldPixels) | newPixels : unsigned(oldPixels) ^ newPixels;
                while (repaint) {
                    const auto pixel = unsigned(__builtin_ctz(repaint));
                    repaint &= repaint - 1;
                    const auto x = int(column * 8 + pixel);
                    const auto coverage = (word >> (pixel * 4)) & 15;
                    const auto color = coverage == 15 ? solidInk : palette.trace[coverage][0][palette.paper(x, y)];
                    if (!incremental || row[x] != color) row[x] = color;
                }
                if (cached && (after & bit)) cached->pixels[y][column] = uint8_t(newPixels);
            }
            if (cached) cached->occupied[y][group] = after;
        }
    }
}

struct MathBlendCache {
    uint32_t keys[64]{};
    uint16_t colors[64]{};
    uint16_t ink = 0;
};

#if defined(__ARM_ARCH_7EM__)
__attribute__((section(".cpu_itcm.math_blend"))) MathBlendCache mathBlendCache;
#else
thread_local MathBlendCache mathBlendCache;
#endif

uint16_t mathShade(const ScopePalette &palette, uint16_t paper, unsigned alpha) {
    const auto ink = palette.channels[2];
    if (alpha == 15 || ink == paper) return ink;
    auto &cache = mathBlendCache;
    if (cache.ink != ink) {
        std::fill_n(cache.keys, std::size(cache.keys), 0u);
        cache.ink = ink;
    }
    // Only partial coverage reaches this table, so zero can mark an empty slot.
    const uint32_t key = (uint32_t(paper) << 4) | alpha;
    const unsigned slot = (key * 2654435761u) >> 26;
    if (cache.keys[slot] != key) {
        cache.colors[slot] = waveformShade(ink, paper, alpha);
        cache.keys[slot] = key;
    }
    return cache.colors[slot];
}

int smoothFirst(uint32_t span) { return int(span & 0xffff) / Subpixel; }
int smoothLast(uint32_t span) { return (int(span >> 16) + Subpixel - 1) / Subpixel; }

constexpr auto SmoothCoverage = [] {
    std::array<std::array<uint8_t, Subpixel>, 2> coverage{};
    for (unsigned fraction = 0; fraction < Subpixel; ++fraction) {
        coverage[0][fraction] = traceCoverage(Subpixel - fraction);
        // A last edge on an integer row covers that row fully.
        coverage[1][fraction] = fraction ? traceCoverage(fraction) : 15;
    }
    return coverage;
}();

struct SmoothSpan {
    int first, last;
    unsigned firstInk, lastInk;
    explicit SmoothSpan(uint32_t span) : first(smoothFirst(span)), last(smoothLast(span)),
        firstInk(SmoothCoverage[0][span & (Subpixel - 1)]),
        lastInk(SmoothCoverage[1][(span >> 16) & (Subpixel - 1)]) {}
    [[gnu::always_inline]] unsigned coverage(int row) const {
        if (row < first || row > last) return 0;
        if (row == first) return firstInk;
        return row == last ? lastInk : 15;
    }
    [[gnu::always_inline]] int coverageEnd(int row, unsigned &ink) const {
        if (row < first) { ink = 0; return first - 1; }
        if (row > last) { ink = 0; return Scope::PlotRows; }
        if (row == first) { ink = firstInk; return row; }
        if (row == last) { ink = lastInk; return row; }
        ink = 15;
        return last - 1;
    }
};

inline __attribute__((always_inline)) void restoreTracePaper(uint16_t *top, int first, int last, const uint16_t *paper,
                                                             bool split, uint32_t reference, uint16_t referenceInk) {
    if (reference == EmptyTrace && !split) {
        int row = first;
        for (; row + 3 <= last; row += 4) {
            top[(row + 0) * Width] = paper[row + 0];
            top[(row + 1) * Width] = paper[row + 1];
            top[(row + 2) * Width] = paper[row + 2];
            top[(row + 3) * Width] = paper[row + 3];
        }
        for (; row <= last; ++row) top[row * Width] = paper[row];
    } else if (reference == EmptyTrace) {
        for (int row = first; row <= last; ++row) top[row * Width] = paper[row * 2];
    } else {
        for (int row = first; row <= last; ++row)
            top[row * Width] = contains(reference, row) ? referenceInk : paper[row << unsigned(split)];
    }
}

void patchSmoothChannel(uint16_t *pixels, int x, unsigned channel, bool split, uint32_t previous,
                        uint32_t current, uint32_t reference, const ScopePalette &palette) {
    const int oldFirst = smoothFirst(previous), oldLast = smoothLast(previous);
    const SmoothSpan next(current);
    const unsigned column = palette.gridColumns[x];
    const auto *paper = palette.columns[column];
    const auto *shade = palette.gridShades[column];
    auto *const top = pixels + Y * Width + X + x;
    const auto restore = [&](int first, int last) {
        restoreTracePaper(top, first, last, paper, split, reference, palette.colors[ReferencePaper]);
    };
    if (previous != EmptyTrace) {
        if (oldFirst < next.first) restore(oldFirst, std::min(oldLast, next.first - 1));
        if (oldLast > next.last) restore(std::max(oldFirst, next.last + 1), oldLast);
    }
    if (current == EmptyTrace) return;
    const auto ink = palette.channels[channel];
    const auto solid = [&](int first, int last) {
        for (int row = first; row <= last; ++row) top[row * Width] = ink;
    };
    // An interior pixel already had full coverage if it was inside both spans.
    solid(next.first + 1, std::min(next.last - 1, oldFirst));
    solid(std::max({next.first + 1, oldFirst + 1, oldLast}), next.last - 1);
    const auto edge = [&](int row, unsigned coverage) {
        const unsigned background = contains(reference, row) ? ReferencePaper : shade[row << unsigned(split)];
        top[row * Width] = channel ? palette.trace[0][coverage][background] : palette.trace[coverage][0][background];
    };
    edge(next.first, next.firstInk);
    if (next.last != next.first) edge(next.last, next.lastInk);
}

template<bool Math>
uint16_t smoothTraceColor(const SmoothSpan (&spans)[3], int y, unsigned paper, const ScopePalette &palette) {
    const auto over = Math ? spans[Scope::MathTrace].coverage(y) : 0u;
    if (over == 15) return palette.channels[2];
    const auto ch2 = spans[1].coverage(y);
    const auto ch1 = ch2 == 15 ? 0u : spans[0].coverage(y);
    const auto ink = palette.trace[ch1][ch2][paper];
    return over ? mathShade(palette, ink, over) : ink;
}

void fillTraceRows(uint16_t *top, int first, int last, uint16_t ink) {
    int row = first;
    for (; row + 3 <= last; row += 4) {
        top[row * Width] = ink;
        top[(row + 1) * Width] = ink;
        top[(row + 2) * Width] = ink;
        top[(row + 3) * Width] = ink;
    }
    for (; row <= last; ++row) top[row * Width] = ink;
}

void paintSmoothRuns(uint16_t *top, int first, int last, const SmoothSpan (&spans)[3],
                     const uint8_t *paper, bool split, uint32_t reference, const ScopePalette &palette) {
    int row = first;
    while (row <= last) {
        unsigned ch1 = 0, ch2;
        int end = std::min(last, spans[1].coverageEnd(row, ch2));
        if (ch2 != 15) end = std::min(end, spans[0].coverageEnd(row, ch1));
        // Opaque runs bypass compositing and the grid lookup.
        const uint16_t solid = ch2 == 15 ? palette.channels[1] : ch1 == 15 && !ch2 ? palette.channels[0] : 0;
        if (solid) {
            fillTraceRows(top, row, end, solid);
            row = end + 1;
        } else {
            const auto *ink = palette.trace[ch1][ch2];
            if (reference == EmptyTrace) {
                for (; row <= end; ++row) top[row * Width] = ink[paper[row << unsigned(split)]];
            } else {
                for (; row <= end; ++row) {
                    const auto background = contains(reference, row) ? ReferencePaper : paper[row << unsigned(split)];
                    top[row * Width] = ink[background];
                }
            }
        }
    }
}

constexpr unsigned NoTraceColor = 0x10000;
template<bool Math>
unsigned crispTraceColor(const TraceColumn &spans, int row, const ScopePalette &palette) {
    if constexpr (Math)
        if (contains(spans[Scope::MathTrace], row)) return palette.channels[2];
    if (contains(spans[1], row)) return palette.channels[1];
    return contains(spans[0], row) ? palette.channels[0] : NoTraceColor;
}

void patchCrispPoints(uint16_t *pixels, int x, bool split, const TraceColumn &old, const TraceColumn &next,
                      uint32_t reference, const ScopePalette &palette) {
    // Each point occupies one row. Repaint its old and new rows in channel order.
    const auto *paper = palette.columns[palette.gridColumns[x]];
    auto *const top = pixels + Y * Width + X + x;
    const auto paint = [&](uint32_t span) {
        if (span == EmptyTrace) return;
        const int row = span & 255;
        top[row * Width] = span == next[1] ? palette.channels[1] : span == next[0] ? palette.channels[0] :
                           contains(reference, row) ? palette.colors[ReferencePaper] : paper[row << unsigned(split)];
    };
    for (unsigned ch = 0; ch < 2; ++ch) {
        if (old[ch] == next[ch]) continue;
        paint(old[ch]);
        paint(next[ch]);
    }
}

void patchCrispChannels(uint16_t *pixels, int x, bool split, const TraceColumn &old, const TraceColumn &next,
                        uint32_t reference, const ScopePalette &palette) {
    const auto *paper = palette.columns[palette.gridColumns[x]];
    auto *const top = pixels + Y * Width + X + x;
    const auto fill = [&](int first, int last, uint16_t ink) {
        fillTraceRows(top, first, last, ink);
    };
    const auto restore = [&](int first, int last) {
        restoreTracePaper(top, first, last, paper, split, reference, palette.colors[ReferencePaper]);
    };
    const auto outside = [](int first, int last, uint32_t span, const auto &paint) {
        const int above = std::min(last, int(span & 255) - 1);
        const int below = std::max(first, int(span >> 8) + 1);
        // Overlapping spans often leave an empty range on one side.
        if (first <= above) paint(first, above);
        if (below <= last) paint(below, last);
    };
    const auto changed = [&](uint32_t from, uint32_t to, const auto &paint) {
        if (from != EmptyTrace) outside(int(from & 255), int(from >> 8), to, paint);
    };
    if (old[0] != next[0]) {
        // Keep changes to CH1 below the current CH2 span.
        changed(old[0], next[0], [&](int first, int last) { outside(first, last, next[1], restore); });
        changed(next[0], old[0], [&](int first, int last) {
            outside(first, last, next[1], [&](int start, int end) { fill(start, end, palette.channels[0]); });
        });
    }
    if (old[1] != next[1]) {
        changed(old[1], next[1], [&](int first, int last) {
            outside(first, last, next[0], restore);
            if (next[0] != EmptyTrace)
                fill(std::max(first, int(next[0] & 255)), std::min(last, int(next[0] >> 8)), palette.channels[0]);
        });
        changed(next[1], old[1], [&](int first, int last) { fill(first, last, palette.channels[1]); });
    }
}

template<bool Smooth, bool Math>
uint16_t plotColor(const TraceColumn &spans, int y, unsigned paper, const ScopePalette &palette) {
    if constexpr (Smooth) {
        const SmoothSpan cover[] = {SmoothSpan(spans[0]), SmoothSpan(spans[1]), SmoothSpan(spans[Scope::MathTrace])};
        return smoothTraceColor<Math>(cover, y, paper, palette);
    } else {
        const auto ink = crispTraceColor<Math>(spans, y, palette);
        return ink != NoTraceColor ? ink : palette.colors[paper];
    }
}

constexpr uint16_t EmptyPeak = UINT16_MAX;
constexpr unsigned PeakInk = EffectOpacity[PeakLevel];

template<bool Smooth>
uint16_t peakSpan(uint32_t span) {
    if (span == EmptyTrace) return EmptyPeak;
    if constexpr (Smooth) return uint16_t(smoothFirst(span) | smoothLast(span) << 8);
    return uint16_t(span);
}

uint16_t growPeak(uint16_t held, uint16_t current) {
    if (current == EmptyPeak) return held;
    if (held == EmptyPeak) return current;
    return uint16_t(std::min(held & 255, current & 255) | std::max(held >> 8, current >> 8) << 8);
}

template<bool Smooth>
[[gnu::noinline]] void drawSinglePeakColumn(uint16_t *top, int x, uint32_t activeSpan, uint32_t previousSpan, unsigned channel,
                          uint32_t reference, const ScopePalette &palette, PeakHold::Pass &pass, bool incremental) {
    auto &held = pass.envelope[x].channels[channel];
    const auto old = incremental ? pass.previous[x].channels[channel] : EmptyPeak;
    // A span already painted in this buffer is part of the retained envelope.
    if (activeSpan == previousSpan && held == old) return;
    const auto active = peakSpan<Smooth>(activeSpan), previous = peakSpan<Smooth>(previousSpan);
    held = growPeak(held, active);
    if (pass.previous) pass.previous[x].channels[channel] = held;
    const unsigned a = channel == 0 ? PeakLevel : 0, b = channel == 1 ? PeakLevel : 0;
    const auto *paper = palette.gridShades[palette.gridColumns[x]];
    const auto shade = [&](int first, int last) {
        if (reference == EmptyTrace)
            for (int y = first; y <= last; ++y) top[y * Width] = palette.effects[a][b][paper[y]];
        else
            for (int y = first; y <= last; ++y)
                top[y * Width] = palette.effects[a][b][contains(reference, y) ? ReferencePaper : paper[y]];
    };
    const auto outside = [&](int first, int last, uint16_t skip, const auto &paint) {
        paint(first, std::min(last, int(skip & 255) - 1));
        paint(std::max(first, int(skip >> 8) + 1), last);
    };
    if (held != old)
        outside(held & 255, held >> 8, old, [&](int first, int last) {
            if (first <= last) outside(first, last, active, shade);
        });
    // The old trace is already part of the retained envelope.
    if (previous != EmptyPeak) outside(previous & 255, previous >> 8, active, shade);
    if (active == EmptyPeak) return;
    const auto ink = palette.channels[channel];
    const auto solid = [&](int first, int last) {
        for (int y = first; y <= last; ++y) top[y * Width] = ink;
    };
    if constexpr (Smooth) {
        const SmoothSpan next(activeSpan);
        const int oldFirst = (previous & 255) + 1, oldLast = (previous >> 8) - 1;
        const auto interior = oldFirst <= oldLast ? uint16_t(oldFirst | oldLast << 8) : EmptyPeak;
        outside(next.first + 1, next.last - 1, interior, solid);
        const auto edge = [&](int row, unsigned coverage) {
            const auto background = contains(reference, row) ? ReferencePaper : paper[row];
            const auto under = palette.effects[a][b][background];
            top[row * Width] = waveformShade(ink, under, coverage);
        };
        edge(next.first, next.firstInk);
        if (next.last != next.first) edge(next.last, next.lastInk);
    } else {
        outside(active & 255, active >> 8, previous, solid);
    }
}

template<bool Smooth, bool Math>
uint16_t peakPixel(const TraceColumn &live, const SmoothSpan (&cover)[3], const PeakHold::Column &peaks,
                   int y, unsigned paper, const ScopePalette &palette) {
    const unsigned first = contains(peaks.channels[0], y) ? PeakLevel : 0;
    const unsigned second = contains(peaks.channels[1], y) ? PeakLevel : 0;
    if constexpr (Smooth) {
        const auto over = Math ? cover[Scope::MathTrace].coverage(y) : 0u;
        if (over == 15) return palette.channels[2];
        const auto ch2 = cover[1].coverage(y);
        auto color = palette.channels[1];
        if (ch2 != 15) {
            const auto ch1 = cover[0].coverage(y);
            if (!(first | second)) color = palette.trace[ch1][ch2][paper];
            else {
                color = palette.effects[first][second][paper];
                if (ch1) color = waveformShade(palette.channels[0], color, ch1);
                if (ch2) color = waveformShade(palette.channels[1], color, ch2);
            }
        }
        return over ? mathShade(palette, color, over) : color;
    } else {
        const auto color = crispTraceColor<Math>(live, y, palette);
        return color == NoTraceColor ? palette.effects[first][second][paper] : color;
    }
}

template<bool Smooth, bool Math>
[[gnu::noinline]] void drawPeakColumn(uint16_t *top, int x, const TraceColumn &live, const TraceColumn *previous,
                    uint32_t reference, const ScopePalette &palette, PeakHold::Pass &pass) {
    auto &peaks = pass.envelope[x];
    // Keep separated dirty bands in one word, with exact bounds at the outer edges.
    constexpr int RowsPerBit = 8;
    static_assert(Scope::PlotRows / RowsPerBit < 31);
    uint32_t dirtyGroups = 0;
    int first = Scope::PlotRows + 1, last = -1;
    const auto dirtyRows = [&](int start, int end) {
        if (start > end) return;
        dirtyGroups |= (UINT32_MAX << (start / RowsPerBit)) & (UINT32_MAX >> (31 - end / RowsPerBit));
        first = std::min(first, start);
        last = std::max(last, end);
    };
    const auto dirty = [&](uint16_t span) {
        if (span != EmptyPeak) dirtyRows(span & 255, span >> 8);
    };
    for (unsigned ch = 0; ch < (Math ? 3u : 2u); ++ch) {
        const auto old = previous ? (*previous)[ch] : EmptyTrace;
        const bool changed = old != live[ch];
        const auto after = changed ? peakSpan<Smooth>(live[ch]) : EmptyPeak;
        if (!Math || ch < 2) {
            auto &held = peaks.channels[ch];
            // An unchanged span already contributed, but the other buffer may have added a new peak.
            if (changed) held = growPeak(held, after);
            const auto painted = previous ? pass.previous[x].channels[ch] : EmptyPeak;
            if (held != painted) {
                if (painted == EmptyPeak) dirty(held);
                else {
                    dirtyRows(held & 255, (painted & 255) - 1);
                    dirtyRows((painted >> 8) + 1, held >> 8);
                }
            }
            if (pass.previous) pass.previous[x].channels[ch] = held;
        }
        if (!changed) continue;
        const auto before = peakSpan<Smooth>(old);
        const int oldTop = before & 255, oldBottom = before >> 8;
        const int newTop = after & 255, newBottom = after >> 8;
        if (before == EmptyPeak || after == EmptyPeak || oldBottom < newTop || newBottom < oldTop) {
            dirty(before);
            dirty(after);
        } else {
            // Shared interior pixels already have full coverage. AA endpoints can change even at the same row.
            constexpr int SolidEdge = Smooth ? 0 : 1;
            dirtyRows(std::min(oldTop, newTop), std::max(oldTop, newTop) - SolidEdge);
            dirtyRows(std::min(oldBottom, newBottom) + SolidEdge, std::max(oldBottom, newBottom));
        }
    }
    if (!dirtyGroups) return;
    const auto *paper = palette.gridShades[palette.gridColumns[x]];
    const SmoothSpan cover[]{SmoothSpan(live[0]), SmoothSpan(live[1]), SmoothSpan(live[2])};
    const auto extent = [](uint16_t span, int row, unsigned &ink) {
        const int low = span & 255, high = span >> 8;
        ink = 0;
        if (span == EmptyPeak || row > high) return Scope::PlotRows;
        if (row < low) return low - 1;
        ink = 15;
        return high;
    };
    const auto liveExtent = [&](unsigned channel, int row, unsigned &ink) {
        if constexpr (Smooth) return cover[channel].coverageEnd(row, ink);
        else return extent(peakSpan<false>(live[channel]), row, ink);
    };
    const auto paint = [&](int start, int stop) {
        for (int y = start; y <= stop;) {
            unsigned math = 0, ch1 = 0, ch2 = 0;
            int end = stop;
            if constexpr (Math) end = std::min(end, liveExtent(Scope::MathTrace, y, math));
            if (math != 15) {
                end = std::min(end, liveExtent(1, y, ch2));
                if (ch2 != 15) end = std::min(end, liveExtent(0, y, ch1));
            }
            const auto solid = math == 15 ? palette.channels[2] : math ? NoTraceColor : ch2 == 15 ? palette.channels[1] :
                               ch1 == 15 && !ch2 ? palette.channels[0] : NoTraceColor;
            if (solid != NoTraceColor) {
                for (; y <= end; ++y) top[y * Width] = uint16_t(solid);
            } else if (math || ch1 || ch2) {
                const auto background = contains(reference, y) ? ReferencePaper : paper[y];
                top[y * Width] = peakPixel<Smooth, Math>(live, cover, peaks, y, background, palette);
                ++y;
            } else {
                unsigned a, b;
                end = std::min(end, extent(peaks.channels[0], y, a));
                end = std::min(end, extent(peaks.channels[1], y, b));
                a = a ? PeakLevel : 0;
                b = b ? PeakLevel : 0;
                if (reference == EmptyTrace)
                    for (; y <= end; ++y) top[y * Width] = palette.effects[a][b][paper[y]];
                else
                    for (; y <= end; ++y) {
                        const auto background = contains(reference, y) ? ReferencePaper : paper[y];
                        top[y * Width] = palette.effects[a][b][background];
                    }
            }
        }
    };
    do {
        const unsigned begin = __builtin_ctz(dirtyGroups);
        const unsigned length = __builtin_ctz(~(dirtyGroups >> begin));
        paint(std::max(first, int(begin * RowsPerBit)), std::min(last, int((begin + length) * RowsPerBit - 1)));
        dirtyGroups &= dirtyGroups + (1u << begin);
    } while (dirtyGroups);
}

template<bool Smooth, bool Math>
uint16_t waveformWithPeak(const TraceColumn &spans, int y, unsigned paper, const ScopePalette &palette,
                         const PeakHold::Column *peak) {
    if (!peak) return plotColor<Smooth, Math>(spans, y, paper, palette);
    const SmoothSpan cover[]{SmoothSpan(spans[0]), SmoothSpan(spans[1]), SmoothSpan(spans[2])};
    return peakPixel<Smooth, Math>(spans, cover, *peak, y, paper, palette);
}

uint16_t waveformPixel(const Scope &scope, const TraceColumn &spans, int x, int y, uint32_t reference,
                       const ScopePalette &palette, const PeakHold::Column *peak) {
    const unsigned paper = contains(reference, y) ? ReferencePaper : palette.paper(x, y);
    if (scope.showsMath())
        return scope.waveformAa() ? waveformWithPeak<true, true>(spans, y, paper, palette, peak) :
                                    waveformWithPeak<false, true>(spans, y, paper, palette, peak);
    return scope.waveformAa() ? waveformWithPeak<true, false>(spans, y, paper, palette, peak) :
                                waveformWithPeak<false, false>(spans, y, paper, palette, peak);
}

template<class Paint>
void persistenceSpan(uint16_t span, Paint paint) {
    if (span == EmptyPeak) return;
    const unsigned first = span & 255u, last = span >> 8;
    const unsigned start = first / 8, end = last / 8;
    const auto left = UINT32_MAX << ((first % 8) * 4);
    const auto right = UINT32_MAX >> ((7 - last % 8) * 4);
    if (start == end) {
        paint(start, left & right);
        return;
    }
    paint(start, left);
    for (unsigned group = start + 1; group < end; ++group) paint(group, UINT32_MAX);
    paint(end, right);
}

template<bool Smooth>
void drawPersistence(uint16_t *pixels, const Scope &scope, const TraceColumn *trace, const uint32_t *reference,
                     const ScopePalette &palette, const PeakHold::Column *peaks, TracePersistence &history,
                     unsigned back, bool full, uint32_t now) {
    const unsigned steps = history.fadeSteps(scope, now);
    if (!history.running || !scope.running()) history.tickAt = now;
    else if (steps) history.tickAt += steps * persistenceTick(scope);
    history.running = scope.running();
    const bool capture = !history.seenRecord || history.record != scope.recordRevision();
    history.seenRecord = true;
    history.record = scope.recordRevision();
    history.ghosts = false;
    const bool math = scope.showsMath();
    for (int x = 0; x < ScopeColumns; ++x) {
        auto &column = history.ages[x];
        auto &previous = history.painted[back][x];
        uint32_t painted[TracePersistence::MaskWords]{};
        bool ageChanged = steps != 0;
        if (steps >= 3) std::fill(std::begin(column), std::end(column), 0);
        else if (steps)
            for (auto &word : column)
                for (unsigned i = 0; i < steps; ++i)
                    word -= (word | (word >> 1)) & 0x55555555u;
        const uint16_t spans[]{peakSpan<Smooth>(trace[x][0]), peakSpan<Smooth>(trace[x][1]),
                               math ? peakSpan<Smooth>(trace[x][Scope::MathTrace]) : EmptyPeak};
        if (capture) {
            const auto remember = [&](unsigned group, uint32_t bits) {
                auto &old = column[group];
                const auto next = old | bits;
                ageChanged |= old != next;
                old = next;
            };
            persistenceSpan(spans[0], [&](unsigned group, uint32_t rows) { remember(group, rows & 0x33333333u); });
            persistenceSpan(spans[1], [&](unsigned group, uint32_t rows) { remember(group, rows & 0xccccccccu); });
        }
        auto &dirty = history.ageDirty[x];
        if (ageChanged) dirty = 3;
        const bool preserve = !full && !peaks && !(dirty & (1u << back));
        dirty &= ~(1u << back);
        auto &oldSpans = history.occlusion[back][x];
        if (preserve && std::equal(std::begin(spans), std::end(spans), oldSpans)) {
            for (auto group : previous) history.ghosts |= group != 0;
            continue;
        }
        std::copy(std::begin(spans), std::end(spans), oldSpans);
        uint32_t ghosts[TracePersistence::WordsPerColumn];
        std::copy(std::begin(column), std::end(column), ghosts);
        const auto occlude = [&](unsigned group, uint32_t rows) { ghosts[group] &= ~rows; };
        for (const auto span : spans) persistenceSpan(span, occlude);
        if (peaks) {
            persistenceSpan(peaks[x].channels[0], occlude);
            persistenceSpan(peaks[x].channels[1], occlude);
        }
        const auto *paper = palette.gridShades[palette.gridColumns[x]];
        const auto saved = reference ? reference[x] : EmptyTrace;
        for (unsigned group = 0; group < std::size(column); ++group) {
            const auto ages = ghosts[group];
            if (!ages) continue;
            history.ghosts = true;
            const unsigned shift = (group % 4) * 8;
            auto rows = packedCoverageBits(ages);
            painted[group / 4] |= rows << shift;
            if (preserve) rows &= ~(previous[group / 4] >> shift);
            while (rows) {
                const unsigned bit = unsigned(__builtin_ctz(rows));
                rows &= rows - 1;
                const unsigned y = group * 8 + bit, age = (ages >> (bit * 4)) & 15;
                pixels[(Y + y) * Width + X + x] =
                    palette.effects[age & 3][age >> 2][contains(saved, y) ? ReferencePaper : paper[y]];
            }
        }
        for (unsigned group = 0; group < std::size(previous); ++group) {
            auto expired = full ? 0 : previous[group] & ~painted[group];
            while (expired) {
                const unsigned y = group * 32 + unsigned(__builtin_ctz(expired));
                expired &= expired - 1;
                const auto background = contains(saved, y) ? ReferencePaper : paper[y];
                const auto *peak = peaks ? &peaks[x] : nullptr;
                pixels[(Y + y) * Width + X + x] = math ? waveformWithPeak<Smooth, true>(trace[x], y, background, palette, peak) :
                                                                        waveformWithPeak<Smooth, false>(trace[x], y, background, palette, peak);
            }
            previous[group] = painted[group];
        }
    }
}

unsigned densityTick(const Scope &scope) {
    using Persistence = ScopePreferences::Persistence;
    const auto setting = scope.persistence();
    if (setting == Persistence::Infinite) return 0;
    return setting == Persistence::Off ? 500 : ScopePreferences::PersistenceMs[unsigned(setting)] / 2;
}

constexpr unsigned DensityBandRows = 32;
constexpr uint8_t DensityBands = uint8_t((1u << (Scope::PlotRows / DensityBandRows + 1)) - 1);
uint8_t densityBands(int first, int last) {
    if (first > last) return 0;
    return uint8_t((UINT32_MAX << (unsigned(first) / DensityBandRows)) &
                   (UINT32_MAX >> (31 - unsigned(last) / DensityBandRows)));
}

template<bool Smooth>
uint8_t densityCoverageChanges(const TraceColumn *trace, const TraceColumn *previous, unsigned x, unsigned graded) {
    if (!previous) return 0;
    uint8_t changed = 0;
    for (unsigned ch = 0; ch < 2; ++ch) {
        const bool grade = graded & (1u << ch);
        if (!Smooth && grade) continue;
        if (trace[x][ch] == previous[x][ch]) continue;
        for (auto raw : {trace[x][ch], previous[x][ch]}) {
            const auto span = peakSpan<Smooth>(raw);
            if (span == EmptyPeak) continue;
            const int first = span & 255, last = span >> 8;
            changed |= grade ? densityBands(first, first) | densityBands(last, last) : densityBands(first, last);
        }
    }
    return changed;
}

struct DensityMixKey {
    std::array<uint16_t, 4> paper;
    std::array<uint16_t, 2> channelInk, densityInk;
    std::array<ScopePreferences::Density, 2> mode;
    std::array<uint8_t, 2> color, brightness;
    unsigned graded;
    bool smooth;

    bool operator==(const DensityMixKey &other) const {
        return paper == other.paper && channelInk == other.channelInk && densityInk == other.densityInk &&
               mode == other.mode && color == other.color && brightness == other.brightness &&
               graded == other.graded && smooth == other.smooth;
    }
};

struct DensityMixTable {
    DensityMixKey key;
    uint16_t entries[4][256];
};

#if defined(__ARM_ARCH_7EM__)
__attribute__((section(".cpu_itcm.density_mix"))) DensityMixTable densityMixTable;
#else
thread_local DensityMixTable densityMixTable;
#endif

template<bool Smooth>
[[gnu::noinline]] void drawDensity(uint16_t *pixels, const Scope &scope, const TraceColumn *trace, const uint32_t *reference,
                                   const ScopePalette &palette, const PeakHold::Column *peaks, TraceDensity &history,
                                   uint32_t now, unsigned back = 0, bool full = true, bool retained = false,
                                   const TraceColumn *previous = nullptr) {
    const bool capture = history.record != scope.recordRevision();
    history.record = scope.recordRevision();
    if (!history.running || !scope.running()) history.densityAt = history.trailAt = now;
    history.running = scope.running();
    const auto densityInterval = densityTick(scope), trailInterval = persistenceTick(scope);
    const unsigned fade = capture && densityInterval ? (now - history.densityAt) / densityInterval : 0;
    const unsigned trailFade = trailInterval ? (now - history.trailAt) / trailInterval : 0;
    history.densityAt += fade * densityInterval;
    history.trailAt += trailFade * trailInterval;
    const bool trails = scope.persistence() != ScopePreferences::Persistence::Off;
    const auto graded = history.mask;
    unsigned gate = 0;
    if (capture) {
        auto &random = history.rng;
        random ^= random << 13;
        random ^= random >> 17;
        random ^= random << 5;
        gate = 2 + unsigned(__builtin_ctz(random));
    }
    const bool math = scope.showsMath();
    constexpr uint16_t Heat[] = {
        color(80, 96, 255), color(80, 96, 255), color(92, 117, 255), color(104, 137, 255),
        color(109, 176, 255), color(101, 205, 237), color(91, 226, 200), color(104, 237, 158),
        color(141, 241, 122), color(191, 239, 106), color(235, 230, 91), color(255, 210, 82),
        color(255, 177, 78), color(255, 143, 75), color(255, 110, 73), color(255, 72, 72)
    };
    uint16_t inks[2][16];
    unsigned opacity[2][16];
    uint8_t advance[2][256];
    const unsigned decay[]{graded & 1u ? fade : trailFade, graded & 2u ? fade : trailFade};
    DensityMixKey mixKey;
    std::copy_n(palette.colors, mixKey.paper.size(), mixKey.paper.begin());
    std::copy_n(palette.channels, mixKey.channelInk.size(), mixKey.channelInk.begin());
    mixKey.graded = graded;
    mixKey.smooth = Smooth;
    for (unsigned ch = 0; ch < 2; ++ch) {
        const auto mode = scope.density(ch);
        const auto mono = scope.densityColor(ch);
        const auto base = channelColor(scope, ch);
        const auto brightness = scope.traceBrightness(ch);
        mixKey.mode[ch] = mode;
        mixKey.color[ch] = uint8_t(mono);
        mixKey.densityInk[ch] = base;
        mixKey.brightness[ch] = uint8_t(brightness);
        for (unsigned grade = 0; grade < 16; ++grade) {
            inks[ch][grade] = mode == ScopePreferences::Density::Colors ? Heat[grade] :
                              mono && mode == ScopePreferences::Density::Mono ? DensityColors[mono] : base;
            opacity[ch][grade] = grade ? std::max(1u, ((4 + grade * 11 / 15) * brightness + 50) / 100) : 0;
        }
    }
    if (capture) {
        for (unsigned ch = 0; ch < 2; ++ch) {
            const auto step = [&](unsigned grade) {
                return graded & (1u << ch) ? grade + unsigned(grade < 15 && grade < gate) : 3;
            };
            const unsigned shift = ch * 4, keep = 0xf0u >> shift;
            uint8_t levels[16];
            for (unsigned grade = 0; grade < 16; ++grade) levels[grade] = uint8_t(step(grade) << shift);
            for (unsigned pair = 0; pair < 256; ++pair)
                advance[ch][pair] = uint8_t((pair & keep) | levels[(pair >> shift) & 15]);
        }
    }
    uint8_t aged[256];
    if (decay[0] || decay[1]) {
        const auto lower = [](unsigned value, unsigned loss) { return value > loss ? value - loss : 0; };
        for (unsigned i = 0; i < std::size(aged); ++i)
            aged[i] = uint8_t(lower(i & 15, decay[0]) | lower(i >> 4, decay[1]) << 4);
    }
    if (!(densityMixTable.key == mixKey)) {
        densityMixTable.key = mixKey;
        const auto blend = [&](unsigned ch, unsigned level, uint16_t paper) {
            if (!level) return paper;
            if (graded & (1u << ch)) return shade565(inks[ch][level], paper, opacity[ch][level]);
            return (Smooth ? waveformShade : shade565)(palette.channels[ch], paper, level);
        };
        for (unsigned paper = 0; paper < mixKey.paper.size(); ++paper) {
            auto &entries = densityMixTable.entries[paper];
            for (unsigned first = 0; first < 16; ++first) {
                const auto ink = blend(0, first, palette.colors[paper]);
                for (unsigned second = 0; second < 16; ++second)
                    entries[first | second << 4] = blend(1, second, ink);
            }
        }
    }
    if (!retained || trailFade) history.trail = false;
    const unsigned ungraded = graded == 1 ? 1 : 0;
    const unsigned ungradedShift = ungraded * 4;
    const unsigned trailMask = trails ? ((graded & 1u ? 0 : 0x0f) | (graded & 2u ? 0 : 0xf0)) : 0;
    // Accumulate trail activity while painting dirty rows and update the flag once.
    unsigned paintedLevels = 0;
    for (unsigned x = 0; x < ScopeColumns; ++x) {
        auto &levels = history.levels[x];
        const uint16_t spans[]{peakSpan<Smooth>(trace[x][0]), peakSpan<Smooth>(trace[x][1])};
        int first = history.first[x], last = history.last[x];
        uint8_t changed = 0;
        if (decay[0] || decay[1]) {
            if (retained) changed = densityBands(first, last);
            for (int y = first; y <= last; ++y) levels[y] = aged[levels[y]];
            while (first <= last && !levels[first]) ++first;
            while (first <= last && !levels[last]) --last;
            if (first > last) { first = Scope::PlotRows + 1; last = 0; }
        }
        if (capture)
            for (unsigned ch = 0; ch < 2; ++ch) {
                if ((!trails && !(graded & (1u << ch))) || spans[ch] == EmptyPeak) continue;
                const int top = spans[ch] & 255, bottom = spans[ch] >> 8;
                int firstChange = Scope::PlotRows + 1, lastChange = -1;
                for (int y = top; y <= bottom; ++y) {
                    const unsigned old = levels[y];
                    const auto next = advance[ch][old];
                    levels[y] = uint8_t(next);
                    if (retained && old != next) {
                        firstChange = std::min(firstChange, y);
                        lastChange = y;
                    }
                }
                if (retained) changed |= densityBands(firstChange, lastChange);
                first = std::min(first, top);
                last = std::max(last, bottom);
            }
        history.first[x] = uint8_t(first);
        history.last[x] = uint8_t(last);
        uint8_t dirty = 0;
        if (retained) {
            history.pending[back ^ 1][x] |= changed;
            // Trace coverage is relative to the projection already in this buffer.
            dirty = (history.pending[back][x] | changed | densityCoverageChanges<Smooth>(trace, previous, x, graded)) & DensityBands;
            history.pending[back][x] = 0;
        }
        if (full ? first > last : !dirty) continue;
        const SmoothSpan cover[]{SmoothSpan(trace[x][0]), SmoothSpan(trace[x][1]),
                                 SmoothSpan(math ? trace[x][Scope::MathTrace] : EmptyTrace)};
        const auto coverage = [&](unsigned ch, int y) {
            if constexpr (Smooth) return cover[ch].coverage(y);
            else return contains(trace[x][ch], y) ? 15u : 0u;
        };
        const auto *paper = palette.gridShades[palette.gridColumns[x]];
        const auto saved = reference ? reference[x] : EmptyTrace;
        const auto paint = [&](int y, uint16_t ink) {
            if (math) {
                const auto alpha = coverage(Scope::MathTrace, y);
                if (alpha) ink = mathShade(palette, ink, alpha);
            }
            pixels[(Y + y) * Width + X + x] = ink;
        };
        const auto paintRows = [&](int top, int bottom) {
            for (int y = top; y <= bottom; ++y) {
                const unsigned level = levels[y];
                if (!level && full) continue;
                const unsigned background = contains(saved, y) ? ReferencePaper : paper[y];
                unsigned pair = level;
                if (graded != 3) {
                    constexpr unsigned TrailOpacity[] = {0, 2, 4, 7};
                    auto alpha = std::max(TrailOpacity[(level >> ungradedShift) & 15], coverage(ungraded, y));
                    if (peaks && contains(peaks[x].channels[ungraded], y)) alpha = std::max(PeakInk, alpha);
                    paintedLevels |= level;
                    pair = (level & (0xf0u >> ungradedShift)) | (alpha << ungradedShift);
                }
                const bool lower = Smooth && (level & 15u) == 1 && (graded & 1u) && (y == cover[0].first || y == cover[0].last);
                const bool upper = Smooth && (level >> 4) == 1 && (graded & 2u) && (y == cover[1].first || y == cover[1].last);
                uint16_t ink;
                if (!(lower || upper)) ink = densityMixTable.entries[background][pair];
                else {
                    ink = palette.colors[background];
                    for (unsigned ch = 0; ch < 2; ++ch) {
                        const auto token = (pair >> (ch * 4)) & 15u;
                        if (!token) continue;
                        if (graded & (1u << ch)) {
                            const auto edge = (ch ? upper : lower) ? coverage(ch, y) : 15u;
                            ink = waveformShade(shade565(inks[ch][token], ink, opacity[ch][token]), ink, edge);
                        }
                        else ink = waveformShade(palette.channels[ch], ink, token);
                    }
                }
                paint(y, ink);
            }
        };
        if (full) paintRows(first, last);
        else while (dirty) {
            const unsigned band = unsigned(__builtin_ctz(unsigned(dirty)));
            dirty = uint8_t(dirty & (dirty - 1));
            const int top = int(band * DensityBandRows);
            paintRows(top, std::min(Scope::PlotRows, top + int(DensityBandRows) - 1));
        }
    }
    history.trail |= (paintedLevels & trailMask) != 0;
}

constexpr int64_t ReferenceFraction = 65536;
struct ReferenceWindow { int64_t start = 0, span = 0; };

ReferenceWindow referenceWindow(const Scope &scope) {
    if (scope.decoderView() || !scope.showsReference()) return {};
    const int span = scope.viewSamples();
    const int64_t start = int64_t(scope.viewStart(span)) - scope.recordAnchor();
    const auto &reference = scope.reference();
    if (!(scope.recordPeriod() != reference.period))
        return {(reference.anchor + start) * ReferenceFraction, span * ReferenceFraction};
    const auto periodQ12 = [](SamplePeriod period) -> uint64_t {
        if (!period.hz) return 0;
        const uint64_t ns = uint64_t(period.ticks) * 1000000000;
        const auto whole = ns / period.hz;
        return whole > UINT32_MAX ? 0 : whole * 4096 + ((ns % period.hz) * 4096 + period.hz / 2) / period.hz;
    };
    const auto live = periodQ12(scope.recordPeriod()), saved = periodQ12(reference.period);
    if (!live || !saved) return {};
    const uint64_t limit = (INT64_MAX / 2) / (uint64_t(std::abs(start)) + unsigned(span) + 1);
    const int64_t ratio = int64_t(std::clamp<uint64_t>((live * ReferenceFraction + saved / 2) / saved, 1, limit));
    return {int64_t(reference.anchor) * ReferenceFraction + start * ratio, span * ratio};
}

template<typename Sample>
std::pair<Sample, Sample> referenceBounds(const Sample *first, const Sample *end) {
    const auto bounds = std::minmax_element(first, end);
    return {*bounds.first, *bounds.second};
}

#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
std::pair<uint8_t, uint8_t> referenceBounds(const uint8_t *first, const uint8_t *end) {
    if (end - first < 12) return referenceBounds<uint8_t>(first, end);
    uint32_t low = UINT32_MAX, high = 0;
    const auto collect = [&](uint32_t lowInput, uint32_t highInput) __attribute__((always_inline)) {
        uint32_t scratch;
        asm volatile("usub8 %0, %3, %1\n\t"
                     "sel %1, %1, %3\n\t"
                     "usub8 %0, %4, %2\n\t"
                     "sel %2, %4, %2"
                     : "=&r" (scratch), "+&r" (low), "+&r" (high)
                     : "r" (lowInput), "r" (highInput) : "cc");
    };
    const uint8_t *prefix = first;
    while (reinterpret_cast<uintptr_t>(first) & 3) ++first;
    const auto *at = static_cast<const uint8_t *>(__builtin_assume_aligned(first, 4));
    const auto *const alignedEnd = at + ((end - at) & ~3);
    do {
        uint32_t word;
        std::memcpy(&word, at, sizeof word);
        collect(word, word);
        at += sizeof word;
    } while (at != alignedEnd);
    // Reduce four unsigned byte lanes to a scalar minimum and maximum.
    collect((low >> 16) | (low << 16), (high >> 16) | (high << 16));
    collect(low >> 8, high >> 8);
    auto minimum = uint8_t(low), maximum = uint8_t(high);
    for (; prefix != first; ++prefix) {
        minimum = std::min(minimum, *prefix);
        maximum = std::max(maximum, *prefix);
    }
    for (; at != end; ++at) {
        minimum = std::min(minimum, *at);
        maximum = std::max(maximum, *at);
    }
    return {minimum, maximum};
}
#endif

template<typename Sample>
void drawReferenceSamples(uint16_t *pixels, const Scope &scope, ReferenceWindow window, uint32_t *spans,
                          const Sample *samples, ReferenceProjection *cache, uint16_t ink) {
    const auto &reference = scope.reference();
    const auto scale = scopeScale(scope, reference.channel);
    const int liveProbe = scope.probeScale(reference.channel);
    if (cache && (cache->revision != scope.referenceRevision() || cache->zero != scale.zero ||
                  cache->units != scale.units || cache->liveProbe != liveProbe)) {
        cache->revision = scope.referenceRevision();
        cache->zero = scale.zero;
        cache->units = scale.units;
        cache->liveProbe = liveProbe;
        std::memset(cache->rows, 0, sizeof cache->rows);
    }
    const auto projectLevel = [&](int32_t value) {
        if (reference.probe == liveProbe) return scale.traceY<false>(value);
        const int64_t row = int64_t(scale.zero - Y) -
            int64_t(value) * reference.probe * Dy / (int64_t(scale.units) * liveProbe);
        return int(std::clamp<int64_t>(row, 0, Scope::PlotRows));
    };
    const auto project = [&](Sample value) {
        if constexpr (std::is_same_v<Sample, uint8_t>) {
            static_assert(Scope::PlotRows < UINT8_MAX);
            if (cache) {
                auto &row = cache->rows[value];
                if (!row) row = uint8_t(projectLevel(scope.referenceValue(value)) + 1);
                return int(row) - 1;
            }
        }
        return projectLevel(scope.referenceValue(value));
    };
    const auto index = [&](int64_t position) {
        return int(std::clamp<int64_t>(position < 0 ? -1 : position / ReferenceFraction, -1, reference.count));
    };
    const auto step = window.span / ScopeColumns;
    const unsigned remainder = unsigned(window.span % ScopeColumns);
    int previous = -1;
    unsigned carry = 0;
    int64_t start = window.start;
    for (int x = 0; x < ScopeColumns; ++x) {
        carry += remainder;
        const bool extra = carry >= ScopeColumns;
        if (extra) carry -= ScopeColumns;
        const int64_t end = start + step + extra;
        const int rawFirst = index(start), rawEnd = index(end);
        const int first = std::max(0, rawFirst);
        const int last = std::min(int(reference.count), std::max(rawFirst + 1, rawEnd));
        start = end;
        spans[x] = EmptyTrace;
        if (first >= last) { previous = -1; continue; }
        const auto [minimum, maximum] = referenceBounds(samples + first, samples + last);
        int top = project(minimum), bottom = project(maximum);
        if (top > bottom) std::swap(top, bottom);
        if (previous >= 0) { top = std::min(top, previous); bottom = std::max(bottom, previous); }
        previous = project(samples[last - 1]);
        spans[x] = unsigned(top) | (unsigned(bottom) << 8);
        for (int y = top; y <= bottom; ++y) pixels[(Y + y) * Width + X + x] = ink;
    }
}

void drawReference(uint16_t *pixels, const Scope &scope, ReferenceWindow window, uint32_t *spans, ReferenceProjection *cache,
                   uint16_t ink) {
    if (scope.reference().adc) drawReferenceSamples(pixels, scope, window, spans, scope.referenceAdcData(), cache, ink);
    else drawReferenceSamples(pixels, scope, window, spans, scope.referenceSyntheticData(), nullptr, ink);
}

template<bool Paired, bool Raw = false>
[[gnu::always_inline]] inline void shortAdcBounds(const Scope::PackedRecord &record, unsigned channels,
                                                 unsigned first, unsigned end,
                                                 Scope::PackedRecord::Bounds (&out)[2]) {
    if (first < record.headCount && end > record.headCount) {
        record.bounds(channels, first, end, out);
        return;
    }
    const auto *data = first < record.headCount ? record.head + first : record.wrap + (first - record.headCount);
    const auto *last = data + (end - first - 1);
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
    uint32_t low = *data, high = low;
    const auto collect = [&](uint32_t pairs) __attribute__((always_inline)) {
        uint32_t scratch;
        asm volatile("ssub8 %0, %3, %1\n\t"
                     "sel %1, %1, %3\n\t"
                     "ssub8 %0, %3, %2\n\t"
                     "sel %2, %3, %2"
                     : "=&r" (scratch), "+&r" (low), "+&r" (high) : "r" (pairs) : "cc");
    };
    if constexpr (Paired) {
        if (end - first >= 2) {
            // Contiguous columns can use both pairs in each word before folding the lanes.
            std::memcpy(&low, data, sizeof low);
            high = low;
            const auto *at = data + 2;
            for (; at < last; at += 2) {
                uint32_t pairs;
                std::memcpy(&pairs, at, sizeof pairs);
                collect(pairs);
            }
            const uint32_t upperLow = low >> 16, upperHigh = high >> 16;
            uint32_t scratch;
            asm volatile("ssub8 %0, %1, %3\n\t"
                         "sel %1, %3, %1\n\t"
                         "ssub8 %0, %2, %4\n\t"
                         "sel %2, %2, %4"
                         : "=&r" (scratch), "+&r" (low), "+&r" (high) : "r" (upperLow), "r" (upperHigh) : "cc");
            if (at == last) collect(*at);
        }
    } else if (data != last) {
        // Both extrema start with the first two pairs, so they share one comparison.
        const uint32_t second = data[1];
        asm volatile("ssub8 %0, %2, %1\n\t"
                     "sel %0, %2, %1\n\t"
                     "sel %1, %1, %2"
                     : "=&r" (high), "+&r" (low) : "r" (second) : "cc");
        for (auto *at = data + 2; at <= last; ++at) collect(*at);
    }
#else
    uint32_t low = 0, high = 0;
    for (unsigned ch = 0; ch < 2; ++ch) {
        if (!(channels & (1u << ch))) continue;
        const unsigned shift = ch * 8;
        auto minimum = int8_t(*data >> shift), maximum = minimum;
        for (auto *at = data + 1; at <= last; ++at) {
            const auto code = int8_t(*at >> shift);
            minimum = std::min(minimum, code);
            maximum = std::max(maximum, code);
        }
        low |= unsigned(uint8_t(minimum)) << shift;
        high |= unsigned(uint8_t(maximum)) << shift;
    }
#endif
    const auto tail = *last;
    if constexpr (Raw) {
        if (channels & 1) out[0] = {int8_t(low), int8_t(high), int8_t(tail)};
        if (channels & 2) out[1] = {int8_t(low >> 8), int8_t(high >> 8), int8_t(tail >> 8)};
    } else {
        // Each channel has a fixed byte position in the packed extrema.
        if (channels & 1) {
            const auto *lookup = record.lookup[0];
            out[0] = {lookup[uint8_t(low)], lookup[uint8_t(high)], lookup[uint8_t(tail)]};
        }
        if (channels & 2) {
            const auto *lookup = record.lookup[1];
            out[1] = {lookup[uint8_t(low >> 8)], lookup[uint8_t(high >> 8)], lookup[tail >> 8]};
        }
    }
}

template<bool Packed>
[[gnu::noinline]] unsigned adaptiveMeanChannels(const Scope &scope, PackedAdcRecord record, int begin, int span) {
    using Spread = std::conditional_t<Packed, uint8_t, int32_t>;
    if constexpr (Packed) record.lookup = nullptr;
    const auto channels = scope.displayedChannels();
    const int count = int(scope.count()), step = span / ScopeColumns, remainder = span % ScopeColumns;
    Spread spreads[2][ScopeColumns];
    int32_t low[2]{INT32_MAX, INT32_MAX}, high[2]{INT32_MIN, INT32_MIN}, excursion[2]{};
    unsigned columns = 0;
    int carry = 0;
    for (int x = 0; x < ScopeColumns; ++x) {
        const int first = std::max(0, begin);
        begin += step;
        carry += remainder;
        if (carry >= ScopeColumns) { carry -= ScopeColumns; ++begin; }
        const int last = std::min(begin, count);
        if (first >= last) continue;
        PackedAdcRecord::Bounds bounds[2];
        uint16_t pair = 0;
        if constexpr (Packed) {
            pair = record.raw(unsigned(first));
            if (step < 16) {
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
                if (step >= 8) shortAdcBounds<true, true>(record, channels, unsigned(first), unsigned(last), bounds);
                else
#endif
                    shortAdcBounds<false, true>(record, channels, unsigned(first), unsigned(last), bounds);
            } else record.bounds(channels, unsigned(first), unsigned(last), bounds);
        }
        for (unsigned ch = 0; ch < 2; ++ch) {
            if (!(channels & (1u << ch))) continue;
            auto &range = bounds[ch];
            int32_t head;
            if constexpr (Packed) head = int8_t(pair >> (8 * ch));
            else {
                const auto *samples = scope.channelSamples(ch);
                head = samples[first];
                const auto extrema = std::minmax_element(samples + first, samples + last);
                range = {*extrema.first, *extrema.second, samples[last - 1]};
            }
            low[ch] = std::min(low[ch], range.minimum);
            high[ch] = std::max(high[ch], range.maximum);
            const int32_t spread = range.maximum - range.minimum;
            spreads[ch][columns] = Spread(spread);
            excursion[ch] = std::max(excursion[ch], spread - std::abs(head - range.tail));
        }
        ++columns;
    }
    unsigned mean = 0;
    if (!columns) return mean;
    for (unsigned ch = 0; ch < 2; ++ch) {
        if (!(channels & (1u << ch))) continue;
        auto *median = spreads[ch] + columns / 2;
        std::nth_element(spreads[ch], median, spreads[ch] + columns);
        const int noise = *median;
        if (2 * noise <= high[ch] - low[ch] && excursion[ch] <= 2 * noise + 4) mean |= 1u << ch;
    }
    return mean == 3 ? 7 : mean; // Use the mean of Math only when both inputs use it.
}

unsigned adaptiveMeanChannels(const Scope &scope, int begin, int span) {
    const auto record = scope.packedRecord();
    return record ? adaptiveMeanChannels<true>(scope, record, begin, span) :
                    adaptiveMeanChannels<false>(scope, {}, begin, span);
}

template<bool Smooth, bool Math, bool Average, bool Points>
void drawTrace(uint16_t *pixels, const Scope &scope, TraceColumn *trace, bool incremental, const uint32_t *reference,
               const ScopePalette &palette,
               TraceAverage *average, AdcProjection *projection, PeakHold::Pass *peak, unsigned meanMask) {
    const int count = int(scope.count());
    const int span = scope.viewSamples();
    const bool split = scope.decoderSplit();
    int begin = split ? scope.decoderWaveStart(span) : scope.viewStart(span);
    const bool temporal = Average && average;
    const unsigned weight = temporal ? scope.traceAverages() : 1;
    const auto action = temporal ? average->begin(scope, begin, span) : TraceAverage::Action::Seed;
    const bool reuse = action == TraceAverage::Action::Reuse;
    const int step = span / ScopeColumns, remainder = span % ScopeColumns;
    const bool vectors = !Points && scope.traceStyle() == Scope::TraceStyle::Vectors;
    const auto interpolation = scope.traceInterpolation();
    const bool curved = (vectors || Average) && !step && interpolation != TraceInterpolation::Linear;
    const int before = interpolation == TraceInterpolation::Sinc ? 3 : 1;
    VerticalScale scale[3]{scopeScale(scope, 0), scopeScale(scope, 1), {}};
    // With one or two samples per column, both channels can share the packed loads.
    const bool pairs = !Average && !Points && step == 1;
    const bool shortPacked = !Points && step >= 2 && step < 16;
    // A sparse linear trace can project the ADC codes directly, even between samples.
    const bool sparsePacked = !Average && !Points && !step && !curved;
    auto packed = scope.packedRecord();
    const bool direct = !Math && packed && (pairs || sparsePacked);
    const int32_t *samples[] = {packed || reuse ? nullptr : scope.channelSamples(0),
                                packed || reuse ? nullptr : scope.channelSamples(1)};
    Scope::MathSamples math;
    if constexpr (Math) {
        if (!reuse) {
            const auto first = unsigned(std::max(0, begin));
            const auto end = unsigned(std::clamp(int64_t(begin) + span, int64_t(0), int64_t(count)));
            math = scope.mathSamples(first, end);
        }
        scale[Scope::MathTrace] = scopeScale(scope, Scope::MathTrace);
    }
    const unsigned shown = scope.displayedChannels();
    const unsigned peakChannels = Average ? shown & ~meanMask : shown;
    const unsigned sumChannels = Average ? shown & meanMask : 0;
    const unsigned firstChannel = shown == 2 ? 1 : 0;
    const unsigned channels = Math ? Scope::MathTrace + 1 : shown == 1 ? 1 : 2;
    bool wideSums = false;
    if constexpr (Average) {
        if (packed && step && !reuse) {
            const int length = std::min(count, step + (remainder != 0));
            for (unsigned ch = firstChannel; ch < std::min(channels, 2u); ++ch) {
                // The signed ADC calibration table is monotone.
                const auto *lookup = packed.lookup[ch];
                wideSums |= int64_t(lookup[128]) * length < INT32_MIN || int64_t(lookup[127]) * length > INT32_MAX;
            }
        }
    }
    const bool projected = !Average && !Math && !curved && projection && packed;
    if (projected) {
        static_assert(Scope::PlotRows * Subpixel <= AdcProjection::RowMask);
        for (unsigned ch = firstChannel; ch < channels; ++ch) {
            const int multiplier = scope.recordAdcMultiplier(ch);
            const int adcZero = scope.recordAdcZero(ch);
            if (!projection->xy[ch] && projection->units[ch] == scale[ch].units && projection->zero[ch] == scale[ch].zero &&
                projection->multiplier[ch] == multiplier && projection->adcZero[ch] == adcZero && projection->smooth[ch] == Smooth &&
                projection->split[ch] == split) continue;
            projection->xy[ch] = false;
            projection->units[ch] = scale[ch].units;
            projection->zero[ch] = scale[ch].zero;
            projection->multiplier[ch] = multiplier;
            projection->adcZero[ch] = adcZero;
            projection->smooth[ch] = Smooth;
            projection->split[ch] = split;
            unsigned level = 0;
            for (unsigned i = 0; i < 256; ++i) {
                const unsigned code = (i + 128) & 255;
                const int value = packed.lookup[ch][code];
                if (i && value != packed.lookup[ch][(code - 1) & 255]) ++level;
                const unsigned row = scale[ch].template traceY<Smooth>(value) >> unsigned(split);
                projection->rows[ch][code] = int32_t((level << AdcProjection::RowBits) | row);
            }
        }
        packed.lookup = projection->rows;
    }
    const bool wideMath = Math && scale[Scope::MathTrace].units != scope.unitsPerDiv(Scope::MathTrace);
    const auto project = [&](unsigned channel, int value) {
        if constexpr (!Average && !Math)
            if (projected) return value & int(AdcProjection::RowMask);
        if constexpr (Math)
            if (channel == Scope::MathTrace && wideMath) return scale[channel].template wideTraceY<Smooth>(value);
        return scale[channel].template traceY<Smooth>(value) >> unsigned(split);
    };
    int carry = 0, previous[3]{-1, -1, -1};
    int sampleY[3]{}, sampleRise[3]{};
    const bool cacheInterval = Average && packed && !step && !curved && !reuse;
    int interval = -1, intervalLevel[3]{}, intervalNext[3]{};
    int kernelStart = -1;
    int32_t kernelSamples[3][8];
    const auto sample = [&](unsigned ch, unsigned index) {
        if constexpr (Math)
            if (ch == Scope::MathTrace) return math[index];
        if (packed) return packed.lookup[ch][uint8_t(packed.raw(index) >> (ch * 8))];
        return samples[ch][index];
    };
    for (int x = 0; x < ScopeColumns; ++x) {
        const int phase = carry;
        const int first = std::max(begin, 0);
        int next = begin + step;
        carry += remainder;
        if (carry >= ScopeColumns) {
            carry -= ScopeColumns;
            ++next;
        }
        const int last = std::min(std::max(begin + 1, next), count);
        begin = next;

        TraceColumn spans{EmptyTrace, EmptyTrace, EmptyTrace};
        Scope::PackedRecord::Bounds rawBounds[2];
        int64_t rawSums[2]{};
        if (packed && sumChannels && step && !reuse && first < last) {
            if (wideSums) packed.sums(sumChannels, unsigned(first), unsigned(last), rawSums);
            else {
                int32_t sums[2];
                packed.sums(sumChannels, unsigned(first), unsigned(last), sums);
                for (unsigned ch = 0; ch < 2; ++ch)
                    if (sumChannels & (1u << ch)) rawSums[ch] = sums[ch];
            }
        }
        if (packed && peakChannels && !Points && !direct && !curved && (!Math || step) && first < last) {
            if (shortPacked) {
#if defined(__ARM_FEATURE_DSP) && defined(__ARMEL__)
                if (step >= 8) shortAdcBounds<true>(packed, peakChannels, unsigned(first), unsigned(last), rawBounds);
                else
#endif
                    shortAdcBounds<false>(packed, peakChannels, unsigned(first), unsigned(last), rawBounds);
            } else packed.bounds(peakChannels, unsigned(first), unsigned(last), rawBounds);
        }
        const auto firstPair = direct && first < last ? packed.raw(unsigned(first)) : uint16_t(0);
        const auto tailPair = direct && last - first == 2 ? packed.raw(unsigned(last - 1)) : firstPair;
        uint16_t followingPair = 0;
        TraceKernel kernel{};
        const unsigned fraction = curved ? unsigned((phase * TracePhases + ScopeColumns / 2) / ScopeColumns) : 0;
        if (!reuse && fraction && fraction < TracePhases && first >= before && first + before + 1 < count)
            kernel = traceKernel(interpolation, fraction);
        // Adjacent columns within one sample interval use different weights
        // but the same calibrated samples, including the Math trace.
        if (kernel.count && first != kernelStart) {
            kernelStart = first;
            for (unsigned ch = firstChannel; ch < channels; ++ch)
                for (unsigned i = 0; i < kernel.count; ++i)
                    kernelSamples[ch][i] = sample(ch, unsigned(first - before) + i);
        }
        if (cacheInterval && first < last && first != interval) {
            interval = first;
            const auto load = [&](unsigned index, int (&values)[3]) {
                const auto pair = packed.raw(index);
                values[0] = packed.lookup[0][pair & 255];
                values[1] = packed.lookup[1][pair >> 8];
                if constexpr (Math) values[2] = math.combine(values[0], values[1]);
            };
            load(unsigned(first), intervalLevel);
            if (first + 1 < count) load(unsigned(first + 1), intervalNext);
        }
        if constexpr (Points && !Average) {
            if (first < last && (step || x == 0 || phase < remainder)) {
                const auto index = unsigned(last - 1);
                const uint16_t pair = packed ? packed.raw(index) : 0;
                for (unsigned ch = firstChannel; ch < channels; ++ch) {
                    const int value = !packed ? sample(ch, index) :
                        Math && ch == Scope::MathTrace ? math.fromPair(pair) : packed.lookup[ch][uint8_t(pair >> (8 * ch))];
                    const auto row = unsigned(project(ch, value));
                    spans[ch] = row | (row << (Smooth ? 16 : 8));
                }
            }
        } else for (unsigned ch = firstChannel; ch < channels; ++ch) {
            if (first >= last) {
                previous[ch] = -1;
                continue;
            }
            const auto interpolate = [&] {
                if (kernel.count) return int(traceWeighted(kernelSamples[ch], kernel));
                const int value = cacheInterval ? intervalLevel[ch] : sample(ch, first);
                if (phase && first + 1 < count) {
                    const auto following = cacheInterval ? intervalNext[ch] : sample(ch, first + 1);
                    const auto delta = int64_t(following) - value;
                    return int(int64_t(value) + (curved ? delta * fraction / TracePhases : delta * phase / ScopeColumns));
                }
                return value;
            };
            const bool mean = Average && (meanMask & (1u << ch));
            if (mean || curved) {
                int64_t sum = 0;
                unsigned length = 1;
                if (!reuse) {
                    if (!step) sum = interpolate();
                    else {
                        length = unsigned(last - first);
                        if (packed && (!Math || ch < 2)) sum = rawSums[ch];
                        else if (Math && packed && math.fitsInt32) {
                            // With no per-sample clipping, the column sum is linear.
                            sum = rawSums[0] * math.firstFactor + rawSums[1] * math.secondFactor - math.mean * length;
                        } else for (int i = first; i < last; ++i) sum += sample(ch, i);
                    }
                }
                int level;
                if (temporal) level = average->value(x, ch, action, sum, length, weight);
                else if (length == 1) level = int(sum);
                else {
                    const int half = int(length / 2);
                    const int64_t rounded = sum + (sum < 0 ? -half : half);
                    level = rounded >= INT32_MIN && rounded <= INT32_MAX ? int32_t(rounded) / int(length) : int(rounded / length);
                }
                const int row = project(ch, level);
                int join = previous[ch];
                if (!vectors || join < 0 || (Smooth && std::abs(join - row) <= Subpixel)) join = row;
                previous[ch] = row;
                spans[ch] = unsigned(std::min(row, join)) | (unsigned(std::max(row, join)) << (Smooth ? 16 : 8));
                continue;
            }
            if constexpr (Points) {
                const auto row = unsigned(project(ch, sample(ch, unsigned(last - 1))));
                spans[ch] = row | (row << (Smooth ? 16 : 8));
                continue;
            }
            if constexpr (Smooth) {
                if (vectors && !step) {
                    // Project successive samples once, then advance through their interval at pixel spacing.
                    if (x == 0 || phase < remainder) {
                        if (packed && !Math) {
                            if (ch == firstChannel)
                                followingPair = first + 1 < count ? packed.raw(unsigned(first + 1)) : firstPair;
                            const auto *lookup = packed.lookup[ch];
                            const unsigned shift = ch * 8;
                            sampleY[ch] = project(ch, lookup[uint8_t(firstPair >> shift)]);
                            sampleRise[ch] = project(ch, lookup[uint8_t(followingPair >> shift)]) - sampleY[ch];
                        } else {
                            sampleY[ch] = project(ch, sample(ch, first));
                            sampleRise[ch] = first + 1 < count ?
                                project(ch, sample(ch, first + 1)) - sampleY[ch] : 0;
                        }
                    }
                    const int row = sampleY[ch] + sampleRise[ch] * phase / ScopeColumns;
                    int join = previous[ch];
                    // A fractional edge covers adjacent rows. Fill the gap only on steeper segments.
                    if (join < 0 || std::abs(join - row) <= Subpixel) join = row;
                    previous[ch] = row;
                    spans[ch] = unsigned(std::min(row, join)) | (unsigned(std::max(row, join)) << 16);
                    continue;
                }
            }
            if (direct) {
                const auto *lookup = packed.lookup[ch];
                const unsigned shift = ch * 8;
                int row, tailRow;
                bool varying = false;
                if (step) {
                    const int a = lookup[uint8_t(firstPair >> shift)], b = lookup[uint8_t(tailPair >> shift)];
                    varying = a != b;
                    row = project(ch, a);
                    tailRow = varying ? project(ch, b) : row;
                } else {
                    // Several screen columns can share one ADC sample at fast timebases.
                    if (x == 0 || phase < remainder) sampleY[ch] = project(ch, lookup[uint8_t(firstPair >> shift)]);
                    row = tailRow = sampleY[ch];
                }
                int top = std::min(row, tailRow), bottom = std::max(row, tailRow);
                if (vectors && previous[ch] >= 0 && (!Smooth || varying || std::abs(previous[ch] - top) > Subpixel)) {
                    top = std::min(top, previous[ch]);
                    bottom = std::max(bottom, previous[ch]);
                }
                previous[ch] = tailRow;
                spans[ch] = unsigned(top) | (unsigned(bottom) << (Smooth ? 16 : 8));
                continue;
            }
            int lo, hi, tail;
            if (packed && (!Math || (ch < 2 && step))) {
                const auto &bounds = rawBounds[ch];
                lo = bounds.minimum;
                hi = bounds.maximum;
                tail = bounds.tail;
            } else if (Math && math.packed && ch == Scope::MathTrace && step >= 2) {
                const auto bounds = math.bounds(unsigned(first), unsigned(last));
                lo = bounds.minimum;
                hi = bounds.maximum;
                tail = bounds.tail;
            } else {
                lo = hi = sample(ch, first);
                for (int i = first + 1; i < last; ++i) {
                    const int value = sample(ch, i);
                    lo = std::min(lo, value);
                    hi = std::max(hi, value);
                }
                tail = vectors && lo != hi ? sample(ch, last - 1) : lo;
            }
            const int firstEdge = project(ch, hi);
            const int otherEdge = lo == hi ? firstEdge : project(ch, lo);
            int top = std::min(firstEdge, otherEdge), bottom = std::max(firstEdge, otherEdge);
            bool join = vectors && previous[ch] >= 0;
            if constexpr (Smooth) {
                // Preserve real min/max envelopes and bridge steeper edges. A single
                // point already covers both neighboring rows on a shallow slope.
                join = join && (lo != hi || std::abs(previous[ch] - top) > Subpixel);
            }
            if (join) {
                top = std::min(previous[ch], top);
                bottom = std::max(previous[ch], bottom);
            }
            if (vectors) previous[ch] = tail == hi ? firstEdge : tail == lo ? otherEdge : project(ch, tail);
            spans[ch] = unsigned(top) | (unsigned(bottom) << (Smooth ? 16 : 8));
        }
        // At eight pixels per sample the connecting curve can hide how little
        // data is present. Keep the dots in the trace cache for clean erasure.
        if constexpr (!Points && !Average) {
            if (vectors && !split && span <= ScopeColumns / 8 && first < last) {
                const bool following = phase > ScopeColumns / 2;
                const int distance = following ? ScopeColumns - phase : phase;
                const int index = first + int(following);
                if (2 * distance < 3 * span && index < count && (!following || x + 1 < ScopeColumns)) {
                    constexpr int unit = Smooth ? Subpixel : 1, shift = Smooth ? 16 : 8;
                    const int radius = (2 * distance < span ? 2 : 1) * unit;
                    for (unsigned ch = firstChannel; ch < channels; ++ch) {
                        const int row = project(ch, sample(ch, unsigned(index)));
                        const int top = std::min(int(spans[ch] & ((1u << shift) - 1)), std::max(0, row - radius));
                        const int bottom = std::max(int(spans[ch] >> shift), std::min(Scope::PlotRows * unit, row + radius));
                        spans[ch] = unsigned(top) | (unsigned(bottom) << shift);
                    }
                }
            }
        }
        if (!pixels) {
            std::copy_n(spans, Math ? 3 : 2, trace[x]);
            continue;
        }
        if (peak) {
            auto *top = pixels + Y * Width + X + x;
            const auto saved = reference ? reference[x] : EmptyTrace;
            if constexpr (!Math) {
                if (shown != 3) {
                    drawSinglePeakColumn<Smooth>(top, x, spans[firstChannel],
                                                 incremental ? trace[x][firstChannel] : EmptyTrace,
                                                 firstChannel, saved, palette, *peak, incremental);
                    trace[x][0] = spans[0];
                    trace[x][1] = spans[1];
                    continue;
                }
            }
            drawPeakColumn<Smooth, Math>(top, x, spans, incremental ? &trace[x] : nullptr, saved, palette, *peak);
            std::copy_n(spans, Scope::MathTrace + 1, trace[x]);
            continue;
        }
        if (incremental && spans[0] == trace[x][0] && spans[1] == trace[x][1] &&
            (!Math || spans[Scope::MathTrace] == trace[x][Scope::MathTrace])) continue;
        const auto saved = reference ? reference[x] : EmptyTrace;
        if constexpr (Smooth) {
            if (!Math && shown != 3) {
                patchSmoothChannel(pixels, x, firstChannel, split, incremental ? trace[x][firstChannel] : EmptyTrace,
                                   spans[firstChannel], saved, palette);
            } else {
                const SmoothSpan cover[] = {SmoothSpan(spans[0]), SmoothSpan(spans[1]), SmoothSpan(spans[Scope::MathTrace])};
                const auto *paper = palette.gridShades[palette.gridColumns[x]];
                const auto paintRows = [&](int first, int last) {
                    if constexpr (!Math) {
                        // An isolated edge row needs only one coverage calculation.
                        if (first < last) {
                            paintSmoothRuns(pixels + Y * Width + X + x, first, last, cover, paper, split, saved, palette);
                            return;
                        }
                    }
                    for (int y = first; y <= last; ++y)
                        pixels[(Y + y) * Width + X + x] = smoothTraceColor<Math>(cover, y,
                            contains(saved, y) ? ReferencePaper : paper[y << unsigned(split)], palette);
                };
                for (unsigned ch = 0; ch < channels; ++ch) {
                    const auto old = incremental ? trace[x][ch] : EmptyTrace;
                    const auto current = spans[ch];
                    if (old == current) continue;
                    const int oldFirst = smoothFirst(old), oldLast = smoothLast(old);
                    const int first = cover[ch].first, last = cover[ch].last;
                    if constexpr (!Math && !Points) {
                        // CH2 paints its own changes. A solid CH2 interior hides CH1.
                        if (step && ch == 0 && cover[1].first < std::min(first, oldFirst) &&
                            cover[1].last > std::max(last, oldLast)) continue;
                    }
                    if (old == EmptyTrace || current == EmptyTrace || oldLast < first || last < oldFirst) {
                        if (old != EmptyTrace) paintRows(oldFirst, oldLast);
                        if (current != EmptyTrace) paintRows(first, last);
                    } else {
                        // Shared interior rows are solid. Restore only the edges and exposed rows.
                        const int endTop = std::max(oldFirst, first);
                        paintRows(std::min(oldFirst, first), endTop);
                        paintRows(std::max(endTop + 1, std::min(oldLast, last)), std::max(oldLast, last));
                    }
                }
            }
        } else if (!incremental) {
            for (unsigned ch = 0; ch < channels; ++ch) {
                if (spans[ch] == EmptyTrace) continue;
                const auto ink = palette.channels[ch];
                for (unsigned y = spans[ch] & 255; y <= spans[ch] >> 8; ++y)
                    pixels[(Y + y) * Width + X + x] = ink;
            }
        } else if (!Math && shown == 3) {
            if constexpr (Points) patchCrispPoints(pixels, x, split, trace[x], spans, saved, palette);
            else patchCrispChannels(pixels, x, split, trace[x], spans, saved, palette);
        } else {
            const auto &old = trace[x];
            const auto *paper = palette.columns[palette.gridColumns[x]];
            const auto exposed = [](uint32_t from, uint32_t to, const auto &paint) {
                if (from == EmptyTrace) return;
                const int first = int(from & 255), last = int(from >> 8);
                // The intersection keeps this channel's coverage. Visit only exposed rows.
                paint(first, std::min(last, int(to & 255) - 1));
                paint(std::max(first, int(to >> 8) + 1), last);
            };
            if (!Math && shown != 3) {
                const auto ch = firstChannel;
                const auto restore = [&](int first, int last) {
                    restoreTracePaper(pixels + Y * Width + X + x, first, last, paper, split, saved, palette.colors[ReferencePaper]);
                };
                const auto paint = [&](int first, int last) {
                    const auto ink = palette.channels[ch];
                    for (int y = first; y <= last; ++y)
                        pixels[(Y + y) * Width + X + x] = ink;
                };
                exposed(old[ch], spans[ch], restore);
                exposed(spans[ch], old[ch], paint);
            } else {
                const auto paint = [&](int first, int last) {
                    for (int y = first; y <= last; ++y) {
                        const auto ink = crispTraceColor<Math>(spans, y, palette);
                        if (ink == crispTraceColor<Math>(old, y, palette)) continue;
                        pixels[(Y + y) * Width + X + x] =
                            ink != NoTraceColor ? ink : contains(saved, y) ? palette.colors[ReferencePaper] : paper[y << unsigned(split)];
                    }
                };
                for (unsigned ch = 0; ch < channels; ++ch)
                    if (old[ch] != spans[ch]) {
                        exposed(old[ch], spans[ch], paint);
                        exposed(spans[ch], old[ch], paint);
                    }
            }
        }
        if (trace) {
            for (unsigned ch = 0; ch < (Math ? 3u : 2u); ++ch) trace[x][ch] = spans[ch];
            if (!Math && !incremental) trace[x][Scope::MathTrace] = EmptyTrace;
        }
    }
}

void drawTrace(uint16_t *pixels, const Scope &scope, TraceColumn *trace, bool incremental, const uint32_t *reference,
               const ScopePalette &palette,
               TraceAverage *average = nullptr, AdcProjection *projection = nullptr, PeakHold::Pass *peak = nullptr) {
    const bool split = scope.decoderSplit();
    const bool temporal = average && !split && scope.traceAverages() > 1 && !scope.recordRolling();
    if (average && scope.recordRolling()) average->reset();
    using Reduction = ScopePreferences::Reduction;
    unsigned mean = temporal ? 7 : 0;
    if (!temporal && scope.traceReduction() != Reduction::Peak) {
        const int span = scope.viewSamples();
        if (span > ScopeColumns) {
            if (scope.traceReduction() == Reduction::Mean) mean = 7;
            else if (!scope.recordRolling())
                mean = adaptiveMeanChannels(scope, split ? scope.decoderWaveStart(span) : scope.viewStart(span), span);
        }
    }
    const auto render = [&](auto useAverage, auto usePoints) {
        constexpr bool Average = decltype(useAverage)::value;
        constexpr bool Points = decltype(usePoints)::value;
        auto *frameAverage = temporal ? average : nullptr;
        if (!split && scope.showsMath()) {
            if (scope.waveformAa())
                drawTrace<true, true, Average, Points>(pixels, scope, trace, incremental, reference, palette, frameAverage, nullptr, peak, mean);
            else
                drawTrace<false, true, Average, Points>(pixels, scope, trace, incremental, reference, palette, frameAverage, nullptr, peak, mean);
        } else {
            if (scope.waveformAa())
                drawTrace<true, false, Average, Points>(pixels, scope, trace, incremental, reference, palette, frameAverage, projection, peak, mean);
            else
                drawTrace<false, false, Average, Points>(pixels, scope, trace, incremental, reference, palette, frameAverage, projection, peak, mean);
        }
    };
    const bool points = !temporal && scope.traceStyle() == Scope::TraceStyle::Points;
    if (mean && points) render(std::true_type{}, std::true_type{});
    else if (mean) render(std::true_type{}, std::false_type{});
    else if (points) render(std::false_type{}, std::true_type{});
    else render(std::false_type{}, std::false_type{});
}

[[gnu::noinline]] void updateDensity(uint16_t *pixels, const Scope &scope, TraceColumn *trace, const uint32_t *reference,
                                    const ScopePalette &palette, TraceAverage &average, AdcProjection &projection,
                                    TraceDensity &history, uint32_t now, unsigned back) {
    TraceColumn previous[ScopeColumns];
    const bool compareCoverage = scope.waveformAa() || history.mask != scope.displayedChannels();
    if (compareCoverage) std::memcpy(previous, trace, sizeof previous);
    drawTrace(nullptr, scope, trace, false, reference, palette, &average, &projection);
    if (scope.waveformAa()) drawDensity<true>(pixels, scope, trace, reference, palette, nullptr, history, now, back, false, true, previous);
    else drawDensity<false>(pixels, scope, trace, reference, palette, nullptr, history, now, back, false, true,
                            compareCoverage ? previous : nullptr);
}

SpectrumOverlay spectrumOverlay(const Scope &scope, const SpectrumCache &cache, const SpectrumOverlay *old = nullptr) {
    const auto &spectrum = cache.data;
    SpectrumOverlay result = old ? *old : SpectrumOverlay{};
    const bool overlay = scope.spectrumOverlay();
    using Mode = Scope::CursorMode;
    const auto mode = overlay ? Mode::Off : scope.spectrumCursorMode();
    result.selected = scope.selectedSpectrumCursor();
    for (unsigned i = 0; i < 4; ++i) {
        const bool enabled = mode == Mode::Both || mode == (i < 2 ? Mode::Time : Mode::Level);
        result.cursors[i] = enabled ? scope.spectrumCursor(i) : -1;
    }
    const unsigned pair = result.selected & 2u;
    if (old && pair == (old->selected & 2u) && result.cursors[pair] == old->cursors[pair] &&
        result.cursors[pair + 1] == old->cursors[pair + 1]) return result;
    if (!old) {
        result.count = spectrum.count;
        result.firstSample = cache.firstSample;
        result.sourceSamples = spectrum.count * spectrum.decimation;
        result.recordSamples = scope.count();
        result.filtered = spectrum.decimation > 1;
        const unsigned last = spectrum.lastBin;
        const unsigned zoom = overlay ? 0 : scope.spectrumZoom();
        const unsigned span = zoom && last ? std::max(1u, last >> zoom) : last;
        result.firstBin = zoom ? scope.spectrumFirstBin(last, span) : 0;
        result.lastBin = result.firstBin + span;
    }
    const unsigned firstBinQ8 = result.firstBin * 256;
    const unsigned spanQ8 = (result.lastBin - result.firstBin) * 256;
    const auto hz = [&](unsigned position) {
        return spectrum.frequencyMilliHz(firstBinQ8 + position * spanQ8 / (ScopeColumns - 1));
    };
    const auto formatHz = [&](unsigned i, uint64_t millihertz, bool valid) {
        WaveformMeasurements value;
        value.valid = valid;
        value.timed = value.valid;
        value.frequencyMilliHz = millihertz;
        formatMeasurement(Measurement::Frequency, value, false, result.labels[i]);
    };
    const bool linear = scope.spectrumLinear();
    const auto levelAt = [&](int row) {
        return linear ? ((Scope::PlotRows - row) * 1000 + Scope::PlotRows / 2) / Scope::PlotRows :
               -(row * SpectrumRangeTenthsDb + Scope::PlotRows / 2) / Scope::PlotRows;
    };
    const auto formatLevel = [&](unsigned i, int level, bool delta) {
        auto &label = result.labels[i];
        if (!spectrum.count) {
            std::strcpy(label, "--");
            return;
        }
        Reading reading;
        reading.state = ReadingState::Number;
        reading.counts = level;
        reading.decimals = 1;
        char value[14];
        numberText(reading, value);
        std::strcpy(label, value);
        std::strcat(label, linear ? " PCT" : delta ? " DB" : " DBFS");
    };
    const auto deltaHz = [](uint64_t a, uint64_t b) { return a < b ? b - a : a - b; };
    unsigned peak = spectrum.peakBin;
    if (!old) {
        auto peakFrequency = spectrum.peakMilliHz;
        if (result.firstBin || result.lastBin != spectrum.lastBin) {
            if (peak < result.firstBin || peak > result.lastBin) {
                peak = 0;
                for (unsigned bin = std::max(1u, result.firstBin); bin <= result.lastBin; ++bin)
                    if (spectrum.amplitude[bin] > (peak ? spectrum.amplitude[peak] : 0u)) peak = bin;
                peakFrequency = spectrum.frequencyMilliHz(peak * 256);
            } else if (peak) peakFrequency = std::clamp(peakFrequency, hz(0), hz(ScopeColumns - 1));
        }
        formatHz(0, peakFrequency, peak != 0);
        formatHz(4, hz(ScopeColumns - 1), spectrum.count != 0);
        formatHz(7, hz(0), spectrum.count != 0);
    }
    if (result.cursors[pair] >= 0) {
        const int a = result.cursors[pair], b = result.cursors[pair + 1];
        if (pair == 0) {
            const auto first = hz(a), second = hz(b);
            if (!old || (old->selected & 2u) || a != old->cursors[0]) formatHz(1, first, spectrum.count != 0);
            if (!old || (old->selected & 2u) || b != old->cursors[1]) formatHz(2, second, spectrum.count != 0);
            formatHz(3, deltaHz(first, second), spectrum.count != 0);
            if (mode == Mode::Both && (!old || (old->selected & 2u)))
                formatLevel(6, std::abs(levelAt(result.cursors[2]) - levelAt(result.cursors[3])), true);
        } else {
            const int first = levelAt(a), second = levelAt(b);
            formatLevel(1, first, false);
            formatLevel(2, second, false);
            formatLevel(3, std::abs(first - second), true);
            if (mode == Mode::Both && (!old || !(old->selected & 2u)))
                formatHz(6, deltaHz(hz(result.cursors[0]), hz(result.cursors[1])), spectrum.count != 0);
        }
    }
    if (old || overlay) return result;
    Reading level;
    if (peak) {
        level.state = ReadingState::Number;
        level.decimals = 1;
        level.counts = spectrumDbfs(spectrum.amplitude[peak], scope.spectrumFullScale() * 256);
    }
    char value[14];
    numberText(level, value);
    std::memcpy(result.labels[5], value, std::min(std::strlen(value), sizeof result.labels[5] - 1));
    return result;
}

void drawSpectrumLabels(Canvas &header, Canvas &measurements, const Scope &scope,
                        const SpectrumOverlay &next, const SpectrumOverlay *old) {
    auto &c = header;
    const auto fftInk = scope.plotOverrides().get(PlotColor::Fft, SpectrumInk);
    if (scope.spectrumOverlay()) {
        if (old && old->count == next.count && old->filtered == next.filtered && !std::strcmp(old->labels[0], next.labels[0]) &&
            !std::strcmp(old->labels[4], next.labels[4])) return;
        if (old) c.box(156, 38, 164, 9, c.paper());
        if (!next.count) {
            c.text(157, 38, "FFT NEEDS 32 SAMPLES", 1, c.muted());
            return;
        }
        c.text(157, 38, scope.spectrumLinear() ? "LIN" : "DB", 1, fftInk);
        c.text(177, 38, "PK", 1, c.muted());
        c.text(192, 38, next.labels[0], 1, fftInk);
        c.text(244, 38, next.filtered ? "MAX" : "NYQ", 1, c.muted());
        c.text(264, 38, next.labels[4], 1, fftInk);
        return;
    }
    const auto color = channelColor(scope, scope.spectrumChannel());
    constexpr const char *labels[] = {"PK", "A", "B", "D", "NYQ", "DB"};
    constexpr const char *levels[] = {"LA", "LB", "DL"};
    const unsigned pair = next.selected & 2u;
    const bool showCursors = next.cursors[pair] >= 0;
    const bool both = next.cursors[0] >= 0 && next.cursors[2] >= 0;
    const bool showBand = scope.spectrumRangeEditing() || scope.spectrumZoom();
    for (unsigned i = 0; i < 6; ++i) {
        const bool cursorField = i >= 1 && i <= 3;
        const unsigned cursor = i - 1 + pair;
        const bool otherDelta = both && i == 0;
        const unsigned value = showBand && i >= 4 ? (i == 4 ? 7 : 4) : otherDelta ? 6 : i;
        const bool selectionChanged = old &&
            (((cursorField || otherDelta) && (old->selected & 2u) != pair) ||
             (cursorField && (old->selected == cursor) != (next.selected == cursor)));
        if (cursorField && !showCursors) continue;
        if (old && !selectionChanged && (i != 4 || old->filtered == next.filtered) &&
            !std::strcmp(next.labels[value], old->labels[value])) continue;
        const int x = i < 4 ? 4 + int(i) * 79 : i == 4 ? 125 : 232;
        const int y = i < 4 ? Bottom + 3 : 32;
        auto &labelCanvas = i < 4 ? measurements : header;
        if (old) labelCanvas.box(x, y - 1, i < 4 ? 77 : i == 4 ? 104 : 78, 9, labelCanvas.paper());
        const auto ink = i == 1 || i == 2 ?
            scope.plotOverrides().get(PlotColor::Cursor, next.selected == cursor ? Green : labelCanvas.muted()) : color;
        const char *label = showBand && i >= 4 ? (i == 4 ? "START" : "STOP") :
                            otherDelta ? (pair ? "DF" : "DL") :
                            cursorField && pair ? levels[i - 1] : i == 4 && next.filtered ? "MAX" : labels[i];
        labelCanvas.text(x, y, label, 1, ink);
        char aligned[sizeof next.labels[value] + 1];
        const bool signedLevel = (cursorField && pair && i <= 2) || (i == 5 && !showBand);
        const auto *text = signedLevel ? withSignCell(next.labels[value], aligned) : next.labels[value];
        labelCanvas.text(x + width(label, 1) + 4, y, text, 1, labelCanvas.readout(ink));
    }
    if (!old || next.count != old->count) {
        if (old) c.box(89, 31, 33, 9, c.paper());
        if (next.count) {
            Reading value;
            value.state = ReadingState::Number;
            value.counts = int32_t(next.count);
            char text[14];
            numberText(value, text);
            c.text(89, 32, text, 1, c.muted());
        }
    }
}

[[gnu::noinline]] void restoreSpectrumWaveform(uint16_t *top, const Scope &scope, const TraceColumn &live, unsigned x,
                                              uint32_t before, uint32_t span, const ScopePalette &palette,
                                              uint32_t reference, const PeakHold::Column *peak) {
    const int first = before & 255, last = before >> 8;
    // The new FFT span divides the old span into at most two exposed ranges.
    const int upper = span == EmptyTrace ? last : std::min(last, int(span & 255) - 1);
    const int lower = span == EmptyTrace ? last + 1 : std::max(first, int(span >> 8) + 1);
    if (first > upper && lower > last) return;
    const auto *paper = palette.gridShades[palette.gridColumns[x]];
    const int starts[]{first, lower}, ends[]{upper, last};
    const auto paint = [&](auto pixel) {
        for (unsigned range = 0; range < std::size(starts); ++range)
            for (int y = starts[range]; y <= ends[range]; ++y)
                top[y * Width] = pixel(y, contains(reference, y) ? ReferencePaper : paper[y]);
    };
    const auto restore = [&](auto smoothing, auto mathTrace) {
        constexpr bool Smooth = decltype(smoothing)::value, Math = decltype(mathTrace)::value;
        const SmoothSpan cover[]{SmoothSpan(live[0]), SmoothSpan(live[1]), SmoothSpan(live[2])};
        if (peak) paint([&](int y, unsigned background) {
            return peakPixel<Smooth, Math>(live, cover, *peak, y, background, palette);
        });
        else paint([&](int y, unsigned background) {
            if constexpr (Smooth) return smoothTraceColor<Math>(cover, y, background, palette);
            else {
                const auto ink = crispTraceColor<Math>(live, y, palette);
                return uint16_t(ink != NoTraceColor ? ink : palette.colors[background]);
            }
        });
    };
    if (scope.waveformAa()) {
        if (scope.showsMath()) restore(std::true_type{}, std::true_type{});
        else restore(std::true_type{}, std::false_type{});
    } else if (scope.showsMath()) restore(std::false_type{}, std::true_type{});
    else restore(std::false_type{}, std::false_type{});
}

void drawSpectrumPlot(uint16_t *pixels, const Scope &scope, const Spectrum &spectrum, const SpectrumOverlay &next,
                      const ScopePalette &palette, uint32_t *cache, const SpectrumOverlay *old, bool project, const TraceColumn *wave = nullptr,
                      const uint32_t *reference = nullptr, const PeakHold::Column *peaks = nullptr) {
    const bool overlay = scope.spectrumOverlay();
    if ((!overlay && !spectrum.count) || (overlay && !project)) return;
    const auto inks = plotInks(scope);
    const auto color = inks.channels[scope.displayChannel(scope.spectrumChannel())];
    constexpr unsigned NoCursor = 0x10000;
    const auto selected = scope.plotOverrides().get(PlotColor::Cursor, inks.channels[2]);
    const auto cursorColor = [&](const SpectrumOverlay &frame, int at, unsigned pair) -> unsigned {
        if ((frame.selected & 2u) == pair && frame.cursors[frame.selected] == at) return selected;
        return frame.cursors[pair] == at || frame.cursors[pair + 1] == at ? inks.cursorIdle : NoCursor;
    };
    const auto paint = [&](unsigned x, int y, uint32_t span, unsigned cursor) {
        pixels[(Y + y) * Width + X + x] = cursor != NoCursor && y % 4 == 0 ? cursor :
                                        contains(span, y) ? color : palette.colors[palette.paper(int(x), y)];
    };
    const auto paintLevels = [&] {
        const int rows[] = {next.cursors[2], next.cursors[3], old ? old->cursors[2] : -1, old ? old->cursors[3] : -1};
        for (auto at = std::begin(rows); at != std::end(rows); ++at) {
            const int row = *at;
            if (row < 0 || std::find(std::begin(rows), at, row) != at) continue;
            const auto ink = cursorColor(next, row, 2);
            for (unsigned x = 0; x < ScopeColumns; x += 4) {
                if (ink != NoCursor) pixels[(Y + row) * Width + X + x] = ink;
                else paint(x, row, cache[x], cursorColor(next, x, 0));
            }
        }
    };
    if (!project) {
        // Restore dots only where a cursor can differ. Horizontal marks have precedence at crossings.
        const int columns[] = {old->cursors[0], old->cursors[1], next.cursors[0], next.cursors[1]};
        for (auto at = std::begin(columns); at != std::end(columns); ++at) {
            const auto x = *at;
            if (x < 0 || std::find(std::begin(columns), at, x) != at) continue;
            const auto cursor = cursorColor(next, x, 0);
            if (cursor == cursorColor(*old, x, 0)) continue;
            for (int y = 0; y <= Scope::PlotRows; y += 4) paint(x, y, cache[x], cursor);
        }
        paintLevels();
        return;
    }
    const auto fullScale = scope.spectrumFullScale() * 256;
    const bool linear = scope.spectrumLinear();
    const SpectrumDbfsScale dbfs(linear ? 0 : fullScale);
    int previous = -1, row = 0;
    unsigned lastBin = UINT32_MAX;
    const unsigned last = next.lastBin;
    const unsigned binSpan = last - next.firstBin;
    for (unsigned x = 0; x < ScopeColumns; ++x) {
        const auto before = old ? cache[x] : EmptyTrace;
        auto span = before;
        if (!spectrum.count) span = EmptyTrace;
        else {
            const unsigned bin = next.firstBin + x * binSpan / (ScopeColumns - 1);
            if (bin != lastBin) {
                auto amp = spectrum.amplitude[bin];
                // Preserve any peak in the bin range covered by this screen column.
                const unsigned end = std::min(last + 1, next.firstBin + (x + 1) * binSpan / (ScopeColumns - 1));
                for (unsigned i = bin + 1; i < end; ++i) amp = std::max(amp, spectrum.amplitude[i]);
                if (linear) {
                    if (amp >= fullScale) row = 0;
                    else if (amp <= UINT32_MAX / Scope::PlotRows)
                        row = Scope::PlotRows - int(amp * Scope::PlotRows / fullScale);
                    else row = Scope::PlotRows - int(uint64_t(amp) * Scope::PlotRows / fullScale);
                } else {
                    row = std::clamp(-dbfs.tenths(amp) * Scope::PlotRows / SpectrumRangeTenthsDb, 0, Scope::PlotRows);
                }
                lastBin = bin;
            }
            const int join = previous < 0 ? row : previous;
            span = unsigned(std::min(row, join) | (std::max(row, join) << 8));
            previous = row;
        }
        if (cache) cache[x] = span;
        if (overlay) {
            auto *const top = pixels + Y * Width + X + x;
            if (before != EmptyTrace && before != span)
                restoreSpectrumWaveform(top, scope, wave[x], x, before, span, palette,
                                        reference ? reference[x] : EmptyTrace, peaks ? &peaks[x] : nullptr);
            // Updating the waveform may paint over the old FFT even when its bins stay in place.
            if (span != EmptyTrace)
                for (int y = int(span & 255); y <= int(span >> 8); ++y)
                    top[y * Width] = inks.fft;
            continue;
        }
        const auto cursor = cursorColor(next, x, 0);
        const auto oldInk = old ? cursorColor(*old, x, 0) : NoCursor;
        if (span != before || cursor != oldInk) {
            if (cursor != oldInk) {
                for (int y = 0; y <= Scope::PlotRows; y += 4) paint(x, y, span, cursor);
            }
            if (span != before) {
                auto *const top = pixels + Y * Width + X + x;
                const auto *paper = palette.columns[palette.gridColumns[x]];
                const auto restore = [&](int first, int last) {
                    for (int y = first; y <= last; ++y)
                        top[y * Width] = cursor != NoCursor && y % 4 == 0 ? cursor : paper[y];
                };
                const auto fill = [&](int first, int last) {
                    for (int y = first; y <= last; ++y)
                        top[y * Width] = cursor != NoCursor && y % 4 == 0 ? cursor : color;
                };
                const int first = int(span & 255), last = int(span >> 8);
                if (before == EmptyTrace) fill(first, last);
                else {
                    const int oldFirst = int(before & 255), oldLast = int(before >> 8);
                    restore(oldFirst, std::min(oldLast, first - 1));
                    restore(std::max(oldFirst, last + 1), oldLast);
                    fill(first, std::min(last, oldFirst - 1));
                    fill(std::max(first, oldLast + 1), last);
                }
            }
        }
    }
    if (!overlay) paintLevels();
}

constexpr const char *CursorNames[] = {"TIME A", "TIME B", "LEVEL A", "LEVEL B"};

bool cursorView(const Scope &scope) {
    return scope.timeView() && scope.cursorMode() != Scope::CursorMode::Off &&
           !scope.cursorMenu() && !scope.measurementMenu() && !scope.triggerMenu() && !scope.decoderView() &&
           !scope.counterMenu() && !scope.settingsPanel();
}

void cursorLines(const Scope &scope, int (&lines)[4]) {
    if (!cursorView(scope) || !scope.count()) return;
    for (unsigned i = 0; i < 4; ++i)
        if (i < 2 ? scope.timeCursors() : scope.levelCursors()) lines[i] = scope.cursorPosition(i);
}

void paintCursorLines(uint16_t *pixels, const Scope &scope, const int (&lines)[4],
                      const ScopePalette &palette, const TraceColumn *trace, const int *old = nullptr, const uint32_t *fft = nullptr,
                      const uint32_t *reference = nullptr, const PeakHold::Column *peaks = nullptr) {
    const auto inks = plotInks(scope);
    const auto paint = [&](unsigned line, int at, bool erase) {
        if (at < 0) return;
        const bool time = line < 2;
        const int end = time ? Scope::PlotRows : ScopeColumns;
        const bool selected = line == scope.selectedCursor() && scope.control() == Scope::Control::Cursor;
        const auto channel = scope.cursorChannel();
        const auto shown = scope.displayChannel(channel);
        auto ink = time ? (selected ? inks.channels[2] : inks.cursorIdle) : inks.channels[shown];
        if (!time && !selected)
            ink = inks.channels[shown] == (shown ? Yellow : Blue) && scope.plotColors() == PlotColors::Current && !scope.plotOverrides().has(ChannelRoles[shown]) ?
                  InactiveLevelColors[shown] : plotBrightness(ink, inks.paper, 70);
        ink = scope.plotOverrides().get(PlotColor::Cursor, ink);
        if (!erase) {
            static_assert(Scope::PlotRows % 6 == 0 && ScopeColumns % 6 == 0);
            const int stride = time ? Width : 1;
            auto *pixel = pixels + (Y + (time ? 0 : at)) * Width + X + (time ? at : 0);
            for (int i = 0; i < end; i += 6, pixel += 6 * stride) {
                pixel[0] = ink;
                pixel[stride] = ink;
            }
            *pixel = ink;
            return;
        }
        for (int i = 0; i <= end; i += (i % 6 == 0 ? 1 : 5)) {
            const int x = time ? at : i, y = time ? i : at;
            uint16_t value;
            if (x == ScopeColumns) value = palette.colors[palette.paper(x, y)];
            else if (fft && contains(fft[x], y)) value = inks.fft;
            else value = waveformPixel(scope, trace[x], x, y, reference ? reference[x] : EmptyTrace, palette, peaks ? &peaks[x] : nullptr);
            pixels[(Y + y) * Width + X + x] = value;
        }
    };
    if (old)
        for (unsigned i = 0; i < 4; ++i)
            if (old[i] != lines[i]) paint(i, old[i], true);
    const auto selected = scope.selectedCursor();
    for (unsigned i = 0; i < 4; ++i)
        if (i != selected) paint(i, lines[i], false);
    paint(selected, lines[selected], false);
}

void drawCursorReadouts(Canvas &c, const Scope &scope, uint64_t ns, int level) {
    c.box(4, Bottom + 2, Width - 8, 9, c.paper());
    const auto field = [&](int x, const char *label, Measurement measurement,
                           const WaveformMeasurements &value, uint16_t ink) {
        char text[12];
        formatMeasurement(measurement, value, scope.voltage(scope.cursorChannel()), text);
        c.text(x, Bottom + 3, label, 1, ink);
        c.text(x + width(label, 1) + 5, Bottom + 3, text, 1, ink);
    };
    WaveformMeasurements value;
    value.valid = scope.count() != 0;
    if (scope.timeCursors()) {
        value.periodNs = ns;
        value.timed = true;
        const auto ink = scope.plotOverrides().get(PlotColor::Cursor, Green);
        field(5, "DT", Measurement::Period, value, ink);
        value.timed = ns != 0;
        if (ns) value.frequencyMilliHz = (1000000000000ull + ns / 2) / ns;
        const bool a = scope.cursorPosition(0) < 0, b = scope.cursorPosition(1) < 0;
        if (a || b) c.text(106, Bottom + 3, a && b ? "A+B OFFSCREEN" : a ? "A OFFSCREEN" : "B OFFSCREEN", 1, ink);
        else field(106, scope.levelCursors() ? "1/DT" : "CALC 1/DT", Measurement::Frequency, value, ink);
    }
    if (scope.levelCursors()) {
        value.maximum = level;
        const bool ch2 = scope.displayChannel(scope.cursorChannel());
        field(204, scope.voltage(scope.cursorChannel()) ? (ch2 ? "CH2 DV" : "CH1 DV") : (ch2 ? "CH2 DCT" : "CH1 DCT"),
              Measurement::PeakToPeak,
              value, scope.plotOverrides().get(PlotColor::Cursor, channelColor(scope, scope.cursorChannel())));
    }
}

void drawCursorMenu(Canvas &c, const Scope &scope) {
    const bool fft = scope.spectrum();
    const auto mode = fft ? scope.spectrumCursorMode() : scope.cursorMode();
    const auto channel = scope.cursorChannel();
    const auto accent = fft ? SpectrumInk : channelColor(scope, channel);
    constexpr const char *TimeModes[] = {"OFF", "TIME", "LEVEL", "TIME + LEVEL"};
    constexpr const char *FftModes[] = {"OFF", "FREQUENCY", "LEVEL", "FREQ + LEVEL"};
    const bool levels = mode == Scope::CursorMode::Both || mode == Scope::CursorMode::Level;
    MenuPage{c};
    c.text(X + 10, Y + 9, fft ? "FFT CURSORS" : "CURSORS", 2, c.ink());
    c.text(X + 10, Y + 39, "LINES", 1, c.muted());
    c.text(X + 90, Y + 34, fft ? FftModes[unsigned(mode)] : TimeModes[unsigned(mode)], 2, c.ink());
    if (fft && mode == Scope::CursorMode::Both) {
        c.text(X + 10, Y + 84, "EDITING", 1, c.muted());
        c.text(X + 90, Y + 84, scope.selectedSpectrumCursor() < 2 ? "FREQUENCY" : "LEVEL", 1, accent);
        keyFrame(c, 1, false, accent);
        menuKeyLabel(c, keyX(1), "SWAP PAIR", c.ink());
    } else if (!fft && levels) {
        c.text(X + 10, Y + 84, "LEVEL SOURCE", 1, c.muted());
        c.text(X + 90, Y + 84, channelInputLabel(scope, channel), 1, accent);
        if (scope.displayedChannels() == 3) {
            keyFrame(c, 0, false, accent);
            menuKeyLabel(c, keyX(0), "SWITCH CH", c.ink());
        }
    }
    const char *help = mode == Scope::CursorMode::Off ? "CURSOR LINES ARE HIDDEN." :
                       mode == Scope::CursorMode::Both ? (fft ? "MEASURE FREQUENCY AND LEVEL." : "MEASURE TIME AND LEVEL.") :
                       levels ? "MEASURE THE LEVEL BETWEEN TWO LINES." :
                       fft ? "MEASURE FREQUENCY BETWEEN TWO LINES." : "MEASURE TIME BETWEEN TWO LINES.";
    c.text(X + 10, Y + 108, help, 1, helpInk());
    keyFrame(c, 3, false, accent);
    menuKeyLabel(c, keyX(3), mode == Scope::CursorMode::Off ? "BACK" : "USE LINES", c.ink());
}

void drawScopeF4Label(Canvas &c, const Scope &scope, const char *tap, uint16_t ink) {
    const int x = keyX(3);
    if (!scope.softkeyHoldAvailable(Key::F4)) {
        menuKeyLabel(c, x, tap, ink);
        return;
    }
    tapHoldKey(c, x, tap, scope.spectrum() ? "TIME PLOT" : "SCOPE SETUP", ink);
}

bool sameReadout(const ScopeReadouts::Cell &a, const ScopeReadouts::Cell &b) {
    return a.measurement == b.measurement && a.channel == b.channel && a.counterStatus == b.counterStatus &&
           !std::strcmp(a.value, b.value);
}

void drawReadouts(Canvas &c, const Scope &scope, bool menu, const ScopeReadouts &next, const ScopeReadouts *old = nullptr) {
    if (menu && !scope.analyzeMeasurementsPage()) return;
    constexpr const char *Short[] = {"", "F", "T", "PP", "RMS", "AC", "AVG", "MIN", "MAX", "D", "N", "AMP", "TOP", "BOT", "FC"};
    static_assert(sizeof Short / sizeof *Short == unsigned(Measurement::Count));
    constexpr auto Signed = measurementBit(Measurement::Mean) | measurementBit(Measurement::Minimum) |
                            measurementBit(Measurement::Maximum) | measurementBit(Measurement::Top) |
                            measurementBit(Measurement::Bottom);
    const bool stacked = !menu && scope.twoReadingRows();
    // Descenders and tinted labels can share a scanline. Refresh the two rows together.
    if (old && stacked) {
        if (std::equal(std::begin(next.cells), std::end(next.cells), old->cells, sameReadout)) return;
        c.box(0, Bottom + 1, Width, KeyTop - Bottom - 1, c.paper());
        old = nullptr;
    }
    const unsigned count = stacked ? ScopeReadouts::MaxCells : Scope::MeasurementSlots;
    for (unsigned i = 0; i < count; ++i) {
        const auto &cell = next.cells[i];
        if (old && sameReadout(cell, old->cells[i]) &&
            (!i || menu || (old->cells[i - 1].channel == next.cells[i - 1].channel &&
                            old->cells[i - 1].measurement == next.cells[i - 1].measurement))) continue;
        const bool estimate = cell.counterStatus == CounterStatus::Approximate;
        const bool timed = cell.counterStatus == CounterStatus::Timed;
        const bool fallback = cell.measurement != Measurement::CounterFrequency &&
                              (estimate || timed || cell.counterStatus == CounterStatus::Measured);
        const bool clipped = !std::strcmp(cell.value, "CLIP");
        char aligned[sizeof cell.value + 1];
        const auto *value = clipped && menu ? "CLIPPED" :
                            !clipped && (Signed & measurementBit(cell.measurement)) ? withSignCell(cell.value, aligned) : cell.value;
        if (menu) {
            const int y = Y + AnalyzeMeasurementTop + int(i) * AnalyzeMeasurementPitch;
            constexpr int ValueX = X + 172, ValueWidth = ScopeColumns - 175;
            const auto *mark = fallback ? (estimate ? "CNT EST" : "CNT") : estimate ? "EST" : timed ? "T" : "";
            if (old) c.box(ValueX, y - 4, ValueWidth, 18, c.paper());
            if (cell.measurement == Measurement::Off) {
                c.text(ValueX, y, "UNUSED", 1, c.muted());
                continue;
            }
            const int markWidth = *mark ? width(mark, 1) + 5 : 0;
            const int scale = width(value, 2) + markWidth < ValueWidth ? 2 : 1;
            const bool stacked = width(value, scale) + markWidth >= ValueWidth;
            c.text(ValueX, y - (scale == 2 || stacked ? 3 : 0), value, scale, clipped ? importantInk() : c.readout());
            if (*mark) c.text(stacked ? ValueX : ValueX + width(value, scale) + 5,
                              y + (stacked ? 6 : 0), mark, 1, c.muted());
        } else {
            const int x = keyX(i % Scope::MeasurementSlots), span = KeyWidth;
            // Two nine-pixel lines fit between the final graticule row and the softkeys.
            const int y = stacked ? KeyTop - (i < Scope::MeasurementSlots ? 18 : 9) : InstrumentInfoY;
            if (old) c.box(x, y - 1, span, 11, c.paper());
            if (cell.measurement == Measurement::Off) continue;
            const auto *label = Short[unsigned(cell.measurement)];
            if (fallback) label = cell.measurement == Measurement::Period ? (estimate ? "TCE" : "TC") : (estimate ? "FCE" : "FC");
            else if (estimate || timed) label = estimate ? "FCE" : "FCT";
            const auto ink = channelColor(scope, cell.channel);
            const bool first = i == 0 || next.cells[i - 1].channel != cell.channel ||
                               next.cells[i - 1].measurement == Measurement::Off;
            if (first)
                c.filledLabel(x, y - 1, 9, 9, scope.displayChannel(cell.channel) ? "2" : "1", ink);
            const int left = first ? 11 : 2;
            const int valueWidth = width(value, 1);
            const auto length = std::strlen(value);
            if (cell.measurement == Measurement::PeakToPeak && length && value[length - 1] == 'V' &&
                left + valueWidth + 1 + width("pp", 1) <= span) {
                c.text(x + left, y, value, 1, c.readout(ink));
                c.text(x + left + valueWidth + 1, y, "pp", 1, c.readout(ink));
                continue;
            }
            const int tag = width(label, 1) + 4;
            const bool showTag = left + tag + valueWidth <= span;
            if (showTag) c.tag(x + left, y, label, ink);
            c.text(x + left + (showTag ? tag : 0), y, value, 1, clipped ? importantInk() : c.readout(ink));
        }
    }
}

void scopePageTitle(Canvas &c, const char *title, unsigned page, unsigned total) {
    constexpr int Right = X + ScopeColumns - 12;
    constexpr int BadgeWidth = 74, TitleX = X + 12;
    const char count[]{char('0' + page), '/', char('0' + total), 0};
    const auto ink = c.ink();
    c.text(TitleX, Y + 12, title, 2, ink);
    c.outline(Right - BadgeWidth, Y + 8, BadgeWidth, 20, ink);
    c.text(Right - 68, Y + 15, "PAGE", 1, ink);
    c.text(Right - 39, Y + 12, count, 2, ink);
}

void scopePageFooter(Canvas &c, const char *previous, const char *next) {
    constexpr int Top = Bottom + 3;
    const auto hint = [&](const char *label, bool down) {
        const auto ink = helpInk();
        constexpr int NameOffset = 41;
        const int x = down ? X + ScopeColumns - 12 - NameOffset - width(label, 1) : X + 12;
        c.box(x + 3, Top + (down ? 0 : 3), 1, 4, ink);
        for (int row = 0; row < 4; ++row)
            c.box(x + row, Top + (down ? 3 + row : 3 - row), 7 - 2 * row, 1, ink);
        c.text(x + 11, Top, down ? "NEXT" : "PREV", 1, ink);
        c.text(x + NameOffset, Top, label, 1, ink);
    };
    if (previous) hint(previous, false);
    if (next) hint(next, true);
}

void scopeSettingsKey(Canvas &c, unsigned key, const char *label, uint16_t accent,
                      bool active = false, bool enabled = true, bool next = false) {
    if (!*label) return;
    const int x = keyX(key);
    keyFrame(c, key, active, accent, key == 3);
    if (next) c.text(keyTextX(x, "NEXT", 1), KeyHintY, "NEXT", 1, helpInk());
    c.text(keyTextX(x, label, 1), next ? KeySecondRow + (KeyLowerHeight - 7) / 2 : KeyTop + (KeyHeight - 7) / 2, label, 1, key == 3 ? backInk() : enabled ? c.ink() : c.muted());
}

void drawPlotColors(Canvas &c, const Scope &scope) {
    constexpr const char *Names[] = {"BACKGROUND", "GRID", "CH1", "CH2", "MATH", "REFERENCE", "CURSOR", "TRIGGER", "FFT OVERLAY",
                                     "PANEL", "TEXT", "SECONDARY TEXT", "SELECTION", "READOUT", "TAG TEXT"};
    static_assert(std::size(Names) == unsigned(PlotColor::Count));
    MenuPage{c};
    const auto &overrides = scope.plotOverrides();
    const auto selected = scope.selectedPlotColor();
    const bool ui = unsigned(selected) >= PlotOverrides::PlotCount;
    scopePageTitle(c, ui ? "UI COLORS" : "PLOT COLORS", ui ? 2 : 1, 2);
    const unsigned first = ui ? PlotOverrides::PlotCount : 0;
    const unsigned end = ui ? std::size(Names) : PlotOverrides::PlotCount;
    for (unsigned i = first; i < end; ++i) {
        const int y = Y + 33 + 11 * int(i - first);
        const auto role = PlotColor(i);
        if (role == selected) c.box(X + 6, y, 2, 7, Green);
        c.text(X + 12, y, Names[i], 1, role == selected ? c.selection(Green) : c.ink());
        c.outline(X + 171, y - 2, 29, 10, c.border());
        c.box(X + 172, y - 1, 27, 8, scope.plotColor(role));
        const bool themed = (role == PlotColor::Channel1 && channelSwatch(0)) || (role == PlotColor::Channel2 && channelSwatch(1));
        c.text(X + 210, y, themed ? "THEME OVERRIDE" : overrides.has(role) ? "CUSTOM" : "PRESET", 1, c.muted());
    }
    const auto value = scope.plotColor(selected);
    const unsigned components[]{unsigned(value >> 11), unsigned(value >> 5) & 63u, unsigned(value) & 31u};
    for (unsigned i = 0; i < std::size(components); ++i) {
        char label[]{"R 00"};
        label[0] = "RGB"[i];
        label[2] = char('0' + components[i] / 10);
        label[3] = char('0' + components[i] % 10);
        c.text(X + 157 + 40 * int(i), Bottom - 13, label, 1, scope.plotColorComponent() == i ? Green : c.ink());
    }
    scopePageFooter(c, ui ? "PLOT COLORS" : nullptr, ui ? nullptr : "UI COLORS");
    constexpr const char *Keys[]{"RGB NEXT", "INHERIT", "RESET ALL", "BACK"};
    for (unsigned i = 0; i < std::size(Keys); ++i) scopeSettingsKey(c, i, Keys[i], Green);
}

void drawAnalyze(Canvas &c, const Scope &scope, const ScopeReadouts &reads) {
    if (scope.plotColorMenu()) {
        drawPlotColors(c, scope);
        return;
    }
    MenuPage{c};
    if (scope.analyzeToolsMenu()) {
        c.text(X + 12, Y + 12, "SCOPE TOOLS", 2, c.ink());
        constexpr const char *Tools[]{"FREQUENCY COUNTER", "ACQUISITION", "SERIAL DECODER"};
        constexpr const char *Labels[]{"COUNTER", "ACQUIRE", "DECODER", "BACK"};
        for (unsigned i = 0; i < 4; ++i) {
            const char key[]{'F', char('1' + i), 0};
            if (i < std::size(Tools)) {
                const int y = Y + 43 + 29 * int(i);
                c.text(X + 12, y + 4, key, 1, c.muted());
                c.text(X + 37, y, Tools[i], 2, c.ink());
            }
            scopeSettingsKey(c, i, Labels[i], Green);
        }
        return;
    }
    constexpr const char *Pages[]{"MEASUREMENTS", "WAVEFORM", "DISPLAY"};
    const unsigned page = scope.analyzeMeasurementsPage() ? 1 : scope.analyzeRow() < Scope::SpectrumRow ? 2 : 3;
    scopePageTitle(c, Pages[page - 1], page, std::size(Pages));
    scopePageFooter(c, page > 1 ? Pages[page - 2] : nullptr, page < std::size(Pages) ? Pages[page] : nullptr);
    const auto ch = scope.measurementChannel();
    const auto accent = channelColor(scope, ch);
    c.text(X + 236, Y + 29, channelLabel(scope, ch), 1, accent);
    if (scope.analyzeRow() < Scope::MeasurementSlots && scope.timeView())
        c.text(X + 145, Y + 29, scope.measurementViewport() ? "REL: WINDOW" : "REL: RECORD", 1, c.muted());
    else if (scope.analyzeRow() == Scope::ViewRow)
        c.text(X + 145, Y + 29, "REL: TRANSFER", 1, c.muted());
    else if (scope.analyzeRow() == Scope::WaveformRow)
        c.text(X + 145, Y + 29, scope.peakHold() ? "REL: PEAK ON" : "REL: PEAK OFF", 1, c.muted());

    const bool waveformRowSelected = scope.analyzeRow() == Scope::WaveformRow;
    const bool rollRowSelected = scope.analyzeRow() == Scope::RollRow;
    const bool mathRowSelected = scope.analyzeRow() == Scope::MathRow;
    const bool viewRowSelected = scope.analyzeRow() == Scope::ViewRow;
    const bool referenceSelected = scope.analyzeRow() == Scope::ReferenceRow;
    const bool spectrumSelected = scope.analyzeRow() == Scope::SpectrumRow;
    const bool gridSelected = scope.analyzeRow() == Scope::GridBrightnessRow;
    const bool traceSelected = scope.analyzeRow() == Scope::TraceBrightnessRow;
    const bool colorsSelected = scope.analyzeRow() == Scope::PlotColorsRow;
    constexpr int SettingsPitch = 18;
    constexpr int ValueX = X + 166;
    const auto settingLabel = [&](int y, const char *label, bool selected) {
        if (selected) c.box(X + 6, y - 2, 2, 11, c.selection(accent));
        c.menuText(X + 12, y - 2, label, selected ? c.selection(accent) : c.muted());
    };
    if (page == 1) {
        for (unsigned i = 0; i < Scope::MeasurementSlots; ++i) {
            const int y = Y + AnalyzeMeasurementTop + int(i) * AnalyzeMeasurementPitch;
            const bool active = scope.analyzeRow() == i;
            const char slot[]{'S','L','O','T',' ',char('1' + i),0};
            const auto measurement = reads.cells[i].measurement;
            const char *label = measurement == Measurement::Off ? slot :
                                measurement == Measurement::Frequency ? "FREQUENCY" :
                                measurement == Measurement::PeakToPeak ? "PEAK-TO-PEAK" :
                                measurementName(measurement);
            settingLabel(y, label, active);
        }
        constexpr int FooterY = Y + AnalyzeMeasurementTop + int(Scope::MeasurementSlots) * AnalyzeMeasurementPitch;
        settingLabel(FooterY, "MEAS FOOTER", scope.analyzeRow() == Scope::MeasurementFooterRow);
        c.toggleSwitch(X + 172, FooterY - 4, scope.measurementsVisible());
        drawReadouts(c, scope, true, reads);
    } else if (page == 2) {
        constexpr int WaveformRow = Y + AnalyzeMeasurementTop;
        settingLabel(WaveformRow, "SMOOTHING", waveformRowSelected);
        c.toggleSwitch(X + 138, WaveformRow - 4, scope.waveformAa(), "OFF", "4-BIT");
        constexpr const char *Interpolations[] = {"LINEAR", "SPLINE", "SINC"};
        c.text(X + 103, WaveformRow, Interpolations[unsigned(scope.traceInterpolation())], 1, c.ink());
        constexpr const char *TraceStyles[] = {"VECTORS", "POINTS", "ENVELOPE"};
        c.text(X + 222, WaveformRow, TraceStyles[unsigned(scope.traceStyle())], 1, c.ink());
        constexpr int RollRow = WaveformRow + SettingsPitch;
        settingLabel(RollRow, "ROLL", rollRowSelected);
        c.toggleSwitch(ValueX, RollRow - 4, scope.rollAuto(), "OFF", "AUTO");
        constexpr int MathRow = RollRow + SettingsPitch;
        settingLabel(MathRow, "MATH", mathRowSelected);
        const char *Operations[] = {"OFF", "CH1 + CH2", scope.swapChannels() ? "CH2 - CH1" : "CH1 - CH2"};
        c.text(ValueX, MathRow, Operations[unsigned(scope.math())], 1, scope.showsMath() ? Green : c.ink());
        if (scope.math() != Scope::Math::Off)
            c.text(X + 228, MathRow, scope.mathRemoveDc() ? "AC" : "DC", 1, c.muted());
        constexpr int ViewRow = MathRow + SettingsPitch;
        settingLabel(ViewRow, "VIEW", viewRowSelected);
        constexpr const char *Views[] = {"TIME", "X-Y", "TIME + FFT", "FFT"};
        c.text(ValueX, ViewRow, Views[unsigned(scope.view())], 1, c.ink());
        constexpr int ReferenceRow = ViewRow + SettingsPitch;
        settingLabel(ReferenceRow, "REFERENCE", referenceSelected);
        if (scope.reference().count) c.toggleSwitch(X + 139, ReferenceRow - 4, scope.referenceVisible());
        else c.text(ValueX, ReferenceRow, "EMPTY", 1, c.ink());
        if (referenceSelected) {
            const auto source = scope.displayedChannels() == 3 ? scope.referenceSource() : scope.firstDisplayedChannel();
            c.text(X + 225, ReferenceRow, scope.displayChannel(source) ? "SRC CH2" : "SRC CH1", 1, channelColor(scope, source));
        } else if (scope.reference().count)
            c.text(X + 225, ReferenceRow, channelLabel(scope, scope.reference().channel), 1,
                   scope.plotOverrides().get(PlotColor::Reference, ReferenceInk));
    } else {
        constexpr int SpectrumRow = Y + AnalyzeMeasurementTop;
        settingLabel(SpectrumRow, "FFT SAMPLES", spectrumSelected);
        c.text(ValueX, SpectrumRow, scope.spectrumFullRate() ? "FULL RATE" : "WHOLE RECORD", 1, c.ink());
        constexpr int GridRow = SpectrumRow + SettingsPitch;
        settingLabel(GridRow, "GRID BRIGHTNESS", gridSelected);
        const auto percent = [&](int x, int y, unsigned value, uint16_t color) {
            char text[6];
            auto *end = meterSessionDecimal(text, value);
            *end++ = '%';
            *end = 0;
            c.text(x, y, text, 1, color);
        };
        percent(ValueX, GridRow, scope.gridBrightness(), c.ink());
        constexpr const char *GridStyles[] = {"MAJOR", "FULL", "AXES", "NONE"};
        c.text(X + 211, GridRow, GridStyles[unsigned(scope.gridStyle())], 1, c.ink());
        constexpr int TraceRow = GridRow + SettingsPitch;
        settingLabel(TraceRow, "TRACE BRIGHTNESS", traceSelected);
        percent(ValueX, TraceRow, scope.traceBrightness(scope.displayChannel(0)), displayedChannelInk(scope, 0));
        if (scope.channels() == 2) percent(X + 208, TraceRow, scope.traceBrightness(scope.displayChannel(1)), displayedChannelInk(scope, 1));
        constexpr const char *Reductions[] = {"PEAK", "MEAN", "AUTO"};
        c.text(X + 241, TraceRow, Reductions[unsigned(scope.traceReduction())], 1, c.ink());
        constexpr int PlotColorRow = TraceRow + SettingsPitch;
        settingLabel(PlotColorRow, "PLOT COLORS", colorsSelected);
        constexpr const char *Colors[] = {"CURRENT", "HIGH CONTRAST", "DAYLIGHT", "AMBER"};
        c.text(ValueX, PlotColorRow, Colors[unsigned(scope.plotColors())], 1, c.ink());
    }
    const bool bothChannels = scope.displayedChannels() == 3;
    const bool mathCoupling = mathRowSelected && scope.math() != Scope::Math::Off;
    const auto *otherChannel = scope.displayChannel(ch ^ 1) ? "USE CH2" : "USE CH1";
    const char *actions[] = {bothChannels ? otherChannel : "", scope.measurementsVisible() ? "HIDE MEAS" : "SHOW MEAS",
                             scope.timeView() ? "CURSORS" : "", "BACK"};
    if (scope.analyzeMeasurementsPage()) actions[1] = "SCOPE TOOLS";
    if (mathCoupling) actions[1] = scope.mathRemoveDc() ? "MATH DC" : "MATH AC";
    if (viewRowSelected) {
        actions[0] = "COUNTER";
        actions[1] = "ACQUIRE";
        actions[2] = "DECODER";
    }
    if (referenceSelected) {
        actions[0] = bothChannels ? "REF SOURCE" : "";
        actions[1] = scope.count() ? "SAVE REF" : "";
        actions[2] = scope.reference().count ? "CLEAR REF" : "";
    }
    if (spectrumSelected) {
        actions[0] = "";
        actions[2] = scope.spectrum() ? "CURSORS" : "";
        actions[1] = scope.spectrumRemoveDc() ? "KEEP DC" : "REMOVE DC";
    }
    if (gridSelected) {
        actions[0] = "GRID STYLE";
        actions[2] = "";
        actions[1] = scope.gridBrightness() < 100 ? "GRID 100%" : "";
    }
    if (traceSelected) {
        actions[1] = scope.traceBrightness(ch) < 100 ? "TRACE 100%" : "";
        actions[2] = "REDUCTION";
    }
    if (colorsSelected) {
        c.text(X + 12, Bottom - 13, scope.showScaleLabels() ? "REL: FOCUS SCALE" : "REL: ALL SCALES", 1, c.muted());
        actions[0] = scope.showZeroMarkers() ? "HIDE ZERO" : "SHOW ZERO";
        actions[2] = scope.showTriggerMarkers() ? "HIDE TRIG" : "SHOW TRIG";
        actions[1] = "EDIT RGB";
    }
    if (waveformRowSelected) {
        actions[0] = "INTERPOLATE";
        actions[1] = "TRACE STYLE";
        actions[2] = scope.waveformAa() ? "AA OFF" : "AA ON";
    }
    for (unsigned i = 0; i < std::size(actions); ++i) scopeSettingsKey(c, i, actions[i], accent);
}

void formatSerialRow(SerialTable::Row &row, const Scope &scope, const SerialEvents::Event &event) {
    constexpr const char *Names[] = {"UART DATA", "START", "RESTART", "STOP", "ADDR W", "10BIT HEAD", "DATA", "CUT",
                                     "SPI WORD", "SPI CUT", "FRAGMENT", "BREAK", "START CODE", "SLOT", "DMX CUT",
                                     "FRAGMENT", "BREAK", "SYNC", "LIN ID", "DATA", "CHECKSUM", "LIN CUT",
                                     "CAN ID", "EXT ID", "RTR ID", "EXT RTR", "CRC", "DATA", "CAN CUT", "CAN STUFF",
                                     "CAN FD", "FD BRS", "FD CRC", "ERROR FLAG", "OVERLOAD"};
    static_assert(sizeof Names / sizeof *Names == unsigned(SerialEvent::Count));
    const auto period = scope.recordPeriod();
    const auto duration = [&](unsigned samples) {
        if (!period.hz || !period.ticks) return uint64_t(0);
        const uint64_t ticks = uint64_t(period.ticks) * samples;
        return (ticks / period.hz) * 1000000000 + ((ticks % period.hz) * 1000000000 + period.hz / 2) / period.hz;
    };
    WaveformMeasurements time;
    time.valid = time.timed = period.hz && period.ticks;
    time.periodNs = duration(event.sample);
    formatMeasurement(Measurement::Period, time, false, row.cell[0]);
    const bool addr = event.kind == SerialEvent::Address, prefix = event.kind == SerialEvent::AddressPrefix;
    const bool uart = event.kind == SerialEvent::Uart, spi = event.kind == SerialEvent::SpiWord;
    const bool dmx = event.kind == SerialEvent::DmxStartCode || event.kind == SerialEvent::DmxSlot;
    const bool lin = event.kind >= SerialEvent::LinSync && event.kind <= SerialEvent::LinChecksum;
    const bool payload = uart || spi || dmx || lin || event.kind == SerialEvent::Data;
    const bool read = event.flags & Read;
    const auto protocol = scope.serialSettings().protocol;
    std::strcpy(row.cell[1], addr && read ? "ADDR R" : prefix && read ? "10BIT READ" :
                uart && protocol != SerialProtocol::Uart ? serialProtocolName(protocol) : Names[unsigned(event.kind)]);
    if (event.kind == SerialEvent::DmxSlot) {
        Reading slot;
        slot.state = ReadingState::Number;
        slot.counts = event.detail;
        char number[14];
        numberText(slot, number);
        std::strcat(row.cell[1], " ");
        std::strcat(row.cell[1], number);
    }
    constexpr char Hex[] = "0123456789ABCDEF";
    const bool fd = event.kind == SerialEvent::CanFd || event.kind == SerialEvent::CanFdBrs;
    const bool canId = (event.kind >= SerialEvent::CanFrame && event.kind <= SerialEvent::CanRemoteExtended) || fd;
    const bool fdCrc = event.kind == SerialEvent::CanFdControl;
    if (canId || event.kind == SerialEvent::CanData || event.kind == SerialEvent::CanControl || fdCrc) {
        const bool ext = event.kind == SerialEvent::CanExtended || event.kind == SerialEvent::CanRemoteExtended ||
                         (fd && (event.flags & Read));
        const unsigned dlc = event.detail & 15;
        const unsigned digits = canId ? (ext ? 8 : 3) : event.kind == SerialEvent::CanData ? event.detail * 2 :
                                fdCrc ? (dlc > 10 ? 6 : 5) : 4;
        const unsigned upper = canId ? (event.detail & ~CanFdEsi) : fdCrc ? event.detail >> 4 : 0;
        const uint32_t value = uint32_t(event.value) | (uint32_t(upper) << 16);
        for (unsigned d = 0; d < digits; ++d) row.cell[2][d] = Hex[(value >> (4 * (digits - d - 1))) & 15];
        if (canId) {
            const auto flags = event.flags;
            const bool esi = fd && (event.detail & CanFdEsi);
            std::strcpy(row.cell[3], flags & NotChecked ? "UNCHECKED" : flags & Partial ? "PARTIAL" :
                flags & TimingUncertain ? "STUFF" : flags & FrameError ? "FORM" : flags & ParityError ? "STUFF CNT" :
                flags & ChecksumError ? (flags & Nack ? "CRC+NACK" : "BAD CRC") :
                flags & Nack ? (esi ? "NACK ESI" : "NACK") : esi ? "ACK ESI" : "ACK");
        } else if (event.kind == SerialEvent::CanControl || fdCrc) {
            std::strcpy(row.cell[3], "DLC ");
            row.cell[3][4] = dlc >= 10 ? '1' : char('0' + dlc);
            if (dlc >= 10) row.cell[3][5] = char('0' + dlc - 10);
        }
    } else if (addr || prefix || payload) {
        if (event.kind == SerialEvent::LinPid) {
            std::strcpy(row.cell[1], "ID ");
            row.cell[1][3] = Hex[event.detail >> 4];
            row.cell[1][4] = Hex[event.detail & 15];
            row.cell[1][5] = '\0';
        }
        auto *value = row.cell[2];
        if (spi && scope.serialSettings().spiBits > 12) *value++ = Hex[event.value >> 12];
        if (event.value > 255 || (uart && scope.serialSettings().bits == 9) ||
            (spi && scope.serialSettings().spiBits > 8))
            *value++ = Hex[(event.value >> 8) & 15];
        *value++ = Hex[(event.value >> 4) & 15];
        *value = Hex[event.value & 15];
        const auto flags = event.flags;
        const char *status = dmx ? (flags & FrameError ? "FRAME" : flags & TimingUncertain ? "SHORT MAB" : "OK") :
                             lin ? (flags & FrameError ? "FRAME" : flags & ParityError ? "PARITY" :
                             flags & ChecksumError ? "BAD CHECK" : flags & NotChecked ? "UNCHECKED" :
                             flags & TimingUncertain ? "CHECK SYNC" : "OK") :
                             uart ? (flags & FrameError ? (flags & ParityError ? "PAR+FRAME" : "FRAME") :
                             flags & ParityError ? "PARITY" : "OK") :
                             spi ? (flags & FrameError ? "CLOCK IDLE" : flags & TimingUncertain ? "CHECK" : "OK") :
                             flags & TimingUncertain ? (flags & Nack ? "NACK?" : "ACK?") : flags & Nack ? "NACK" : "ACK";
        std::strcpy(row.cell[3], status);
    } else if (event.kind == SerialEvent::CanError || event.kind == SerialEvent::CanOverload) {
        Reading length;
        length.state = ReadingState::Number;
        length.counts = event.value;
        char number[14];
        numberText(length, number);
        std::strcpy(row.cell[2], number);
        std::strcpy(row.cell[3], event.flags & Partial ? "PARTIAL" : event.flags & FrameError ? "LONG FLAG" : "BITS");
    } else if (event.kind == SerialEvent::DmxBreak || event.kind == SerialEvent::LinBreak) {
        Reading length;
        length.state = ReadingState::Number;
        length.counts = int32_t((duration(event.value) + 500) / 1000);
        char number[14];
        numberText(length, number);
        std::strcpy(row.cell[2], number);
        std::strcat(row.cell[2], "US");
        const char *status = event.flags & Partial ? "PARTIAL" : event.flags & TimingUncertain ? "SPACING" : "OK";
        std::strcpy(row.cell[3], status);
    } else if (event.kind == SerialEvent::SpiCut) {
        Reading value;
        value.state = ReadingState::Number;
        value.counts = event.value;
        char number[14];
        numberText(value, number);
        std::strcpy(row.cell[3], number);
        std::strcat(row.cell[3], " BITS");
    }
}

SerialTable serialTable(const Scope &scope) {
    SerialTable table;
    const auto &decoded = scope.decoded();
    table.first = scope.decoderScroll();
    table.count = decoded.count;
    table.selected = scope.decoderSelection();
    table.pageStart = scope.decoderPageStart();
    table.running = scope.running();
    table.slow = decoded.slow;
    table.truncated = decoded.truncated;
    table.missing = decoded.missingInput;
    table.uncalibrated = decoded.needsCalibration;
    table.needsDc = decoded.needsDc;
    for (unsigned i = 0; i < scope.decoderRows() && table.first + i < table.count; ++i)
        formatSerialRow(table.rows[i], scope, decoded.events[table.first + i]);
    return table;
}

SerialDetail serialDetail(const Scope &scope) {
    const auto &events = scope.decoded();
    if (!events.count) return {};
    const auto selected = scope.decoderSelection();
    const auto pageStart = scope.decoderPageStart();
    return {events.events[selected], scope.recordPeriod(), pageStart + selected, pageStart + events.count, events.truncated};
}

bool sameSerialFooter(const SerialTable &a, const SerialTable &b) {
    return a.first == b.first && a.count == b.count && a.pageStart == b.pageStart && a.running == b.running && a.slow == b.slow &&
           a.truncated == b.truncated && a.missing == b.missing && a.uncalibrated == b.uncalibrated && a.needsDc == b.needsDc;
}

void serialAnnotation(const SerialEvents::Event &event, const SerialSettings &settings, char (&label)[10]) {
    unsigned digits = 0;
    uint32_t value = event.value;
    switch (event.kind) {
    case SerialEvent::Uart: digits = settings.bits == 9 ? 3 : 2; break;
    case SerialEvent::Address: digits = value > 255 ? 3 : 2; break;
    case SerialEvent::AddressPrefix:
    case SerialEvent::Data:
    case SerialEvent::DmxStartCode:
    case SerialEvent::DmxSlot:
    case SerialEvent::LinData:
    case SerialEvent::LinChecksum: digits = 2; break;
    case SerialEvent::LinPid: value = event.detail; digits = 2; break;
    case SerialEvent::SpiWord: digits = std::max(2u, (unsigned(settings.spiBits) + 3) / 4); break;
    case SerialEvent::CanFrame:
    case SerialEvent::CanRemote: digits = 3; break;
    case SerialEvent::CanExtended:
    case SerialEvent::CanRemoteExtended: digits = 8; value |= uint32_t(event.detail) << 16; break;
    case SerialEvent::CanFd:
    case SerialEvent::CanFdBrs:
        digits = event.flags & Read ? 8 : 3;
        value |= uint32_t(event.detail & ~CanFdEsi) << 16;
        break;
    case SerialEvent::CanData: digits = 2 * event.detail; break;
    case SerialEvent::CanControl:
    case SerialEvent::CanFdControl: std::strcpy(label, "CRC"); return;
    case SerialEvent::Start: std::strcpy(label, "START"); return;
    case SerialEvent::Restart: std::strcpy(label, "RESTART"); return;
    case SerialEvent::Stop: std::strcpy(label, "STOP"); return;
    case SerialEvent::DmxBreak:
    case SerialEvent::LinBreak: std::strcpy(label, "BREAK"); return;
    case SerialEvent::LinSync: std::strcpy(label, "SYNC"); return;
    case SerialEvent::DmxFragment:
    case SerialEvent::LinFragment: std::strcpy(label, "FRAG"); return;
    case SerialEvent::CanStuff: std::strcpy(label, "STUFF"); return;
    case SerialEvent::CanError: std::strcpy(label, "ERROR"); return;
    case SerialEvent::CanOverload: std::strcpy(label, "OVERLOAD"); return;
    case SerialEvent::Cut:
    case SerialEvent::SpiCut:
    case SerialEvent::DmxCut:
    case SerialEvent::LinCut:
    case SerialEvent::CanCut: std::strcpy(label, "CUT"); return;
    case SerialEvent::Count: return;
    }
    constexpr char Hex[] = "0123456789ABCDEF";
    for (unsigned i = 0; i < digits; ++i) label[i] = Hex[(value >> (4 * (digits - i - 1))) & 15];
    label[digits] = '\0';
}

void drawDecoderAnnotations(Canvas &c, const Scope &scope) {
    constexpr int Top = Bottom + 1, LabelY = Top + 3;
    c.box(4, Top, Width - 8, 10, c.paper());
    const auto &events = scope.decodedAnnotations();
    if (!events.count) {
        const char *message = events.needsDc ? "SOURCE NEEDS DC" : events.needsCalibration ? "SOURCE NEEDS VOLT CAL" :
                              events.missingInput ? "CHECK SOURCE CHANNELS" : events.slow ? "LOW SAMPLE RATE" :
                              "NO EVENTS IN VIEW";
        c.centered(LabelY, message, 1, events.slow ? Yellow : c.muted());
        return;
    }
    const int span = scope.viewSamples(), first = scope.viewStart(span);
    int nextLabel = X;
    for (unsigned i = 0; i < events.count; ++i) {
        const auto &event = events.events[i];
        const int x = X + int((int64_t(event.sample) - first) * ScopeColumns / span);
        const auto ink = event.flags & ~Read ? Yellow : Green;
        c.box(x, Top, 1, 2, ink);
        char label[10]{};
        serialAnnotation(event, scope.serialSettings(), label);
        const int w = width(label, 1);
        const int left = std::clamp(x - w / 2, X, X + ScopeColumns + 1 - w);
        if (left < nextLabel || !*label) continue;
        c.text(left, LabelY, label, 1, ink);
        nextLabel = left + w + 3;
    }
}

void drawSerialTable(Canvas &c, const SerialTable &table, const SerialTable *old, const Scope &scope) {
    const auto protocol = scope.serialSettings().protocol;
    const bool split = scope.decoderSplit();
    const int top = split ? SplitTableTop : Y;
    const int columns[] = {X + 12, X + 86, X + (protocol == SerialProtocol::Can ? 155 : 169), X + 206};
    for (unsigned i = 0; i < scope.decoderRows(); ++i) {
        const auto &row = table.rows[i];
        const bool selected = table.count && table.first + i == table.selected;
        const bool wasSelected = old && old->count && old->first + i == old->selected;
        if (old && selected == wasSelected && !std::memcmp(row.cell, old->rows[i].cell, sizeof row.cell)) continue;
        const int y = top + (split ? 15 + int(i) * 11 : 24 + int(i) * 12);
        if (old) c.box(X + 6, y - 1, ScopeColumns - 12, 9, c.paper());
        if (selected) c.box(X + 6, y, 2, 7, c.selection(Green));
        for (unsigned j = 0; j < 4; ++j) c.text(columns[j], y, row.cell[j], 1, j == 3 ? c.muted() : c.ink());
    }
    if (!old || !sameSerialFooter(*old, table)) {
        const int y = split ? 184 : Bottom - 13;
        if (old) c.box(X + 6, y - 1, ScopeColumns - 12, 9, c.paper());
        const char *message = table.needsDc ? "SOURCE NEEDS DC" : table.uncalibrated ? "SOURCE NEEDS VOLT CAL" :
                              table.missing ? "CHECK SOURCE CHANNELS" : table.slow ? "LOW SAMPLE RATE" :
                              table.truncated ? table.running ? "HOLD FOR MORE" : "MORE EVENTS" : !table.count ? "NO EVENTS" : "";
        c.text(X + 12, y, message, 1, table.slow || table.truncated ? Yellow : c.muted());
        if (table.count) {
            Reading n;
            n.state = ReadingState::Number;
            char first[14], count[14];
            n.counts = int32_t(table.pageStart + table.first + 1);
            numberText(n, first);
            n.counts = int32_t(table.pageStart + table.count);
            numberText(n, count);
            if (table.truncated) std::strcat(count, "+");
            const int start = X + ScopeColumns - 12 - width(first, 1) - width(count, 1) - 7;
            c.text(start, y, first, 1, c.muted());
            c.text(start + width(first, 1) + 1, y, "/", 1, c.muted());
            c.text(start + width(first, 1) + 7, y, count, 1, c.muted());
        }
    }
}

void drawSplitMarkers(Canvas &c, const Scope &scope) {
    constexpr int Top = SplitPlotBottom + 2;
    c.box(X, Top, ScopeColumns + 1, 3, c.paper());
    if (!scope.count()) return;
    const int span = scope.viewSamples(), start = scope.decoderWaveStart(span);
    const auto &events = scope.decoded();
    const unsigned first = scope.decoderScroll(), end = std::min(events.count, first + scope.decoderRows());
    const auto selected = scope.decoderSelection();
    const auto marker = [&](unsigned i, uint16_t ink) {
        const int offset = int(events.events[i].sample) - start;
        if (offset >= 0 && offset < span) {
            const int x = X + int(int64_t(offset) * ScopeColumns / span);
            c.box(x, Top, 1, 3, ink);
        }
    };
    for (unsigned i = first; i < end; ++i)
        if (i != selected) marker(i, c.muted());
    if (selected < events.count) marker(selected, Green);
}

const char *csvExportHint(const Scope &scope) {
    using Export = Scope::ExportStatus;
    switch (scope.exportStatus()) {
        case Export::Requested:
        case Export::Sending: return scope.exportToDisk() ? "RANGE: CANCEL CSV" : "REL: CANCEL CSV";
        case Export::Finalizing: return "FINALIZING CSV";
        case Export::Done: return scope.exportToDisk() ? "CSV SAVED" : "CSV SENT";
        case Export::JackBusy: return "CSV JACK BUSY";
        case Export::DiskUnavailable: return "DISK UNAVAILABLE";
        case Export::DiskError: return "DISK WRITE ERROR";
        case Export::RawUnavailable: return "RAW UNAVAILABLE";
        case Export::Idle: return "REL SEND / RANGE SAVE";
    }
    return "";
}

bool csvExportError(Scope::ExportStatus status) {
    using Export = Scope::ExportStatus;
    return status == Export::JackBusy || status == Export::DiskUnavailable || status == Export::DiskError;
}

void drawDecoderDetail(Canvas &c, const Scope &scope, bool incremental) {
    if (incremental) c.box(X + 6, Y + 30, ScopeColumns - 12, 112, c.paper());
    else {
        MenuPage{c};
        c.text(X + 12, Y + 10, "EVENT DETAIL", 2, c.ink());
        c.text(X + 194, Y + 14, serialProtocolName(scope.serialSettings().protocol), 1, Green);
        if (!scope.running()) {
            keyFrame(c, 2, false, Green);
            menuKeyLabel(c, keyX(2), "JUMP", c.ink());
        }
        keyFrame(c, 3, false, Green);
        menuKeyLabel(c, keyX(3), "BACK", backInk());
    }
    const auto &events = scope.decoded();
    if (!events.count) {
        c.text(X + 12, Y + 42, "NO EVENTS IN CAPTURE", 1, c.muted());
        return;
    }
    const auto selected = scope.decoderSelection();
    const auto &event = events.events[selected];
    SerialTable::Row row;
    formatSerialRow(row, scope, event);
    char sample[12], ordinal[24];
    *meterSessionDecimal(sample, event.sample) = 0;
    const auto pageStart = scope.decoderPageStart();
    auto *end = meterSessionDecimal(ordinal, pageStart + selected + 1);
    *end++ = '/';
    end = meterSessionDecimal(end, pageStart + events.count);
    if (events.truncated) *end++ = '+';
    *end = 0;
    constexpr char Hex[] = "0123456789ABCDEF";
    const char flags[]{Hex[event.flags >> 4], Hex[event.flags & 15], 0};
    const char *names[] = {"EVENT", "TYPE", "TIME", "SAMPLE", "VALUE", "STATUS", "FLAGS HEX"};
    const char *values[] = {ordinal, row.cell[1], row.cell[0], sample, row.cell[2], row.cell[3], flags};
    for (unsigned i = 0; i < std::size(names); ++i) {
        const int y = Y + 35 + int(i) * 14;
        c.text(X + 12, y, names[i], 1, c.muted());
        c.text(X + 112, y, *values[i] ? values[i] : "--", 1, c.ink());
    }
    c.text(X + 12, Y + 134, "ARROWS FOR EVENT", 1, helpInk(c.muted()));
}

void drawDecoder(Canvas &c, const Scope &scope) {
    const bool split = scope.decoderSplit();
    const int top = split ? SplitTableTop : Y;
    if (!scope.decoderSettings())
        c.outline(X, top, ScopeColumns + 1, (split ? SplitTableBottom : Bottom) - top + 1, c.border());
    const auto &s = scope.serialSettings();
    const auto protocol = serialProtocolName(s.protocol);
    if (!scope.decoderSettings()) {
        const int heading = top + (split ? 4 : 8);
        c.text(X + 12, heading, "TIME", 1, c.muted());
        c.text(X + 86, heading, "EVENT", 1, c.muted());
        c.text(X + (s.protocol == SerialProtocol::Can ? 155 : 169), heading,
               s.protocol == SerialProtocol::Dmx ? "DATA" : "HEX", 1, c.muted());
        c.text(X + 206, heading, "STATUS", 1, c.muted());

        if (!scope.running() && scope.count()) {
            using Export = Scope::ExportStatus;
            const auto status = scope.exportStatus();
            c.text(X + 12, split ? 193 : Bottom - 25, csvExportHint(scope), 1,
                   csvExportError(status) ? Yellow : status == Export::Idle ? c.muted() : Green);
        }
    } else {
        constexpr const char *names[] = {"PROTOCOL", "RX", "BAUD", "DATA BITS", "PARITY", "STOP BITS",
                                         "IDLE", "BIT ORDER", "WIRING", "THRESHOLD CH1", "THRESHOLD CH2",
                                         "SPI MODE", "WORD BITS", "BIT ORDER", "WIRING", "WORD START", "PAUSE", "START SAMPLE",
                                         "DETECT BAUD", "SOURCE", "THRESHOLD", "THRESHOLD",
                                         "NOMINAL BAUD", "CHECKSUM", "FRAME ID", "DATA LENGTH", "BIT RATE", "FD DATA RATE",
                                         "SAMPLE POINT", "FD SAMPLE PT", "SOURCE", "DIFF THRESHOLD",
                                         "HYSTERESIS", "MIN PULSE"};
        c.text(X + 12, Y + 8, "DECODER SETUP", 1, c.ink());
        const auto selected = scope.decoderRow();
        const MenuPage page(c);
        const auto rows = page.follow(scope.serialFieldCount(), Scope::DecoderRows, selected);
        for (unsigned row = rows.first; row < rows.end; ++row) {
            const int y = Y + 24 + int(row - rows.first) * 12;
            const auto stripe = page.stripe(row, y - 2, 12);
            const auto field = scope.serialField(row);
            if (row == selected) c.box(X + 6, y, 2, 7, c.selection(Green));
            c.text(X + 12, y, names[unsigned(field)], 1, row == selected ? c.selection(Green) : c.muted());
            const char *text = "";
            char number[14];
            Reading value;
            using Field = Scope::SerialField;
            switch (field) {
            case Field::Protocol: text = protocol; break;
            case Field::Channel: text = s.channel ? "CH2" : "CH1"; break;
            case Field::Baud: value.counts = int32_t(serialBaud(s)); break;
            case Field::LinBaud: value.counts = int32_t(SerialSettings::LinRates[s.linBaudIndex]); break;
            case Field::CanBaud: value.counts = int32_t(SerialSettings::CanRates[s.canBaudIndex]); break;
            case Field::CanInput: text = s.canDifferential ? "CH1 - CH2" : s.channel ? "RXD CH2" : "RXD CH1"; break;
            case Field::CanLevel:
                value.counts = s.canThresholdMv;
                c.text(X + 222, y, "mV", 1, c.muted());
                break;
            case Field::Hysteresis:
                if (s.hysteresisMv < 0) text = "AUTO";
                else {
                    value.counts = s.hysteresisMv;
                    c.text(X + 222, y, "mV", 1, c.muted());
                }
                break;
            case Field::MinPulse:
                if (!s.minPulseNs) text = "OFF";
                else {
                    const bool microseconds = s.minPulseNs >= 1000;
                    value.counts = s.minPulseNs / (microseconds ? 1000 : 1);
                    c.text(X + 222, y, microseconds ? "us" : "ns", 1, c.muted());
                }
                break;
            case Field::CanDataBaud: value.counts = int32_t(SerialSettings::CanDataRates[s.canDataBaudIndex]); break;
            case Field::CanSample:
            case Field::CanDataSample:
                value.counts = field == Field::CanSample ? s.canSamplePermille : s.canDataSamplePermille;
                value.decimals = 1;
                c.text(X + 174, y, "PCT", 1, c.muted());
                break;
            case Field::LinChecksum: text = s.linEnhanced ? "ENHANCED" : "CLASSIC"; break;
            case Field::LinId: {
                constexpr char Hex[] = "0123456789ABCDEF";
                number[0] = Hex[s.linId >> 4];
                number[1] = Hex[s.linId & 15];
                number[2] = '\0';
                text = number;
                break;
            }
            case Field::LinLength:
                value.counts = s.linLengths[s.linId];
                if (!value.counts) text = "UNKNOWN";
                break;
            case Field::DetectBaud:
                switch (scope.baudStatus()) {
                case Scope::BaudStatus::Idle: text = "F3 DETECT"; break;
                case Scope::BaudStatus::NeedsHold: text = "HOLD A CAPTURE"; break;
                case Scope::BaudStatus::NoRate: text = "NO SURE RATE"; break;
                case Scope::BaudStatus::ShortCapture: text = "TOO SHORT"; break;
                case Scope::BaudStatus::Ambiguous: text = "MULTIPLE RATES"; break;
                case Scope::BaudStatus::Ready: value.counts = int32_t(scope.baudHint()); break;
                case Scope::BaudStatus::Applied: text = "APPLIED"; break;
                }
                break;
            case Field::Bits: value.counts = s.bits; break;
            case Field::Parity: {
                constexpr const char *Parity[] = {"NONE", "EVEN", "ODD", "MARK", "SPACE"};
                static_assert(std::size(Parity) == unsigned(SerialParity::Count));
                text = Parity[unsigned(s.parity)];
                break;
            }
            case Field::Stop: text = s.stopHalves == 2 ? "1" : s.stopHalves == 3 ? "1.5" : "2"; break;
            case Field::Polarity:
                text = (rs485Line(s.protocol) ? s.rs485Inverted :
                        s.protocol == SerialProtocol::Can ? s.canInverted != s.canDifferential : s.inverted)
                    ? "LOW" : "HIGH";
                break;
            case Field::Order: text = s.msb ? "MSB FIRST" : "LSB FIRST"; break;
            case Field::Swap: text = s.swap ? "SDA CH2 / SCL CH1" : "SDA CH1 / SCL CH2"; break;
            case Field::SpiMode: value.counts = s.spiMode; break;
            case Field::SpiBits: value.counts = s.spiBits; break;
            case Field::SpiOrder: text = s.spiMsb ? "MSB FIRST" : "LSB FIRST"; break;
            case Field::SpiSwap: text = s.spiSwap ? "CLK CH2 / DAT CH1" : "CLK CH1 / DAT CH2"; break;
            case Field::SpiAlign: text = s.spiManual ? "MANUAL" : "PAUSE"; break;
            case Field::SpiGap:
                if (const auto gap = spiGapNs(s)) {
                    WaveformMeasurements duration;
                    duration.valid = duration.timed = true;
                    duration.periodNs = gap;
                    char label[12];
                    formatMeasurement(Measurement::Period, duration, false, label);
                    std::strcpy(number, label);
                    text = number;
                } else text = "OFF";
                break;
            case Field::SpiStart: value.counts = s.spiStart; break;
            case Field::Rs485Input: {
                constexpr const char *Sources[] = {"CH1 - CH2", "RO CH1", "RO CH2"};
                text = Sources[unsigned(s.rs485Input)];
                break;
            }
            case Field::Rs232Level:
                value.counts = s.rs232ThresholdMv;
                c.text(X + 222, y, "mV", 1, c.muted());
                break;
            case Field::Rs485Level:
                if (s.rs485Input == SerialSettings::Rs485Input::Pair) {
                    value.counts = s.rs485ThresholdMv;
                    c.text(X + 222, y, "mV", 1, c.muted());
                    break;
                }
                [[fallthrough]];
            case Field::Threshold1:
            case Field::Threshold2: {
                const unsigned ch = field == Field::Threshold2 ||
                    (field == Field::Rs485Level && s.rs485Input == SerialSettings::Rs485Input::Receiver2);
                if (!s.threshold[ch]) text = "AUTO";
                else {
                    value.counts = serialThreshold(s.threshold[ch], scope.voltage(ch));
                    c.text(X + 222, y, scope.voltage(ch) ? "mV" : "CT", 1, c.muted());
                }
                break;
            }
            }
            if (!*text) {
                const bool signedThreshold = field == Field::CanLevel || field == Field::Rs232Level ||
                                             field == Field::Rs485Level || field == Field::Threshold1 || field == Field::Threshold2;
                value.state = ReadingState::Number;
                numberText(value, number, signedThreshold);
                text = number;
            }
            const bool candidate = field == Field::DetectBaud && scope.baudStatus() == Scope::BaudStatus::Ready;
            c.text(X + 142, y, text, 1, candidate ? Yellow : c.ink());
        }
        if (scope.serialField(selected) == Scope::SerialField::DetectBaud &&
            scope.baudStatus() == Scope::BaudStatus::ShortCapture)
            c.text(X + 12, Bottom - 13, "TRY A LONGER CAPTURE", 1, Yellow);
        else if (scope.serialField(selected) == Scope::SerialField::DetectBaud &&
                 scope.baudStatus() == Scope::BaudStatus::Ambiguous)
            c.text(X + 12, Bottom - 13, "CAPTURE MORE VARIED BYTES", 1, Yellow);
        else c.text(X + 12, Bottom - 13, "ARROWS SELECT / EDIT", 1, helpInk(c.muted()));
        if (s.protocol == SerialProtocol::Dmx) c.text(X + 194, Bottom - 13, "250K 8N2", 1, c.muted());
    }
    const bool baudAction = scope.decoderSettings() && uartFraming(s.protocol);
    const char *keys[] = {protocol, scope.decoderSettings() ? "TABLE" : "SETUP",
                          baudAction ? (scope.baudStatus() == Scope::BaudStatus::Ready ? "APPLY" : "DETECT") :
                          scope.decoderSettings() ? "" : scope.decoderAnnotations() ? "HIDE TAGS" : "ANNOTATE", "BACK"};
    for (int i = 0; i < 4; ++i) {
        const int x = keyX(i);
        keyFrame(c, i, false, Green);
        if (*keys[i]) {
            menuKeyLabel(c, x, keys[i], c.ink());
        }
    }
}

void drawCounterMenu(Canvas &c, const Scope &scope) {
    const MenuPage menu(c);
    c.text(X + 12, Y + 10, "FREQUENCY COUNTER", 2, c.ink());
    constexpr const char *Labels[] = {"SOURCE", "AVERAGES", "CLOCK CORRECTION", "METHOD", "SHORT WINDOW F/T",
                                      "NO EDGES COUNTED", "TOP BAR"};
    const char *sources[] = {"OFF", channelInputLabel(scope, 0), channelInputLabel(scope, 1), "BOTH"};
    constexpr const char *Readouts[] = {"OFF", "FRAME RATES", "SAMPLE RATE"};
    static_assert(std::size(Labels) == Scope::TopReadoutRow + 1 && std::size(Readouts) == unsigned(Scope::TopReadout::Count));
    Reading value;
    value.state = ReadingState::Number;
    char average[14], ppm[14];
    value.counts = int32_t(scope.counterAverages());
    numberText(value, average);
    value.counts = scope.counterPpm();
    numberText(value, ppm, true);
    const char *options[] = {sources[scope.counterSource()], average, ppm,
                             (scope.counterSource() & 1) && scope.counterTimed() ?
                                 (scope.swapChannels() ? "INPUT 1 TIMED" : "CH1 TIMED EDGES") : "GATE",
                             scope.counterFallback() ? "COUNTER" : "OFF",
                             scope.counterEstimate() ? "TRACE F ~" : "NO EDGE",
                             Readouts[unsigned(scope.topReadout())]};
    for (unsigned i = 0; i < std::size(Labels); ++i) {
        const int y = Y + 30 + int(i) * 17;
        const auto stripe = menu.stripe(i, y - 4, 17);
        const bool selected = i == scope.counterRow();
        if (selected) c.box(X + 6, y - 3, 2, 13, c.selection(Green));
        menuRowText(c, X + 12, y, Labels[i], 138, selected ? c.selection(Green) : c.muted());
        menuRowText(c, X + 157, y, options[i], 108, c.ink());
        if (i == 2) c.text(X + 162 + width(ppm, 2), y, "PPM", 1, c.muted());
    }
    c.text(X + 12, Bottom + 3,
           scope.counterSource() == 3 ? "SHARED LEVEL FOLLOWS TRIGGER SOURCE" : "LEVEL FOLLOWS SOURCE TRIGGER", 1, c.muted());
    const int x = keyX(3);
    keyFrame(c, 3, false, Green);
    menuKeyLabel(c, x, "BACK", c.ink());
}

void counterText(const Scope &scope, const ScopeReadouts &readouts, char (&text)[24]) {
    if (!scope.counterHeaderVisible()) return;
    const auto channel = scope.counterReferenceChannel();
    std::strcpy(text, scope.displayChannel(channel) == 0 ? "FC CH1 " : "FC CH2 ");
    const auto reading = scope.counterReading(channel);
    switch (reading.status) {
    case CounterStatus::Waiting: std::strcpy(text + 7, "WAIT"); return;
    case CounterStatus::NoSignal:
        std::strcpy(text + 7, readouts.counterEstimate[0] ? readouts.counterEstimate : "NO EDGE");
        return;
    case CounterStatus::Unavailable: std::strcpy(text + 7, "N/A"); return;
    default: break;
    }
    char value[12];
    formatCounterFrequency(reading, value);
    unsigned offset = 7;
    if (reading.quality == CounterQuality::Changing) {
        std::strcpy(text + offset, "CHG ");
        offset += 4;
    } else if (reading.quality == CounterQuality::Filtered) {
        std::strcpy(text + offset, "FLT ");
        offset += 4;
    } else if (reading.status == CounterStatus::Approximate) {
        std::strcpy(text + offset, "EST ");
        offset += 4;
    } else if (reading.status == CounterStatus::Timed) {
        std::strcpy(text + offset, "T ");
        offset += 2;
    }
    std::strcpy(text + offset, value);
}

void drawCounterText(Canvas &c, const char *text, const char *old = nullptr) {
    if (old) {
        if (!std::strcmp(text, old)) return;
        c.box(174, 23, 135, 8, c.paper());
    }
    if (*text) c.text(174, 24, text, 1, c.readout(Green));
}

ScopeTopBar scopeTopBar(const Scope &scope) {
    using Mode = Scope::TopReadout;
    const auto mode = scope.topReadout();
    if (!scope.running() && scope.triggered() && scope.triggerMode() == Scope::TriggerMode::Single) return {};
    if (mode == Mode::Off || !scope.plotView() || scope.recordOverview() ||
        scope.decoderView() || scope.spectrum() || scope.spectrumOverlay()) return {};
    if (mode == Mode::Frames) return {mode, scope.frameRates(), {}};
    return {mode, {}, scope.acquisitionPeriod()};
}

void addScopeTopBar(StatusStrip &strip, const ScopeTopBar &topBar, uint16_t ink) {
    using Mode = Scope::TopReadout;
    if (topBar.mode == Mode::Off) return;
    char text[32];
    if (topBar.mode == Mode::Frames) {
        std::strcpy(text, "CAP ");
        *meterSessionDecimal(text + 4, topBar.rates.captures) = 0;
        strip.text(StatusPriority::CaptureRate, text, ink);
        std::strcpy(text, "LCD ");
        *meterSessionDecimal(text + 4, topBar.rates.waveforms) = 0;
        strip.text(StatusPriority::DisplayRate, text, ink);
    } else {
        const auto period = topBar.samplePeriod;
        if (!period.hz || !period.ticks) {
            strip.text(StatusPriority::CaptureRate, "SAMPLE RATE WAIT", ink);
            return;
        }
        const auto whole = period.hz / period.ticks;
        const unsigned scale = whole >= 1000000 ? 1000000 : whole >= 1000 ? 1000 : 1;
        const auto divisor = uint64_t(period.ticks) * scale;
        Reading value;
        value.state = ReadingState::Number;
        value.counts = int32_t((uint64_t(period.hz) * 100 + divisor / 2) / divisor);
        value.decimals = 2;
        char digits[14];
        numberText(value, digits);
        std::strcpy(text, digits);
        std::strcat(text, scale == 1000000 ? " MS/S" : scale == 1000 ? " kS/S" : " S/S");
        strip.text(StatusPriority::CaptureRate, text, ink);
    }
}

void drawChannelMenu(Canvas &c, const Scope &scope) {
    const auto channel = scope.selectedChannel();
    const bool ch2 = scope.displayChannel(channel);
    const unsigned editRow = scope.channelEditRow();
    if (scope.channelDensityEdit()) {
        constexpr const char *Modes[] = {"OFF", "COLORS", "MONO"};
        constexpr const char *Colors[] = {"CHANNEL", "BLUE", "YELLOW", "GREEN", "RED", "VIOLET"};
        static_assert(std::size(Colors) == std::size(DensityColors));
        const auto mode = scope.density(channel);
        const bool mono = mode == ScopePreferences::Density::Mono;
        SettingsPage list(c, ch2 ? "CH2 DENSITY" : "CH1 DENSITY", mono ? 2 : 1, editRow, SettingAction::Edit);
        list.row(0, "MODE", Modes[unsigned(mode)]);
        if (mono) {
            const auto color = scope.densityColor(channel);
            list.swatch(1, "COLOR", Colors[color], color ? DensityColors[color] : channelColor(scope, channel));
        }
        if (editRow == 0) list.describe("SHOW HOW OFTEN TRACES HIT EACH PIXEL.", "TIME AND TIME + FFT VIEWS.");
        else list.describe("CHOOSE THE COLOR FOR MONO DENSITY.");
        return;
    }
    if (scope.channelAnalogEdit()) {
        const bool coarse = scope.coarseAnalogStep();
        SettingsPage list(c, ch2 ? "CH2 OFFSET" : "CH1 OFFSET", 3, editRow,
                          editRow == 2 ? SettingAction::MenuOpen : SettingAction::Edit);
        Reading reading;
        reading.state = ReadingState::Number;
        reading.counts = (int(FactoryCalibration::CenterPosition) - int(scope.analogPosition(channel))) * 5;
        reading.decimals = 2;
        char number[14], offset[18];
        numberText(reading, number);
        std::strcpy(offset, number);
        std::strcat(offset, " DIV");
        list.row(0, "ANALOG OFFSET", offset);
        list.row(1, "STEP", coarse ? "0.50 DIV" : "0.05 DIV");
        list.row(2, "CENTER OFFSET");
        if (scope.blockedAnalogPosition()) list.describe("ANALOG CALIBRATION UNAVAILABLE.");
        else if (editRow == 1) list.describe("CHOOSE FINE OR COARSE OFFSET STEPS.");
        else if (editRow == 2) list.describe("RESET THE ANALOG OFFSET TO ZERO.");
        else list.describe("MOVES THE ANALOG INPUT BEFORE SAMPLING.",
                           !scope.running() && scope.displayAnalogPosition(channel) != scope.analogPosition(channel)
                               ? "APPLIES ON RUN." : "");
        return;
    }

    using Field = Scope::ChannelSetting;
    const auto selected = scope.channelSetting();
    SettingsPage list(c, ch2 ? "CH2 SETTINGS" : "CH1 SETTINGS", scope.channelSettingsCount(), unsigned(selected),
                      selected >= Field::Density ? SettingAction::MenuOpen : SettingAction::Edit);
    const bool enabled = scope.enabledChannels() & (1u << channel);
    const bool ac = scope.acCoupled(channel);
    char ratio[12];
    std::strcpy(meterSessionDecimal(ratio, scope.probeRatio(channel)), "X");
    list.toggle(unsigned(Field::Enable), "CHANNEL", enabled);
    list.toggle(unsigned(Field::Coupling), "COUPLING", ac, "DC", "AC");
    list.row(unsigned(Field::Probe), "PROBE RATIO", ratio);
    list.row(unsigned(Field::Polarity), "POLARITY", scope.inverted(channel) ? "INVERTED" : "NORMAL");
    list.row(unsigned(Field::Density), "WAVEFORM DENSITY");
    list.row(unsigned(Field::Offset), "ANALOG OFFSET");
    if (scope.channels() > 1) list.row(unsigned(Field::SwitchChannel), "SWITCH CHANNEL");
    const bool held = scope.count() && !scope.running();
    switch (selected) {
    case Field::Enable:
        if (scope.blockedChannelToggle())
            list.describe(scope.xy() ? "X-Y NEEDS BOTH INPUTS." : "KEEP AT LEAST ONE CHANNEL ON.");
        else list.describe("ENABLE OR DISABLE THIS INPUT.",
                           held && bool(scope.displayedChannels() & (1u << channel)) != enabled
                               ? "THE INPUT CHANGE APPLIES ON RUN." : "");
        break;
    case Field::Coupling:
        list.describe("AC COUPLING BLOCKS DC.",
                      held && scope.displayedAcCoupled(channel) != ac ? "THE COUPLING CHANGE APPLIES ON RUN." : "");
        break;
    case Field::Probe: list.describe("MATCH THE RATIO ON THE PROBE."); break;
    case Field::Polarity: list.describe("INVERT THE WAVEFORM VERTICALLY."); break;
    case Field::Density: list.describe("SET THE DENSITY MODE AND COLOR."); break;
    case Field::Offset: list.describe("ADJUST OR CENTER THE ANALOG OFFSET."); break;
    case Field::SwitchChannel: list.describe("EDIT THE OTHER CHANNEL."); break;
    }
}

void voltageText(int millivolts, char (&out)[12], int ratio = 1) {
    WaveformMeasurements value;
    value.valid = true;
    value.mean = millivolts;
    formatMeasurement(Measurement::Mean, value, true, out, ratio);
}

void browserFilename(Canvas &c, int x, int y, const char *name, int widthWithDetails, int fullWidth, bool selected, uint16_t ink) {
    if (width(name, 2) <= widthWithDetails) {
        fileLabel(c, x, y - 3, name, 2, ink);
        return;
    }
    if (width(name, 1) <= widthWithDetails) {
        fileLabel(c, x, y, name, 1, ink);
        return;
    }
    char line[51];
    const unsigned first = std::min<unsigned>(widthWithDetails / 6, sizeof line - 1);
    std::memcpy(line, name, first);
    if (!selected) std::memcpy(line + first - 3, "...", 3);
    line[first] = 0;
    fileLabel(c, x, selected ? y - 3 : y, line, 1, ink);
    if (!selected) return;
    name += first;
    const unsigned second = std::min<unsigned>(std::strlen(name), std::min<unsigned>(fullWidth / 6, sizeof line - 1));
    std::memcpy(line, name, second);
    if (name[second]) std::memcpy(line + second - 3, "...", 3);
    line[second] = 0;
    fileLabel(c, x, y + 5, line, 1, ink);
}

void drawCaptureBrowser(Canvas &c, const CaptureBrowser &browser) {
    using State = CaptureBrowser::State;
    const auto state = browser.state();
    const MenuPage page(c);
    c.text(X + 12, Y + 10, "SAVED WAVEFORMS", 2, c.ink());
    const char *actions[] = {"", "", "", "BACK"};
    const auto showCleared = [&](int x, int y) {
        char count[16];
        *meterSessionDecimal(count, browser.cleared()) = 0;
        c.text(x, y, count, 1, c.ink());
        c.text(x + width(count, 1) + 5, y, "REMOVED", 1, c.muted());
    };
    if (state == State::Opening || state == State::PreviewError)
        c.text(X+12,Y+41,state == State::Opening ? "OPENING FILE" : "CANNOT READ CAPTURE",1,c.ink());
    else if (state == State::Preview) {
        if (browser.previewRaw()) {
            char start[16];
            *meterSessionDecimal(start,browser.previewStart()+1) = 0;
            c.text(X+12,Y+38,"ADC SAMPLES FROM",1,c.muted());
            c.text(X+118,Y+38,start,1,c.ink());
            for (unsigned ch = 0; ch < 2; ++ch) {
                if (!(browser.previewChannels() & (1u << ch))) continue;
                int last = 0;
                for (unsigned i = 0; i < browser.previewCount(); ++i) {
                    const int y = Y+53+(255-browser.sample(i,ch))*64/255;
                    const int from = i ? last : y;
                    c.box(X+12+int(i),std::min(from,y),1,std::abs(from-y)+1,ch ? Yellow : Blue);
                    last = y;
                }
            }
        } else for (unsigned i = 0; i < browser.previewCount(); ++i)
            fileLabel(c,X+6,Y+36+int(i)*12,browser.textRow(i),1,c.ink());
    } else if (state == State::Confirm || state == State::Deleting) {
        const bool confirm = state == State::Confirm;
        c.text(X + 12, Y + 38, confirm ? "DELETE THIS FILE?" : "DELETING FILE", 1, Yellow);
        const char *name = browser.entry(browser.selected()).name;
        char first[41];
        const auto length = std::min(std::strlen(name), sizeof first - 1);
        std::memcpy(first, name, length);
        first[length] = 0;
        fileLabel(c, X + 12, Y + 57, first, 1, c.ink());
        fileLabel(c, X + 12, Y + 71, name + length, 1, c.ink());
        actions[0] = confirm ? "DELETE" : "";
        actions[3] = confirm ? "CANCEL" : "";
    } else if (state == State::ConfirmClear) {
        c.text(X + 12, Y + 38, "DELETE ALL SAVED WAVEFORMS?", 1, Yellow);
        c.text(X + 12, Y + 57, "CSV, RAW AND COMPRESSED EXPORTS", 1, c.ink());
        actions[0] = "DELETE";
        actions[3] = "CANCEL";
    } else if (state == State::Clearing) {
        c.text(X + 12, Y + 38, browser.stopping() ? "STOPPING AFTER CURRENT FILE" : "CLEARING SAVED WAVEFORMS", 1, Yellow);
        showCleared(X + 12, Y + 57);
        actions[3] = browser.stopping() ? "" : "STOP";
    } else if (state == State::Ready && browser.count()) {
        page.paged(browser.hasPrevious(), browser.hasNext());
        for (unsigned i = 0; i < browser.count(); ++i) {
            const auto &file = browser.entry(i);
            const int y = Y + 36 + int(i) * 16;
            const auto stripe = page.stripe(i, y - 4, 16);
            const bool selected = i == browser.selected();
            if (selected) c.box(X + 5, y - 3, 2, 13, c.selection(Green));
            char size[16];
            const bool small = file.bytes < 1024;
            auto *end = meterSessionDecimal(size, small ? file.bytes : (uint64_t(file.bytes) + 1023) / 1024);
            std::strcpy(end, small ? " B" : " KiB");
            const int sizeX = X + ScopeColumns - 9 - width(size, 1);
            browserFilename(c, X + 12, y, file.name, sizeX - X - 19, ScopeColumns - 22,
                            selected, selected ? c.selection(Green) : c.ink());
            c.text(sizeX, y, size, 1, c.muted());
        }
        if (browser.previewSupported()) actions[0] = "OPEN";
        else c.text(X+108, Bottom-16, "GZIP: OPEN ON PC", 1, c.muted());
        if (browser.canDelete()) {
            actions[1] = "CLEAR ALL";
            actions[2] = "DELETE";
        }
    } else {
        const bool error = state == State::ReadError || state == State::DeleteError;
        c.text(X + 12, Y + 38, state == State::Listing ? "READING RECOVERY DISK" :
               state == State::ReadError ? "CANNOT READ CAPTURES" :
               state == State::DeleteError ? "DELETE FAILED" : "NO SAVED WAVEFORMS", 1, error ? importantInk(Yellow) : c.muted());
        if (state == State::DeleteError) actions[1] = "REFRESH";
    }
    if ((state == State::Ready || state == State::DeleteError) && browser.cleared())
        showCleared(X + 160, Bottom - 16);

    for (unsigned i = 0; i < 4; ++i) {
        if (!*actions[i]) continue;
        const int x = keyX(i);
        keyFrame(c, i, false, Blue);
        menuKeyLabel(c, x, actions[i], c.ink());
    }
}

void drawAcquisitionNumber(Canvas &c, int y, unsigned count) {
    Reading reading;
    reading.state = ReadingState::Number;
    reading.counts = int32_t(count);
    char number[14];
    numberText(reading, number);
    c.text(X + 171, y, number, 1, c.ink());
}

void drawAcquisitionCount(Canvas &c, const Scope &scope, bool incremental) {
    constexpr int Row = Y + 126;
    if (incremental) c.box(X + 171, Row, 70, 8, c.paper());
    else c.text(X + 12, Row, scope.running() ? "CAPTURED PER CHANNEL" : "HELD PER CHANNEL", 1, c.muted());
    if (scope.count()) drawAcquisitionNumber(c, Row, scope.count());
    else c.text(X + 171, Row, "--", 1, c.ink());
}

void drawInterleaveProfiles(Canvas &c, const Scope &scope) {
    c.text(X + 12, Y + 12, "FIR PROFILES", 2, c.ink());
    const auto *active = scope.interleaveFir();
    const auto selected = scope.interleaveProfileRow();
    for (unsigned row = 0; row < InterleaveFirProfiles::Capacity; ++row) {
        const auto &entry = scope.interleaveProfile(row);
        const int y = Y + 36 + int(row * 12);
        const char number[]{char('1' + row), 0};
        if (row == selected) c.box(X + 6, y, 2, 7, Green);
        c.text(X + 14, y, number, 1, row == selected ? c.selection(Green) : c.muted());
        if (!entry.any()) {
            c.text(X + 42, y, "EMPTY", 1, c.muted());
            continue;
        }
        c.text(X + 42, y, entry.burst ? "BURST" : "STREAM", 1, c.ink());
        const auto period = entry.setup.period;
        Reading rate;
        rate.state = ReadingState::Number;
        const uint64_t whole = (uint64_t(period.hz) + period.ticks / 2) / period.ticks;
        const bool mhz = whole >= 1000000;
        rate.counts = int32_t(mhz ? (whole + 500) / 1000 : whole);
        rate.decimals = mhz ? 3 : 0;
        char text[14];
        numberText(rate, text);
        c.text(X + 142, y, text, 1, c.ink());
        c.text(X + 216, y, mhz ? "MS/S" : "S/S", 1, c.muted());
        if (active == &entry.filter) c.box(X + 257, y + 1, 5, 5, Green);
    }
    const auto &entry = scope.interleaveProfile(selected);
    if (entry.any()) {
        const auto frontEnd = entry.setup.frontEnd;
        c.text(X + 14, Y + 94, "CH1 RANGE", 1, c.muted());
        drawAcquisitionNumber(c, Y + 94, unsigned(ScopeVoltageRanges[frontEnd & 255]));
        c.text(X + 228, Y + 94, "MV/DIV", 1, c.muted());
        c.text(X + 14, Y + 106, "ANALOG POSITION", 1, c.muted());
        drawAcquisitionNumber(c, Y + 106, (frontEnd >> 8) & 255);
        c.text(X + 14, Y + 118, "ADC ZERO OFFSET", 1, c.muted());
        Reading offset;
        offset.state = ReadingState::Number;
        offset.counts = entry.setup.offset;
        char text[14];
        numberText(offset, text, true);
        c.text(X + 171, Y + 118, text, 1, c.ink());
        c.text(X + 228, Y + 118, "CODES", 1, c.muted());
    }
    const bool confirming = scope.interleaveProfileConfirm();
    if (confirming) c.text(X + 14, Bottom - 10, "REMOVE THE SELECTED FIR PROFILE?", 1, Yellow);
    if (entry.any()) {
        keyFrame(c, 2, confirming, Yellow);
        menuKeyLabel(c, keyX(2), confirming ? "CONFIRM" : "DELETE", c.ink());
    }
    keyFrame(c, 3, false, Blue);
    menuKeyLabel(c, keyX(3), confirming ? "CANCEL" : "BACK", backInk());
}

void drawAcquisitionMenu(Canvas &c, const Scope &scope) {
    if (scope.captureBrowser().active()) {
        drawCaptureBrowser(c, scope.captureBrowser());
        return;
    }
    const MenuPage menu(c);
    if (scope.interleaveProfilesMenu()) {
        drawInterleaveProfiles(c, scope);
        return;
    }
    if (scope.interleaveMatchMenu()) {
        c.text(X + 12, Y + 12, "INTERLEAVE MATCH", 2, c.ink());
        constexpr int Gain = Y + 45, Skew = Y + 61;
        const bool skew = scope.interleaveSkewSelected();
        const bool ready = scope.interleaveMatchEditable();
        const auto held = scope.heldInterleave();
        using Verify = Scope::InterleaveVerify;
        using Fit = InterleaveTone::State;
        const auto verify = scope.interleaveVerify();
        const bool collecting = verify == Verify::Before || verify == Verify::After ||
                                verify == Verify::Training || verify == Verify::Preview;
        const bool liveFir = ready && scope.interleaveFir();
        if (held.firSignature || liveFir)
            c.text(X + 228, Y + 16, "FIR", 1, Green);
        if (ready) c.box(X + 6, skew ? Skew : Gain, 2, 7, Green);
        c.text(X + 12, Gain, "ADC GAIN", 1, ready && !skew ? Green : c.ink());
        c.text(X + 12, Skew, "ADC TIMING", 1, ready && skew ? Green : c.ink());
        if (ready || held.gainPpm) {
            Reading value;
            value.state = ReadingState::Number;
            value.counts = int32_t(ready ? scope.interleaveGainPpm() : held.gainPpm);
            char number[14];
            numberText(value, number);
            c.text(X + 171, Gain, number, 1, c.ink());
            c.text(X + 228, Gain, "PPM", 1, c.muted());
            value.counts = ready ? scope.interleaveSkew().picoseconds : held.skewPs;
            numberText(value, number, true);
            c.text(X + 171, Skew, number, 1, c.ink());
            c.text(X + 228, Skew, "PS", 1, c.muted());
        }
        if (ready) {
            c.text(X + 12, Bottom - 10, "LEFT/RIGHT ADJUST   UP/DOWN SELECT", 1, helpInk(c.muted()));
            if (verify != Verify::Save) {
                keyFrame(c, 2, false, Green);
                menuKeyLabel(c, keyX(2), "RESET", c.ink());
            }
        } else if (held.gainPpm) {
            c.text(X + 12, Y + 77, "HELD FIRST ADC", 1, c.muted());
            c.text(X + 171, Y + 77, held.highFirst ? "HIGH" : "LOW", 1, c.ink());
            if (verify == Verify::Off && scope.heldInterleaveToneAvailable()) {
                const auto &tone = scope.interleaveTone();
                const auto state = tone.state();
                c.text(X + 12, Y + 93, "REFERENCE TONE", 1, c.muted());
                drawAcquisitionNumber(c, Y + 93, scope.interleaveToneMHz());
                c.text(X + 228, Y + 93, "MHZ", 1, c.muted());
                if (state == Fit::Ready) {
                    c.text(X + 12, Y + 109, "SUGGESTED GAIN", 1, Green);
                    drawAcquisitionNumber(c, Y + 109, tone.gainPpm());
                    c.text(X + 228, Y + 109, "PPM", 1, c.muted());
                    Reading value;
                    value.state = ReadingState::Number;
                    value.counts = tone.skewPs();
                    char number[14];
                    numberText(value, number, true);
                    c.text(X + 12, Y + 121, "SUGGESTED TIMING", 1, Green);
                    c.text(X + 171, Y + 121, number, 1, c.ink());
                    c.text(X + 228, Y + 121, "PS", 1, c.muted());
                }
                constexpr const char *status[] = {"LEFT/RIGHT SELECT REFERENCE", "FITTING HELD CAPTURE", "SET GAIN BEFORE TIMING",
                                                  "WRONG REFERENCE FREQUENCY", "CHECK INPUT LEVEL OR FREQUENCY",
                                                  "INPUT IS NOT A CLEAN SINE", "CORRECTION OUT OF RANGE"};
                c.text(X + 12, Bottom - 10, status[unsigned(state)], 1, state >= Fit::Frequency ? Yellow : c.muted());
                keyFrame(c, 1, state == Fit::Measuring, Green);
                menuKeyLabel(c, keyX(1), "FIT TONE", c.ink());
                if (scope.heldInterleaveTrainingAvailable()) {
                    keyFrame(c, 2, false, Green);
                    menuKeyLabel(c, keyX(2), "TRAIN", c.ink());
                }
            } else if (verify == Verify::Off) {
                c.text(X + 12, Bottom - 22, "FIT NEEDS 4096 DC POINTS AND ADC ZERO", 1, Yellow);
                c.text(X + 12, Bottom - 10, "RESET GAIN AND TIMING BEFORE CAPTURE", 1, Yellow);
            }
        } else {
            c.text(X + 12, Bottom - 10, "RUN INTERLEAVED CH1 IN DC AND ZERO ADC", 1, Yellow);
        }
        if (scope.heldInterleaveFitAvailable() || liveFir || verify != Verify::Off) {
            keyFrame(c, 0, false, Blue);
            const char *action = verify == Verify::Off ? (liveFir ? "CLEAR FIR" : "VERIFY") :
                              (collecting || verify == Verify::Solving || verify == Verify::Save) ? "CANCEL" : "DISMISS";
            menuKeyLabel(c, keyX(0), action, c.ink());
        }
        if (scope.interleaveProfilesAvailable()) {
            keyFrame(c, 1, false, Blue);
            menuKeyLabel(c, keyX(1), "PROFILES", c.ink());
        }
        if (collecting) {
            const char *stage = verify == Verify::Training ? "TRAINING TONE" : verify == Verify::Preview ? "VALIDATION TONE" :
                                verify == Verify::Before ? "BEFORE / DEFAULTS" : "AFTER / CORRECTED";
            c.text(X + 12, Y + 93, stage, 1, Green);
            drawAcquisitionNumber(c, Y + 93, scope.interleaveVerifyToneMHz());
            c.text(X + 228, Y + 93, "MHZ", 1, c.muted());
            if (held.gainPpm) {
                using Issue = Scope::InterleaveVerifyIssue;
                const auto issue = scope.interleaveVerifyIssue();
                const auto state = scope.interleaveTone().state();
                const char *hint = "HOLD A FRESH CAPTURE FOR EACH TONE";
                if (issue == Issue::Setup) hint = "RESTORE THE BASELINE SCOPE SETUP";
                else if (issue == Issue::Correction)
                    hint = verify == Verify::After ? "CAPTURE WITH THE SAME CORRECTION" : "CAPTURE WITH ALL MATCHING OFF";
                else if (issue == Issue::Fresh) hint = "CAPTURE THE NEXT TONE FIRST";
                else if (state == Fit::Measuring) hint = "FITTING HELD CAPTURE";
                else if (state == Fit::Frequency) hint = "WRONG REFERENCE FREQUENCY";
                else if (state == Fit::Level || state == Fit::Impure) hint = "CHECK SINE LEVEL AND PURITY";
                c.text(X + 12, Bottom - 10, hint, 1, c.muted());
                keyFrame(c, 1, state == Fit::Measuring, Green);
                menuKeyLabel(c, keyX(1), "CHECK", c.ink());
            }
        } else if (verify == Verify::Solving || verify == Verify::FitFailed) {
            const bool solving = verify == Verify::Solving;
            c.text(X + 12, Y + 93, solving ? "SOLVING FIR" : "FIR OUT OF RANGE", 1, solving ? Green : Yellow);
        } else if (verify != Verify::Off) {
            const bool save = verify == Verify::Save;
            const bool passed = verify == Verify::Passed || save;
            c.text(X + 12, Y + 93, save ? "FIR PREVIEW PASSED" : passed ? "VERIFICATION PASSED" : "VERIFICATION FAILED",
                   1, passed ? Green : importantInk(Yellow));
            c.text(X + 12, Y + 109, "MEDIAN IMPROVEMENT", 1, c.muted());
            Reading value;
            value.state = ReadingState::Number;
            value.decimals = 1;
            value.counts = scope.interleaveVerifyMedianTenths();
            char number[14];
            numberText(value, number, true);
            c.text(X + 171, Y + 109, number, 1, c.ink());
            c.text(X + 228, Y + 109, "DB", 1, c.muted());
            if (save) {
                if (scope.interleaveVerifyIssue() == Scope::InterleaveVerifyIssue::Full)
                    c.text(X + 12, Y + 125, "ALL FOUR FIR SLOTS ARE USED", 1, Yellow);
                keyFrame(c, 2, false, Green);
                menuKeyLabel(c, keyX(2), "USE FIR", c.ink());
            }
        }
        keyFrame(c, 3, false, Blue);
        menuKeyLabel(c, keyX(3), "BACK", backInk());
        return;
    }
    if (scope.faceLayoutSetup()) {
        c.text(X + 12, Y + 12, "SCOPE LAYOUT", 2, c.ink());
        constexpr const char *labels[] = {"WAVEFORM", "MEASUREMENTS"};
        const auto &order = ScopePreferences::FaceOrders[scope.faceLayoutOrder()];
        constexpr int First = Y + 42, Pitch = 16;
        for (unsigned row = 0; row < std::size(labels); ++row) {
            const int y = First + Pitch * int(row);
            const auto stripe = menu.stripe(row, y - 5, Pitch);
            const bool selected = row == scope.faceLayoutRow();
            if (selected) c.box(X + 6, y, 2, 7, c.selection(Green));
            c.text(X + 12, y, labels[order[row]], 1, selected ? c.selection(Green) : c.ink());
        }
        c.text(X + 12, Bottom - 22, "UP/DOWN SELECT   LEFT/RIGHT MOVE", 1, helpInk(c.muted()));
        c.text(X + 12, Bottom - 10, scope.swapChannels() ? "CH1 / CH2 SWAPPED" : "CH1 / CH2 STANDARD", 1, c.muted());
        constexpr const char *persistence[] = {"OFF", "250 MS", "500 MS", "1 S", "5 S", "10 S", "INFINITE"};
        static_assert(std::size(persistence) == unsigned(ScopePreferences::Persistence::Count));
        c.text(X + 12, Y + 103, "PERSISTENCE", 1, c.muted());
        c.text(X + 86, Y + 103, persistence[unsigned(scope.persistence())], 1, c.ink());
        c.text(X + 139, Y + 103, "REL CLEAR HISTORY + REF", 1, c.muted());
        keyFrame(c, 0, false, Green);
        keyFrame(c, 1, scope.swapChannels(), Green);
        keyFrame(c, 2, scope.persistence() != ScopePreferences::Persistence::Off, Green);
        keyFrame(c, 3, false, Green);
        menuKeyLabel(c, keyX(0), "RESET", c.ink());
        menuKeyLabel(c, keyX(1), "SWAP CH1/2", c.ink());
        menuKeyLabel(c, keyX(2), "PERSISTENCE", c.ink());
        menuKeyLabel(c, keyX(3), "BACK", backInk());
        return;
    }
    using Page = Scope::AcquisitionPage;
    const auto page = scope.acquisitionPage();
    const auto card = [&](unsigned i, const char *label, bool active = false, bool enabled = true, bool next = false) {
        scopeSettingsKey(c, i, label, Green, active, enabled, next);
    };
    const auto setting = [&](int y, const char *label, const char *value, bool selected, int valueWidth = 95) {
        if (selected) c.box(X + 6, y - 2, 2, 12, c.selection(Green));
        const int labelScale = width(label, 2) <= 149 ? 2 : 1;
        const int valueScale = width(value, 2) <= valueWidth ? 2 : 1;
        c.text(X + 12, y - (labelScale == 2 ? 3 : 0), label, labelScale,
               selected ? c.selection(Green) : c.muted());
        c.text(X + 171, y - (valueScale == 2 ? 3 : 0), value, valueScale, c.ink());
    };
    constexpr const char *Pages[]{"CAPTURE", "CONTROLS", "WAVEFORM FILES"};
    if (page == Page::Files) c.text(X + 12, Y + 12, "WAVEFORM FILES", 2, c.ink());
    else scopePageTitle(c, Pages[unsigned(page)], unsigned(page) + 1, std::size(Pages));
    if (page == Page::Files) {
        setting(Y + 42, "DISK COMPRESSION", scope.gzipCaptures() ? "GZIP" : "OFF", true);
        c.text(X + 12, Y + 55, "LEFT/RIGHT EDIT", 1, helpInk(c.muted()));
        using Export = Scope::ExportStatus;
        const auto status = scope.exportStatus();
        const bool disk = scope.exportToDisk();
        const bool raw = disk && scope.exportKind() == Scope::ExportKind::WaveformRaw;
        const bool busy = status == Export::Requested || status == Export::Sending;
        const bool finalizing = status == Export::Finalizing;
        const bool ready = !scope.running() && scope.count();
        const char *message = ready ? "READY TO EXPORT" : !scope.running() ? "NO WAVEFORM CAPTURED" :
                              scope.count() ? "PRESS HOLD TO FREEZE" : "WAITING FOR CAPTURE";
        uint16_t statusInk = c.ink();
        switch (status) {
            case Export::Requested: message = disk ? "WAITING" : "SENDING"; statusInk = Green; break;
            case Export::Sending: message = disk ? "WRITING" : "SENDING"; statusInk = Green; break;
            case Export::Finalizing: message = "FINALIZING"; statusInk = Green; break;
            case Export::Done: message = disk ? "SAVED" : "SENT"; statusInk = Green; break;
            case Export::JackBusy: message = "JACK BUSY"; statusInk = importantInk(Yellow); break;
            case Export::DiskUnavailable: message = "DISK UNAVAILABLE"; statusInk = importantInk(Yellow); break;
            case Export::DiskError: message = "DISK WRITE ERROR"; statusInk = importantInk(Yellow); break;
            case Export::RawUnavailable: message = "NO ADC CODES"; statusInk = importantInk(Yellow); break;
            case Export::Idle: break;
        }
        const int scale = width(message, 2) <= ScopeColumns - 24 ? 2 : 1;
        c.text(X + 12, Y + 77, message, scale, statusInk);
        if (status != Export::Idle) {
            c.text(X + 12, Y + 97, raw ? (scope.gzipExport() ? "RECOVERY RAW.GZ" : "RECOVERY RAW") :
                   disk ? (scope.gzipExport() ? "RECOVERY CSV.GZ" : "RECOVERY CSV") : "SERIAL CSV", 1, c.muted());
        }
        if (ready) {
            const auto channels = scope.displayedChannels();
            c.text(X + 12, Y + 112, channels == 3 ? "2 CHANNELS" :
                   channelLabel(scope, scope.firstDisplayedChannel()), 1, c.muted());
        }
        drawAcquisitionCount(c, scope, false);
        if (scope.serialExportAvailable() && !finalizing && (!busy || !disk)) card(0, busy ? "CANCEL" : "SEND CSV", busy, ready);
        if (!finalizing && (!busy || (disk && !raw)))
            card(1, busy ? "CANCEL" : scope.gzipCaptures() ? "SAVE CSV.GZ" : "SAVE CSV", busy, ready);
        if (!busy && !finalizing) card(2, "BROWSE");
        if (ready && !finalizing && (!busy || raw))
            c.text(X + 12, Bottom + 3, busy ? "REL CANCEL RAW" : scope.gzipCaptures() ? "REL SAVE RAW.GZ" : "REL SAVE RAW", 1, c.muted());
        card(3, "BACK");
        return;
    }

    const auto format = scope.captureFormatRow();
    const auto planned = scope.plannedBurstMsps();
    const unsigned count = scope.acquisitionRowCount();
    const int pitch = page == Page::Controls ? 17 : count == 3 ? 26 : count == 6 ? 13 : 18;
    for (unsigned index = 0; index < count; ++index) {
        const unsigned row = scope.acquisitionRow(index);
        const int y = Y + (count == 3 ? 42 : 35) + int(index) * pitch;
        const auto stripe = menu.stripe(index, y - 5, pitch);
        const bool selected = scope.acquisitionSelection() == index;
        if (row == 0 || row == 2) {
            Reading reading;
            reading.state = ReadingState::Number;
            reading.counts = row == 0 ? int32_t(scope.recordDepth()) : int32_t(scope.traceAverages());
            char number[14], depth[19] = "AUTO ";
            const bool automatic = row == 0 && scope.autoRecordDepth();
            numberText(reading, number);
            if (automatic) std::strcpy(depth + 5, number);
            const auto *label = row != 0 ? "AVERAGING" :
                scope.recordDepthPending() ? "NEXT CAPTURE" : "RECORD DEPTH";
            setting(y, label, automatic ? depth : number, selected);
        } else if (row == Scope::ExtraHistoryRow) {
            setting(y, "EXTRA HISTORY", scope.extraHistoryLabel(), selected);
        } else if (row == 1) {
            setting(y, "AUTO KEY", scope.classicAuto() ? "CLASSIC" : "QUICK", selected);
        } else if (row == Scope::BurstRateRow && page == Page::Capture) {
            const auto rate = scope.burstRateMsps(scope.burstRate());
            const auto *label = scope.burstRate() == Scope::BurstRate::Auto ? "AUTO" : rate == 140 ? "140 MS/S" : rate == 90 ? "90 MS/S" : rate == 70 ? "70 MS/S" :
                                rate == 100 ? "100 MS/S" : rate == 50 ? "50 MS/S" : "OFF";
            setting(y, "BURST RATE", label, selected, planned == rate ? 95 : 50);
            if (planned != rate)
                c.text(X + 226, y, planned == 45 ? "45 MAX" : planned == 70 ? "70 MAX" : "50 MAX", 1, Yellow);
        } else if (row == Scope::InterleaveRow && page == Page::Capture) {
            using Mode = Scope::InterleaveMode;
            const auto mode = scope.interleaveMode();
            setting(y, "INTERLEAVE CH1", mode == Mode::Off ? "OFF" : mode == Mode::Auto ? "AUTO" : "ON", selected);
            if (scope.interleaveRequested())
                c.text(X + 221, y, !scope.burstRequested() ? "STREAM" : planned == 140 ? "280 MS/S" : planned == 90 ? "180 MS/S" :
                       planned == 70 ? "140 MS/S" : planned == 100 ? "200 MS/S" : planned == 45 ? "90 MS/S" : "100 MS/S", 1, Green);
        } else if (row == format + 1) {
            setting(y, "F2 HOLD", scope.rehomeLabel(), selected);
        } else if (row == format + 3) {
            setting(y, "STREAM RATE", scope.recordRate() ? "RECORD" : "SCREEN", selected);
        } else if (row == scope.panDirectionRow()) {
            setting(y, "PAN DIRECTION", scope.reversePan() ? "MOVE WAVEFORM" : "MOVE WINDOW", selected);
        } else if (row == scope.triggerAnchorRow()) {
            setting(y, "TRIGGER ANCHOR", scope.lockTrigger() ? "TRIGGER" : "RECORD START", selected);
        } else if (row == scope.acquisitionLayoutRow()) {
            setting(y, "SCOPE LAYOUT", "MENU EDIT", selected);
        }
    }
    if (page == Page::Capture) {
        if (scope.autoDepthLimited()) c.text(X + 12, Y + 113, "SCREEN EXCEEDS AVAILABLE DEPTH", 1, Yellow);
        else if (scope.dacStreaming()) c.text(X + 171, Y + 113, "DAC BUS LIMIT", 1, Yellow);
        drawAcquisitionCount(c, scope, false);
    }
    if (scope.interleaveRowSelected()) {
        using Calibration = Scope::InterleaveCalibration;
        const auto calibration = scope.interleaveCalibration();
        const bool zeroRunning = calibration == Calibration::Running;
        const auto blockers = scope.interleaveBlockers();
        const char *hint = nullptr;
        if (zeroRunning) hint = "MEASURING ADC ZERO";
        else if (scope.interleaveMode() == Scope::InterleaveMode::Off) hint = "SELECT ON OR AUTO";
        else if (blockers & 8) hint = "ENABLE CH1 ONLY";
        else if (blockers & 64) hint = "AUTO BLOCKED BY DAC OUTPUT";
        else if (blockers) hint = "WAIT FOR AN ELIGIBLE PLAN";
        else if (scope.acCoupled(0)) hint = "SELECT DC COUPLING";
        else if (!scope.interleaveCalibrationReady()) hint = "WAIT FOR LIVE AUTO OR NORMAL";
        else {
            constexpr const char *Results[] = {"GROUND CH1 FOR ZERO", "MEASURING ADC ZERO", "ADC ZERO UPDATED",
                                              "INPUT TOO NOISY", "INPUT CLIPPED", "OFFSET OUT OF RANGE",
                                              "CALIBRATION TIMED OUT", "CALIBRATION INTERRUPTED", "CALIBRATION CANCELLED"};
            int8_t shift;
            hint = calibration == Calibration::Done && !scope.interleaveOffset(shift) ? Results[0] : Results[unsigned(calibration)];
        }
        c.text(X + 12, Bottom - 10, hint, 1, zeroRunning ? Green : c.muted());
        c.text(X + 12, Bottom + 3, "MENU MATCH", 1, c.ink());
        if (zeroRunning || scope.interleaveCalibrationReady())
            c.text(X + 106, Bottom + 3, zeroRunning ? "REL CANCEL ZERO" : "REL ZERO ADC", 1, c.ink());
    } else if (scope.burstRateRowSelected()) {
        c.text(X + 12, Bottom + 3, scope.burstOverlapEnabled() ? "REL OVERLAP ON" : "REL OVERLAP OFF", 1, c.ink());
        if (scope.fastAdcRepairAvailable())
            c.text(X + 122, Bottom + 3, scope.fastAdcRepairRequested() ? "MENU REPAIR ON" : "MENU REPAIR OFF", 1, c.ink());
    } else {
        c.text(X + 12, Bottom + 3, scope.acquisitionRow() == scope.acquisitionLayoutRow() ?
               "UP/DOWN SELECT   MENU EDIT LAYOUT" : "UP/DOWN SELECT   LEFT/RIGHT EDIT", 1, helpInk(c.muted()));
    }
    card(0, "CAPTURE", page == Page::Capture);
    card(1, "CONTROLS", page == Page::Controls, true, page == Page::Capture);
    card(2, "FILES", false, true, page == Page::Controls);
    card(3, "BACK");
}

void sweepFrequency(uint64_t milliHz, char (&out)[12]) {
    WaveformMeasurements value;
    value.timed = value.valid = milliHz != 0;
    value.frequencyMilliHz = milliHz;
    formatMeasurement(Measurement::Frequency, value, false, out);
}

void drawSweepResults(Canvas &c, const Scope &scope) {
    const auto &results = scope.sweepResults();
    MenuPage{c};
    c.text(X + 12, Y + 12, "BODE RESULTS", 2, c.ink());
    const auto row = [&](int y, const char *label, BodeCrossing value, const char *unit) {
        char frequency[12];
        sweepFrequency(value.frequencyMilliHz, frequency);
        c.text(X + 12, Y + y, label, 1, c.muted());
        c.text(X + 127, Y + y, frequency, 1, c.ink());
        if (value.frequencyMilliHz && *unit) {
            Reading number;
            number.state = ReadingState::Number;
            number.counts = value.valueTenths;
            number.decimals = 1;
            char digits[14];
            numberText(number, digits, true);
            c.text(X + 191, Y + y, digits, 1, c.ink());
            c.text(X + 196 + width(digits, 1), Y + y, unit, 1, c.muted());
        }
    };
    row(40, results.notch ? "NOTCH" : "PEAK", results.center, "dB");
    row(56, "LOWER -3 dB", results.lower, "");
    row(72, "UPPER -3 dB", results.upper, "");
    row(88, "BANDWIDTH", {results.bandwidthMilliHz, 0}, "");
    row(104, "GAIN MARGIN", results.gainMargin, "dB");
    row(120, "PHASE MARGIN", results.phaseMargin, "DEG");
    keyFrame(c, 3, false, Blue);
    menuKeyLabel(c, keyX(3), "BACK", backInk());
}

void sweepValue(bool valid, int tenths, char (&text)[14]) {
    Reading numeric;
    numeric.decimals = 1;
    numeric.state = valid ? ReadingState::Number : ReadingState::Waiting;
    numeric.counts = tenths;
    numberText(numeric, text, true);
}

void drawSweepTable(Canvas &c, const Scope &scope) {
    constexpr const char *Status[] = {"NO HOLD", "NO CAL", "WAIT", "NO CH1", "SHORT", "ALIAS",
                                      "CLIPPED", "WEAK", "OK", "NO FRAME"};
    static_assert(std::size(Status) == unsigned(TransferStatus::NoFrame) + 1);
    constexpr unsigned Rows = Scope::SweepTableRows;
    const unsigned selected = scope.sweepSelectedCursor();
    const unsigned first = scope.sweepCursor(selected) / Rows * Rows;
    c.text(X + 12, Y + 42, "PT", 1, c.muted());
    c.text(X + 56, Y + 42, "FREQ", 1, c.muted());
    c.text(X + 125, Y + 42, "GAIN DB", 1, Green);
    c.text(X + 173, Y + 42, "DEG", 1, Blue);
    c.text(X + 218, Y + 42, "STATUS", 1, c.muted());
    for (unsigned i = first; i < std::min(first + Rows, scope.sweepMeasured()); ++i) {
        const auto &point = scope.sweepPoint(i);
        const int y = Y + 53 + int(i - first) * 11;
        if (i == scope.sweepCursor(selected)) c.box(X + 5, y - 1, ScopeColumns - 9, 9, c.selection(c.grid()));
        char index[5], frequency[12], gain[14], phase[14];
        *meterSessionDecimal(index, i + 1) = 0;
        sweepFrequency(point.frequencyMilliHz, frequency);
        sweepValue(point.gainValid, point.gainTenthsDb, gain);
        sweepValue(point.status == TransferStatus::Ready, point.phaseTenths, phase);
        c.text(X + 12, y, index, 1, c.ink());
        if (i == scope.sweepCursor(0)) c.text(X + 36, y, "A", 1, Yellow);
        if (i == scope.sweepCursor(1)) c.text(X + 45, y, "B", 1, SpectrumInk);
        c.text(X + 56, y, frequency, 1, c.ink());
        c.text(X + 125, y, gain, 1, Green);
        c.text(X + 173, y, phase, 1, Blue);
        c.text(X + 218, y, Status[unsigned(point.status)], 1, point.status == TransferStatus::Ready ? c.muted() : Yellow);
    }
}

void drawSweepGraphs(Canvas &c, const Scope &scope, Scope::SweepView view) {
    using View = Scope::SweepView;
    const unsigned measured = scope.sweepMeasured();
    constexpr int Left = X + 35, PlotWidth = Scope::SweepPlotWidth;
    constexpr uint16_t CursorInk[] = {Yellow, SpectrumInk};
    const auto graph = [&](bool phase, int top, int height, uint16_t ink) {
        c.outline(Left, top, PlotWidth + 1, height + 1, c.border());
        c.text(X + 6, top + height / 2 - 3, phase ? "DEG" : "dB", 1, ink);
        const int low = phase ? -1800 : scope.sweepMinimumGain(), high = phase ? 1800 : scope.sweepMaximumGain();
        c.box(Left + 1, top + high * height / (high - low), PlotWidth - 1, 1, c.grid());
        bool continued = false;
        int previousValue = 0;
        DialPoint previous{};
        for (unsigned i = 0; i < measured; ++i) {
            const auto &p = scope.sweepPoint(i);
            const bool valid = phase ? p.status == TransferStatus::Ready : p.gainValid;
            if (!valid) { continued = false; continue; }
            const int value = phase ? p.phaseTenths : p.gainTenthsDb;
            DialPoint dot{Left + p.plotColumn, top + (high - value) * height / (high - low)};
            if (continued && (!phase || std::abs(value - previousValue) <= 1800)) dialLine(c, previous, dot, ink);
            c.box(dot.x - 1, dot.y - 1, 3, 3, ink);
            previous = dot;
            previousValue = value;
            continued = true;
        }
        if (measured) {
            // Draw the selected cursor last when the two share a frequency.
            const unsigned selected = scope.sweepSelectedCursor();
            for (const unsigned cursor : {selected ^ 1, selected}) {
                const int x = Left + scope.sweepPoint(scope.sweepCursor(cursor)).plotColumn;
                for (int y = top; y <= top + height; y += 2) c.box(x, y, 1, 1, CursorInk[cursor]);
            }
        }
    };
    if (view == View::Both) {
        graph(false, Y + 42, 27, Green);
        graph(true, Y + 74, 27, Blue);
    } else graph(view == View::Phase, Y + 42, 59, view == View::Phase ? Blue : Green);
    if (measured) {
        const auto &a = scope.sweepPoint(scope.sweepCursor(0)), &b = scope.sweepPoint(scope.sweepCursor(1));
        const auto row = [&](int y, const char *label, uint16_t labelInk, const char *hz,
                             bool hasGain, int gain, bool hasPhase, int phase) {
            char gainText[14], phaseText[14];
            sweepValue(hasGain, gain, gainText);
            sweepValue(hasPhase, phase, phaseText);
            c.text(X + 12, y, label, 1, labelInk);
            char aligned[15];
            c.text(X + 43, y, withSignCell(hz, aligned), 1, c.ink());
            c.text(X + 119, y, gainText, 1, Green);
            c.text(X + 189, y, phaseText, 1, Blue);
        };
        const auto pointRow = [&](unsigned cursor, const BodePoint &p) {
            char hz[12];
            sweepFrequency(p.frequencyMilliHz, hz);
            const int y = Y + 107 + 11 * int(cursor);
            if (scope.sweepSelectedCursor() == cursor) c.box(X + 6, y, 2, 7, CursorInk[cursor]);
            row(y, cursor ? "B" : "A", CursorInk[cursor], hz, p.gainValid, p.gainTenthsDb,
                p.status == TransferStatus::Ready, p.phaseTenths);
        };
        pointRow(0, a);
        pointRow(1, b);
        const auto delta = bodeDelta(a, b);
        char hz[14];
        if (!delta.frequencyValid) std::strcpy(hz, "--");
        else if (!delta.frequencyMilliHz) std::strcpy(hz, "0Hz");
        else {
            char magnitude[12];
            sweepFrequency(uint64_t(delta.frequencyMilliHz < 0 ? -delta.frequencyMilliHz : delta.frequencyMilliHz), magnitude);
            const bool negative = delta.frequencyMilliHz < 0;
            if (negative) hz[0] = '-';
            std::strcpy(hz + unsigned(negative), magnitude);
        }
        row(Y + 129, "B-A", c.muted(), hz, delta.gainValid, delta.gainTenthsDb, delta.phaseValid, delta.phaseTenths);
    }
}

void drawSweep(Canvas &c, const Scope &scope) {
    using State = Scope::SweepState;
    constexpr const char *Messages[] = {"", "STARTING", "SETTLING", "CAPTURING", "MEASURING", "DONE",
                                        "CANCELLED", "NEED CALIBRATED HOLD", "GENERATOR UNAVAILABLE", "CAPTURE FAILED",
                                        "WAITING FOR TONE", "GENERATOR FAILED"};
    static_assert(sizeof Messages / sizeof *Messages == unsigned(State::GeneratorFault) + 1);
    const auto state = scope.sweepState();
    const bool running = scope.sweepRunning();
    const bool editing = scope.sweepEditing();
    const unsigned measured = scope.sweepMeasured();
    using View = Scope::SweepView;
    const auto view = !editing && !running ? scope.sweepView() : View::Both;
    constexpr const char *Titles[] = {"BODE SWEEP", "BODE GAIN", "BODE PHASE", "BODE TABLE"};
    static_assert(std::size(Titles) == unsigned(View::Count));
    using Export = Scope::ExportStatus;
    const auto exportStatus = scope.exportStatus();
    const bool exporting = exportStatus == Export::Requested || exportStatus == Export::Sending ||
                           exportStatus == Export::Finalizing;
    if (editing) MenuPage{c};
    else c.outline(X, Y, ScopeColumns + 1, Scope::PlotRows + 1, c.border());
    c.text(X + 12, Y + 9, editing ? "BODE SETUP" : Titles[unsigned(view)], 2, c.ink());
    const char *status = Messages[unsigned(state)];
    if (!running && measured && (state == scope.sweepLastState() || exportStatus != Export::Idle)) {
        status = csvExportHint(scope);
        if (exportStatus == Export::Idle && state != State::Done)
            status = state == State::Cancelled ? "CANCELLED  REL/RANGE" : "PARTIAL  REL/RANGE";
    }
    c.text(X + 141, Y + 13, status, 1,
           csvExportError(exportStatus) ? Yellow : running || exporting || state == State::Done ? Green : Yellow);
    char lo[12], hi[12];
    sweepFrequency(scope.sweepStartMilliHz(), lo);
    sweepFrequency(scope.sweepStopMilliHz(), hi);
    using Setting = Scope::SweepSetting;
    const auto settingInk = [&](Setting setting) { return editing && scope.sweepSetting() == setting ? c.selection(Green) : c.muted(); };
    c.text(X + 12, Y + 29, "START", 1, settingInk(Setting::Start));
    c.text(X + 50, Y + 29, lo, 1, c.ink());
    c.text(X + 112, Y + 29, scope.sweepStopAtLimit() ? "LIMIT" : "STOP", 1, settingInk(Setting::Stop));
    c.text(X + 145, Y + 29, hi, 1, c.ink());
    c.text(X + 214, Y + 29, "AVG", 1, settingInk(Setting::Average));
    char averages[5];
    *meterSessionDecimal(averages, scope.sweepAverages()) = 0;
    c.text(X + 239, Y + 29, averages, 1, c.ink());
    if (editing) {
        constexpr const char *Drives[] = {"FROM GEN", "FACTORY", "LOW", "HIGH", "CUSTOM"};
        const auto &sweep = scope.sweepSettings();
        const auto number = [&](int x, int y, unsigned value) {
            char text[6];
            *meterSessionDecimal(text, value) = 0;
            c.text(X + x, y, text, 1, c.ink());
        };
        {
            constexpr int Row = Y + 41;
            const auto stripe = c.settingsStripe(1, X + 1, Row - 2, ScopeColumns - 1, 12);
            c.text(X + 12, Row, "DRIVE", 1, settingInk(Setting::Drive));
            c.text(X + 45, Row, Drives[unsigned(sweep.drive)], 1, c.ink());
            if (sweep.drive == ScopePreferences::Sweep::Drive::Custom) {
                c.text(X + 104, Row, "LO", 1, settingInk(Setting::Low));
                number(121, Row, sweep.low);
                c.text(X + 149, Row, "HI", 1, settingInk(Setting::High));
                number(166, Row, sweep.high);
            }
            c.text(X + 197, Row, "WAIT MS", 1, settingInk(Setting::Settle));
            number(242, Row, scope.sweepSettleMs());
        }
        constexpr int GridRow = Y + 53;
        c.text(X + 12, GridRow, "GRID", 1, settingInk(Setting::Density));
        if (scope.sweepPointsPerDecade()) {
            number(45, GridRow, scope.sweepPointsPerDecade());
            c.text(X + 64, GridRow, "PTS/DEC", 1, c.ink());
        } else c.text(X + 45, GridRow, "1-2-5", 1, c.ink());
        number(128, GridRow, scope.sweepSize());
        c.text(X + 152, GridRow, "POINTS", 1, c.muted());
        if (scope.generatorSweep()) {
            c.text(X + 12, Y + 77, "GEN OUT AND CH1 AT CIRCUIT INPUT", 1, helpInk());
            c.text(X + 12, Y + 90, "CH2 AT CIRCUIT OUTPUT", 1, helpInk());
            c.text(X + 12, Y + 107, "HOLD BOTH SCOPE INPUTS BEFORE START.", 1, c.muted());
        }
    }

    if (!editing) {
        if (view == View::Table) drawSweepTable(c, scope);
        else drawSweepGraphs(c, scope, view);
    }
    if (measured && !running && !editing) {
        const auto marker = scope.sweepCursorMarker();
        const bool phaseMarker = marker >= BodeMarker::PhaseZero;
        const bool showMarker = marker != BodeMarker::None && view != View::Table &&
                                !(view == View::Gain && phaseMarker) && !(view == View::Phase && !phaseMarker);
        if (showMarker) {
            constexpr const char *Names[] = {"", "PEAK", "LOW -3DB", "HIGH -3DB", "PHASE 0", "PHASE 180"};
            static_assert(std::size(Names) == unsigned(BodeMarker::Count));
            const auto &results = scope.sweepResults();
            const char *name = marker == BodeMarker::Center && results.notch ? "NOTCH" : Names[unsigned(marker)];
            char frequency[12];
            sweepFrequency(results.marker(marker).frequencyMilliHz, frequency);
            c.text(X + 6, Bottom + 3, name, 1, c.muted());
            c.text(X + 11 + width(name, 1), Bottom + 3, frequency, 1, c.ink());
        }
    }
    const char *actions[] = {exporting ? "" : running ? "CANCEL" : "START",
                             running || exporting ? "" : !measured ? "ONE TONE" : editing ? "LAST RUN" : "RESULTS",
                             running || exporting ? "" : "EDIT", "BACK"};
    for (unsigned i = 0; i < 4; ++i) {
        const int x = keyX(i);
        keyFrame(c, i, i == 0 && running, Green);
        menuKeyLabel(c, x, actions[i], c.ink());
    }
}

const char *transferMessage(TransferStatus status) {
    constexpr const char *Messages[] = {"HOLD BOTH CHANNELS FIRST", "BOTH CHANNELS NEED VOLT CAL",
                                        "MEASURING", "NO CH1 REFERENCE TONE", "CAPTURE MORE PERIODS",
                                        "USE A FASTER TIMEBASE", "INPUT CLIPPED", "CH2 TONE TOO WEAK", "", "NO CAPTURE"};
    static_assert(std::size(Messages) == unsigned(TransferStatus::NoFrame) + 1);
    return Messages[unsigned(status)];
}

void impedanceText(char (&text)[16], double value, bool inductance) {
    std::strcpy(text, "--");
    if (!(value >= 0 && value < 1e9)) return;
    const char *suffix = inductance ? " H" : " @";
    if (inductance && value < 1e-6) { value *= 1e9; suffix = " nH"; }
    else if (inductance && value < .001) { value *= 1e6; suffix = " uH"; }
    else if (value < 1) { value *= 1000; suffix = inductance ? " mH" : " m@"; }
    else if (!inductance && value >= 1000) { value /= 1000; suffix = " k@"; }
    const uint8_t decimals = value >= 100 ? 0 : value >= 10 ? 1 : 2;
    constexpr int Factor[]{1, 10, 100};
    Reading reading;
    reading.state = ReadingState::Number;
    reading.decimals = decimals;
    reading.counts = int32_t(value * Factor[decimals] + .5);
    char number[14];
    numberText(reading, number);
    std::strcpy(text, number);
    std::strcat(text, suffix);
}

void drawImpedance(Canvas &c, const Scope &scope) {
    const auto &point = scope.transferPoint();
    const auto result = scope.impedanceResult();
    char reference[16], esr[16], inductance[16], frequency[12];
    impedanceText(reference, scope.impedanceReferenceMilliohms() / 1000.0, false);
    impedanceText(esr, result.valid ? result.esrOhms : -1, false);
    impedanceText(inductance, result.valid && result.inductanceHenries > 0 ? result.inductanceHenries : -1, true);
    WaveformMeasurements tone;
    tone.timed = tone.valid = point.frequencyMilliHz != 0;
    tone.frequencyMilliHz = point.frequencyMilliHz;
    formatMeasurement(Measurement::Frequency, tone, false, frequency);
    MenuPage{c};
    c.text(25, 52, "REF RESISTOR", 1, c.muted());
    c.text(103, 52, reference, 1, c.ink());
    c.text(178, 52, "TEST FREQ", 1, c.muted());
    c.text(298 - width(frequency, 1), 52, frequency, 1, c.ink());
    const auto row = [&](int y, const char *label, const char *reading) {
        c.menuText(25, y, label, c.muted());
        c.text(146, y - 2, reading, 2, c.ink());
    };
    row(83, "INDUCTANCE", inductance);
    row(111, "ESR", esr);
    const char *message = point.status == TransferStatus::NoReference ? "NO GENERATOR TONE" :
                          point.status == TransferStatus::WeakOutput ? "PART SIGNAL TOO WEAK" :
                          point.status != TransferStatus::Ready ? transferMessage(point.status) :
                          !result.valid ? "REF DROP TOO SMALL. USE A LARGER RESISTOR." :
                          result.esrOhms < 0 ? "VERIFY FIXTURE AND CHANNEL MATCH." : "";
    c.text(25, 143, message, 1, point.status == TransferStatus::Measuring ? Green : Yellow);
    setupHelp(c, "GEN > REF RESISTOR > PART > GND.",
              scope.swapChannels() ? "CH2 AT GEN. CH1 AT PART." : "CH1 AT GEN. CH2 AT PART.");
}

void drawImpedanceGraph(Canvas &c, const Scope &scope) {
    using Graph = Scope::ImpedanceGraph;
    const unsigned count = scope.impedanceMeasured();
    if (!count) return;
    ImpedanceResult points[ScopePreferences::Sweep::Slots];
    double maxInductance = 0, maxEsr = -1;
    for (unsigned i = 0; i < count; ++i) {
        points[i] = scope.impedanceResult(i);
        if (!points[i].valid) continue;
        maxInductance = std::max(maxInductance, points[i].inductanceHenries);
        maxEsr = std::max(maxEsr, points[i].esrOhms);
    }
    const auto graph = scope.impedanceGraph();
    const bool showL = graph == Graph::Inductance || (graph == Graph::Both && maxInductance > 0);
    const bool showEsr = graph == Graph::Esr || (graph == Graph::Both && (maxEsr >= 0 || !showL));
    constexpr int Left = 156, Right = 295, Top = 164, Bottom = 198;
    c.box(Left, Top, 1, Bottom - Top + 1, c.border());
    c.box(Left, Bottom, Right - Left + 1, 1, c.border());

    const auto start = scope.impedanceResultNominalHz(0), stop = scope.impedanceResultNominalHz(count - 1);
    const auto span = start == stop ? 0.0 : bodeLogRatio(stop, start);
    const auto xAt = [&](unsigned frequency) {
        return span == 0 ? (Left + Right) / 2 : Left + 3 + int(bodeLogRatio(frequency, start) * (Right - Left - 6) / span);
    };
    if (count > 1) {
        const int selectedX = xAt(scope.impedanceResultNominalHz(scope.impedanceResultIndex()));
        for (int y = Top; y < Bottom; y += 3) c.box(selectedX, y, 1, 1, c.muted());
    }
    char low[12], high[12];
    sweepFrequency(uint64_t(start) * 1000, low);
    sweepFrequency(uint64_t(stop) * 1000, high);
    c.text(Left, 202, low, 1, c.muted());
    if (start != stop) c.text(Right - width(high, 1), 202, high, 1, c.muted());
    constexpr const char *ScaleLabel = "MAX";
    c.text((Left + Right - width(ScaleLabel, 1)) / 2, 153, ScaleLabel, 1, c.muted());
    const auto drawSeries = [&](bool inductance, double maximum, uint16_t ink) {
        char scale[16];
        impedanceText(scale, maximum, inductance);
        const int scaleWidth = width(scale, 1);
        c.text(inductance ? Left : Right - scaleWidth, 153, scale, 1, ink);

        DialPoint previous{};
        unsigned previousOrdinal = 0;
        bool connected = false;
        for (unsigned i = 0; i < count; ++i) {
            const auto &result = points[i];
            const auto ordinal = scope.impedanceResultOrdinal(i);
            const auto value = inductance ? result.inductanceHenries : result.esrOhms;
            if (!result.valid || value < 0 || (inductance && value == 0)) {
                connected = false;
                continue;
            }
            const int height = maximum > 0 ? int(value / maximum * (Bottom - Top - 6)) : 0;
            const DialPoint p{xAt(scope.impedanceResultNominalHz(i)), Bottom - 3 - height};
            if (connected && ordinal == previousOrdinal + 1) dialLine(c, previous, p, ink);
            const int radius = (inductance ? 1 : 2) + int(i == scope.impedanceResultIndex());
            const int size = 2 * radius + 1;
            if (inductance) c.box(p.x - radius, p.y - radius, size, size, ink);
            else c.outline(p.x - radius, p.y - radius, size, size, ink);
            previous = p;
            previousOrdinal = ordinal;
            connected = true;
        }
    };
    if (showL) drawSeries(true, maxInductance > 0 ? maxInductance : -1, Cyan);
    if (showEsr) drawSeries(false, maxEsr, Yellow);
}

void referenceOhms(char *text, uint32_t milliohms) {
    *meterSessionDecimal(text, milliohms, 3) = 0;
}

void drawImpedanceReferences(Canvas &c, const Scope &scope) {
    using Profiles = ImpedanceReferenceProfiles;
    const auto &refs = scope.impedanceReferenceProfiles();
    const auto row = scope.impedanceReferenceRow();
    if (scope.impedanceReferenceEditor()) {
        char title[20] = "REF PROFILE ";
        *meterSessionDecimal(title + 12, row + 1) = 0;
        drawMenuPage(c, title, {{"DIGIT", HelpIcon::Horizontal}, {"EDIT", HelpIcon::Vertical}}, {{"[MENU] SAVE"}});
        c.menuText(24, 58, "RESISTANCE IN OHMS", c.ink());
        auto value = scope.impedanceReferenceDraft();
        const auto selected = scope.impedanceReferenceDigit();
        for (unsigned digit = 0; digit < 9; ++digit) {
            const char number[]{char('0' + value % 10), 0};
            const int x = 243 - 21 * int(digit) - (digit >= 3 ? 10 : 0);
            if (digit == selected) c.filledLabel(x, 103, 20, 29, number, highlightInk(), 2);
            else c.text(x + 2, 110, number, 2, defaultInk());
            value /= 10;
        }
        c.text(191, 110, ".", 2, c.ink());
        c.text(271, 110, "@", 2, c.ink());
        setupHelp(c, "ENTER THE MEASURED RESISTANCE.", "SAVING ALSO SELECTS THIS PROFILE.", "CANCEL");
        return;
    }
    if (scope.impedanceReferencePresets()) {
        SettingsPage list(c, "REF PRESETS", Profiles::PresetCount, row, SettingAction::Apply);
        for (unsigned i = list.first; i < list.end; ++i) {
            char value[16];
            impedanceText(value, Profiles::presetValue(i) / 1000.0, false);
            list.row(i, value, !refs.selected && refs.preset == i ? "ACTIVE" : nullptr);
        }
        list.describe("CHOOSE A STANDARD REFERENCE RESISTANCE.");
        return;
    }
    SettingsPage list(c, "REF RESISTOR", Profiles::Count + 1, row, SettingAction::Apply);
    for (unsigned i = 0; i < Profiles::Count; ++i) {
        char label[20] = "PROFILE ", value[16];
        *meterSessionDecimal(label + 8, i + 1) = 0;
        if (refs.selected == i + 1) std::strcat(label, " ACTIVE");
        if (refs.milliohms[i]) referenceOhms(value, refs.milliohms[i]);
        else std::strcpy(value, "EMPTY");
        list.row(i, label, value);
    }
    list.row(Profiles::Count, "PRESET VALUES");
    if (row == Profiles::Count) list.describe("OPEN THE STANDARD RESISTANCE LIST.");
    else if (refs.milliohms[row]) list.describe("VALUES IN OHMS.", "[F2] EDIT THIS PROFILE.");
    else list.describe("PRESS MENU TO ENTER A RESISTANCE.");
}

void drawImpedanceMode(Canvas &c, const Scope &scope) {
    using Field = Scope::ImpedanceSetting;
    using State = Scope::SweepState;
    const auto source = scope.impedanceSource();
    if (scope.impedanceReferencePicker() || scope.impedanceReferencePresets() || scope.impedanceReferenceEditor()) {
        drawImpedanceReferences(c, scope);
        return;
    }
    if (scope.impedanceWiring()) {
        if (scope.impedanceCalibrationHelp()) {
            drawPanelHeader(c, "PROBE CAL HOW-TO", {{"PAGE", HelpIcon::Horizontal}});
            MenuPage{c};
            c.menuText(24, 53, "1  MEASURE THE PART FIRST", c.ink());
            c.text(24, 70, "THIS FINDS THE INPUT RANGES TO CALIBRATE.", 1, c.muted());
            c.menuText(24, 90, "2  REMOVE THE TEST FIXTURE", c.ink());
            c.text(24, 107, "BOTH TIPS TO GEN OUT. BOTH GROUNDS TO GEN GND.", 1, c.muted());
            c.menuText(24, 127, "3  CALIBRATE PROBES", c.ink());
            c.text(24, 144, "OPEN ADVANCED, CHOOSE CALIBRATE PROBES,", 1, c.muted());
            c.text(24, 155, "PRESS MENU TO CALIBRATE DAC AND PWM.", 1, c.muted());
            c.menuText(24, 175, "4  RECONNECT AND MEASURE", c.ink());
            c.text(24, 192, "KEEP THE SAME PROBES AND ATTENUATION.", 1, c.muted());
            setupHelp(c, "CAL APPLIES TO MATCHING FREQUENCIES AND RANGES.", "CALIBRATION LASTS UNTIL POWER OFF.");
            return;
        }
        const bool sourceIsCh2 = source < 2 && scope.displayChannel(source);
        drawPanelHeader(c, "WIRING HOW-TO", {{"PAGE", HelpIcon::Horizontal}});
        MenuPage{c};
        c.text(24, 52, "GEN OUT > REF RESISTOR > PART > GEN GND", 1, c.ink());
        c.menuText(24, 77, sourceIsCh2 ? "CH2 TIP" : "CH1 TIP", c.muted());
        c.text(130, 79, "AT GEN OUT", 1, c.ink());
        c.menuText(24, 98, sourceIsCh2 ? "CH1 TIP" : "CH2 TIP", c.muted());
        c.text(130, 100, "BETWEEN RESISTOR AND PART", 1, c.ink());
        c.menuText(24, 119, "BOTH GROUNDS", c.muted());
        c.text(151, 121, "AT GEN GND", 1, c.ink());
        c.text(24, 137, "TEST OUT OF CIRCUIT. DISCHARGE CAPS.", 1, c.ink());
        c.menuText(24, 151, "CHOOSING THE RESISTOR", c.muted());
        c.text(24, 166, "START AT 10 K@ WITH THE BUILT-IN GEN.", 1, c.ink());
        c.text(24, 177, "AIM NEAR PART IMPEDANCE AT THE TEST FREQ.", 1, c.ink());
        c.text(24, 188, "WEAK COIL TONE? TRY A HIGHER FREQ.", 1, c.ink());
        c.text(24, 199, "SMALL REF DROP? TRY A LARGER RESISTOR.", 1, c.ink());
        setupHelp(c, "PRESS RIGHT FOR PROBE CALIBRATION.", "MATCH BOTH PROBE RATIOS.");
        return;
    }
    if (scope.impedanceCalibrating()) {
        const auto state = scope.sweepState();
        const bool running = scope.sweepRunning();
        const bool finished = state == State::Done;
        const auto sinePoints = scope.impedanceCalibrationCount(false), pwmPoints = scope.impedanceCalibrationCount(true);
        drawPanelHeader(c, "CALIBRATE PROBES", {},
                        {{running ? "[MENU] STOP" : finished ? "[MENU] RERUN" : "[MENU] RUN"}});
        MenuPage{c};
        const auto countLabel = [&](int y, const char *mode, unsigned count) {
            char status[24];
            auto *number = std::strcpy(status, mode) + std::strlen(mode);
            std::strcpy(meterSessionDecimal(number, count), count == 1 ? " POINT" : " POINTS");
            c.menuText(24, y, status, c.ink());
        };
        if (finished && (sinePoints || pwmPoints)) {
            c.filledLabel(24, 53, 272, 28, "CALIBRATION DONE", Green, 2);
            countLabel(93, "DAC SINE  ", sinePoints);
            countLabel(112, "PWM       ", pwmPoints);
            c.menuText(24, 145, "RECONNECT THE TEST FIXTURE", c.ink());
            setupHelp(c, "BACK TO IMPEDANCE, THEN SELECT MEASURE.");
            return;
        }
        c.menuText(24, 53, "BOTH TIPS TO GEN OUT", c.ink());
        c.menuText(24, 75, "BOTH GROUNDS TO GEN GND", c.ink());
        c.text(24, 98, "DISCONNECT THE REFERENCE RESISTOR AND PART.", 1, c.muted());
        c.text(24, 112, "KEEP BOTH PROBES AT THEIR TEST ATTENUATION.", 1, c.muted());
        if (running) {
            c.menuText(24, 148, scope.impedanceCalibrationPwm() ? "CALIBRATING PWM" : "CALIBRATING DAC SINE", highlightInk());
        } else if (finished) {
            c.filledLabel(24, 142, 272, 24, "NO POINTS CALIBRATED", Yellow, 2);
        }
        if (running) setupHelp(c, "CALIBRATING GAIN AND PHASE. [MENU] STOPS.");
        else if (finished) setupHelp(c, "CHECK BOTH PROBES ARE ON GEN OUT.", "[MENU] RERUNS CALIBRATION.");
        else if (state == State::Cancelled) setupHelp(c, "CALIBRATION CANCELED.");
        else if (state == State::NeedsInputs) setupHelp(c, "BOTH INPUTS NEED VOLTAGE CALIBRATION.");
        else if (state == State::JackBusy || state == State::GeneratorFault) setupHelp(c, "GENERATOR OUTPUT UNAVAILABLE.");
        else if (state == State::CaptureFault) setupHelp(c, "SCOPE CAPTURE FAILED. [MENU] RETRIES.", scope.inputFaultText());
        else setupHelp(c, "CALIBRATES DAC SINE AND PWM IN ONE RUN.", "USES THE CURRENT SWEEP FREQUENCIES.");
        return;
    }
    if (scope.impedanceAdvanced()) {
        constexpr unsigned First = unsigned(Field::Excitation);
        const auto field = scope.impedanceSetting();
        char drive[8], average[8];
        SettingsPage list(c, "IMPEDANCE ADVANCED", unsigned(Field::Count) - First, unsigned(field) - First,
                          field == Field::Calibrate ? SettingAction::MenuOpen : SettingAction::Edit);
        std::strcpy(meterSessionDecimal(drive, scope.impedanceDrive()), "%");
        *meterSessionDecimal(average, scope.impedanceAverages()) = 0;
        const auto *sourceLabel = source == 2 ? "AUTO" : scope.displayChannel(source) ? "CH2" : "CH1";
        // The value column uses the same width as settings switches.
        constexpr const char *Graphs[]{"BOTH", "L", "ESR"};
        list.row(unsigned(Field::Excitation) - First, "EXCITATION", scope.impedancePwm() ? "PWM" : "DAC SINE");
        list.row(unsigned(Field::Drive) - First, "SINE DRIVE", scope.impedancePwm() ? "--" : scope.impedanceDrive() ? drive : "AUTO", !scope.impedancePwm());
        list.row(unsigned(Field::Average) - First, "AVERAGES", average);
        list.row(unsigned(Field::Source) - First, "SOURCE INPUT", sourceLabel);
        list.row(unsigned(Field::Graph) - First, "GRAPH", Graphs[unsigned(scope.impedanceGraph())]);
        list.row(unsigned(Field::Calibrate) - First, "CALIBRATE PROBES");
        switch (field) {
        case Field::Excitation:
            if (scope.impedancePwm()) list.describe("PWM USES A 50% SQUARE WAVE.", "SWEEPS ALSO MEASURE ODD HARMONICS.");
            else list.describe("DAC USES A SINE AT EACH FREQUENCY.", "DAC AND PWM HAVE SEPARATE PROBE CAL.");
            break;
        case Field::Drive:
            if (scope.impedancePwm()) list.describe("PWM USES A FIXED 50% DUTY CYCLE.");
            else list.describe("AUTO RAISES DRIVE FOR A WEAK TONE.", "LOWER DRIVE IF THE WAVEFORM CLIPS.");
            break;
        case Field::Average: list.describe("CAPTURES TO AVERAGE AT EACH FREQUENCY."); break;
        case Field::Source: list.describe("CHOOSE THE INPUT AT GEN OUT.", "AUTO USES THE LARGER TONE."); break;
        case Field::Calibrate: list.describe("CALIBRATES DAC SINE AND PWM IN ONE RUN.",
                                           "SEE WIRING HOW-TO FOR THE STEPS."); break;
        default: list.describe("L PLOTS INDUCTANCE. ESR PLOTS RESISTANCE.",
                               "BOTH SHOWS EACH TRACE WITH ITS OWN SCALE."); break;
        }
        return;
    }
    const bool running = scope.sweepRunning();
    const auto field = scope.impedanceSetting();
    constexpr SettingsListLayout Rows{unsigned(Field::Excitation), 8, 15};
    char resultSummary[32];
    const bool opens = field == Field::Measure || field == Field::Wiring || field == Field::Advanced || field == Field::Reference;
    SettingsPage list(c, "IMPEDANCE", unsigned(Field::Excitation), unsigned(field),
                      opens ? SettingAction::MenuOpen : SettingAction::Edit, Rows);
    char reference[16], start[12], stop[12], frequency[12], esr[16], inductance[16];
    const auto profile = scope.impedanceReferenceProfiles().selected;
    const auto remoteReference = scope.impedanceRemoteReferenceMilliohms();
    if (remoteReference && (scope.sweepRunning() || field == Field::Result)) {
        impedanceText(reference, remoteReference / 1000.0, false);
    } else if (profile) {
        char exact[12];
        referenceOhms(exact, scope.impedanceReferenceMilliohms());
        if (std::strlen(exact) <= 8) {
            reference[0] = 'P';
            reference[1] = char('0' + profile);
            reference[2] = ' ';
            std::strcpy(reference + 3, exact);
        } else {
            std::strcpy(reference, "PROFILE ");
            *meterSessionDecimal(reference + 8, profile) = 0;
        }
    } else impedanceText(reference, scope.impedanceReferenceMilliohms() / 1000.0, false);
    const auto hz = [](char (&text)[12], unsigned value) {
        if (!value) {
            std::strcpy(text, "--");
        } else if (value >= 1000) {
            std::strcpy(meterSessionDecimal(text, value / 100, 1), " kHz");
        } else {
            std::strcpy(meterSessionDecimal(text, value), " Hz");
        }
    };
    hz(start, scope.impedanceStartHz());
    hz(stop, scope.impedanceStopHz());
    hz(frequency, scope.impedanceResultFrequency());
    list.row(unsigned(Field::Wiring), "WIRING HOW-TO", nullptr, !running);
    list.row(unsigned(Field::Reference), "REF RESISTOR", reference, !running);
    list.row(unsigned(Field::Frequency), "START FREQ", start, !running);
    list.row(unsigned(Field::SweepTo), "SWEEP TO", scope.impedanceStopHz() ? stop : "OFF", !running);
    const auto resultSource = scope.impedanceResultSource();
    list.row(unsigned(Field::Advanced), "ADVANCED", nullptr, !running);
    list.row(unsigned(Field::Measure), running ? "STOP" : "MEASURE");
    list.row(unsigned(Field::Result), "READING AT", frequency, scope.impedanceMeasured() && !running);

    const auto result = scope.impedanceResult();
    impedanceText(esr, result.valid ? result.esrOhms : -1, false);
    impedanceText(inductance, result.valid && result.inductanceHenries > 0 ? result.inductanceHenries : -1, true);
    const auto part = !running && result.valid
        ? preferredInductor(result.inductanceHenries) : PreferredPart{};
    c.box(25, 147, 270, 1, c.border());
    const auto reading = [&](int y, const char *label, const char *value, uint16_t ink) {
        c.text(26, y, label, 1, ink);
        c.text(26, y + 9, value, width(value, 2) <= 118 ? 2 : 1, c.ink());
    };
    if (part.significand) {
        c.text(26, 155, "ESR", 1, Yellow);
        c.text(26, 172, "L", 1, Cyan);
        const auto resultValue = [&](int y, const char *value) {
            if (std::strlen(value) <= 10) c.menuText(52, y, value, c.ink());
            else c.text(52, y + 2, value, 1, c.ink());
        };
        resultValue(153, esr);
        resultValue(170, inductance);
        drawPreferredPart(c, part, ComponentKind::Inductor, 26, 186, c.ink());
    } else {
        reading(153, "ESR", esr, Yellow);
        reading(182, "INDUCTANCE", inductance, Cyan);
    }
    drawImpedanceGraph(c, scope);

    const auto state = scope.sweepState();
    if (running) list.describe("MEASURING. [MENU] STOPS.");
    else if (state == State::NeedsInputs) list.describe("BOTH INPUTS NEED VOLTAGE CALIBRATION.");
    else if (state == State::JackBusy || state == State::GeneratorFault) list.describe("GENERATOR OUTPUT UNAVAILABLE.");
    else if (state == State::CaptureFault) list.describe("SCOPE CAPTURE FAILED.", scope.inputFaultText());
    else switch (field) {
    case Field::Wiring: list.describe("[MENU] SHOWS WHERE TO CONNECT THE PROBES."); break;
    case Field::Reference: list.describe("[MENU] OPENS PROFILES AND PRESET VALUES.", "ARROWS QUICKLY CHANGE THE PRESET."); break;
    case Field::Frequency: list.describe("SET THE TEST OR SWEEP START FREQUENCY."); break;
    case Field::SweepTo: list.describe("RIGHT SETS THE SWEEP END. OFF USES ONE TONE."); break;
    case Field::Advanced: list.describe("SET SINE DRIVE, AVERAGES, SOURCE INPUT, AND GRAPH."); break;
    case Field::Result:
        if (!scope.impedanceMeasured() && state != State::Done) list.describe("SELECT MEASURE TO TAKE A READING.");
        else if (scope.impedanceResultStatus() == TransferStatus::NoReference) list.describe("NO SOURCE TONE.");
        else if (scope.impedanceResultStatus() == TransferStatus::WeakOutput)
            list.describe("PART SIGNAL TOO WEAK.", !scope.impedancePwm() && scope.impedanceDrive() && scope.impedanceDrive() < 100 ? "TRY AUTO OR HIGHER SINE DRIVE." : "CHECK PROBE AND REFERENCE RESISTOR.");
        else if (scope.impedanceResultStatus() != TransferStatus::Ready) list.describe("NO USABLE RESULTS.", transferMessage(scope.impedanceResultStatus()));
        else if (!result.valid) list.describe("NO USABLE RESULTS.", "CHECK WIRING AND REF RESISTOR.");
        else if (result.esrOhms < 0) list.describe("CHECK CHANNEL ORDER AND PROBE MATCH.");
        else if (scope.impedanceSkipped()) {
            auto *next = meterSessionDecimal(resultSummary, scope.impedanceMeasured());
            constexpr char Separator[] = " VALID / ";
            std::strcpy(next, Separator);
            next += sizeof Separator - 1;
            std::strcpy(meterSessionDecimal(next, scope.impedanceSkipped()), " SKIPPED.");
            list.describe("LEFT/RIGHT BROWSES RESULTS.", resultSummary);
        }
        else list.describe("LEFT/RIGHT BROWSES THE MEASURED FREQUENCIES.",
                           resultSource < 2 && scope.displayChannel(resultSource) ? "SOURCE: CH2." : "SOURCE: CH1.");
        break;
    default:
        list.describe(scope.impedancePwm() ? "PWM SQUARE. [MENU] STARTS THE TEST." : "[MENU] STARTS THE TEST.", "SEE WIRING HOW-TO FOR HOOKUP.");
        break;
    }
}

void drawTransfer(Canvas &c, const Scope &scope) {
    if (scope.sweepResultsPage()) {
        drawSweepResults(c, scope);
        return;
    }
    if (scope.sweepPage()) {
        drawSweep(c, scope);
        return;
    }
    if (scope.impedancePanel()) {
        drawImpedance(c, scope);
        return;
    }
    using Status = TransferStatus;
    const auto &point = scope.transferPoint();
    MenuPage{c};
    c.text(X + 12, Y + 12, "TRANSFER CH2 / CH1", 2, c.ink());
    c.text(X + 12, Y + 39, transferMessage(point.status), 1,
           point.status == Status::Measuring ? Green : Yellow);
    char frequency[12];
    WaveformMeasurements value;
    value.timed = value.valid = point.frequencyMilliHz != 0;
    value.frequencyMilliHz = point.frequencyMilliHz;
    formatMeasurement(Measurement::Frequency, value, false, frequency);
    const auto row = [&](int y, const char *label, const char *number, const char *unit) {
        c.text(X + 12, Y + y, label, 1, c.muted());
        c.text(X + 140, Y + y, number, 1, c.ink());
        if (*unit) c.text(X + 145 + width(number, 1), Y + y, unit, 1, c.muted());
    };
    row(65, "FREQUENCY", frequency, "");
    Reading reading;
    reading.decimals = 1;
    reading.state = point.gainValid ? ReadingState::Number : ReadingState::Waiting;
    reading.counts = point.gainTenthsDb;
    char number[14];
    numberText(reading, number, true);
    row(84, "GAIN", number, "dB");
    reading.state = point.status == Status::Ready ? ReadingState::Number : ReadingState::Waiting;
    reading.counts = point.phaseTenths;
    numberText(reading, number, true);
    row(103, "PHASE", number, "DEG");
    if (!scope.panelChild()) {
        keyFrame(c, 1, false, Green);
        menuKeyLabel(c, keyX(1), "SWEEP", c.ink());
    }
    keyFrame(c, 3, false, Blue);
    menuKeyLabel(c, keyX(3), "BACK", backInk());
}

// Negative values distinguish a fresh trigger from waiting with no capture.
constexpr int FreshNormalTrace = -1, NoNormalTrace = -2;

ScopeCaptureBadge scopeCaptureBadge(const Scope &scope, int normalTraceAge) {
    using Badge = ScopeCaptureBadge;
    using Input = Scope::Input;
    using Mode = Scope::TriggerMode;
    const auto input = scope.input();
    if (input == Input::Fault || input == Input::Starting || (input == Input::Off && !scope.count()) ||
        scope.autoSetup() != Scope::AutoSetup::Idle || scope.demo()) return Badge::None;
    if (!scope.running()) return Badge::Hold;
    if (scope.rolling()) return Badge::Roll;
    if (scope.triggerMode() == Mode::Single) return Badge::Wait;
    if (scope.triggerMode() == Mode::Normal)
        return normalTraceAge == FreshNormalTrace ? Badge::Triggered : Badge::Wait;
    if (scope.triggered()) return Badge::Triggered;
    return scope.count() ? Badge::Auto : Badge::Wait;
}

void drawScopeCaptureBadge(Canvas &c, ScopeCaptureBadge badge) {
    constexpr int Top = 12, Span = 56, Height = 11;
    constexpr int Left = StatusStrip::Right - Span;
    const unsigned index = unsigned(badge) - 1;
    const auto fallback = badge == ScopeCaptureBadge::Auto ? c.muted() : ScopeBadgeDefaults[index];
    c.filledLabel(Left, Top, Span, Height, ScopeBadgeLabels[index], scopeBadgeInk(ScopeBadgeColor(index), fallback));
}

void drawNormalTraceAge(Canvas &c, int age, bool incremental) {
    constexpr int Left = 144;
    if (incremental) c.box(Left, 39, 58, 8, c.paper());
    if (age >= 0) {
        Reading seconds;
        seconds.state = ReadingState::Number;
        seconds.counts = age;
        char digits[14];
        numberText(seconds, digits);
        c.text(Left + 1, 40, "AGE", 1, c.muted());
        c.text(Left + 25, 40, digits, 1, c.muted());
        c.text(Left + 27 + width(digits, 1), 40, age == 999 ? "S+" : "S", 1, c.muted());
    }
}

void triggerDescription(char (&text)[48], const Scope &scope, bool waiting);

void addScopeStatus(StatusStrip &strip, const Scope &scope, const ScopeTopBar &topBar,
                    const SpectrumOverlay &spectrum, Canvas &c, const char *notice = nullptr) {
    if (scope.timeView() && scope.plotView() && !scope.decoderView() &&
        !(scope.running() ? scope.rolling() : scope.recordRolling())) {
        char text[48];
        triggerDescription(text, scope, false);
        const auto ink = channelColor(scope, scope.triggerChannel());
        if (notice && (!std::strcmp(text, notice) || !std::strncmp(notice, "WAITING FOR ", 12)))
            strip.noticeFallback(text, ink);
        else strip.text(StatusPriority::Help, text, ink);
    }
    addScopeTopBar(strip, topBar, c.readout());
    if (scope.timeView() && scope.plotView() && !scope.decoderView() && scope.count()) {
        if (scope.traceAverages() > 1 && !scope.recordRolling()) strip.text(StatusPriority::Average, "AVG", c.muted(), true);
        if (scope.peakHold()) strip.text(StatusPriority::Peak, "PEAK", c.muted(), true);
    }
    if (scope.recordOverview() && scope.plotView() && scope.count()) {
        const int count = int(scope.count()), span = scope.detailViewSamples();
        const int first = std::clamp(int(scope.overviewSample()) - span / 2, 0, count - span);
        strip.window(first, span, count, Green, c.grid());
    } else if (scope.plotView() && (scope.spectrum() || scope.spectrumOverlay())) {
        constexpr const char *Averages[]{"", "FFT AVG 4", "FFT AVG 16", "FFT AVG 64"};
        if (scope.spectrumAverageShift())
            strip.text(StatusPriority::FftAverage, Averages[scope.spectrumAverageShift() / 2], c.muted(), true);
        strip.window(spectrum.firstSample, spectrum.sourceSamples, spectrum.recordSamples,
                     scope.plotOverrides().get(PlotColor::Fft, SpectrumInk), c.grid());
    }
}

void scopeArrowGuide(Canvas &c, const Scope &scope, bool refresh = false) {
    if (refresh) c.box(ModeHelpLeft, ModeArrowTop, ModeHelpRight - ModeHelpLeft,
                       ModeButtonTop - 1 - ModeArrowTop, c.paper());
    const char *horizontal = nullptr, *vertical = nullptr;
    if (scope.recordOverview()) horizontal = "WINDOW";
    else if (scope.spectrum()) {
        if (scope.spectrumRangeEditing()) {
            horizontal = "PAN";
            vertical = "ZOOM";
        } else {
            if (scope.spectrumCursorMode() == Scope::CursorMode::Off) return;
            const bool level = scope.selectedSpectrumCursor() >= 2;
            horizontal = level ? "SELECT" : "FREQ";
            vertical = level ? "LEVEL" : "SELECT";
        }
    } else switch (scope.control()) {
    case Scope::Control::Scale: horizontal = "TIMEBASE"; vertical = "SCALE"; break;
    case Scope::Control::Position: horizontal = "PAN"; vertical = "MOVE TRACE"; break;
    case Scope::Control::Trigger: horizontal = "PRETRIGGER"; vertical = "LEVEL"; break;
    case Scope::Control::Zoom: horizontal = "PAN"; vertical = "ZOOM"; break;
    case Scope::Control::Cursor:
        if (scope.selectedCursor() < 2) horizontal = CursorNames[scope.selectedCursor()];
        else vertical = CursorNames[scope.selectedCursor()];
        break;
    }
    drawPanelHelp(c, {{horizontal, HelpIcon::Horizontal}, {vertical, HelpIcon::Vertical}}, {});
}

void drawTriggerSettings(Canvas &c, const Scope &scope) {
    using Field = Scope::TriggerField;
    const auto row = scope.triggerMenuRow();
    SettingsPage list(c, "TRIGGER", scope.triggerFieldCount(), row, SettingAction::Edit);
    const auto &qual = scope.qualification();
    constexpr const char *names[] = {"TYPE", "SOURCE", "SLOPE", "MODE", "LEVEL", "LOW LEVEL", "HIGH LEVEL",
                                     "CONDITION", "LOW TIME", "HIGH TIME", "NOISE REJECT", "PRETRIGGER",
                                     "CENTER TRIGGER", "LEVEL MIDPOINT"};
    static_assert(std::size(names) == unsigned(Field::Midpoint) + 1);
    constexpr const char *types[] = {"EDGE", "PULSE WIDTH", "RUNT", "RISE/FALL"};
    constexpr const char *conditions[] = {"LESS THAN", "GREATER THAN", "INSIDE", "OUTSIDE", "ANY"};
    constexpr const char *Help[]{
        "CHOOSE WHICH SIGNAL EVENT TRIGGERS A CAPTURE.",
        "CHOOSE THE INPUT CHANNEL THAT SETS THE TRIGGER.",
        "TRIGGER ON A RISING OR FALLING EDGE.",
        "CHOOSE AUTO, NORMAL OR SINGLE CAPTURE.",
        "SET THE LEVEL THE SIGNAL MUST CROSS.",
        "SET THE LOWER LEVEL FOR THIS TRIGGER.",
        "SET THE UPPER LEVEL FOR THIS TRIGGER.",
        "CHOOSE HOW THE MEASURED TIME MUST MATCH THE LIMITS.",
        "SET THE LOWER TIMING LIMIT.",
        "SET THE UPPER TIMING LIMIT.",
        "REJECT NOISE AROUND THE TRIGGER LEVEL.",
        "SET HOW MUCH OF THE RECORD COMES BEFORE THE TRIGGER.",
        "MOVE THE TRIGGER POINT TO THE CENTER OF THE DISPLAY.",
        "SET THE TRIGGER LEVEL TO THE MIDDLE OF THE CAPTURED SIGNAL."
    };
    static_assert(std::size(Help) == std::size(names));
    list.describe(Help[unsigned(scope.triggerField(row))]);
    for (unsigned i = list.first; i < list.end; ++i) {
        const auto field = scope.triggerField(i);
        const char *label = names[unsigned(field)];
        const char *value = nullptr;
        const char *unit = "";
        char levelText[12];
        int number = 0;
        uint8_t decimals = 0;
        switch (field) {
        case Field::Type: value = types[unsigned(qual.type)]; break;
        case Field::Source: value = channelInputLabel(scope, scope.triggerChannel()); break;
        case Field::Slope: value = scope.rising() ? "RISING" : "FALLING"; break;
        case Field::Mode: value = scope.triggerMode() == Scope::TriggerMode::Auto ? "AUTO" : scope.triggerMode() == Scope::TriggerMode::Normal ? "NORMAL" : "SINGLE"; break;
        case Field::Condition: value = conditions[unsigned(qual.condition)]; break;
        case Field::Noise:
            list.toggle(i, label, qual.reject);
            continue;
        case Field::Center: value = scope.timeView() ? "CENTER TRACE" : "TIME VIEW"; break;
        case Field::Midpoint: value = scope.count() ? "APPLY" : "NEEDS CAPTURE"; break;
        case Field::Pretrigger:
            if (scope.rolling()) value = "ROLL MODE";
            else {
                number = int(scope.pretriggerPermille());
                decimals = number % 10 ? 1 : 0;
                if (!decimals) number /= 10;
            }
            break;
        case Field::Level:
        case Field::Low:
        case Field::High:
            number = field == Field::Low ? scope.lowTrigger() :
                     field == Field::High ? scope.highTrigger() : scope.triggerLevel();
            if (const auto ratio = scope.probeScale(scope.triggerChannel()); ratio != 1) {
                voltageText(number, levelText, ratio);
                value = levelText;
            } else unit = scope.voltage(scope.triggerChannel()) ? "mV" : "CTS";
            break;
        case Field::MinTime:
        case Field::MaxTime: {
            const auto ns = field == Field::MinTime ? qual.minimumNs : qual.maximumNs;
            const uint32_t divisor = ns >= 1000000000 ? 1000000000 : ns >= 1000000 ? 1000000 : ns >= 1000 ? 1000 : 1;
            number = ns / divisor;
            unit = divisor == 1000000000 ? "S" : divisor == 1000000 ? "MS" : divisor == 1000 ? "US" : "NS";
            break;
        }
        }
        const bool signedLevel = field == Field::Level || field == Field::Low || field == Field::High;
        char text[24];
        if (!value) {
            Reading reading;
            reading.state = ReadingState::Number;
            reading.counts = number;
            reading.decimals = decimals;
            char numeric[14];
            numberText(reading, numeric, signedLevel);
            std::strcpy(text, numeric);
            if (*unit) {
                std::strcat(text, " ");
                std::strcat(text, unit);
            }
            value = text;
        }
        char aligned[sizeof levelText + 1];
        list.row(i, label, signedLevel && value == levelText ? withSignCell(value, aligned) : value);
    }
}

void drawScopeFrame(uint16_t *pixels, const Scope &scope, TraceColumn *trace, const ScopeReadouts &reads,
                    ReferenceWindow saved, uint32_t *reference, const ScopePalette &palette, TraceAverage *average,
                    const ScopePlacement &placement,
                    AdcProjection *projection = nullptr, PeakHold::Pass *peak = nullptr,
                    ReferenceProjection *referenceProjection = nullptr, int normalTraceAge = NoNormalTrace) {
    using Input = Scope::Input;
    const auto *theme = scopeTheme(scope);
    const auto paper = scopePaper(scope, theme);
    Canvas c(pixels, 0, theme, paper);
    if (scope.plotView() && (palette.colors[0] || palette.colors[1] || palette.colors[2]))
        clearScopePlot(pixels, palette, Y + placement.plot, scope.decoderSplit(), uiInk(paper));
    else c.clear();
    if (scope.triggerMenu()) {
        drawTriggerSettings(c, scope);
        return;
    }
    if (scope.impedanceMode()) {
        drawImpedanceMode(c, scope);
        return;
    }
    const bool panel = scope.decoderView() || scope.counterMenu() || scope.settingsPanel();
    const bool xy = scope.xy() && !panel, fft = scope.spectrum() && !panel;
    const char *modeName = "SCOPE";
    if (scope.acquisitionMenu() && scope.acquisitionPage() == Scope::AcquisitionPage::Files) modeName = "FILES";
    else if (scope.generatorSweep()) modeName = "GEN SWEEP";
    else if (scope.counterMenu()) modeName = "COUNTER";
    else if (scope.channelMenu()) modeName = "CHANNEL";
    else if (scope.probeMenu()) modeName = "PROBE RATIO";
    else if (scope.cursorMenu()) modeName = "CURSORS";
    else if (scope.transferPanel()) modeName = scope.impedancePanel() ? "IMPEDANCE" : "TRANSFER";
    else if (scope.decoderView()) modeName = "DECODE";
    else if (scope.acquisitionMenu()) modeName = "ACQUIRE";
    else if (scope.plotColorMenu()) modeName = "PLOT COLORS";
    else if (scope.analyzeToolsMenu()) modeName = "SCOPE TOOLS";
    else if (scope.measurementMenu()) modeName = "ANALYZE";
    else if (scope.spectrumOverlay() && !panel)
        modeName = scope.displayChannel(scope.spectrumChannel()) ? "FFT CH2" : "FFT CH1";
    else if (fft) modeName = scope.spectrumLinear() ? "FFT LIN" : "FFT DBFS";
    else if (xy) modeName = "X-Y";
    else if (scope.math() != Scope::Math::Off)
        modeName = !scope.mathAvailable() ? "MATH N/A" : scope.math() == Scope::Math::Add ? "MATH 1+2" :
                   scope.swapChannels() ? "MATH 2-1" : "MATH 1-2";
    const bool showSetupHelp = scopeSetupShortcutAvailable(scope);
    const bool showDecoderHelp = scope.decoderView() && !scope.decoderSettings() && !scope.decoderDetail();
    const bool largeTitle = width(modeName, 2) <= (scope.plotView() || showSetupHelp || showDecoderHelp ? 70 : 120);
    const auto &browser = scope.captureBrowser();
    const bool filePreview = scope.acquisitionMenu() && browser.state() == CaptureBrowser::State::Preview;
    if (scope.channelMenu()) drawChannelMenu(c, scope);
    else if (scope.impedancePanel())
        drawPanelHeader(c, modeName, {{"REF RESISTOR", HelpIcon::Horizontal}}, {});
    else if (scope.sweepPage() && scope.sweepEditing())
        drawPanelHeader(c, "BODE SETUP", {{"SELECT", HelpIcon::Vertical}, {"EDIT", HelpIcon::Horizontal}},
                        {}, largeTitle, ModeHelpRight);
    else if (scope.sweepPage() && scope.sweepMeasured() && !scope.sweepRunning())
        drawPanelHeader(c, "BODE SWEEP", {{scope.sweepView() == Scope::SweepView::Table ? "PAGE" : "MARKER", HelpIcon::Vertical}},
                        {{"[MENU] VIEW"}, {"[HOLD] A/B"}}, false, ModeHelpRight, ModeHelpRight);
    else if (filePreview)
        drawPanelHeader(c, modeName, {{"PAGE", HelpIcon::Horizontal}}, {}, largeTitle, ModeHelpRight);
    else if (scope.acquisitionMenu() && browser.state() == CaptureBrowser::State::Ready)
        drawPanelHeader(c, modeName, {{"SELECT", HelpIcon::Vertical},
                                     {browser.hasPrevious() || browser.hasNext() ? "PAGE" : nullptr, HelpIcon::Horizontal}},
                        {}, largeTitle, ModeHelpRight);
    else if (scope.cursorMenu())
        drawPanelHeader(c, modeName, {{"CHANGE LINES", HelpIcon::Horizontal}}, {{"[MENU] APPLY"}}, largeTitle, ModeHelpRight);
    else if (scope.channelMenu() || scope.counterMenu() || scope.acquisitionMenu() ||
             scope.decoderSettings() || (scope.measurementMenu() && !scope.analyzeToolsMenu()))
        drawPanelHeader(c, modeName, {{"SELECT", HelpIcon::Vertical},
                                     {scope.plotColorMenu() ? "RGB" : "EDIT", HelpIcon::Horizontal}},
                        {}, largeTitle, ModeHelpRight);
    else if (scope.probeMenu())
        drawPanelHeader(c, modeName, {{"SELECT", HelpIcon::Vertical}}, {{"[F1] APPLY"}}, largeTitle, ModeHelpRight, ModeHelpRight);
    else drawPanelHeader(c, modeName, {}, {}, largeTitle);
    if (showSetupHelp) {
        const char *help = !scope.readingPages() ? "[MENU] SETUP" :
                           scope.measurementPage() ? "[MENU] SETUP  [REL] 2/2" : "[MENU] SETUP  [REL] 1/2";
        if (scope.counterHeaderVisible() && scope.readingPages())
            help = scope.measurementPage() ? "[REL] PAGE 2/2" : "[REL] PAGE 1/2";
        drawPanelHelp(c, {}, {{help}}, scope.counterHeaderVisible() ? 170 : ModeHelpRight);
    }
    if (scope.plotView() && !scope.decoderView()) scopeArrowGuide(c, scope);
    else if (showDecoderHelp)
        drawPanelHelp(c, {{scope.decoderSplit() ? "[MENU] TABLE" : "[MENU] SPLIT"}}, {{"HOLD [MENU] FOR DETAIL"}});
    const auto input = scope.input();
    const bool rolling = scope.running() ? scope.rolling() : scope.recordRolling();
    constexpr const char *AutoMessages[] = {"", "AUTO SETUP", "AUTO DONE", "AUTO CANCEL", "AUTO NO SIGNAL",
                                             "AUTO CLIPPED", "AUTO TIMEOUT"};
    const auto badge = scopeCaptureBadge(scope, normalTraceAge);
    if (badge != ScopeCaptureBadge::None) {
        drawScopeCaptureBadge(c, badge);
        drawNormalTraceAge(c, normalTraceAge, false);
    } else {
        const char *status = input == Input::Fault ? scope.inputFaultText() :
                             scope.autoSetup() != Scope::AutoSetup::Idle ? AutoMessages[unsigned(scope.autoSetup())] :
                             scope.demo() ? "DEMO" : input == Input::Starting ? "ADC WAIT" : "ADC OFF";
        const auto ink = scope.demo() || input == Input::Fault ? Yellow : c.muted();
        constexpr int Right = StatusStrip::Right;
        const int span = width(status, 1) + BadgePadding;
        if (Right - span >= ModeHelpRight) c.filledLabel(Right - span, 12, span, 11, status, ink);
        else c.text(Right - width(status, 1), 15, status, 1, ink);
    }
    if (scope.channelMenu()) return;
    const unsigned shown = scope.displayedChannels();
    const bool dual = shown == 3;
    const bool plotHeader = scope.plotView() ||
                            (scope.decoderView() && !scope.decoderSettings() && !scope.decoderDetail());
    if (plotHeader) {
        const int calibrationRight = !scope.spectrumOverlay() && showScopePretrigger(scope) ? 119 : 305;
        if (scope.displayedInterleave()) {
            const bool calibrated = scope.displayedInterleaveCalibrated();
            const char *label = calibrated ? "INT ZERO" : "INT EST";
            c.text(calibrationRight - width(label, 1), 39, label, 1, calibrated ? c.muted() : Yellow);
        }
        else if (scope.nominalAdcScale()) c.text(calibrationRight - width("CAL EST", 1), 39, "CAL EST", 1, Yellow);

        const bool overlayScales = scope.spectrumOverlay() && !panel;
        const int scaleY = overlayScales && !scope.counterHeaderVisible() ? 29 : 31;
        // Leave the rows above and below free for the counter and FFT readouts.
        const int scaleHeight = overlayScales && scaleY == 31 ? 7 : 8;
        const auto scaleLabel = [&](int x, const char *label, uint16_t ink, bool active = false) {
            const int span = width(label, 1) + 2;
            if (active) c.filledLabel(x - 1, scaleY, span, scaleHeight, label, ink);
            else c.tintedLabel(x - 1, scaleY, span, scaleHeight, label, ink, ink);
        };
        const auto settingText = [](char (&label)[18], int value, const char *unit) {
            char text[14];
            Reading reading;
            reading.state = ReadingState::Number;
            reading.counts = value;
            numberText(reading, text);
            std::strcpy(label, text);
            std::strcat(label, " ");
            std::strcat(label, unit);
        };
        const auto appendProbe = [&](char *label, unsigned channel) {
            const unsigned ratio = scope.probeRatio(channel);
            if (ratio == 1) return;
            std::strcat(label, " ");
            if (ratio >= 1000) std::strcpy(meterSessionDecimal(label + std::strlen(label), ratio / 1000), "kX");
            else std::strcpy(meterSessionDecimal(label + std::strlen(label), ratio), "X");
        };
        const bool showScale = scope.showScaleLabels();
        const bool editingScale = scope.timeView() && scope.plotView() && !panel && !scope.recordOverview() &&
                                  !scope.spectrumOverlay() && scope.control() == Scope::Control::Scale;
        if (fft) {
            const auto channel = scope.spectrumChannel();
            const auto ink = channelColor(scope, channel);
            constexpr const char *Windows[] = {"RECT", "HANN", "HAMM", "BLACK"};
            const auto *label = scope.displayedAcCoupled(channel) ? (scope.displayChannel(channel) ? "2 AC" : "1 AC") :
                                channelLabel(scope, channel);
            char input[16];
            std::strcpy(input, label);
            appendProbe(input, channel);
            // The FFT point count owns x=89 onward, including on incremental refresh.
            const char *window = Windows[unsigned(scope.spectrumWindow())];
            const int span = width(input, 1) + 2;
            if (span + width(window, 1) > 78) window = "BLK";
            const int windowX = std::min(22 + span, 85 - width(window, 1));
            c.filledLabel(std::min(17, windowX - span - 3), 31, span, 9, input, ink);
            c.text(windowX, 32, window, 1, ink);
        } else {
            int timeX = scope.timeView() && !scope.spectrumOverlay() ? ScopeTimebaseColumn :
                        dual ? (xy ? 234 : 228) : 171;
            const unsigned focus = scope.control() == Scope::Control::Trigger ? scope.triggerChannel() : scope.selectedChannel();
            int secondX = 125;
            for (unsigned labelChannel = 0; labelChannel < 2; ++labelChannel) {
                const unsigned ch = scope.displayChannel(labelChannel);
                if (!(shown & (1u << ch))) continue;
                const int x = labelChannel && dual ? secondX : xy ? 18 : X;
                const auto ink = channelColor(scope, ch);
                const bool ac = scope.displayedAcCoupled(ch);
                const char *name = ac ? (labelChannel ? "2 AC" : "1 AC") : channelLabel(scope, ch);
                if (xy) {
                    constexpr const char *axes[2][2][2] = {{{"X CH1", "X1 AC"}, {"X CH2", "X2 AC"}},
                                                           {{"Y CH1", "Y1 AC"}, {"Y CH2", "Y2 AC"}}};
                    name = axes[ch][labelChannel][ac];
                }
                const bool selected = focus == ch;
                char label[32];
                std::strcpy(label, name);
                appendProbe(label, ch);
                if (showScale || (scope.plotView() && !panel && selected)) {
                    char scale[18];
                    if (!scope.voltage(ch) && scope.probeScale(ch) == 1)
                        settingText(scale, scope.unitsPerDiv(ch), "CT");
                    else {
                        char voltage[12];
                        voltageText(scope.tipUnitsPerDiv(ch), voltage);
                        std::strcpy(scale, voltage);
                    }
                    std::strcat(label, " ");
                    std::strcat(label, scale);
                }
                // Place columns in display order, reserving the full arrow and a gap.
                const int nextX = x + width(label, 1) + (editingScale ? 19 : 4);
                secondX = std::max(secondX, nextX);
                timeX = std::max(timeX, nextX);
                scaleLabel(x, label, ink, selected);
                if (editingScale && selected) drawArrowHint(c, x - 15, scaleY - 2, false, "", helpInk());
                if (scope.inverted(ch)) c.text(x, 39, "INV", 1, ink);
            }
            if (showScale || editingScale) {
                const auto time = scope.nanosecondsPerDiv();
                if (scope.timeView() && !rolling && (scope.zoomed() || scope.recordOverview()) && scope.count()) {
                    const auto sample = scope.recordPeriod();
                    const uint64_t ticks = uint64_t(scope.viewSamples()) * sample.ticks;
                    WaveformMeasurements scale;
                    scale.valid = scale.timed = true;
                    scale.periodNs = (ticks / sample.hz) * 100000000 +
                                     ((ticks % sample.hz) * 100000000 + sample.hz / 2) / sample.hz;
                    char label[12];
                    formatMeasurement(Measurement::Period, scale, false, label);
                    scaleLabel(timeX, label, c.readout());
                } else {
                    char label[18];
                    if (time >= 1000000000) settingText(label, int(time / 1000000000), "S");
                    else if (time >= 1000000) settingText(label, int(time / 1000000), "MS");
                    else if (time >= 1000) settingText(label, int(time / 1000), "US");
                    else settingText(label, int(time), "NS");
                    scaleLabel(timeX, label, c.readout());
                }
                if (editingScale) drawArrowHint(c, timeX - 15, scaleY - 2, true, "", helpInk());
            }
        }
    }

    if (scope.transferPanel()) {
        drawTransfer(c, scope);
        return;
    }
    if (scope.acquisitionMenu()) {
        drawAcquisitionMenu(c, scope);
        return;
    }
    if (scope.probeMenu()) {
        const auto channel = scope.probeChannel();
        const auto accent = channelColor(scope, channel);
        MenuPage{c};
        c.text(X + 12, Y + 10, scope.displayChannel(channel) ? "CH2 PROBE RATIO" : "CH1 PROBE RATIO", 2, accent);
        if (scope.swapChannels()) c.text(X + 12, Y + 25, channel ? "INPUT 2" : "INPUT 1", 1, c.muted());
        for (unsigned i = 0; i < Scope::probeChoices(); ++i) {
            const int y = Y + 32 + int(i) * 13;
            const bool selected = i == scope.probeChoice();
            const auto ratio = Scope::probeChoiceRatio(i);
            if (selected) c.box(X + 6, y, 2, 7, c.selection(accent));
            c.text(X + 12, y, "X", 1, selected ? c.selection(accent) : c.ink());
            char number[12];
            *meterSessionDecimal(number, ratio) = 0;
            c.text(X + 19, y, number, 1, selected ? c.selection(accent) : c.ink());
            if (ratio == scope.probeRatio(channel)) c.text(X + 61, y, "CURRENT", 1, c.muted());
        }
        keyFrame(c, 0, false, accent);
        menuKeyLabel(c, keyX(0), "APPLY", c.ink());
        keyFrame(c, 3, false, accent);
        menuKeyLabel(c, keyX(3), "CANCEL", backInk());
        return;
    }
    if (scope.counterMenu()) {
        drawCounterMenu(c, scope);
        return;
    }
    if (scope.decoderView()) {
        if (scope.decoderDetail()) {
            drawDecoderDetail(c, scope, false);
            return;
        }
        drawDecoder(c, scope);
        if (scope.decoderSplit()) {
            if (scope.count()) drawTrace(pixels, scope, trace, false, nullptr, palette, nullptr, projection);
            else {
                constexpr const char *label = "NO CAPTURE";
                const int area = width(label, 1) + 10;
                if (palette.colors[0] != Panel) c.box((Width - area) / 2, Y + 29, area, 13, c.paper());
                c.centered(Y + 32, label, 1, c.muted());
            }
        }
        return;
    }
    if (scope.cursorMenu()) {
        drawCursorMenu(c, scope);
        return;
    }
    if (scope.measurementMenu()) {
        drawAnalyze(c, scope, reads);
        return;
    }

    Canvas plot(pixels, placement.plot, theme, paper);
    Canvas measurements(pixels, placement.measurements, theme, paper);
    Canvas keys(pixels, 0, theme, scopeKeyPaper(theme, paper));
    auto *const plotPixels = pixels + placement.plot * Width;
    if (fft) {
        constexpr const char *Db[] = {"0", "-20", "-40", "-60", "-80"};
        constexpr const char *Linear[] = {"FS", "", "1/2", "", "0"};
        for (int i = 0; i <= 4; ++i)
            plot.text(3, Y + i * (2 * Dy) - (i == 4 ? 7 : 3), scope.spectrumLinear() ? Linear[i] : Db[i], 1, plot.muted());
    } else if (xy && scope.showZeroMarkers()) {
        const int analog = int(FactoryCalibration::CenterPosition) - int(scope.displayAnalogPosition(0));
        const int zero = std::clamp((ScopeColumns + scope.offset(0) * Dx) / 2 + analog * Dx / 20, 0, ScopeColumns);
        plot.box(X + zero, Y - 3, 1, 3, channelColor(scope, 0));
        if (dual) plot.box(X - 5, scopeScale(scope, 1).y(0) - 1, 4, 3, channelColor(scope, 1));
    } else if (!xy && scope.showZeroMarkers()) {
        for (unsigned ch = 0; ch <= Scope::MathTrace; ++ch)
            if ((shown | (scope.showsMath() ? 1u << Scope::MathTrace : 0u)) & (1u << ch))
                plot.box(X - 5 - 5 * int(scope.displayChannel(ch)), scopeScale(scope, ch).y(0) - 1, 4, 3, channelColor(scope, ch));
    }
    if (!scope.count() || (xy && !scope.pairedRecord()) || (fft && scope.count() < Spectrum::Minimum)) {
        const char *message = fft ? "NEED 32 SAMPLES" : xy && shown != 3 ? "NEED CH1 + CH2" :
                              xy && scope.count() ? "NO PAIRED CAPTURE" : "NO CAPTURE";
        const int labelWidth = width(message, 1);
        plot.box((Width - labelWidth) / 2 - 5, Y + 4 * Dy - 6, labelWidth + 10, 13, plot.paper());
        plot.centered(Y + 4 * Dy - 3, message, 1, plot.muted());
    }
    else if (!xy && !fft) {
        if (saved.span) {
            if (!scope.spectrumOverlay())
                c.text(301, 39, "REF", 1, scope.plotOverrides().get(PlotColor::Reference, ReferenceInk));
            drawReference(plotPixels, scope, saved, reference, referenceProjection, palette.colors[ReferencePaper]);
        }
        drawTrace(plotPixels, scope, trace, false, saved.span ? reference : nullptr, palette, average, projection, peak);
    }

    if (!scope.spectrumOverlay() && showScopePretrigger(scope)) drawScopePretrigger(c, scope, false);
    drawReadouts(measurements, scope, false, reads);
    if (scope.timeView()) {
        const auto active = scope.selectedChannel();
        const auto next = scope.nextTraceChannel();
        const auto ink = channelColor(scope, active);
        const char *activeLabel = active == Scope::MathTrace ? "MATH" : channelLabel(scope, active);
        const char *action = scope.control() == Scope::Control::Cursor ? "NEXT LINE" : next == active ? activeLabel : next == Scope::MathTrace ? "TRACE>MATH" :
                             scope.displayChannel(next) ? "TRACE>CH2" : "TRACE>CH1";
        const int x = keyX(0);
        keyFrame(keys, 0, scope.control() == Scope::Control::Cursor, ink);
        if (scope.softkeyHoldAvailable(Key::F1))
            tapHoldKey(keys, x, action, scope.control() == Scope::Control::Cursor ? "CURSORS OFF" :
                       scope.canResumeCursors() ? "MOVE LINES" :
                       active == Scope::MathTrace ? "EDIT MATH" :
                       scope.displayChannel(active) ? "EDIT CH2" : "EDIT CH1", ink);
        else {
            keys.text(x + 2, KeyHintY, activeLabel, 1, ink);
            keys.text(keyTextX(x, action, 1), KeySecondRow + 1, action, 1, helpInk());
        }
    }
    if (scope.timeView() && !scope.recordOverview() && scope.control() != Scope::Control::Zoom) {
        using Control = Scope::Control;
        const auto selected = scope.control();
        const auto active = scope.selectedChannel();
        const auto trace = scope.traceControl();
        const bool traceSelected = selected == trace;
        const char *const nextControl = (traceSelected ? trace == Control::Position : trace == Control::Scale)
                                       ? "SCALE" : "POSITION";
        const char *triggerTap = selected == Control::Trigger && scope.displayedChannels() == 3
            ? (scope.displayChannel(scope.triggerChannel() ^ 1) ? "TRIG>CH2" : "TRIG>CH1")
            : (scope.displayChannel(scope.triggerChannel()) ? "TRIGGER CH2" : "TRIGGER CH1");
        for (unsigned i = 1; i < 4; ++i) {
            const int x = keyX(i);
            const auto ink = channelColor(scope, i == 2 ? scope.triggerChannel() : active);
            keyFrame(keys, i, (i == 1 && traceSelected) || (i == 2 && selected == Control::Trigger), ink);
            if (i == 3) {
                drawScopeF4Label(keys, scope, "ANALYZE", keys.ink());
            } else {
                if (i == 2 && scope.spectrumOverlay() && showScopePretrigger(scope)) {
                    keys.text(x + 2, KeyHintY, "SRC", 1, ink);
                    drawScopePretrigger(keys, scope, false);
                    keys.holdRow(x + 1, x + KeyWidth - 1, "SETTINGS");
                } else {
                    tapHoldKey(keys, x, i == 1 ? nextControl : triggerTap,
                               i == 2 ? "SETTINGS" : scope.rehomeLabel(), ink);
                }
            }
        }
        return;
    }
    constexpr const char *labels[] = {"SCALE", "POSITION", "TRIGGER", "ANALYZE"};
    for (unsigned i = scope.timeView() ? 1 : 0; i < 4; ++i) {
        const int x = keyX(i);
        const bool zoom = scope.control() == Scope::Control::Zoom;
        const bool selected = fft ? i == 1 && scope.spectrumRangeEditing() :
                                    (zoom ? i == 1 : i == unsigned(scope.control()));
        const auto channel = scope.control() == Scope::Control::Trigger ? scope.triggerChannel() : scope.selectedChannel();
        const auto accent = scope.control() == Scope::Control::Cursor ? Green : channelColor(scope, channel);
        keyFrame(keys, i, selected, accent);
        const bool channelCard = i < 3 && !fft && !(i == 1 && (zoom || scope.recordOverview()));
        constexpr const char *triggerLabels[] = {"TRIGGER", "WIDTH", "RUNT", "RISE/FALL"};
        const char *label = i == 2 ? triggerLabels[unsigned(scope.qualification().type)] : labels[i];
        const bool positionZoom = i == 1 && scope.timeView() && !rolling &&
            (zoom || (scope.zoomed() && (!selected || channel != Scope::MathTrace)));
        const bool mathDetail = !zoom && selected && channel == Scope::MathTrace && i <= 1;
        if (i == 1 && scope.recordOverview()) label = "RECORD";
        else if (positionZoom) {
            if (scope.zoomShowsWholeRecord()) keys.text(x + 34, KeyHintY, "ALL", 1, accent);
            else {
                const unsigned zoomOut = scope.zoomOut();
                Reading magnification;
                magnification.state = ReadingState::Number;
                magnification.counts = int32_t(zoomOut > 1 ? zoomOut : scope.zoom());
                char factor[14];
                numberText(magnification, factor);
                keys.text(x + 34, KeyHintY, zoomOut > 1 ? "X1/" : "X", 1, accent);
                keys.text(x + (zoomOut > 1 ? 52 : 40), KeyHintY, factor, 1, accent);
            }
            if (zoom) {
                keys.text(x + 2, KeyHintY, "ZOOM", 1, keys.muted());
                label = scope.traceControl() == Scope::Control::Scale ? "SCALE" : "POSITION";
            }
        }
        if (mathDetail) {
            Reading reading;
            reading.state = ReadingState::Number;
            reading.counts = i == 0 ? scope.tipUnitsPerDiv(channel) : scope.offset(channel) * 5;
            reading.decimals = i == 0 ? 0 : 1;
            char text[14];
            numberText(reading, text, i != 0);
            if (i == 0 && scope.voltage(0) && reading.counts >= 1000) {
                char volts[12];
                voltageText(reading.counts, volts);
                keys.text(x + 28, KeyHintY, volts, 1, accent);
            } else {
                keys.text(x + 28, KeyHintY, text, 1, accent);
                keys.text(x + 30 + width(text, 1), KeyHintY, i ? "DIV" : scope.voltage(0) ? "mV" : "CT", 1, accent);
            }
            label = i ? "MATH POS" : "MATH SCALE";
        }
        if (xy && selected && i <= 1)
            label = i == 0 ? (channel ? "Y SCALE" : "X SCALE") : (channel ? "Y POS" : "X POS");
        if (fft) {
            const char *buttons[] = {scope.displayedChannels() == 3 ? "CHANNEL" : "",
                                      scope.spectrumRangeEditing() ? "CURSORS" : "WINDOW",
                                      scope.spectrumLinear() ? "TO DBFS" : "TO LINEAR", "ANALYZE"};
            label = buttons[i];
        }
        if (i == 3 && zoom) label = scope.recordOverview() ? "DETAIL" : "BACK";
        auto labelInk = selected ? keys.selection(accent) : keys.ink();
        // Each plot control identifies its own target. The trigger source can
        // differ from the trace being scaled or positioned.
        if (channelCard) {
            const auto target = i == 2 ? scope.triggerChannel() : scope.selectedChannel();
            const auto next = selected ? scope.nextControlChannel(Scope::Control(i)) : target;
            if (target == Scope::MathTrace) {
                keys.text(x + 2, KeyHintY, "MATH", 1, channelColor(scope, target));
                label = i ? "POSITION" : "SCALE";
            } else {
                keys.text(x + 2, KeyHintY, channelLabel(scope, target), 1, channelColor(scope, target));
            }
            if (target != next) {
                if (i < 2 && !mathDetail && !positionZoom) {
                    const char *name = labels[i];
                    keys.text(x + KeyWidth - 2 - width(name, 1), KeyHintY, name, 1, keys.muted());
                }
                const bool second = scope.displayChannel(next) == 1;
                labelInk = helpInk();
                label = next == Scope::MathTrace ? "USE MATH" : i == 2 ? (second ? "SOURCE CH2" : "SOURCE CH1") :
                        (second ? "USE CH2" : "USE CH1");
            }
        }
        if (i == 3) drawScopeF4Label(keys, scope, label, labelInk);
        else if (scope.softkeyHoldAvailable(Key(i))) {
            // The tap target may include a channel, math operation or zoom state.
            keys.box(x + 1, KeyTop + 1, KeyWidth - 2, KeyHeight - 2, keys.paper());
            const char *hold = i == 0 ? (scope.selectedChannel() == Scope::MathTrace ? "EDIT MATH" : "PROBE RATIO") :
                               i == 1 ? (fft ? (scope.spectrumRangeEditing() ? "FULL RANGE" : "FREQ RANGE") : scope.rehomeLabel()) :
                               "SETTINGS";
            tapHoldKey(keys, x, label, hold, labelInk);
        } else if (channelCard || positionZoom)
            keys.text(keyTextX(x, label, 1), KeySecondRow + (KeyLowerHeight - 7) / 2, label, 1, actionInk(label, labelInk));
        else menuKeyLabel(keys, x, label, labelInk);
    }
}
}

HoldPrompt HoldPrompt::preview(Key key, const char *action, uint32_t elapsed, unsigned duration) {
    if (action) {
        const auto step = PowerHold::progress(elapsed, duration);
        if (step) return {key, action, step};
    }
    return {};
}

namespace {
// The longest prefix, formatted measurement and suffix together fit 47 characters.
void triggerDescription(char (&text)[48], const Scope &scope, bool waiting) {
    const unsigned ch = scope.triggerChannel();
    const auto mode = scope.triggerMode() == Scope::TriggerMode::Single ? "SINGLE" :
                      scope.triggerMode() == Scope::TriggerMode::Normal ? "NORM" : "AUTO";
    std::strcpy(text, waiting ? "WAITING FOR " : scope.triggerPending() ? "NEXT " : "");
    if (!waiting) {
        std::strcat(text, mode);
        std::strcat(text, " ");
    }
    std::strcat(text, channelLabel(scope, ch));
    const auto type = scope.qualification().type;
    if (type == TriggerType::PulseWidth) std::strcat(text, " PULSE");
    else if (type == TriggerType::Runt) std::strcat(text, " RUNT");
    else if (type == TriggerType::Transition) std::strcat(text, " SLEW");
    std::strcat(text, scope.rising() ? " RISE " : " FALL ");
    char level[12];
    WaveformMeasurements v;
    v.valid = true;
    v.mean = scope.triggerLevel();
    formatMeasurement(Measurement::Mean, v, scope.voltage(ch), level, scope.probeScale(ch));
    char aligned[sizeof level + 1];
    std::strcat(text, withSignCell(level, aligned));
    if (waiting) {
        std::strcat(text, " ");
        std::strcat(text, mode);
    }
}
}

void PanelFeedback::scopeRange(Scope &scope, bool held, bool cancel) {
    adjustment_[0] = 0;
    scope.rangeKey(held, cancel);
}

void PanelFeedback::scopeKey(Scope &scope, Key key, unsigned repeats, uint32_t now) {
    const bool plot = scope.plotView() && !scope.decoderView() && !scope.spectrum() && !scope.recordOverview();
    scope.key(key, repeats, now);
    adjustment_[0] = 0;
    if (!plot || !scope.plotView() || scope.decoderView() || scope.spectrum() || scope.recordOverview() ||
        (key > Key::F3 && (key < Key::Up || key > Key::Right))) return;
    const auto control = scope.control();
    if (control != Scope::Control::Scale && control != Scope::Control::Position && control != Scope::Control::Trigger) return;
    editedAt_ = now;
    const bool horizontal = key == Key::Left || key == Key::Right;
    unsigned ch = scope.selectedChannel();
    char number[14];
    Reading value;
    value.state = ReadingState::Number;
    if (control == Scope::Control::Trigger && !horizontal) {
        triggerDescription(adjustment_, scope, false);
        return;
    }
    if (control == Scope::Control::Trigger) {
        ch = scope.triggerChannel();
        value.counts = int(scope.pretriggerPermille());
        value.decimals = 1;
        numberText(value, number);
    }
    if (scope.triggerPending() && control == Scope::Control::Trigger) std::strcpy(adjustment_, "NEXT ");
    std::strcat(adjustment_, ch == Scope::MathTrace ? "MATH" : channelLabel(scope, ch));
    std::strcat(adjustment_, " ");
    if (control == Scope::Control::Trigger) {
        std::strcat(adjustment_, "PRETRIGGER ");
        std::strcat(adjustment_, number);
        std::strcat(adjustment_, "%");
    } else if (control == Scope::Control::Scale) {
        WaveformMeasurements v;
        v.valid = v.timed = true;
        v.periodNs = scope.nanosecondsPerDiv();
        v.mean = scope.tipUnitsPerDiv(ch);
        char label[12];
        formatMeasurement(horizontal ? Measurement::Period : Measurement::Mean, v,
                          scope.voltage(ch == Scope::MathTrace ? 0 : ch), label);
        if (horizontal) std::strcpy(adjustment_, "TIME ");
        std::strcat(adjustment_, label);
        std::strcat(adjustment_, "/DIV");
    } else {
        value.counts = horizontal ? scope.pan() : scope.offset(ch) * 5;
        value.decimals = horizontal ? 0 : 1;
        numberText(value, number, true);
        if (horizontal) std::strcpy(adjustment_, "PAN ");
        else std::strcat(adjustment_, "POSITION ");
        std::strcat(adjustment_, number);
        std::strcat(adjustment_, " DIV");
    }
}

const char *PanelFeedback::scopeHint(const Scope &scope, bool visible, uint32_t now) {
    if (!visible || !scope.plotView() || scope.decoderView() || scope.spectrum()) {
        tracking_ = false;
        adjustment_[0] = 0;
        return nullptr;
    }
    const bool armed = scope.running() && scope.triggerMode() != Scope::TriggerMode::Auto &&
                       (scope.input() == Scope::Input::Live || scope.demo()) && scope.autoSetup() != Scope::AutoSetup::Searching;
    if (!armed || !tracking_ || events_ != scope.triggerEvents() || triggerRevision_ != scope.triggerRevision()) {
        events_ = scope.triggerEvents();
        triggerRevision_ = scope.triggerRevision();
        waitAt_ = now;
        waiting_[0] = 0;
    }
    tracking_ = armed;
    if (*adjustment_ && now - editedAt_ < 1500) return adjustment_;
    adjustment_[0] = 0;
    if (!armed || now - waitAt_ < 1500) return nullptr;
    if (!*waiting_) triggerDescription(waiting_, scope, true);
    return waiting_;
}

uint16_t Scope::plotColor(PlotColor role) const {
    if (plotOverrides_.has(role)) return plotOverrides_.values[unsigned(role)];
    const auto &ink = PlotSchemes[unsigned(effectivePlotColors(plotColors_))];
    switch (role) {
    case PlotColor::Background: return ink.paper;
    case PlotColor::Grid: return ink.grid;
    case PlotColor::Channel1: return ink.channels[0];
    case PlotColor::Channel2: return ink.channels[1];
    case PlotColor::Math: return ink.channels[2];
    case PlotColor::Reference: return ink.reference;
    case PlotColor::Cursor: return ink.cursorIdle;
    case PlotColor::Trigger: return channelColor(*this, triggerChannel());
    case PlotColor::Fft: return ink.fft;
    case PlotColor::Panel: return Background;
    case PlotColor::Text: return Ink;
    case PlotColor::Secondary: return Muted;
    case PlotColor::Selection: return Green;
    case PlotColor::Readout: return plotOverrides_.get(PlotColor::Text, Ink);
    case PlotColor::TagText: return plotOverrides_.get(PlotColor::Text, Ink);
    case PlotColor::Count: return 0;
    }
    return 0;
}

static void drawScopePanel(uint16_t *pixels, const Scope &scope) {
    Canvas canvas(pixels);
    canvas.clear();
    char number[16];
    const bool opens = !scope.panelValue(scope.panelSelection(), number).text;
    SettingsPage list(canvas, scope.panelTitle(), scope.panelRows(), scope.panelSelection(),
                      scope.panelPage() == Scope::PanelPage::Reading ? SettingAction::Apply :
                      scope.readingSlotSelected() ? SettingAction::EditList :
                      opens ? SettingAction::MenuOpen : SettingAction::Edit);
    for (unsigned i = list.first; i < list.end; ++i) {
        const auto value = scope.panelValue(i, number);
        if (value.left) list.toggle(i, scope.panelLabel(i), value.on, value.left, value.right);
        else list.row(i, scope.panelLabel(i), value.text);
    }
    list.describe(scope.panelHelp());
}

void drawScope(uint16_t *pixels, const Scope &scope, TraceAverage *average, UiColors colors, BatteryState battery, bool statusTint) {
    const RenderTheme applyColors(colors);
    if (scope.panelPage() != Scope::PanelPage::None && !scope.panelChild()) {
        drawScopePanel(pixels,scope);
        Canvas canvas(pixels);
        paintStatusStrip(canvas, Background, {}, battery);
        return;
    }
    ScopeMeasurementCache cache;
    uint32_t reference[ScopeColumns];
    TraceAverage firstFrame;
    ScopePalette paletteCache;
    const int normalTraceAge = scope.triggered() ? FreshNormalTrace : NoNormalTrace;
    const auto tint = scopePlotTint(scope, scopeCaptureBadge(scope, normalTraceAge), statusTint);
    const auto &palette = paletteFor(scope, paletteCache, tint);
    const auto readouts = cache.readouts(scope);
    const auto placement = scopePlacement(scope);
    auto *const plotPixels = pixels + placement.plot * Width;
    const bool timePlot = scope.timeView() && scope.plotView() && !scope.decoderView() && scope.count();
    const auto density = timePlot ? scope.densityMask() & scope.displayedChannels() : 0u;
    const auto saved = referenceWindow(scope);
    TraceColumn traces[ScopeColumns];
    drawScopeFrame(pixels, scope, density ? traces : nullptr, readouts, saved, reference,
                   palette, average ? average : &firstFrame, placement, nullptr, nullptr, nullptr, normalTraceAge);
    if (density) {
        TraceDensity history;
        history.prepare(scope, density, 0);
        const auto *savedTrace = saved.span ? reference : nullptr;
        if (scope.waveformAa()) drawDensity<true>(plotPixels, scope, traces, savedTrace, palette, nullptr, history, 0);
        else drawDensity<false>(plotPixels, scope, traces, savedTrace, palette, nullptr, history, 0);
    }
    char frequency[24]{};
    counterText(scope, readouts, frequency);
    const auto *theme = scopeTheme(scope);
    const auto paper = scopePaper(scope, theme);
    Canvas counterCanvas(pixels, 0, theme, paper);
    Canvas plot(pixels, placement.plot, theme, paper);
    Canvas measurements(pixels, placement.measurements, theme, paper);
    drawScopeTriggerMarker(plot, scope, scopeTriggerRow(scope), scope.triggerChannel());
    drawCounterText(counterCanvas, frequency);
    SpectrumOverlay overlay{};
    if (scope.decoderView() && !scope.decoderSettings() && !scope.decoderDetail()) {
        Canvas c(pixels, 0, theme, paper);
        drawSerialTable(c, serialTable(scope), nullptr, scope);
        if (scope.decoderSplit()) drawSplitMarkers(c, scope);
    }
    if (scope.xy() && scope.pairedRecord() && !scope.measurementMenu() && !scope.triggerMenu() &&
        !scope.decoderView() && !scope.counterMenu() && !scope.settingsPanel()) {
        AdcProjection projection;
        XYPointBitmap seenPairs;
        XYMask trace;
        drawXY(plotPixels, scope, projection, seenPairs, palette, trace);
    }
    if ((scope.spectrum() || scope.spectrumOverlay()) && !scope.measurementMenu() && !scope.triggerMenu() && !scope.decoderView() &&
        !scope.counterMenu() && !scope.cursorMenu() && !scope.settingsPanel()) {
        SpectrumCache cache;
        const auto &data = cache.get(scope);
        overlay = spectrumOverlay(scope, cache);
        drawSpectrumLabels(counterCanvas, measurements, scope, overlay, nullptr);
        drawSpectrumPlot(plotPixels, scope, data, overlay, palette, nullptr, nullptr, true);
    }
    if (cursorView(scope)) {
        int lines[4]{-1, -1, -1, -1};
        cursorLines(scope, lines);
        paintCursorLines(plotPixels, scope, lines, palette, nullptr);
        if (!scope.annotationView())
            drawCursorReadouts(measurements, scope, scope.timeCursors() ? scope.cursorDeltaNs() : 0, scope.cursorDeltaLevel());
    }
    if (scope.annotationView()) drawDecoderAnnotations(measurements, scope);
    auto triggerMark = scopeTriggerMark(scope);
    drawScopeTriggerMark(plotPixels, triggerMark, paper);
    Canvas canvas(pixels);
    StatusStrip strip;
    addScopeStatus(strip, scope, scopeTopBar(scope), overlay, counterCanvas);
    paintStatusStrip(canvas, paper, strip, battery);
}

namespace {
constexpr int BuiltInPlotTop = 75, BuiltInPlotHeight = 82, ArbitraryPlotTop = 93, ArbitraryPlotHeight = 71;
struct GeneratorPositions {
    int frequency, preview;
    int plotTop(bool arbitrary) const { return preview + (arbitrary ? ArbitraryPlotTop : BuiltInPlotTop); }
};

GeneratorPositions generatorPositions(const Generator &generator) {
    if (generator.layoutBlock(0) != GeneratorBlock::Preview) return {};
    constexpr int Start = 34;
    const int preview = generator.arbitrary() ? ArbitraryPlotTop : BuiltInPlotTop;
    return {KeyTop - preview, Start - preview};
}

constexpr const char *WaveNames[] = {"SINE", "SQUARE", "TRIANGLE", "HALF SINE", "POSITIVE SINE", "SAWTOOTH", "ARBITRARY"};
constexpr const char *AwgParameters[] = {"POINT", "DAC CODE", "LENGTH"};
static_assert(std::size(WaveNames) == unsigned(GeneratorWave::Count));

void generatorButtons(Canvas &c, const Generator &generator) {
    const bool awg = generator.arbitrary(), ready = !awg || generator.arbitraryPoints();
    const bool editing = generator.editingFrequency();
    for (unsigned i = 0; i < 4; ++i) keyFrame(c, i, i == 1 && editing, Green);
    tapHoldKey(c, keyX(0), "NEXT WAVE", "PICK WAVE", defaultInk());
    if (editing || awg) menuKeyLabel(c, keyX(1), editing ? "DONE" : "EDIT RATE", defaultInk());
    else tapHoldKey(c, keyX(1), "EDIT FREQ", "SWEEP", defaultInk());
    if (awg) tapHoldKey(c, keyX(2), ready ? "NEXT FIELD" : "", "FILES", defaultInk());
    else if (generator.usesPwm()) menuKeyLabel(c, keyX(2), "LEVELS", defaultInk());
    else tapHoldKey(c, keyX(2), generator.parameter() == Generator::Parameter::LowCode ? "EDIT HIGH" : "EDIT LOW",
                    "LEVELS", defaultInk());
    if (ready) {
        const char *action = generator.enabled() ? "TURN OFF" : "TURN ON";
        c.menuText(keyX(3) + (KeyWidth - 9 * int(std::strlen(action))) / 2, KeyTop + (KeyHeight - 11) / 2, action, defaultInk());
    }
}

void drawGeneratorLayout(Canvas &c, const Generator &generator) {
    constexpr const char *Blocks[] = {"FREQUENCY", "PREVIEW"};
    static_assert(std::size(Blocks) == unsigned(GeneratorBlock::Buttons));
    const SettingsRows list(c, "GEN LAYOUT", std::size(Blocks), generator.layoutRow(), SettingAction::ReadOnly,
                            {"MOVE", HelpIcon::Horizontal});
    for (unsigned row = list.first; row < list.end; ++row)
        list.row(row, Blocks[unsigned(generator.layoutBlock(row))]);
    constexpr const char *actions[] = {"DEFAULT", "DONE"};
    for (unsigned i = 0; i < std::size(actions); ++i) {
        drawFooterKey(c, 2 + i, actions[i], defaultInk(), false, i == 1);
    }
}

void drawAwgBrowser(Canvas &c, const Generator &generator) {
    using File = Generator::AwgFile;
    const auto page = drawMenuPage(c, "AWG FILES", {{"SELECT", HelpIcon::Vertical},
                                       {generator.awgPage() || generator.awgNextPage() ? "PAGE" : nullptr, HelpIcon::Horizontal}});
    c.text(17, 42, "/OPENOSC/AWG", 1, Muted);
    const char *status = nullptr;
    uint16_t ink = Muted;
    switch (generator.awgFile()) {
    case File::Requested:
    case File::PageRequested:
    case File::Listing: status = "READING DIRECTORY"; break;
    case File::OpenRequested:
    case File::Reading: status = "READING CSV"; break;
    case File::CreatingFolder: status = "CREATING FOLDER"; break;
    case File::FolderError: status = "FOLDER ERROR"; ink = importantInk(); break;
    case File::Empty: status = "NO CSV FILES"; break;
    case File::NoStorage: status = "NO FAT VOLUME"; ink = importantInk(); break;
    case File::Invalid: status = "INVALID CSV"; ink = importantInk(); break;
    case File::ReadError: status = "READ ERROR"; ink = importantInk(); break;
    default: break;
    }
    if (status) c.text(MenuPage::ContentRight - width(status, 1), 42, status, 1, ink);
    const auto state = generator.awgFile();
    if (state == File::Invalid) {
        constexpr const char *Reasons[] = {"", "FILE TOO LARGE", "INVALID TEXT", "LINE TOO LONG",
                                           "EXPECTED ONE CODE", "CODE ABOVE 4095", "TOO MANY POINTS", "NEED TWO POINTS"};
        static_assert(std::size(Reasons) == unsigned(Generator::AwgCsvError::TooFew) + 1);
        const auto error = unsigned(generator.awgCsvError());
        int x = 17;
        if (const auto line = generator.awgErrorLine()) {
            Reading value;
            value.state = ReadingState::Number;
            value.counts = int32_t(line);
            char number[14];
            numberText(value, number);
            c.text(x, 184, "LINE", 1, importantInk());
            x += width("LINE ", 1);
            c.text(x, 184, number, 1, importantInk());
            x += width(number, 1) + 7;
        }
        c.text(x, 184, Reasons[error], 1, importantInk());
    }
    if (state != File::PageRequested && state != File::Listing) {
        page.paged(generator.awgPage() != 0, generator.awgNextPage());
        for (unsigned row = 0; row < generator.awgFileCount(); ++row) {
            const int y = 55 + int(row) * 21;
            const auto stripe = page.stripe(row, y - 3, 21);
            const bool selected = row == generator.awgSelection();
            if (selected) c.box(17, y, 2, 9, Green);
            c.text(23, y, generator.awgLabel(row), 1, selected ? highlightInk() : defaultInk());
        }
    }
    if (state == File::Browse || state == File::Invalid || state == File::ReadError) {
        if (generator.awgFileCount()) {
            keyFrame(c, 0, false, Green);
            menuKeyLabel(c, keyX(0), "LOAD", defaultInk());
        }
    }
    keyFrame(c, 3, false, Green, true);
    menuKeyLabel(c, keyX(3), "BACK", backInk());
}

uint16_t generatorTraceInk(const Generator &generator) {
    if (generator.outputRunning()) return uiInk(Blue);
    // Blend neutral text toward the current theme's paper so the preview stays legible.
    return shade565(uiInk(Ink), uiInk(Background), 7);
}

// The generator preview is static. Blend fractional rows into the plot, including
// its grid and point marker, independently of the live scope's smoothing setting.
void generatorTraceColumn(Canvas &c, int x, int a, int b, uint16_t ink) {
    const int top = std::min(a, b), end = std::max(a, b) + Subpixel;
    for (int y = top / Subpixel; y * Subpixel < end; ++y) {
        const int covered = std::min(end, (y + 1) * Subpixel) - std::max(top, y * Subpixel);
        auto *pixel = c.pixelAt(x, y);
        *pixel = waveformShade(ink, *pixel, traceCoverage(covered));
    }
}

void drawOutputOverlay(Canvas &c, const Generator &generator, int centerY) {
    using State = Generator::OutputState;
    const auto state = generator.outputState();
    if (state == State::On) return;
    const char *label = state == State::Off ? "OUTPUT OFF" : state == State::Fault ? "OUTPUT ERROR" :
                        state == State::Starting ? "STARTING" : "STOPPING";
    const int textWidth = 9 * int(std::strlen(label));
    const int left = (Width - textWidth) / 2;
    const auto ink = state == State::Fault ? importantInk() : Yellow;
    c.box(left - 8, centerY - 12, textWidth + 16, 24, Background);
    c.outline(left - 8, centerY - 12, textWidth + 16, 24, ink);
    c.menuText(left, centerY - 5, label, ink);
}

void drawArbitraryGenerator(Canvas &c, const Generator &generator, GeneratorPositions position, bool keepPlot) {
    using Parameter = Generator::ArbitraryParameter;
    const bool rateEdit = generator.editingFrequency();
    const auto field = [&](int x, int y, uint32_t value, int digits, int size, bool selected,
                           const Canvas::RowPaper *paper = nullptr) {
        char text[9]{};
        for (int i = digits - 1; i >= 0; --i) {
            text[i] = char('0' + value % 10);
            value /= 10;
        }
        const char *first = text;
        if (!selected) while (*first == '0' && first[1]) ++first;
        if (paper) paper->text(x, y, first, size, defaultInk());
        else c.text(x, y, first, size, defaultInk());
        if (selected) {
            const int markerX = x + (digits - 1 - int(generator.digit())) * 6 * size;
            const int markerY = y + 8 * size;
            if (paper) fillPixels(c.pixelAt(markerX, markerY), 5 * size, paper->foreground(), 2);
            else c.box(markerX, markerY, 5 * size, 2, Green);
        }
    };
    const auto f = position.frequency, p = position.preview;
    c.text(13, 58 + f, "RATE", 1, rateEdit ? Green : Muted);
    const int rateDigits = int(generator.sampleRateDigits());
    c.text(69 + 12 * rateDigits, 58 + f, "S/S", 1, Muted);
    field(64, 49 + f, generator.sampleRate(), rateDigits, 2, rateEdit);
    if (!generator.arbitraryPoints()) {
        c.centered(142 + p, "NO WAVEFORM LOADED", 1, defaultInk());
        if (!rateEdit) {
            c.centered(154 + p, "UP  CREATE EXAMPLE", 1, helpInk());
        }
        drawOutputOverlay(c, generator, 117 + p);
        generatorButtons(c, generator);
        return;
    }
    c.text(196, 48 + f, "ACTUAL S/S", 1, Muted);
    field(196, 60 + f, generator.actualSampleRate(), rateDigits, 1, false);
    const auto cycle = generator.plan().actualMilliHz;
    c.text(13, 75 + f, "REPEAT Hz", 1, Muted);
    // Display the rounded repetition frequency while preserving the sample rate as the editable value.
    char frequency[12]{};
    unsigned whole = cycle / 1000;
    for (int i = 6; i >= 0; --i) {
        frequency[i] = char('0' + whole % 10);
        whole /= 10;
    }
    frequency[7] = '.';
    frequency[8] = char('0' + cycle / 100 % 10);
    frequency[9] = char('0' + cycle / 10 % 10);
    frequency[10] = char('0' + cycle % 10);
    const char *first = frequency;
    while (*first == '0' && first[1] != '.') ++first;
    c.text(76, 75 + f, first, 1, defaultInk());

    const auto parameter = [&](int x, const char *label, unsigned value, Parameter which) {
        const bool selected = !rateEdit && generator.arbitraryParameter() == which;
        const auto paper = c.selectionFill(selected, x - 3, 170 + p,
                                           std::max(24, width(label, 1)) + 6, 25, c.selection(Green));
        paper.text(x, 172 + p, label, 1, Muted);
        field(x, 183 + p, value, 4, 1, selected, selected ? &paper : nullptr);
    };
    parameter(13, "POINT", generator.arbitraryPoint() + 1, Parameter::Point);
    parameter(115, "DAC CODE", generator.arbitraryCode(), Parameter::Code);
    parameter(221, "LENGTH", generator.arbitraryPoints(), Parameter::Length);

    if (!keepPlot) {
        constexpr int PlotX = 15, PlotWidth = 290, TraceTop = 96, TraceBottom = 160;
        c.outline(12, position.plotTop(true), 296, ArbitraryPlotHeight, Border);
        const unsigned count = generator.arbitraryPoints();
        const int marker = PlotX + int(generator.arbitraryPoint() * PlotWidth / count);
        c.box(marker, TraceTop + p, 1, TraceBottom - TraceTop + 1, Grid);
        const auto y = [p](unsigned code) {
            return (TraceBottom + p) * Subpixel - int(code * (TraceBottom - TraceTop) * Subpixel / 4095);
        };
        int previous = y(generator.sample(0, count));
        const auto traceInk = generatorTraceInk(generator);
        for (int i = 0; i < PlotWidth; ++i) {
            const unsigned start = unsigned(i) * count / PlotWidth;
            const unsigned end = std::max(start + 1, unsigned(i + 1) * count / PlotWidth);
            int top = previous, bottom = previous;
            for (unsigned j = start; j < end; ++j) {
                previous = y(generator.sample(j, count));
                top = std::min(top, previous);
                bottom = std::max(bottom, previous);
            }
            generatorTraceColumn(c, PlotX + i, top, bottom, traceInk);
        }
        drawOutputOverlay(c, generator, position.plotTop(true) + ArbitraryPlotHeight / 2);
    }
    if (generator.awgFile() == Generator::AwgFile::Loaded)
        c.text(174, 75 + f, "CSV LOADED", 1, Green);
    generatorButtons(c, generator);
}

void drawGeneratorFrequency(Canvas &c, const Generator &generator, int offset, uint32_t actualMilliHz, bool replace = false) {
    // A fixed kHz decimal point spans all ten editable milliHz digits.
    char frequency[12];
    auto value = generator.milliHz();
    for (int i = 10; i >= 0; --i) {
        if (i == 4) frequency[i] = '.';
        else { frequency[i] = char('0' + value % 10); value /= 10; }
    }
    frequency[11] = 0;
    constexpr int fx = 116;
    const int fy = 36 + offset;
    if (replace) {
        c.box(fx - 2, fy - 2, 280 - (fx - 2), 21, Background);
        c.box(12, fy + 22, 296, 10, Background);
    }
    const char *unit = "kHz";
    if (generator.editingFrequency()) {
        const unsigned digit = generator.digit();
        const unsigned selected = digit < 6 ? 10 - digit : 9 - digit;
        bool leading = true;
        int x = fx;
        for (unsigned i = 0; frequency[i]; ++i) {
            const char letter[] = {frequency[i], 0};
            leading = leading && i < 3 && frequency[i] == '0';
            c.text(x, fy, letter, 2, i == selected ? highlightInk() : leading ? Muted : defaultInk());
            if (i == selected) c.box(x, fy + 17, width(letter, 2), 2, highlightInk());
            x += frequency[i] == '.' ? 6 : 12;
        }
    } else {
        if (generator.milliHz() < 1000000) {
            unit = "Hz";
            *meterSessionDecimal(frequency, generator.milliHz(), 3) = 0;
        } else {
            unsigned start = 0, end = 11;
            while (start < 3 && frequency[start] == '0') ++start;
            while (end > 8 && frequency[end - 1] == '0') --end;
            frequency[end] = 0;
            std::memmove(frequency, frequency + start, end - start + 1);
        }
        c.text(fx, fy, frequency, 2, defaultInk());
    }
    c.text(fx + width(frequency, 2) + 4, fy + 4, unit, 1, Muted);
    if (generator.editingFrequency()) {
        const auto limit = [](char *out, uint64_t milliHz) {
            const unsigned decimals = milliHz >= 1000000 ? 6 : milliHz >= 1000 ? 3 : 0;
            auto *end = meterSessionDecimal(out, milliHz, decimals);
            std::strcpy(end, decimals == 6 ? "kHz" : decimals == 3 ? "Hz" : "mHz");
        };
        char range[48] = "MIN ";
        limit(range + 4, generator.minimumMilliHz());
        std::strcat(range, "   MAX ");
        limit(range + std::strlen(range), generator.maximumMilliHz());
        c.text(13, fy + 23, range, 1, Muted);
    }
    const bool showActual = actualMilliHz != generator.milliHz();
    if (generator.outputState() == Generator::OutputState::Off && !generator.editingFrequency()) {
        const char *hint = showActual ? "CH1 TIP TO OUT  GND TO GND" :
                                        "SCOPE TEST   CH1 TIP TO GEN OUT   GND TO GND";
        c.text(13, fy + 23, hint, 1, helpInk());
    }
    if (showActual) {
        *meterSessionDecimal(frequency, actualMilliHz, unit[0] == 'k' ? 6 : 3) = 0;
        const int actualX = Width - 12 - width(unit, 1) - 4 - width(frequency, 1);
        c.text(actualX - 40, fy + 23, "ACTUAL", 1, Muted);
        c.text(actualX, fy + 23, frequency, 1, defaultInk());
        c.text(actualX + width(frequency, 1) + 4, fy + 23, unit, 1, Muted);
    }
}

void drawGeneratorFrame(uint16_t *pixels, const Generator &generator, GeneratorPositions position, bool keepPlot) {
    Canvas c(pixels);
    if (keepPlot) {
        const int top = position.plotTop(generator.arbitrary());
        const int bottom = top + (generator.arbitrary() ? ArbitraryPlotHeight : BuiltInPlotHeight);
        c.box(0, 0, Width, top, Background);
        c.box(0, bottom, Width, Height - bottom, Background);
    } else c.clear();
    if (generator.wavePicker()) {
        SettingsRows list(c, "WAVEFORM", std::size(WaveNames), unsigned(generator.waveChoice()), SettingAction::Apply);
        for (unsigned i = 0; i < std::size(WaveNames); ++i)
            list.row(i, WaveNames[i], i == unsigned(generator.wave()) ? "CURRENT" : nullptr);
        if (generator.waveChoice() == GeneratorWave::Arbitrary && !generator.arbitraryPoints() && generator.enabled())
            c.text(16, 193, "NO SAMPLES. APPLY TURNS OUTPUT OFF.", 1, importantInk());
        keyFrame(c, 0, false, Green);
        menuKeyLabel(c, keyX(0), "APPLY", defaultInk());
        keyFrame(c, 3, false, Green, true);
        menuKeyLabel(c, keyX(3), "BACK", backInk());
        return;
    }
    if (generator.awgBrowser()) {
        drawAwgBrowser(c, generator);
        return;
    }
    const auto percent = [](char (&text)[8], unsigned tenths) {
        std::strcpy(meterSessionDecimal(text, tenths, 1), "%");
    };
    if (generator.levelsMenu()) {
        const bool pwm = generator.usesPwm();
        const unsigned row = generator.levelsRow();
        const unsigned count = generator.levelsCount();
        SettingsPage list(c, "LEVELS", count, row, SettingAction::Edit);
        char low[8], high[8], duty[8];
        if (!pwm) {
            percent(low, (generator.low() * 1000 + 2047) / 4095);
            percent(high, (generator.high() * 1000 + 2047) / 4095);
            list.row(0, "LOW LEVEL", low);
            list.row(1, "HIGH LEVEL", high);
        }
        if (pwm || count == 3) {
            percent(duty, generator.duty());
            list.row(pwm ? 0 : 2, "DUTY", duty);
        }
        if (pwm || row == 2) list.describe("SETS THE PERCENT OF EACH CYCLE SPENT HIGH.");
        else list.describe(row ? "SETS THE TOP OF THE WAVEFORM." : "SETS THE BOTTOM OF THE WAVEFORM.",
                           "PERCENT OF THE FULL DAC RANGE.");
        return;
    }
    if (generator.setupMenu()) {
        const unsigned row = generator.setupRow();
        SettingsPage list(c, "GEN SETUP", 3, row, row == 1 ? SettingAction::MenuOpen : SettingAction::Edit);
        list.toggle(0, "SCOPE REF", generator.scopeReference());
        list.row(1, "SWEEP");
        list.toggle(2, "SQUARE DRIVE", generator.squareDrive() == GeneratorSquareDrive::Pwm, "DAC", "PWM");
        if (row == 1) list.describe("SWEEP THE GENERATOR FREQUENCY.", "MEASURE RESPONSE ON CH1 AND CH2.");
        else if (row == 2) list.describe("DAC HAS ADJUSTABLE LEVELS.", "PWM HAS FIXED LEVELS AND ADJUSTABLE DUTY.");
        else list.describe("SHOW THE GENERATOR AS A SCOPE REF.");
        return;
    }
    if (generator.layoutEditor()) {
        drawGeneratorLayout(c, generator);
        return;
    }
    const bool freq = generator.editingFrequency();
    const bool showArrows = freq || !generator.arbitrary() || generator.arbitraryPoints();
    const char *parameter = generator.arbitrary() ? AwgParameters[unsigned(generator.arbitraryParameter())] : "ADJUST";
    const char *horizontal = freq || generator.arbitrary() ? "DIGIT" : "FREQ COARSE";
    drawPanelHeader(c, "GEN", {{showArrows ? horizontal : nullptr, HelpIcon::Horizontal},
                     {showArrows ? (freq ? "VALUE" : parameter) : nullptr, HelpIcon::Vertical}}, {{"[MENU] SETUP"}});
    const auto f = position.frequency, p = position.preview;
    c.text(13, 38 + f, WaveNames[unsigned(generator.wave())], 1, Blue);
    if (generator.arbitrary()) {
        drawArbitraryGenerator(c, generator, position, keepPlot);
        return;
    }
    const auto plan = generator.plan();
    using Parameter = Generator::Parameter;
    c.text(282, 38 + f, plan.pwm() ? "PWM" : "DAC", 1, Muted);
    const auto fieldSelection = generator.parameter();
    drawGeneratorFrequency(c, generator, f, plan.actualMilliHz);

    if (!keepPlot) {
        c.outline(12, position.plotTop(false), 296, BuiltInPlotHeight, Border);
        c.box(13, 115 + p, 294, 1, Border);
        constexpr unsigned Period = 145;
        const unsigned pwmWidth = (Period * generator.duty() + 500) / 1000;
        const auto traceInk = generatorTraceInk(generator);
        const auto row = [&](unsigned phase) {
            const unsigned code = plan.pwm() ? (phase < pwmWidth ? 4095 : 0) : generator.sample(phase, Period);
            return (152 + p) * Subpixel - int(code * 73 * Subpixel / 4095);
        };
        const bool square = generator.wave() == GeneratorWave::Square;
        const bool saw = generator.wave() == GeneratorWave::Sawtooth;
        int previous = row(Period - 1), current = row(0);
        for (unsigned phase = 0; phase < Period; ++phase) {
            const int next = row((phase + 1) % Period);
            const int left = square || (saw && phase == 0) ? previous : (previous + current) / 2;
            const int right = square || (saw && phase + 1 == Period) ? current : (current + next) / 2;
            generatorTraceColumn(c, 15 + int(phase), phase ? left : current, right, traceInk);
            generatorTraceColumn(c, 15 + int(Period + phase), left, right, traceInk);
            previous = current;
            current = next;
        }
        drawOutputOverlay(c, generator, position.plotTop(false) + BuiltInPlotHeight / 2);
    }
    const auto field = [&](int x, const char *name, unsigned tenths, bool selected) {
        char value[8];
        percent(value, tenths);
        const int span = std::max(width(name, 1), width(value, 1));
        if (!freq && selected) {
            const auto fill = c.selection(Green);
            c.filledLabel(x - 3, 168 + p, span + 6, 12, name, fill);
            c.filledLabel(x - 3, 180 + p, span + 6, 12, value, fill);
        } else {
            c.text(x + (span - width(name, 1)) / 2, 170 + p, name, 1, Muted);
            c.text(x + (span - width(value, 1)) / 2, 182 + p, value, 1, defaultInk());
        }
    };
    if (!plan.pwm()) {
        field(13, "LOW LEVEL", (generator.low() * 1000 + 2047) / 4095, fieldSelection == Parameter::LowCode);
        field(86, "HIGH LEVEL", (generator.high() * 1000 + 2047) / 4095, fieldSelection == Parameter::QuickHigh);
    }
    if (generator.wave() == GeneratorWave::Square)
        field(plan.pwm() ? 13 : 159, "DUTY", generator.duty(), fieldSelection == Parameter::Duty);
    const auto voltage = generator.estimatedBuiltinVoltage();
    const auto volts = [&](int x, const char *label, unsigned millivolts, const char *unit) {
        Reading value;
        value.state = ReadingState::Number;
        value.counts = int32_t((millivolts + 50) / 100);
        value.decimals = 1;
        char number[14], estimate[32];
        numberText(value, number);
        std::strcpy(estimate, label);
        std::strcat(estimate, number);
        std::strcat(estimate, unit);
        c.text(x, 194 + p, estimate, 1, Muted);
    };
    volts(13, "EST LOW ", voltage.lowMillivolts, " V");
    volts(116, "HIGH ", voltage.highMillivolts, " V");
    const unsigned swing = voltage.peakToPeakMillivolts();
    if (swing && swing < 50) c.text(220, 194 + p, "<0.1 Vpp", 1, Muted);
    else volts(220, "", swing, " Vpp");
    generatorButtons(c, generator);
}

constexpr char GeneratorOutputLabel[] = "GEN ON";
}

void drawGenerator(uint16_t *pixels, const Generator &generator, BatteryState battery) {
    drawGeneratorFrame(pixels, generator, generatorPositions(generator), false);
    Canvas canvas(pixels);
    StatusStrip strip;
    if (generator.outputRunning()) strip.text(StatusPriority::Output, GeneratorOutputLabel, Yellow, true);
    paintStatusStrip(canvas, Background, strip, battery);
}

void drawStorageRecovery(uint16_t *pixels, const char *title, const char *const *lines, unsigned count,
                         const char *keys, bool warning) {
    Canvas canvas(pixels);
    canvas.clear();
    drawPanelHeader(canvas, title);
    StatusStrip strip;
    if (warning) strip.text(StatusPriority::Power, "STORAGE ALERT", importantInk());
    paintStatusStrip(canvas, Background, strip);
    canvas.box(15, 48, Width - 30, 1, canvas.border());
    for (unsigned i = 0; i < count; ++i)
        if (lines[i]) canvas.text(15, 60 + int(i) * 25, lines[i], 1, defaultInk());
    if (keys) canvas.text(15, 212, keys, 1, helpInk());
}

void drawStartupSplash(uint16_t *clearedPixels) {
    Canvas canvas(clearedPixels);
    paintStatusStrip(canvas, Background);
    canvas.centered(100, "CARLOSC", 2, White);
    canvas.centered(131, "STARTING", 1, Cyan);
}

void drawFlashDetection(uint16_t *pixels) {
    Canvas canvas(pixels);
    canvas.clear();
    paintStatusStrip(canvas, Background);
    drawPanelHeader(canvas, "DETECTING FLASH MEMORY");
}

namespace {
struct BatteryHeader {
    static constexpr int FillWidth = 20, BatteryWidth = FillWidth + 2, BatteryHeight = 10;
    static constexpr int BoltSpace = 7;
    static constexpr int iconRight = StatusStrip::Right - 2, iconLeft = iconRight - BatteryWidth;
    static bool charging(const BatteryState &battery) { return battery.valid && battery.charging(); }

    static int statusRight(bool percent, const BatteryState &battery) {
        if (!battery.valid) return iconLeft - width("--", 1) - 10;
        const int labelSpace = width(percent ? "100%" : "0.00V", 1) + 2;
        return iconLeft - labelSpace - (charging(battery) ? BoltSpace : 0) - 8;
    }

    void draw(Canvas &canvas, const BatteryState &battery, const PowerSettings &settings, uint16_t paper) const {
        constexpr int PercentPerColumn = 100 / FillWidth, QuarterWidth = FillWidth / 4;
        const int charge = std::min(unsigned(battery.percent), 100u);
        const int filled = charge / PercentPerColumn, remainder = charge % PercentPerColumn;
        const int top = 1;
        if (!battery.valid) {
            canvas.outline(iconLeft, top, BatteryWidth, BatteryHeight, Muted);
            canvas.box(iconRight, top + 3, 2, 4, Muted);
            canvas.text(iconLeft - width("--", 1) - 2, 2, "--", 1, Muted);
            return;
        }
        int labelLeft = iconLeft;
        {
            char label[14];
            Reading value;
            value.state = ReadingState::Number;
            value.counts = settings.batteryPercent ? battery.percent : (battery.millivolts + 5) / 10;
            value.decimals = settings.batteryPercent ? 0 : 2;
            numberText(value, label);
            std::strcat(label, settings.batteryPercent ? "%" : "V");
            labelLeft = iconLeft - 2 - width(label, 1);
            canvas.text(labelLeft, 2, label, 1, Ink);
        }
        {
            const auto ink = settings.batteryColorByPercent ? (charge <= 20 ? EstimateRed : charge < 50 ? Yellow : Green) :
                                                               (battery.low ? Yellow : Green);
            canvas.outline(iconLeft, top, BatteryWidth, BatteryHeight, ink);
            canvas.box(iconRight, top + 3, 2, 4, ink);
            if (charging(battery)) {
                const int x = labelLeft - BoltSpace, y = top + 1;
                canvas.box(x + 2, y, 2, 1, Yellow);
                canvas.box(x + 1, y + 1, 2, 2, Yellow);
                canvas.box(x, y + 3, 5, 1, Yellow);
                canvas.box(x + 2, y + 4, 2, 1, Yellow);
                canvas.box(x + 1, y + 5, 2, 1, Yellow);
                canvas.box(x, y + 6, 2, 1, Yellow);
            }
            canvas.box(iconLeft + 1, top + 1, filled, BatteryHeight - 2, ink);
            constexpr unsigned QuarterCoverage = 11, FullCoverage = 15;
            const auto shadeColumn = [&](int column, unsigned coverage) {
                const auto shade = shade565(uiInk(ink), uiInk(paper), coverage);
                for (int y = top + 1; y < top + BatteryHeight - 1; ++y)
                    *canvas.pixelAt(iconLeft + column, y) = shade;
            };
            for (int column = QuarterWidth; column <= filled && column < FillWidth; column += QuarterWidth)
                shadeColumn(column, QuarterCoverage);
            if (remainder) {
                const int column = filled + 1;
                const unsigned coverage = column < FillWidth && column % QuarterWidth == 0 ? QuarterCoverage : FullCoverage;
                shadeColumn(column, (coverage * remainder + PercentPerColumn / 2) / PercentPerColumn);
            }
        }
    }
};

// Battery owns the right edge. Callers supply priorities only for the remaining space.
void paintStatusStrip(Canvas &canvas, uint16_t paper, StatusStrip strip,
                      const BatteryState &battery, const PowerSettings &settings, bool usb, bool low, const Generator *source) {
    canvas.box(0, 0, Width, 11, paper);
    BatteryHeader{}.draw(canvas, battery, settings, paper);
    if (usb) strip.text(StatusPriority::Usb, "SERIAL DEBUG", Cyan, true);
    if (low) strip.text(StatusPriority::Low, "LOW", EstimateRed, true);
    const int right = BatteryHeader::statusRight(settings.batteryPercent, battery);
    if (source) {
        constexpr const char *Shapes[]{"SINE", "SQUARE", "TRI", "HALF", "POS", "SAW", "ARB"};
        static_assert(std::size(Shapes) == unsigned(GeneratorWave::Count));
        char label[36] = "GEN ON ";
        std::strcat(label, Shapes[unsigned(source->wave())]);
        std::strcat(label, " ");
        const auto milliHz = source->milliHz();
        const bool khz = milliHz >= 1000000;
        std::strcpy(meterSessionDecimal(label + std::strlen(label), milliHz, khz ? 6 : 3), khz ? "kHz" : "Hz");
        strip.expandBadge(StatusPriority::Output, label, right, StatusPriority::Help);
    }
    strip.draw(canvas, right);
}
}

void drawLcdFps(uint16_t *pixels, int fps, unsigned coreMHz) {
    // Leave the instrument status line between the battery and the counter.
    constexpr int right = 315;
    constexpr int y = 23;
    char label[12] = "-- FPS";
    if (fps >= 0) std::strcpy(meterSessionDecimal(label, unsigned(std::min(fps, 999))), " FPS");
    Canvas canvas(pixels);
    const int fpsCell = width("999 FPS", 1);
    canvas.box(right - fpsCell, y, fpsCell, 7, Background);
    canvas.text(right - width(label, 1), y, label, 1, EstimateRed);
    if (coreMHz) {
        const int clockRight = right - fpsCell - 5;
        const int clockCell = width("999 MHZ", 1);
        std::strcpy(meterSessionDecimal(label, std::min(coreMHz, 999u)), " MHZ");
        canvas.box(clockRight - clockCell, y, clockCell, 7, Background);
        canvas.text(clockRight - width(label, 1), y, label, 1, EstimateRed);
    }
}

static void drawScreenshotPage(uint16_t *pixels, const ScreenshotViewer &viewer) {
    using State = ScreenshotViewer::State;
    if (viewer.state() == State::Preview) {
        viewer.drawImage(pixels);
        Canvas c(pixels);
        constexpr int InsetX = 8, Top = 31, Bottom = Height - 4;
        c.box(0, 11, Width, Top - 11, Background);
        c.outline(InsetX, Top, Width - 2 * InsetX, Bottom - Top, color(255, 0, 0));
        drawPanelHeader(c, "SCREEN CAP", {}, {{"[MODE] EXIT"}});
        return;
    }
    Canvas c(pixels);
    c.clear();
    const auto state = viewer.state();
    if (state == State::Ready && viewer.count())
        drawPanelHeader(c, "SCREENSHOTS", {{"SELECT", HelpIcon::Vertical},
                        {viewer.previous() || viewer.more() ? "PAGE" : nullptr, HelpIcon::Horizontal}});
    else drawPanelHeader(c, "SCREENSHOTS");
    const MenuPage page(c);
    const char *actions[] = {"", "", "", "BACK"};
    if (state == State::ConfirmDelete || state == State::Deleting) {
        const bool confirm = state == State::ConfirmDelete;
        c.text(15, 44, confirm ? "DELETE THIS SCREENSHOT?" : "DELETING SCREENSHOT", 1, importantInk(Yellow));
        const auto *name = viewer.name(viewer.selected());
        for (int y = 66; *name; y += 14) {
            char line[46];
            const auto length = std::min(std::strlen(name), sizeof line - 1);
            std::memcpy(line, name, length);
            line[length] = 0;
            fileLabel(c, 15, y, line, 1, defaultInk());
            name += length;
        }
        actions[0] = confirm && viewer.canDelete() ? "DELETE" : "";
        actions[3] = confirm ? "CANCEL" : "";
    } else if (state == State::ConfirmClear) {
        c.text(15, 44, "DELETE ALL SCREENSHOTS?", 1, importantInk(Yellow));
        c.text(15, 66, "PNG AND BMP FILES", 1, defaultInk());
        actions[0] = viewer.canDelete() ? "DELETE" : "";
        actions[3] = "CANCEL";
    } else if (state == State::Clearing) {
        c.text(15, 44, viewer.stopping() ? "STOPPING AFTER CURRENT FILE" : "CLEARING SCREENSHOTS", 1, importantInk(Yellow));
        actions[3] = viewer.stopping() ? "" : "STOP";
    } else if (state == State::Ready && viewer.count()) {
        page.paged(viewer.previous(), viewer.more());
        for (unsigned i = 0; i < viewer.count(); ++i) {
            const int y = 44 + 20 * int(i);
            const auto stripe = page.stripe(i, y - 4, 20);
            const bool selected = i == viewer.selected();
            if (selected) c.box(17, y - 3, 2, 13, highlightInk());
            constexpr int NameX = 24, NameWidth = MenuPage::ContentRight - NameX;
            browserFilename(c, NameX, y, viewer.name(i), NameWidth, NameWidth, selected, selected ? highlightInk() : defaultInk());
        }
        actions[0] = "OPEN";
        if (viewer.canDelete()) {
            actions[1] = "CLEAR ALL";
            actions[2] = "DELETE";
        }
    } else {
        const auto *message = state == State::Loading ? "OPENING IMAGE" : state == State::Listing ? "READING RECOVERY DISK" :
                              state == State::ReadError ? "CANNOT OPEN IMAGE" :
                              state == State::DeleteError ? "DELETE FAILED" : "NO SCREENSHOTS";
        c.text(15, 44, message, 1, state == State::ReadError || state == State::DeleteError ? importantInk(Yellow) : Muted);
        if (state == State::DeleteError) actions[1] = "REFRESH";
    }
    if ((state == State::Clearing || state == State::Ready || state == State::DeleteError) && viewer.cleared()) {
        char count[16];
        *meterSessionDecimal(count, viewer.cleared()) = 0;
        c.text(15, 190, count, 1, defaultInk());
        c.text(20 + width(count, 1), 190, "REMOVED", 1, Muted);
    }
    for (unsigned i = 0; i < 4; ++i) {
        drawFooterKey(c, i, actions[i], defaultInk(), false, i == 3);
    }
}

void drawScreenshotViewer(uint16_t *pixels, const ScreenshotViewer &viewer, const PowerSettings &settings,
                          UiColors colors, BatteryState battery, bool usbConnected, bool lowBatteryMode) {
    const RenderTheme theme(viewer.state() == ScreenshotViewer::State::Preview ? UiColors{UiTheme::Dark} : colors);
    drawScreenshotPage(pixels, viewer);
    Canvas canvas(pixels);
    paintStatusStrip(canvas, Background, {}, battery, settings, usbConnected,
                     lowBatteryMode && battery.valid && !battery.external);
}

bool Display::update(uint16_t *pixels, unsigned back, const Meter &meter, const Scope &scope, uint32_t now,
                     const Generator *generator, Presentation *presentation, PowerWarning powerWarning, BatteryState battery,
                     const char *notice, unsigned powerHoldStep, StartupNotice startup, bool probeOutput,
                     bool voltageWarning, bool usbConnected, bool lowBatteryMode, HoldPrompt holdPrompt,
                     const ScreenshotViewer *viewer) {
    const bool showLow = lowBatteryMode && battery.valid && !battery.external;
    const auto colors = displayUiColors(meter.uiColors(), showLow || meter.outdoorMode());
    const auto &powerSettings = meter.powerSettings();
    if (batteryColorByPercent_ != powerSettings.batteryColorByPercent ||
        alternatingRows_ != powerSettings.alternatingRows || scopeStatusTint_ != powerSettings.scopeStatusTint ||
        lowBatteryMode_ != showLow || !(uiColors_ == colors)) {
        if (!(uiColors_ == colors)) scopePalette_.key = UINT32_MAX;
        uiColors_ = colors;
        batteryColorByPercent_ = powerSettings.batteryColorByPercent;
        alternatingRows_ = powerSettings.alternatingRows;
        scopeStatusTint_ = powerSettings.scopeStatusTint;
        lowBatteryMode_ = showLow;
        invalidate();
    }
    const RenderTheme renderTheme(uiColors_, alternatingRows_);
    const bool lightTheme = renderingLight;
    if (presentation) *presentation = {};
    const bool hasRecord = scope.count() != 0;
    const bool newObservedRecord = hasRecord && (!seenRecordValid_ || seenRecord_ != scope.recordRevision());
    if (newObservedRecord) {
        seenRecord_ = scope.recordRevision();
        seenRecordAt_ = now;
    }
    seenRecordValid_ = hasRecord;
    auto &front = frames_[back ^ 1];
    auto &cached = frames_[back];
    if (!battery.valid) battery = {};
    const bool batteryPercent = powerSettings.batteryPercent;
    const bool trimVoltage = meter.powerSetup() && meter.batteryTrim();
    if (batteryPercent && !trimVoltage) battery.millivolts = 0;
    const bool generatorOutput = generator && generator->outputRunning();
    const bool recording = meter.logState() == MeterLogState::Recording;
    const auto sameStatus = [&](const Frame &frame) {
        return frame.lightTheme == lightTheme && frame.battery == battery && frame.batteryPercent == batteryPercent &&
               frame.usbConnected == usbConnected && frame.lowBatteryMode == showLow &&
                frame.generatorOutput == generatorOutput && frame.probeOutput == probeOutput &&
                frame.meterRecording == recording &&
               frame.powerWarning == powerWarning &&
               !std::strncmp(frame.notice, notice ? notice : "", sizeof frame.notice - 1);
    };

    const bool viewerVisible = viewer && viewer->active() && !powerHoldStep && !startup && !voltageWarning &&
                               powerWarning != PowerWarning::LowBattery;
    const bool darkViewer = viewerVisible && viewer->state() == ScreenshotViewer::State::Preview;
    bool redrawStatus = true, scopeStatus = false, historyStatus = false, sourceDetail = false;
    bool sameScopeImage = false;
    uint16_t paper = Background;
    // Paint the selected page first, then composite the shared header.
    const bool drawn = [&] {
    if (voltageWarning && !powerHoldStep) {
        const auto &limits = meter.powerSettings().batteryLimits;
        const unsigned choice = limits.warning;
        const uint8_t phase = uint8_t(1 + (now / 500) % 2 + 2 * choice);
        if (front.voltagePhase == phase && sameStatus(front)) return false;
        Canvas canvas(pixels);
        if (!cached.voltagePhase || (cached.voltagePhase - 1) / 2 != (phase - 1) / 2 || cached.lightTheme != lightTheme) {
            canvas.clear();
            const unsigned mv = limits.highMv();
            drawPanelHeader(canvas, "BATTERY VOLTAGE ALERT");
            char condition[] = "ABOVE 4.20 V";
            condition[8] = char('0' + mv / 100 % 10);
            condition[9] = char('0' + mv / 10 % 10);
            canvas.centered(84, "BATTERY VOLTAGE IS CURRENTLY", 1, Ink);
            canvas.centered(101, condition, 2, importantInk());
            canvas.centered(139, "IF CHARGING, UNPLUG USB.", 1, Ink);
            canvas.centered(170, "HOLD HOLD/SAVE FOR 3 SEC TO DISMISS", 1, Ink);
        }
        const auto border = (phase & 1) ? color(255, 32, 32) : color(108, 22, 22);
        for (int i = 0; i < 3; ++i) canvas.outline(12 + i, 35 + i, Width - 24 - 2 * i, 166 - 2 * i, border);
        cached.valid = false;
        cached.startupDialog = false;
        cached.powerHoldStep = 0;
        cached.holdPrompt = {};
        cached.voltagePhase = phase;
        cached.lightTheme = lightTheme;
        return true;
    }
    cached.voltagePhase = 0;
    if (powerHoldStep) {
        if (front.powerHoldStep == powerHoldStep && sameStatus(front)) return false;
        Canvas canvas(pixels);
        constexpr int X = 59, Y = 128, StepWidth = 10;
        if (!cached.powerHoldStep || cached.lightTheme != lightTheme) {
            canvas.clear();
            drawPanelHeader(canvas, "POWER OFF", {}, {{"HOLD [POWER]"}});
            canvas.outline(X - 1, Y - 1, StepWidth * PowerHold::Steps + 2, 12, Border);
            cached.powerHoldStep = 0;
        }
        const int oldWidth = StepWidth * cached.powerHoldStep;
        const int newWidth = StepWidth * int(powerHoldStep);
        if (newWidth > oldWidth) canvas.box(X + oldWidth, Y, newWidth - oldWidth, 10, Yellow);
        if (oldWidth > newWidth) canvas.box(X + newWidth, Y, oldWidth - newWidth, 10, Background);
        cached.valid = false;
        cached.startupDialog = false;
        cached.powerHoldStep = uint8_t(powerHoldStep);
        cached.holdPrompt = {};
        cached.lightTheme = lightTheme;
        return true;
    }
    if (startup) {
        if (front.startupDialog && sameStatus(front)) return false;
        Canvas canvas(pixels);
        canvas.clear();
        canvas.outline(12, 46, Width - 24, 148, Border);
        drawPanelHeader(canvas, "STARTUP NOTICE", {}, {{"[F1] CONFIRM"}});
        if (startup.reset) canvas.centered(startup.storage ? 102 : 111, startup.reset, 1, Ink);
        if (startup.storage) canvas.centered(startup.reset ? 124 : 111, startup.storage, 1, Ink);
        cached.valid = false;
        cached.powerHoldStep = 0;
        cached.holdPrompt = {};
        cached.startupDialog = true;
        cached.lightTheme = lightTheme;
        cached.powerWarning = powerWarning;
        return true;
    }
    cached.startupDialog = false;
    if (viewerVisible) {
        if (front.screenshot && front.screenshotRevision == viewer->revision() && sameStatus(front)) return false;
        const RenderTheme viewerTheme(darkViewer ? UiColors{UiTheme::Dark} : colors);
        drawScreenshotPage(pixels, *viewer);
        cached.valid = false;
        cached.powerHoldStep = 0;
        cached.holdPrompt = {};
        cached.screenshot = true;
        cached.screenshotRevision = viewer->revision();
        return true;
    }
    if (holdPrompt && powerWarning == PowerWarning::None) {
        if (front.holdPrompt == holdPrompt && sameStatus(front)) return false;
        constexpr const char *Buttons[]{"F1", "F2", "F3", "F4", "REL", "RANGE", "HOLD/SAVE", "MODE",
                                        "UP", "DOWN", "LEFT", "RIGHT", "MENU"};
        static_assert(std::size(Buttons) == unsigned(Key::Count));
        constexpr int X = 60, Y = 132, StepWidth = 10;
        Canvas canvas(pixels);
        const bool ready = holdPrompt.step == PowerHold::Steps;
        const bool sameAction = cached.holdPrompt.key == holdPrompt.key && cached.holdPrompt.action == holdPrompt.action;
        unsigned oldStep = cached.holdPrompt.step;
        if (!sameAction || cached.lightTheme != lightTheme || (oldStep == PowerHold::Steps) != ready) {
            canvas.clear();
            const auto *button = Buttons[unsigned(holdPrompt.key)];
            if (ready) canvas.centered(60, "RELEASE TO OPEN", 1, helpInk());
            else holdHint(canvas, (Width - HoldActionOffset - width(button, 1)) / 2, 60, button);
            drawPanelHeader(canvas, holdPrompt.action);
            canvas.outline(X - 1, Y - 1, StepWidth * PowerHold::Steps + 2, 12, Border);
            if (!ready) canvas.centered(163, "RELEASE EARLY TO TAP", 1, Muted);
            oldStep = 0;
        }
        if (holdPrompt.step > oldStep) canvas.box(X + StepWidth * int(oldStep), Y,
                                                  StepWidth * int(holdPrompt.step - oldStep), 10, defaultInk());
        if (holdPrompt.step < oldStep) canvas.box(X + StepWidth * int(holdPrompt.step), Y,
                                                  StepWidth * int(oldStep - holdPrompt.step), 10, Background);
        cached.valid = false;
        cached.powerHoldStep = 0;
        cached.holdPrompt = holdPrompt;
        cached.lightTheme = lightTheme;
        return true;
    }
    cached.holdPrompt = {};
    const bool rotationsVisible = meter.rotationMenu();
    const bool setupVisible = sharedSetupVisible(meter, scope, generator);
    const bool scopeSettings = scope.panelPage() >= Scope::PanelPage::Setup && meter.info();
    const bool panelMenu = !rotationsVisible && !scope.panelChild() &&
        (scopeSettings || (scope.panelPage() != Scope::PanelPage::None && scope.active() &&
                           !setupVisible && !(generator && generator->active())));
    const bool settingsEditor = scopeSettings && scope.panelChild();
    const bool generatorVisible = !rotationsVisible && !panelMenu && !settingsEditor && !setupVisible && generator && generator->active();
    const bool scopeVisible = !rotationsVisible && !panelMenu && (settingsEditor || (!setupVisible && scope.active()));
    sourceDetail = scopeVisible && !generatorVisible && generatorOutput && !generator->outputApplying();
    const bool clearHistoryPending = !rotationsVisible && !scopeVisible && !generatorVisible &&
                                     meter.clearHistoryPending();
    const bool historyCleared = !rotationsVisible && !scopeVisible && !generatorVisible && meter.historyCleared(now);
    const bool sameBattery = front.battery == battery;
    const auto sameScreen = [&](const Frame &frame, bool reuseNoticeArea = false) {
        return frame.valid && frame.panelMenu == panelMenu && frame.batteryPercent == batteryPercent && frame.usbConnected == usbConnected && frame.lowBatteryMode == showLow &&
               (!usbConnected || (frame.battery.valid == battery.valid && frame.battery.charging() == battery.charging())) &&
               frame.rotationMenu == rotationsVisible && frame.scope == scopeVisible &&
               (!scopeVisible || generatorVisible ||
                (frame.generatorPlot.wave == (sourceDetail ? generator->wave() : GeneratorWave::Count) &&
                 (!sourceDetail || frame.generatorFrequency.frequency == generator->milliHz()))) &&
               frame.generator == generatorVisible && frame.lightTheme == lightTheme &&
               frame.clearHistoryPending == clearHistoryPending &&
               frame.historyCleared == historyCleared &&
                frame.generatorOutput == generatorOutput && frame.probeOutput == probeOutput &&
                frame.meterRecording == recording &&
               frame.powerWarning == powerWarning &&
               (notice ? ((reuseNoticeArea && *notice && frame.notice[0]) ||
                          !std::strncmp(frame.notice, notice, sizeof frame.notice - 1)) : !frame.notice[0]);
    };
    const bool frontScreen = sameScreen(front);
    const auto startFrame = [&] {
        Frame next;
        next.valid = true;
        next.panelMenu = panelMenu;
        next.scope = scopeVisible;
        if (sourceDetail) {
            next.generatorPlot.wave = generator->wave();
            next.generatorFrequency.frequency = generator->milliHz();
        }
        next.generator = generatorVisible;
        next.generatorOutput = generatorOutput;
        next.meterRecording = recording;
        next.probeOutput = probeOutput;
        next.lightTheme = lightTheme;
        next.powerWarning = powerWarning;
        if (notice) std::strncpy(next.notice, notice, sizeof next.notice - 1);
        next.battery = battery;
        next.usbConnected = usbConnected;
        next.lowBatteryMode = showLow;
        next.batteryPercent = batteryPercent;
        return next;
    };
    const auto previousBattery = cached.battery;
    bool statusChanged = !sameScreen(cached) || !(previousBattery == battery);
    bool fullRedraw;
    // The meter's idle path only needs its readout state.
    if (rotationsVisible) {
        if (frontScreen && sameBattery && front.rotationRevision == meter.rotationRevision()) return false;
        drawMeterFrame(pixels, meter, now, nullptr);
        cached.scope = cached.generator = cached.scopeWaveform = false;
        cached.panelMenu = false;
        cached.valid = cached.rotationMenu = true;
        cached.clearHistoryPending = false;
        cached.historyCleared = false;
        cached.generatorOutput = generatorOutput;
        cached.probeOutput = probeOutput;
        cached.rotationRevision = meter.rotationRevision();
        cached.lightTheme = lightTheme;
        cached.powerWarning = powerWarning;
        std::strncpy(cached.notice, notice ? notice : "", sizeof cached.notice - 1);
        cached.battery = battery;
        cached.usbConnected = usbConnected;
        cached.lowBatteryMode = showLow;
        cached.batteryPercent = batteryPercent;
        fullRedraw = true;
    } else if (panelMenu) {
        if (frontScreen && sameBattery && front.scopeLayout == scope.layoutRevision()) return false;
        drawScopePanel(pixels,scope);
        cached = startFrame();
        cached.scopeLayout = scope.layoutRevision();
        fullRedraw = true;
    } else if (clearHistoryPending) {
        if (frontScreen && sameBattery) return false;
        drawMeterFrame(pixels, meter, now, nullptr);
        cached = startFrame();
        cached.clearHistoryPending = true;
        fullRedraw = true;
    } else if (!scopeVisible && !generatorVisible) {
        MeterFrame next;
        next.reading = meter.display(now);
        next.info = meter.info();
        const bool formatted = !next.info && (meter.hideTrailingZeros() || usesDisplayFormat(next.reading.function));
        bool numberReady = false;
        const auto prepareNumber = [&]() {
            if (numberReady) return;
            const auto &before = front.meter.reading;
            const auto &after = next.reading;
            const bool sameInput = frontScreen && !front.meter.info && front.meter.displayRevision == meter.displayRevision() &&
                                   before.function == after.function &&
                                   before.state == after.state && before.counts == after.counts &&
                                   before.unit == after.unit && before.decimals == after.decimals;
            next.displayNumber = sameInput ? front.meter.displayNumber : displayedNumber(after, meter.fullReadoutDetail(), meter.hideTrailingZeros());
            numberReady = true;
        };
        if (next.reading.function == Function::Temperature) {
            next.junctionDeciC = int16_t(meter.displayedJunctionDeciC());
            next.junctionSource = meter.junctionSource();
            next.temperatureUnit = meter.temperatureUnit();
        }
        next.trendVisible = meter.view() == MeterView::Trend;
        next.trendSamples = next.trendVisible && meter.trendCount();
        next.dialVisible = meter.view() == MeterView::Analog;
        next.statsVisible = meter.statisticsVisible();
        next.largeReadout = meter.largeReadout() && meter.view() == MeterView::Digits && !next.info;
        next.barVisible = meter.view() == MeterView::Bar;
        next.barScaleUnit = next.barVisible && meter.barScaleUnit();
        const bool showCharge = !next.info && MeterCharge::supported(next.reading.function);
        if (showCharge) next.charge = meter.charge();
        if ((next.dialVisible || next.barVisible) && !next.info) {
            const auto &a = front.meter.reading, &b = next.reading;
            const bool sameGaugeInput = frontScreen &&
                !front.meter.info && (front.meter.dialVisible || front.meter.barVisible) &&
                a.function == b.function && a.unit == b.unit && a.state == b.state && a.counts == b.counts &&
                a.decimals == b.decimals && a.negativeOverload == b.negativeOverload;
            next.dial = sameGaugeInput ? front.meter.dial : meterDial(b);
        }
        if (!next.info && (next.statsVisible || next.trendVisible)) next.statisticsRevision = meter.statisticsRevision();
        if (next.statsVisible && !next.info) {
            if (meterStatsRevision_ != next.statisticsRevision) {
                meterStats_ = displayStatistics(meter.selected(), meter.settledStatistics(), meter.highDetail(), meter.hideTrailingZeros());
                meterStatsRevision_ = next.statisticsRevision;
            }
            next.stats = meterStats_;
            if (next.reading.state == ReadingState::Number && statisticsUseOneUnit(next.stats)) {
                if (formatted) prepareNumber();
                next.sharedStatsUnit = next.stats.values[0].unit == (formatted ? next.displayNumber.unit : next.reading.unit);
            }
        }
        next.rangeStepping = meter.rangeStepping();
        next.serialOutput = meter.serialOutput();
        next.serialBlocked = next.serialOutput && meter.serialBlocked();
        next.live = meter.live(now);
        next.changing = meter.changing();
        next.error = meter.failed();
        next.hold = meter.held();
        next.holdPhase = meter.holdPhase();
        next.blockedFunction = meter.showBlockedFunction(now);
        next.holdSeconds = uint8_t(meter.holdSeconds(now));
        next.holdSetupRevision = meter.holdSetupRevision();
        next.powerSetupRevision = meter.powerSetupRevision();
        if (next.info && meter.setupPage() == Meter::SetupPage::ProbeZero)
            next.probeCandidate = int16_t(meter.probeZeroCandidate(now));
        else if (next.info && meter.setupPage() == Meter::SetupPage::TypeKCalibration)
            next.probeCandidate = int16_t(meter.typeKCandidate(now));
        next.displayRevision = meter.displayRevision();
        if (meter.voltageToolOpen())
            next.reading = meter.voltageToolReading(meter.setupPage() == Meter::SetupPage::BatteryEstimate ?
                                                    Function::Dc : meter.voltageReference().function(), now);
        if (const auto *ref = meter.relativeReference())
            next.zeroReference = {ref->counts, ref->decimals, ref->unit};
        next.relative = meter.relative() || next.reading.chipRelative;
        next.shortHint = possibleShort(next.reading, next.relative);
        if (!next.info && meter.view() == MeterView::Digits) {
            const auto &before = front.meter.reading;
            const auto &after = next.reading;
            const bool sameReading = frontScreen && !front.meter.info && !front.meter.trendVisible &&
                !front.meter.dialVisible && !front.meter.barVisible && front.meter.relative == next.relative &&
                before.function == after.function && before.state == after.state && before.estimate == after.estimate &&
                before.counts == after.counts && before.decimals == after.decimals && before.unit == after.unit;
            next.part = sameReading ? front.meter.part : preferredPart(after, next.relative);
            next.diode = sameReading ? front.meter.diode : diodeHint(after, next.relative);
        }
        const auto sameLayout = [&](const MeterFrame &old) {
            return old.reading.function == next.reading.function && old.shortHint == next.shortHint &&
                   (!meter.voltageToolOpen() || (!meterDigitsChanged(old.reading, next.reading) &&
                                                old.reading.unit == next.reading.unit &&
                                                !(old.reading.frequency != next.reading.frequency))) &&
                   !(old.part != next.part) && old.diode == next.diode &&
                   old.probeCandidate == next.probeCandidate && old.info == next.info && old.displayRevision == next.displayRevision && old.statsVisible == next.statsVisible &&
                   old.trendVisible == next.trendVisible && old.dialVisible == next.dialVisible &&
                   old.largeReadout == next.largeReadout && old.barVisible == next.barVisible && old.barScaleUnit == next.barScaleUnit &&
                   (!next.info || (old.junctionDeciC == next.junctionDeciC &&
                                   old.junctionSource == next.junctionSource &&
                                   old.temperatureUnit == next.temperatureUnit &&
                                   old.serialOutput == next.serialOutput && old.serialBlocked == next.serialBlocked &&
                                   old.holdSetupRevision == next.holdSetupRevision &&
                                   old.powerSetupRevision == next.powerSetupRevision));
        };
        const auto changed = [&](const MeterFrame &frame, const MeterTrendCache &plot) {
            if (next.info) return 0u;
            const auto &a = frame.reading, &b = next.reading;
            unsigned regions = 0;
            if (b.function == Function::Resistance && frame.relative != next.relative) regions |= Status;
            if (b.function == Function::Continuity &&
                lowContinuityResistance(a, frame.relative) != lowContinuityResistance(b, next.relative)) regions |= Status;
            if (a.state != b.state || a.estimate != b.estimate || a.unit != b.unit ||
                a.decimals != b.decimals || a.autoRange != b.autoRange || a.chipHold != b.chipHold ||
                a.diodeBeeper != b.diodeBeeper ||
                frame.live != next.live || frame.changing != next.changing || frame.error != next.error ||
                frame.blockedFunction != next.blockedFunction || frame.hold != next.hold || frame.holdPhase != next.holdPhase || frame.holdSeconds != next.holdSeconds ||
                frame.rangeStepping != next.rangeStepping)
                regions |= Status;
            if (formatted && (a.counts != b.counts || a.decimals != b.decimals || a.unit != b.unit)) {
                prepareNumber();
                const auto previous = withDisplayNumber(a, frame.displayNumber), display = withDisplayNumber(b, next.displayNumber);
                if (meterDigitsChanged(previous, display)) regions |= Digits;
                if (previous.unit != display.unit && display.state == ReadingState::Number) regions |= UnitLabel;
            } else if (meterDigitsChanged(a, b)) regions |= Digits;
            if (b.state == ReadingState::Overload && (frame.relative != next.relative || a.autoRange != b.autoRange))
                regions |= Digits;
            const bool numeric = b.state == ReadingState::Number;
            if (numeric != (a.state == ReadingState::Number) ||
                (numeric && (a.estimate != b.estimate || (!formatted && a.unit != b.unit))) ||
                ((b.function == Function::Resistance || b.function == Function::Capacitance) &&
                 b.state == ReadingState::Overload && (a.state != b.state || a.unit != b.unit))) regions |= UnitLabel;
            if (!next.trendVisible && !next.dialVisible &&
                (a.frequency != b.frequency || frame.junctionDeciC != next.junctionDeciC ||
                 frame.junctionSource != next.junctionSource)) regions |= MeterFrequencyLabel;
            if (frame.relative != next.relative || a.chipRelative != b.chipRelative ||
                frame.zeroReference != next.zeroReference) regions |= Relative;
            if (next.trendVisible && frame.statisticsRevision != next.statisticsRevision) {
                bool samePlot = false;
                if (plot.flat && meter.trendCount() > 1) {
                    const auto [low, high] = meter.trendExtrema();
                    if (low == high) {
                        const auto label = meter.trendLabel(low);
                        samePlot = !(plot.minimum != label || plot.maximum != label);
                    }
                }
                if (!samePlot) regions |= TrendGraph;
            }
            if ((next.dialVisible || next.barVisible) && (frame.dial != next.dial || a.state != b.state || a.estimate != b.estimate))
                regions |= Gauge;
            if (next.statsVisible) {
                if (frame.sharedStatsUnit != next.sharedStatsUnit || bool(frame.stats.count) != bool(next.stats.count))
                    regions |= AllStatistics;
                else if (frame.statisticsRevision != next.statisticsRevision)
                    for (unsigned i = 0; i < 3; ++i)
                        if (frame.stats.values[i] != next.stats.values[i] ||
                            (i == 2 && frame.stats.averageReady != next.stats.averageReady)) regions |= MinimumLabel << i;
            }
            return regions;
        };
        const bool frontLayout = frontScreen && sameLayout(front.meter);
        const unsigned frontChanges = frontLayout ? changed(front.meter, trend_[back ^ 1]) : AllReadout;
        if (sameBattery && frontLayout && !frontChanges &&
            !(front.meter.charge != next.charge)) {
            // Remember a reading that rounded to the same digits so idle polls can compare the raw counts.
            if (front.meter.reading.counts != next.reading.counts) {
                front.meter.reading.counts = next.reading.counts;
                if (formatted) front.meter.displayNumber = next.displayNumber;
            }
            if (next.trendVisible) front.meter.statisticsRevision = next.statisticsRevision;
            return false;
        }
        if (formatted) prepareNumber();
        if (presentation && !next.info && next.live && !next.hold && !next.reading.chipHold &&
            next.reading.state != ReadingState::Waiting) {
            presentation->meterSample = (frontChanges & (Digits | UnitLabel | MeterFrequencyLabel)) != 0;
            presentation->meterRefined = next.reading.state == ReadingState::Number && !next.reading.estimate;
            presentation->meterEstimate = next.reading.state == ReadingState::Number && next.reading.estimate;
        }
        const auto &old = cached.meter;
        fullRedraw = !sameScreen(cached) || !sameLayout(old);
        const auto regions = fullRedraw ? 0 : changed(old, trend_[back]);
        if (!fullRedraw && next.largeReadout) {
            // Numeric cells and statistics can be repainted independently. Overlay
            // changes still rebuild the face in its original layer order.
            const bool numeric = next.reading.state == ReadingState::Number && old.reading.state == ReadingState::Number;
            fullRedraw = !numeric || next.shortHint || next.part.significand || next.diode != DiodeHint::None ||
                         (regions & ~(Digits | AllStatistics)) || old.charge != next.charge;
        }
        if (fullRedraw)
            drawMeterFrame(pixels, meter, now, &trend_[back], &trendProjection_, &next.dial, &next.reading,
                           formatted ? &next.displayNumber : nullptr, &needles_[back]);
        else {
            const auto fn = meter.selected();
            const auto placement = next.info ? MeterPlacement{} : meterPlacement(meter.view());
            const auto *appearance = effectiveMeterAppearance(meter);
            auto face = meterCanvas(pixels, placement.face, appearance);
            auto readout = meterCanvas(pixels, placement.readout, appearance);
            auto auxiliary = meterCanvas(pixels, placement.auxiliary, appearance);
            const auto accent = meterAccent(fn);
            const bool compact = next.trendVisible || next.dialVisible || next.barVisible;
            const bool compactRedrawn = compact && (regions & (Digits | UnitLabel | Relative));
            if (regions & Status)
                drawReadout(face, meter, next.reading, now, accent, Status, &old.reading);
            if (compact) {
                if (next.barVisible && (regions & MeterFrequencyLabel))
                    drawReadout(auxiliary, meter, next.reading, now, accent, MeterFrequencyLabel, &old.reading);
                if (compactRedrawn) {
                    const auto numeric = formatted ? withDisplayNumber(next.reading, next.displayNumber) : next.reading;
                    const auto previous = formatted ? withDisplayNumber(old.reading, old.displayNumber) : old.reading;
                    drawCompactMeterValue(readout, meter, numeric, accent, next.shortHint, showCharge ? nullptr : &previous, regions);
                }
                if (regions & TrendGraph)
                    drawMeterTrend(auxiliary, meter, accent, &trend_[back], &trendProjection_, old.trendSamples && next.trendSamples);
                if (regions & Gauge) {
                    if (next.barVisible)
                        drawMeterBar(auxiliary, next.dial, next.reading, accent, next.barScaleUnit, &old.dial, &old.reading);
                    else drawMeterDial(auxiliary, next.dial, next.reading, accent, &old.dial, &needles_[back]);
                }
            } else if (regions & (AllReadout & ~Status)) {
                const auto numeric = formatted ? withDisplayNumber(next.reading, next.displayNumber) : next.reading;
                const auto previous = formatted ? withDisplayNumber(old.reading, old.displayNumber) : old.reading;
                drawReadout(readout, meter, numeric, now, accent, regions & ~Status, &previous, next.shortHint);
            }
            if (regions & AllStatistics)
                drawStatistics(face, next.stats, next.sharedStatsUnit, regions, &old.stats);
            if (showCharge && (compactRedrawn || (regions & MeterFrequencyLabel) || old.charge != next.charge))
                drawMeterCharge(readout, next.charge, meter.view(), !compactRedrawn);
        }
        cached.meter = next;
        cached.panelMenu = false;
        cached.valid = true;
        cached.scope = cached.generator = cached.scopeWaveform = cached.rotationMenu = false;
        cached.clearHistoryPending = false;
        cached.historyCleared = historyCleared;
        cached.generatorOutput = generatorOutput;
        cached.probeOutput = probeOutput;
        cached.lightTheme = lightTheme;
        cached.powerWarning = powerWarning;
        std::strncpy(cached.notice, notice ? notice : "", sizeof cached.notice - 1);
        cached.battery = battery;
        cached.usbConnected = usbConnected;
        cached.lowBatteryMode = showLow;
        cached.batteryPercent = batteryPercent;
    } else if (generatorVisible) {
        if (frontScreen && sameBattery && front.generatorRevision == generator->revision()) return false;
        auto next = startFrame();
        next.generatorRevision = generator->revision();
        const auto position = generatorPositions(*generator);
        if (generator->onFace() &&
            (!generator->arbitrary() || generator->arbitraryPoints())) {
            auto &plot = next.generatorPlot;
            plot.wave = generator->wave();
            plot.output = generator->outputState();
            plot.top = uint8_t(position.plotTop(generator->arbitrary()));
            if (generator->arbitrary()) {
                plot.samplesRevision = generator->arbitraryRevision();
                plot.point = uint16_t(generator->arbitraryPoint());
            } else {
                const auto plan = generator->plan();
                plot.pwm = plan.pwm();
                next.generatorFrequency.frequency = generator->milliHz();
                next.generatorFrequency.actual = plan.actualMilliHz;
                next.generatorFrequency.parameter = generator->parameter();
                next.generatorFrequency.editing = generator->editingFrequency();
                next.generatorFrequency.enabled = generator->enabled();
                if (!plot.pwm) {
                    plot.low = uint16_t(generator->low());
                    plot.high = uint16_t(generator->high());
                }
                if (plot.wave == GeneratorWave::Square) plot.duty = uint16_t(generator->duty());
            }
        }
        fullRedraw = !sameScreen(cached) || cached.generatorRevision != next.generatorRevision;
        if (fullRedraw) {
            const bool keepPlot = sameScreen(cached) && next.generatorPlot.wave != GeneratorWave::Count &&
                                  next.generatorPlot == cached.generatorPlot;
            const auto &frequency = next.generatorFrequency;
            const auto &previous = cached.generatorFrequency;
            if (keepPlot && !generator->arbitrary() && frequency.parameter == previous.parameter &&
                frequency.editing == previous.editing && frequency.enabled == previous.enabled) {
                if (frequency.frequency != previous.frequency || frequency.actual != previous.actual ||
                    frequency.editing) {
                    Canvas canvas(pixels);
                    drawGeneratorFrequency(canvas, *generator, position.frequency, frequency.actual, true);
                }
                fullRedraw = false;
            } else drawGeneratorFrame(pixels, *generator, position, keepPlot);
        }
        cached = next;
    } else {
        const bool acquisitionCountVisible = scope.acquisitionMenu() &&
                                             scope.acquisitionPage() != Scope::AcquisitionPage::Controls && !scope.faceLayoutSetup() &&
                                             !scope.interleaveMatchMenu() && !scope.captureBrowser().active();
        const unsigned acquisitionCount = acquisitionCountVisible ? scope.count() : 0;
        const bool captured = scope.spectrum() && !scope.decoderSplit() ? scope.count() >= Spectrum::Minimum : scope.count() != 0;
        const bool normal = scope.triggerMode() == Scope::TriggerMode::Normal && scope.running() && !scope.rolling() &&
                            scope.input() == Scope::Input::Live && !scope.demo() && scope.autoSetup() == Scope::AutoSetup::Idle;
        const uint32_t elapsed = now - seenRecordAt_;
        const int normalTraceAge = !normal || !hasRecord ? NoNormalTrace :
            elapsed < 1500 ? (scope.triggered() ? FreshNormalTrace : NoNormalTrace) :
                             int(std::min<uint32_t>(999, elapsed / 1000));
        const auto captureBadge = scopeCaptureBadge(scope, normalTraceAge);
        const auto paperTint = scopePlotTint(scope, captureBadge, scopeStatusTint_);
        const auto topBar = scopeTopBar(scope);
        const bool timePlot = scope.timeView() && scope.plotView() && !scope.decoderView() && scope.count();
        const auto density = scope.timeView() ? scope.densityMask() & scope.displayedChannels() : 0u;
        const bool densityVisible = timePlot && density;
        const bool persistenceVisible = timePlot && !density && scope.persistence() != ScopePreferences::Persistence::Off;
        const bool fadePersistence = persistenceVisible && plotWorkspace_ == PlotWorkspace::Time && !densityWorkspace_ &&
                                     history_.time.trails.persistence.ghosts && history_.time.trails.persistence.fadeSteps(scope, now);
        const auto trailTick = densityVisible && densityWorkspace_ ? persistenceTick(scope) : 0u;
        const bool fadeDensityTrail = trailTick && history_.time.density.valid && history_.time.density.trail &&
            history_.time.density.running && scope.running() && now - history_.time.density.trailAt >= trailTick;
        const bool sameScope = frontScreen && sameBattery && front.scopeLayout == scope.layoutRevision() &&
            front.demo == scope.demo() && front.captured == captured && front.topBar == topBar &&
            front.acquisitionCount == acquisitionCount && front.normalTraceAge == normalTraceAge && front.captureBadge == captureBadge &&
            !fadePersistence && !fadeDensityTrail &&
            (scope.triggerMenu() || scope.decoderSettings() || scope.counterMenu() || scope.settingsPanel() ||
             front.scopeRevision == scope.revision());
        if (sameScope && !measurements_.footerRefreshDue(now)) return false;
        auto next = startFrame();
        next.scopeRevision = scope.revision();
        next.scopeLayout = scope.layoutRevision();
        next.scopeRecord = scope.recordRevision();
        next.acquisitionCount = acquisitionCount;
        next.normalTraceAge = int16_t(normalTraceAge);
        next.captured = captured;
        next.demo = scope.demo();
        next.topBar = topBar;
        const bool decoderSplit = scope.decoderSplit();
        const bool xy = scope.xy() && !decoderSplit;
        const auto workspace = xy ? PlotWorkspace::XY : PlotWorkspace::Time;
        if (plotWorkspace_ != workspace) {
            plotWorkspace_ = workspace;
            densityWorkspace_ = false;
            if (xy) {
                new (&plotPixels_.xy) XYPlotScratch;
                new (&history_.xy) XYHistory;
            } else {
                new (&plotPixels_.time) TimePlotPixels{};
                new (&history_.time) TimeHistory{};
            }
            // A buffer from before the switch refers to the previous pixel cache.
            invalidate();
        }
        auto *trace = xy ? nullptr : plotPixels_.time.traces[back];
        auto *spectrumTrace = xy ? nullptr : plotPixels_.time.spectrumTrace[back];
        const auto saved = referenceWindow(scope);
        next.referenceStart = saved.start;
        next.referenceSpan = saved.span;
        auto *reference = saved.span ? plotPixels_.time.references[back] : nullptr;
        PeakHold::Pass peak{};
        const bool plot = scope.plotView();
        if (!xy) {
            if (bool(density) != densityWorkspace_) {
                densityWorkspace_ = bool(density);
                if (densityWorkspace_) new (&history_.time.density) TraceDensity;
                else new (&history_.time.trails) TimeHistory::Trails;
                invalidate();
            }
            if (!densityWorkspace_ && (scope.persistence() == ScopePreferences::Persistence::Off || !scope.count()))
                history_.time.trails.persistence.valid = false;
            if (densityWorkspace_ && !scope.count()) history_.time.density.valid = false;
            auto &history = history_.time.peak;
            if (!scope.peakHold() || !scope.timeView() || !scope.count()) history.valid = false;
            else if (plot && !decoderSplit) {
                if (history.prepare(scope)) invalidate();
                peak = {history.envelope, densityWorkspace_ ? nullptr : history_.time.trails.previousPeaks[back]};
            }
        }
        auto *peakPass = peak.envelope ? &peak : nullptr;
        const bool cursorsVisible = cursorView(scope);
        const bool retainDensity = densityVisible && !scope.showsMath() &&
                                   !scope.spectrumOverlay() && !peakPass && !cursorsVisible;
        const auto sameLayout = [&](const Frame &frame, bool reuseNoticeArea = false) {
            return sameScreen(frame, reuseNoticeArea) && frame.scopeLayout == next.scopeLayout &&
                   frame.captured == next.captured && frame.demo == next.demo &&
                   frame.referenceStart == next.referenceStart && frame.referenceSpan == next.referenceSpan &&
                   scopePlotTint(scope, frame.captureBadge, scopeStatusTint_) == paperTint;
        };
        const bool resetPersistence = persistenceVisible && history_.time.trails.persistence.prepare(scope, now);
        const bool resetDensity = densityVisible && history_.time.density.prepare(scope, density, now);
        // Time plots without trace history can reuse the scanned-out frame if the visible pixels agree.
        const bool simpleTime = timePlot && !scope.spectrumOverlay() && !scope.recordOverview() && !scope.annotationView() &&
                                !peakPass && !densityVisible && !persistenceVisible;
        next.captureBadge = captureBadge;
        if (timePlot) next.triggerMark = scopeTriggerMark(scope);
        const bool newRecord = cached.scopeRecord != next.scopeRecord;
        const bool full = (densityVisible && (!retainDensity || resetDensity)) ||
                          ((captureBadge == ScopeCaptureBadge::None) != (cached.captureBadge == ScopeCaptureBadge::None)) ||
                          // Each notice replaces the same opaque header strip. Keep the plot between messages.
                          resetPersistence || !sameLayout(cached, true) ||
                          (persistenceVisible && (scope.spectrumOverlay() || cursorsVisible));
        fullRedraw = full;
        const bool decoderTableVisible = scope.decoderView() && !scope.decoderSettings() && !scope.decoderDetail();
        if (decoderTableVisible) {
            next.serial = serialTable(scope);
            if (!decoderSplit && sameBattery && sameLayout(front) && front.normalTraceAge == next.normalTraceAge &&
                front.serial.selected == next.serial.selected &&
                sameSerialFooter(front.serial, next.serial) &&
                !std::memcmp(front.serial.rows, next.serial.rows, sizeof next.serial.rows)) {
                front.scopeRevision = next.scopeRevision;
                return false;
            }
        } else if (scope.decoderDetail()) {
            next.detail = serialDetail(scope);
            if (sameBattery && sameLayout(front) && front.normalTraceAge == next.normalTraceAge &&
                next.detail == front.detail) {
                front.scopeRevision = next.scopeRevision;
                return false;
            }
        }
        const bool decoderAnchorChanged = decoderSplit && (next.serial.selected != cached.serial.selected ||
                                                              next.serial.pageStart != cached.serial.pageStart);
        next.readouts = measurements_.readouts(scope, now);
        if (sameScope && !std::strcmp(next.readouts.counterEstimate, front.readouts.counterEstimate) &&
            std::equal(std::begin(next.readouts.cells), std::end(next.readouts.cells), front.readouts.cells, sameReadout))
            return false;
        const auto &palette = plot ? paletteFor(scope, scopePalette_, paperTint) : FullScopePalette;
        const bool waveform = plot && scope.count();
        const auto placement = scopePlacement(scope);
        auto *const plotPixels = pixels + placement.plot * Width;
        const auto *theme = scopeTheme(scope);
        const auto paper = scopePaper(scope, theme);
        Canvas plotCanvas(pixels, placement.plot, theme, paper);
        Canvas measurements(pixels, placement.measurements, theme, paper);
        Canvas keys(pixels, 0, theme, scopeKeyPaper(theme, paper));
        if (!full) restoreScopeTriggerMark(plotPixels, cached.triggerMark);
        next.scopeWaveform = plot && scope.waveformReady();
        next.triggerLevel = scope.triggerLevel();
        next.triggerRow = full || next.triggerLevel != cached.triggerLevel ? int16_t(scopeTriggerRow(scope)) : cached.triggerRow;
        next.pretrigger = uint16_t(scope.pretriggerPermille());
        if (presentation && next.scopeWaveform) {
            presentation->scopeRecord = !front.scopeWaveform || front.scopeRecord != next.scopeRecord;
            presentation->scopeRecordRevision = next.scopeRecord;
            presentation->scopeProjection = full || newRecord || decoderAnchorChanged;
        }
        if (full) drawScopeFrame(pixels, scope, trace, next.readouts, saved, reference, palette,
                                 &traceAverage_, placement, &adcProjection_, peakPass, &referenceProjection_, normalTraceAge);
        else if (!scope.triggerMenu()) {
            if (cached.scopeRevision != next.scopeRevision && !retainDensity && waveform && ((!decoderSplit && scope.timeView() && newRecord) ||
                (decoderSplit && (newRecord || decoderAnchorChanged))))
                drawTrace(plotPixels, scope, trace, true, reference, palette, decoderSplit ? nullptr : &traceAverage_, &adcProjection_, peakPass);
            if (!cursorsVisible && !scope.cursorMenu() && !scope.decoderView() && !scope.counterMenu() &&
                !scope.settingsPanel() && !scope.analyzeToolsMenu()) {
                drawReadouts(measurements, scope, scope.measurementMenu(), next.readouts, &cached.readouts);
            }
        }
        if (persistenceVisible) {
            auto &history = history_.time.trails.persistence;
            if (scope.waveformAa()) drawPersistence<true>(plotPixels, scope, trace, reference, palette, peak.envelope, history, back, full, now);
            else drawPersistence<false>(plotPixels, scope, trace, reference, palette, peak.envelope, history, back, full, now);
        }
        if (densityVisible) {
            auto &history = history_.time.density;
            if (!full && newRecord)
                updateDensity(plotPixels, scope, trace, reference, palette, traceAverage_, adcProjection_, history, now, back);
            else if (scope.waveformAa())
                drawDensity<true>(plotPixels, scope, trace, reference, palette, peak.envelope, history, now, back, full, retainDensity);
            else drawDensity<false>(plotPixels, scope, trace, reference, palette, peak.envelope, history, now, back, full, retainDensity);
        }
        if (scope.recordOverview()) next.overviewSample = scope.overviewSample();
        if (acquisitionCountVisible && !full && next.acquisitionCount != cached.acquisitionCount) {
            Canvas c(pixels, 0, theme, paper);
            drawAcquisitionCount(c, scope, true);
        }
        if (!full && captureBadge != ScopeCaptureBadge::None && captureBadge != cached.captureBadge) {
            Canvas c(pixels, 0, theme, paper);
            drawScopeCaptureBadge(c, captureBadge);
        }
        if (!full && next.normalTraceAge != cached.normalTraceAge) {
            Canvas c(pixels, 0, theme, paper);
            drawNormalTraceAge(c, normalTraceAge, true);
        }
        counterText(scope, next.readouts, next.counter);
        Canvas counterCanvas(pixels, 0, theme, paper);
        drawScopeTriggerMarker(plotCanvas, scope, next.triggerRow, scope.triggerChannel(), full ? -1 : cached.triggerRow);
        if (!full && next.pretrigger != cached.pretrigger && showScopePretrigger(scope))
            drawScopePretrigger(scope.spectrumOverlay() ? keys : counterCanvas, scope, true);
        drawCounterText(counterCanvas, next.counter, full ? nullptr : cached.counter);
        if (waveform && xy && scope.pairedRecord() && (full || newRecord))
            drawXY(plotPixels, scope, adcProjection_, plotPixels_.xy.seen, palette, history_.xy.trace,
                   &history_.xy.frames[back], !full);
        if (decoderTableVisible) {
            Canvas c(pixels, 0, theme, paper);
            drawSerialTable(c, next.serial, full ? nullptr : &cached.serial, scope);
            if (decoderSplit && (full || newRecord || decoderAnchorChanged)) drawSplitMarkers(c, scope);
        }
        if (scope.decoderDetail() && !full && !(next.detail == cached.detail)) {
            Canvas c(pixels, 0, theme, paper);
            drawDecoderDetail(c, scope, true);
        }
        if ((scope.spectrum() || scope.spectrumOverlay()) && !scope.measurementMenu() && !scope.triggerMenu() && !scope.decoderView() &&
            !scope.counterMenu() && !scope.cursorMenu() && !scope.settingsPanel()) {
            const bool project = full || newRecord;
            if (!project && scope.spectrumOverlay()) next.spectrum = cached.spectrum;
            else {
                const auto &data = spectrum_.get(scope);
                const auto *old = full ? nullptr : &cached.spectrum;
                next.spectrum = spectrumOverlay(scope, spectrum_, project ? nullptr : old);
                if (old && scope.spectrum() && (old->selected >= 2) != (next.spectrum.selected >= 2)) {
                    scopeArrowGuide(counterCanvas, scope, true);
                }
                drawSpectrumLabels(counterCanvas, measurements, scope, next.spectrum, old);
                drawSpectrumPlot(plotPixels, scope, data, next.spectrum, palette, spectrumTrace, old, project, trace, reference, peak.envelope);
            }
        }
        if (cursorsVisible) {
            cursorLines(scope, next.cursorLines);
            next.cursorSelection = scope.selectedCursor();
            next.cursorTime = scope.timeCursors() ? scope.cursorDeltaNs() : 0;
            next.cursorLevel = scope.levelCursors() ? scope.cursorDeltaLevel() : 0;
            if (full || newRecord || next.cursorSelection != cached.cursorSelection ||
                std::memcmp(next.cursorLines, cached.cursorLines, sizeof next.cursorLines))
                paintCursorLines(plotPixels, scope, next.cursorLines, palette, trace, full ? nullptr : cached.cursorLines,
                                 scope.spectrumOverlay() ? spectrumTrace : nullptr, reference, peak.envelope);
            if (!scope.annotationView() && (full || next.cursorTime != cached.cursorTime || next.cursorLevel != cached.cursorLevel))
                drawCursorReadouts(measurements, scope, next.cursorTime, next.cursorLevel);
            if (!full && next.cursorSelection != cached.cursorSelection && scope.control() == Scope::Control::Cursor) {
                scopeArrowGuide(counterCanvas, scope, true);
            }
        }
        if (scope.annotationView() && (full || newRecord)) drawDecoderAnnotations(measurements, scope);
        drawScopeTriggerMark(plotPixels, next.triggerMark, paper);
        if (!full && simpleTime && next.scopeRecord != front.scopeRecord && sameLayout(front) && sameBattery &&
            front.normalTraceAge == next.normalTraceAge && front.captureBadge == captureBadge &&
            front.triggerMark.samePosition(next.triggerMark) && front.triggerRow == next.triggerRow &&
            front.pretrigger == next.pretrigger && front.topBar == next.topBar &&
            (!cursorsVisible || (front.cursorSelection == next.cursorSelection && front.cursorTime == next.cursorTime &&
                                 front.cursorLevel == next.cursorLevel &&
                                 !std::memcmp(front.cursorLines, next.cursorLines, sizeof next.cursorLines))) &&
            sameTraceColumns(trace, plotPixels_.time.traces[back ^ 1]) &&
            !std::strcmp(front.counter, next.counter) &&
            std::equal(std::begin(next.readouts.cells), std::end(next.readouts.cells), front.readouts.cells, sameReadout)) {
            // Both pixel buffers now contain this record. Retire its pending latency sample without a latch.
            sameScopeImage = true;
            front.scopeRecord = next.scopeRecord;
            front.scopeRevision = next.scopeRevision;
            if (presentation) {
                presentation->scopeRecord = presentation->scopeProjection = false;
                presentation->scopeUnchangedRecord = true;
            }
        }
        statusChanged |= !(next.topBar == cached.topBar) || next.triggerLevel != cached.triggerLevel ||
                         next.pretrigger != cached.pretrigger || next.overviewSample != cached.overviewSample ||
                         next.spectrum.firstSample != cached.spectrum.firstSample ||
                         next.spectrum.sourceSamples != cached.spectrum.sourceSamples ||
                         next.spectrum.recordSamples != cached.spectrum.recordSamples;
        cached = next;
    }
    cached.powerHoldStep = 0;
    Canvas canvas(pixels);
    redrawStatus = fullRedraw || statusChanged;
    if (redrawStatus) {
        const auto *appearance = !scopeVisible && !generatorVisible ? effectiveMeterAppearance(meter) : nullptr;
        paper = scopeVisible ? scopePaper(scope, scopeTheme(scope)) :
                appearance ? appearance->get(MeterColor::Background, Background) : Background;
        scopeStatus = scopeVisible && !generatorVisible;
        historyStatus = historyCleared;
    }
    if (fullRedraw || !(previousBattery == battery)) {
        if (trimVoltage && !scopeVisible && !generatorVisible && !rotationsVisible) {
            constexpr int Row = 40;
            canvas.box(167, Row - 1, 140, 9, Background);
            if (!battery.valid) canvas.text(170, Row, "BATTERY WAIT", 1, Muted);
            else {
                Reading value;
                value.state = ReadingState::Number;
                value.counts = battery.millivolts;
                value.decimals = 3;
                char volts[14];
                numberText(value, volts);
                canvas.text(170, Row, volts, 1, Ink);
                canvas.text(173 + width(volts, 1), Row, "V", 1, Muted);
            }
        }
    }
    return !sameScopeImage;
    }();

    // Keep the back buffer's header in sync with its cache even when the swap is skipped.
    if (redrawStatus && (drawn || sameScopeImage)) {
        const RenderTheme chromeTheme(darkViewer ? UiColors{UiTheme::Dark} : colors, alternatingRows_);
        Canvas canvas(pixels);
        StatusStrip strip;
        strip.text(StatusPriority::Power, voltageWarning && !powerHoldStep ? "BATTERY ALERT" : powerStatus(powerWarning),
                   importantInk(Yellow));
        strip.text(StatusPriority::Notice, notice, Ink);
        if (probeOutput) strip.text(StatusPriority::Probe, "PROBE OUT", Yellow, true);
        if (generatorOutput) strip.text(StatusPriority::Output, GeneratorOutputLabel, Yellow, true);
        if (recording) strip.text(StatusPriority::Recording, "REC", importantInk(), true);
        if (scopeStatus) {
            Canvas scopeCanvas(pixels, 0, scopeTheme(scope), paper);
            addScopeStatus(strip, scope, cached.topBar, cached.spectrum, scopeCanvas, notice);
        } else if (historyStatus) strip.text(StatusPriority::Help, "HISTORY CLEARED", Green);
        paintStatusStrip(canvas, paper, strip, battery, powerSettings, usbConnected, showLow,
                         sourceDetail ? generator : nullptr);
        cached.lightTheme = lightTheme;
        cached.battery = battery;
        cached.batteryPercent = batteryPercent;
        cached.usbConnected = usbConnected;
        cached.lowBatteryMode = showLow;
        cached.probeOutput = probeOutput;
        cached.generatorOutput = generatorOutput;
        cached.meterRecording = recording;
        cached.powerWarning = powerWarning;
        std::strncpy(cached.notice, notice ? notice : "", sizeof cached.notice - 1);
    }
    if (drawn && !viewerVisible) cached.screenshot = false;
    return drawn;
}
}
