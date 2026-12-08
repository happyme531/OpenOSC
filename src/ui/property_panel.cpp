#include "openosc/ui/application_view.hpp"
#include "openosc/i18n/text.hpp"
#include "openosc/ui/components/property_rows.hpp"
#include "openosc/ui/scope/format.hpp"
#include "openosc/ui/components/menu_row.hpp"
#include "openosc/ui/components/text_fit.hpp"
#include "openosc/ui/fonts.hpp"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace openosc {
void ApplicationView::properties(const ui::PropertyList &properties, unsigned selected) {
    ui::PropertyNavigator browse;
    browse.reset(selected);
    this->properties(properties, browse);
}
void ApplicationView::properties(const ui::PropertyList &properties, const ui::PropertyNavigator &navigator) {
    menuFrame(properties.title(), true, true);
    // The panel's own card (its role, whatever its title says in the language in force), else F4
    // (Analyze) on the Scope and F3 (Params) on the generator.
    const int key = properties.softKey();
    if (mode_ == MeasurementMode::Oscilloscope) host_.parameters().select(key >= 0 ? unsigned(key) : 3);
    else if (mode_ == MeasurementMode::Generator) host_.parameters().select(key >= 0 ? unsigned(key) : 2);
    // The panel's notice over its rows: one line in IBM Plex 12, else the condensed 11, else up to three
    // lines (the rows move down and show one fewer). Never cut; one longer still is reported.
    int noticeHeight = 0;
    if (properties.notice()) {
        constexpr int Width = 282, Line = 16;
        auto *notice = menuContent_.text(menu_, "", 10, 29);
        const auto candidates = ui::TextCandidates::of(properties.notice());
        auto policy = ui::TextPolicy::faces(font(12), font(11));
        policy.wrap = policy.critical = true;
        auto choice = ui::TextFit::choose(candidates, policy, Width, Line);
        if (!choice.fits()) choice = ui::TextFit::choose(candidates, policy, Width, 3 * Line);
        ui::TextDiagnostics::report("Panel.notice", candidates, policy, choice, Width, 3 * Line);
        ui::TextFit::apply(notice, choice);
        noticeHeight = std::max(Line, std::min(3 * Line, choice.height));
        lv_obj_set_size(notice, Width, noticeHeight);
        lv_obj_set_style_text_color(notice,lv_color_hex(menuPalette_.secondary),0);
    }
    const unsigned visible = properties.preview() ? 3 : noticeHeight > 16 ? 3 : noticeHeight ? 4 : 5;
    const ui::PropertyRows rows{noticeHeight ? 34 + noticeHeight : 30, 26, 25, visible};
    char page[24];
    std::snprintf(page,sizeof page,"%u/%u",navigator.row()/visible+1,(properties.count()+visible-1)/visible);
    auto *counter = menuContent_.text(menu_, page, 252, 7);
    lv_obj_set_size(counter, 40, 16);
    lv_obj_set_style_text_align(counter, LV_TEXT_ALIGN_RIGHT, 0);
    rows.draw(menuContent_, menu_, properties, navigator, menuPalette_);
    if (const auto *draft=properties.preview()) {
        if (!draftPreviewObject_) draftPreviewObject_=draftPreview_.create(menu_);
        lv_obj_set_pos(draftPreviewObject_,10,130); lv_obj_set_size(draftPreviewObject_,284,36);
        lv_obj_set_hidden(draftPreviewObject_,false);
        unsigned points; uint32_t revision;
        const uint16_t *samples=properties.previewSamples(points,revision);
        draftPreview_.update(*draft,shown().generator,samples,points,revision);
    }
    choice(properties, navigator, 24);
}
void ApplicationView::choice(const ui::PropertyList &list, const ui::PropertyNavigator &navigator, int top) {
    if (navigator.mode() == ui::PropertyNavigator::Mode::Choice)
        choicePopup_.show(menu_, top, list, navigator.row(), navigator.draft(), menuPalette_);
    else choicePopup_.hide();
}
void ApplicationView::keyboard(ui::TextRef title, const char *target, const ui::TextKeyboard &keys) {
    using K = ui::TextKeyboard;
    menuFrame(title, true);
    auto *name = label(menu_, target, 10, 28);
    lv_obj_set_size(name, 284, 16);
    lv_label_set_long_mode(name, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_style_text_color(name, lv_color_hex(menuPalette_.secondary), 0);
    auto frame = [this](int x, int y, int w, int h, uint32_t color, int border) {
        auto *box = lv_obj_create(menu_);
        lv_obj_remove_style_all(box);
        lv_obj_set_pos(box, x, y);
        lv_obj_set_size(box, w, h);
        lv_obj_set_style_border_width(box, border, 0);
        lv_obj_set_style_border_color(box, lv_color_hex(color), 0);
    };
    // The field: each character hidden but the last, the tail of a long one, and the cursor.
    frame(10, 46, 284, 24, menuPalette_.frame, 1);
    constexpr int FieldLeft = 16, CountLeft = 238, FieldWidth = CountLeft - FieldLeft - 4;
    const int glyphWidth = lv_font_get_glyph_width(&openosc_mono_14, 'M', 0);
    char shown[34], count[12];
    const unsigned visible = std::min<unsigned>(sizeof shown - 2, FieldWidth / glyphWidth - 1); // One cell for the cursor.
    const unsigned length = keys.length(), first = length > visible ? length - visible : 0;
    unsigned n = 0;
    for (unsigned i = first; i < length; ++i) shown[n++] = i + 1 == length ? keys.text()[i] : '*';
    shown[n++] = '_';
    shown[n] = 0;
    auto *field = label(menu_, shown, FieldLeft, 50);
    lv_obj_set_width(field, FieldWidth);
    lv_obj_set_style_text_font(field, &openosc_mono_14, 0);
    std::snprintf(count, sizeof count, "%u/%u", length, keys.capacity());
    auto *counter = label(menu_, count, CountLeft, 52);
    lv_obj_set_size(counter, 52, 16);
    lv_obj_set_style_text_font(counter, font(12), 0);
    lv_obj_set_style_text_align(counter, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_color(counter, lv_color_hex(menuPalette_.secondary), 0);
    constexpr int Top = 78, Pitch = 24, KeyLeft = 22, Space = 13;
    for (unsigned row = 0; row < K::CharacterRows; ++row) {
        auto *line = label(menu_, K::characters(keys.layer(), row), KeyLeft, Top + int(row) * Pitch + 3);
        lv_obj_set_style_text_font(line, &openosc_mono_14, 0);
        lv_obj_set_style_text_letter_space(line, Space, 0);
        if (keys.row() != row) continue;
        const int x = KeyLeft + int(keys.column()) * (glyphWidth + Space) - 6;
        frame(x, Top + int(row) * Pitch, 20, 22, menuPalette_.accent, 2);
    }
    // The actions under them, each a key of its own.
    static constexpr int widths[K::ActionCount] = {44, 44, 74, 44, 74};
    const bool upper = keys.layer() == K::Layer::Upper, symbols = keys.layer() == K::Layer::Symbols;
    const ui::TextRef names[K::ActionCount] = {upper ? "abc" : "ABC", symbols ? "abc" : "#+=", TextId::CompanionSpace, "<-",
                                               TextId::CompanionConnect};
    const int y = Top + int(K::CharacterRows) * Pitch + 2;
    for (int i = 0, x = 10; i < K::ActionCount; x += widths[i++] + 1) {
        const bool selected = keys.row() == K::CharacterRows && keys.column() == unsigned(i);
        frame(x, y, widths[i], 22, selected ? menuPalette_.accent : menuPalette_.frame, selected ? 2 : 1);
        auto *action = label(menu_, "", x + 2, y + 3);
        lv_obj_set_size(action, widths[i] - 4, 16);
        lv_obj_set_style_text_align(action, LV_TEXT_ALIGN_CENTER, 0);
        ui::TextFit::apply(action, ui::TextFit::choose(ui::TextCandidates::of(names[i]),
                                                       ui::TextPolicy::faces(font(12), font(11), true), widths[i] - 4, 16));
    }
}
void ApplicationView::frequencyEditor(const ui::FrequencyEditor &editor) {
    menuFrame(editor.samples() ? TextId::SampleRateTitle : TextId::FrequencyTitle, true);
    host_.parameters().select(1);
    char number[24], step[32], text[64];
    editor.text(number, sizeof number);
    auto *value = label(menu_, number, 10, 34);
    lv_obj_set_size(value, 254, 44);
    lv_obj_set_style_text_font(value, font(32), 0);
    lv_obj_update_layout(value);
    lv_point_t position;
    lv_label_get_letter_pos(value, editor.digit(), &position);
    auto *marker = lv_obj_create(menu_);
    lv_obj_remove_style_all(marker);
    lv_obj_set_pos(marker, 9 + position.x, 33);
    lv_obj_set_size(marker, lv_font_get_glyph_width(font(32), number[editor.digit()], 0) + 2, 40);
    lv_obj_set_style_border_width(marker, 1, 0);
    lv_obj_set_style_border_color(marker, lv_color_hex(menuPalette_.accent), 0);
    auto *unit = label(menu_, editor.unit(), 234, 43);
    lv_obj_set_style_text_font(unit, font(24), 0);
    lv_obj_set_size(unit, 60, 32);
    lv_obj_set_style_text_align(unit, LV_TEXT_ALIGN_RIGHT, 0);
    plot::Format::quantity(editor.step() / 1000.0, editor.baseUnit(), step, sizeof step);
    ui::MenuRow(menu_, 87, 25, TextId::MsgUnit, editor.unit(), false, menuPalette_);
    ui::MenuRow(menu_, 113, 25, TextId::GainStep, step, true, menuPalette_);
    plot::Format::quantity(editor.value() / 1000.0, editor.baseUnit(), text, sizeof text);
    ui::MenuRow(menu_, 139, 25, TextId::FrequencyDraft, text, false, menuPalette_);
}
} // namespace openosc
