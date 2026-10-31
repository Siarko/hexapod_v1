#include "listScreen.h"
#include <stdio.h>
#include <string.h>

namespace Ui {

    void fitText(Canvas& canvas, const char* src, int maxWidth, char* out, int size){
        strncpy(out, src, size - 1);
        out[size - 1] = 0;
        if(canvas.textWidth(out) <= maxWidth){
            return;
        }
        int dots = canvas.textWidth("...");
        int n = strlen(out);
        while(n > 0){
            out[--n] = 0;
            if(canvas.textWidth(out) + dots <= maxWidth){
                break;
            }
        }
        while(n > 0 && out[n - 1] == ' '){
            out[--n] = 0;
        }
        strncat(out, "...", size - 1 - strlen(out));
    }

    int scrollText(Canvas& canvas, int x, int y, int top, int h, int maxWidth, const char* text, uint32_t elapsedMs,
                   bool alignRight){
        const uint32_t PAUSE_MS = 1000, PX_PER_S = 30;
        int w = canvas.textWidth(text);
        if(maxWidth <= 0){
            return 0;
        }
        if(w <= maxWidth){
            return canvas.text(alignRight ? x + maxWidth - w : x, y, text);
        }
        int overflow = w - maxWidth;
        uint32_t scrollMs = (uint32_t)overflow * 1000 / PX_PER_S;
        uint32_t t = elapsedMs % (PAUSE_MS + scrollMs + PAUSE_MS);
        int offset = t < PAUSE_MS ? 0 : t < PAUSE_MS + scrollMs ? (int)((t - PAUSE_MS) * PX_PER_S / 1000) : overflow;
        canvas.clip(x, top, maxWidth, h);
        canvas.text(x - offset, y, text);
        canvas.unclip();
        return maxWidth;
    }

    void drawTitle(Canvas& canvas, const char* title, const char* right){
        canvas.font(FONT_TEXT);
        canvas.color(LIGHT);
        int rightWidth = right[0] != 0 ? canvas.textWidth(right) + 4 : 0;
        char cut[32];
        fitText(canvas, title, canvas.width() - rightWidth, cut, sizeof(cut));
        canvas.text(0, 9, cut);
        if(right[0] != 0){
            canvas.text(canvas.width() - canvas.textWidth(right), 9, right);
        }
        canvas.hLine(0, 11, canvas.width());
    }

    void drawHold(Canvas& canvas, int x, int y, float progress, Color ink){
        if(progress < HOLD_SHOWN){
            return;
        }
        const int SIZE = 9;
        int filled = (int)(progress * (SIZE - 2) + 0.5f);
        filled = filled > SIZE - 2 ? SIZE - 2 : filled;
        canvas.color(ink);
        canvas.frame(x, y, SIZE, SIZE);
        if(filled > 0){
            canvas.box(x + 1, y + SIZE - 1 - filled, SIZE - 2, filled);
        }
        // inverted, so it shows on the empty and the filled part; the second line skips the centre (XOR twice = gone)
        int c = SIZE / 2;
        canvas.color(INVERT);
        canvas.line(x + 2, y + 2, x + SIZE - 3, y + SIZE - 3);
        canvas.line(x + SIZE - 3, y + 2, x + c + 1, y + c - 1);
        canvas.line(x + c - 1, y + c + 1, x + 2, y + SIZE - 3);
        canvas.color(ink);
    }

    void drawScrollbar(Canvas& canvas, int y, int h, int first, int shown, int total){
        if(total <= shown){
            return;
        }
        int x = canvas.width() - 3;
        canvas.color(LIGHT);
        canvas.vLine(x + 1, y, h);
        int thumb = h * shown / total;
        if(thumb < 4){
            thumb = 4;
        }
        int top = y + (h - thumb) * first / (total - shown);
        canvas.box(x, top, 3, thumb);
    }

    RowKind ListScreen::kindOf(int i){
        Row r = {};
        row(i, r);
        return r.kind;
    }

    void ListScreen::select(int i){
        int n = rowCount();
        sel = n > 0 ? (i % n + n) % n : 0;
        scrollTo(sel);
    }

    void ListScreen::scrollTo(int i){
        if(i < first){
            first = i;
        }else if(i >= first + ROWS){
            first = i - ROWS + 1;
        }
        int n = rowCount();
        if(first > n - ROWS){
            first = n - ROWS;
        }
        if(first < 0){
            first = 0;
        }
    }

    void ListScreen::onShow(uint32_t nowMs){
        (void)nowMs;
        edited = -1;
        select(sel);   // the rows may have changed (a scan's results)
    }

    int ListScreen::repeatMask() const {
        int vertical = Buttons::mask(Buttons::UP) | Buttons::mask(Buttons::DOWN);
        return edited >= 0 ? vertical | Buttons::mask(Buttons::LEFT) | Buttons::mask(Buttons::RIGHT) : vertical;
    }

    bool ListScreen::isRightFree() const {
        ListScreen* self = const_cast<ListScreen*>(this);
        return self->rowCount() == 0 || (edited < 0 && self->kindOf(sel) != ROW_SUBMENU);
    }

    void ListScreen::describe(Description& out){
        out.kind = "list";
        out.setTitle(title());
        out.selected = sel;
        out.editing = edited >= 0;
        int n = rowCount();
        for(int i = 0; i < n; i++){
            Row r = {};
            row(i, r);
            const char* value = r.value;
            if(r.kind == ROW_CHECKBOX){
                value = r.checked ? "on" : "off";
            }else if(r.kind == ROW_SECRET){
                value = r.value[0] != 0 ? "********" : "-";
            }else if(r.kind == ROW_SUBMENU && r.value[0] == 0){
                value = ">";
            }
            out.add(r.label, value, r.disabledWhy != nullptr);
        }
    }

    Result ListScreen::onButton(Button button, uint32_t nowMs){
        int n = rowCount();
        if(edited >= 0){
            hold = 0;
            switch(button){
                case Buttons::UP:
                case Buttons::RIGHT: adjust(edited, +1); break;
                case Buttons::DOWN:
                case Buttons::LEFT: adjust(edited, -1); break;
                case Buttons::PRESS: editEnded(edited, true); edited = -1; break;
                case Buttons::LONG_PRESS: editEnded(edited, false); edited = -1; break;
                default: break;
            }
            return Result::none();
        }
        if(button == Buttons::LEFT){
            return back(nowMs);
        }
        if(n == 0){
            return Result::none();
        }
        switch(button){
            case Buttons::UP:
                select(sel - 1);
                return Result::none();
            case Buttons::DOWN:
                select(sel + 1);
                return Result::none();
            case Buttons::RIGHT:
            case Buttons::PRESS: {
                Row r = {};
                row(sel, r);
                if(r.disabledWhy != nullptr){
                    return Result::none().toast(r.disabledWhy);
                }
                if(button == Buttons::RIGHT){
                    return r.kind == ROW_SUBMENU ? activate(sel, nowMs) : Result::none();
                }
                switch(r.kind){
                    case ROW_CHECKBOX:
                        toggle(sel);
                        return Result::none();
                    case ROW_CHOICE:
                    case ROW_NUMBER:
                        edited = sel;
                        editStarted(sel);
                        return Result::none();
                    case ROW_INFO:
                        return Result::none();
                    default:
                        return activate(sel, nowMs);
                }
            }
            default:
                return Result::none();
        }
    }

    void ListScreen::draw(Canvas& canvas, uint32_t nowMs){
        char right[24];
        titleRight(right, sizeof(right));
        canvas.clear();
        drawTitle(canvas, title(), right);
        int n = rowCount();
        int width = n > ROWS ? canvas.width() - 4 : canvas.width();
        if(scrollRow != sel){
            scrollRow = sel;
            scrollSinceMs = nowMs;
        }
        uint32_t elapsed = nowMs - scrollSinceMs;
        char shown[40];
        for(int k = 0; k < ROWS && first + k < n; k++){
            int i = first + k;
            Row r = {};
            row(i, r);
            int top = TOP + k * ROW_HEIGHT, base = top + ROW_HEIGHT - 3;
            bool on = i == sel;
            canvas.color(LIGHT);
            if(on){
                canvas.box(0, top, width, ROW_HEIGHT);
            }
            Color ink = on ? DARK : LIGHT;
            canvas.color(ink);
            int valueRight = width - 2;
            // the value's own width; the label gets the rest, but at least half the row
            int valueWidth = 0;
            switch(r.kind){
                case ROW_SUBMENU:
                    valueWidth = canvas.textWidth(">") + (r.value[0] != 0 ? canvas.textWidth(r.value) + 3 : 0);
                    break;
                case ROW_CHECKBOX: valueWidth = 8; break;
                case ROW_SECRET: valueWidth = canvas.textWidth(r.value[0] != 0 ? "********" : "-"); break;
                default: valueWidth = r.value[0] != 0 ? canvas.textWidth(r.value) : 0; break;
            }
            int half = (valueRight - 2) / 2;
            int labelMax = valueRight - 2 - (valueWidth > 0 ? (valueWidth < half ? valueWidth : half) + 6 : 0);
            int labelWidth;
            if(on){
                labelWidth = scrollText(canvas, 2, base, top, ROW_HEIGHT, labelMax, r.label, elapsed);
            }else{
                fitText(canvas, r.label, labelMax, shown, sizeof(shown));
                labelWidth = canvas.text(2, base, shown);
            }
            int room = valueRight - (2 + labelWidth + 6);
            switch(r.kind){
                case ROW_SUBMENU: {
                    int arrow = canvas.textWidth(">");
                    canvas.text(valueRight - arrow, base, ">");
                    if(r.value[0] != 0){
                        // a value before the arrow: what the submenu is about (the Wi-Fi's status)
                        int x = valueRight - arrow - 3;
                        if(on){
                            int w = room - arrow - 3;
                            scrollText(canvas, x - w, base, top, ROW_HEIGHT, w, r.value, elapsed, true);
                        }else{
                            fitText(canvas, r.value, room - arrow - 3, shown, sizeof(shown));
                            canvas.text(x - canvas.textWidth(shown), base, shown);
                        }
                    }
                    break;
                }
                case ROW_CHECKBOX: {
                    int x = valueRight - 8, y = top + 2;
                    canvas.frame(x, y, 8, 8);
                    if(r.checked){
                        canvas.box(x + 2, y + 2, 4, 4);
                    }
                    break;
                }
                case ROW_SECRET:
                    if(r.value[0] != 0){
                        canvas.text(valueRight - canvas.textWidth("********"), base, "********");
                    }else{
                        canvas.text(valueRight - canvas.textWidth("-"), base, "-");
                    }
                    break;
                case ROW_CHOICE:
                case ROW_NUMBER:
                    if(i == edited){
                        // the value being changed: arrows, and drawn the other way round than its row
                        char arrows[40];
                        fitText(canvas, r.value, room - canvas.textWidth("<>") - 4, shown, sizeof(shown));
                        snprintf(arrows, sizeof(arrows), "<%s>", shown);
                        int w = canvas.textWidth(arrows);
                        canvas.box(valueRight - w - 2, top + 1, w + 4, ROW_HEIGHT - 2);
                        canvas.color(on ? LIGHT : DARK);
                        canvas.text(valueRight - w, base, arrows);
                        // holding PRESS cancels the edit: the icon fills up left of the value
                        drawHold(canvas, valueRight - w - 2 - 12, top + 1, hold, ink);
                        break;
                    }
                    // fall through
                default:
                    if(on){
                        scrollText(canvas, valueRight - room, base, top, ROW_HEIGHT, room, r.value, elapsed, true);
                    }else{
                        fitText(canvas, r.value, room, shown, sizeof(shown));
                        canvas.text(valueRight - canvas.textWidth(shown), base, shown);
                    }
                    break;
            }
            if(r.disabledWhy != nullptr){
                // greyed out on a one-colour screen: the label struck through (dithering leaves 1 px strokes
                // unreadable)
                canvas.color(ink);
                canvas.hLine(1, base - 3, labelWidth + 2);
            }
        }
        canvas.color(LIGHT);
        drawScrollbar(canvas, TOP, ROWS * ROW_HEIGHT, first, ROWS, n);
    }
}
