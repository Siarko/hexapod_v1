#include "dialog.h"
#include "listScreen.h"

namespace Ui {

    void Dialog::setup(DialogListener* l, int dialogId, const char* q, const char* const* opts, int n){
        listener = l;
        id = dialogId;
        question = q;
        count = n > MAX_OPTIONS ? MAX_OPTIONS : n;
        for(int i = 0; i < count; i++){
            options[i] = opts[i];
        }
        sel = 0;
    }

    Result Dialog::onButton(Button button, uint32_t nowMs){
        switch(button){
            case Buttons::UP:
                sel = (sel + count - 1) % count;
                return Result::none();
            case Buttons::DOWN:
                sel = (sel + 1) % count;
                return Result::none();
            case Buttons::PRESS:
            case Buttons::LEFT: {
                int choice = button == Buttons::PRESS ? sel : -1;
                if(listener != nullptr){
                    listener->onDialog(id, choice, nowMs);
                }
                return Result::back();
            }
            default:
                return Result::none();
        }
    }

    void Dialog::draw(Canvas& canvas, uint32_t nowMs){
        (void)nowMs;
        const int ROW = 11;
        int x = 6, w = canvas.width() - 12;
        int h = 15 + count * ROW + 3;
        int y = (canvas.height() - h) / 2;
        canvas.font(FONT_TEXT);
        canvas.color(DARK);
        canvas.box(x - 1, y - 1, w + 2, h + 2);
        canvas.color(LIGHT);
        canvas.frame(x, y, w, h);
        char shown[32];
        fitText(canvas, question, w - 6, shown, sizeof(shown));
        canvas.text(x + 3, y + 11, shown);
        canvas.hLine(x, y + 14, w);
        for(int i = 0; i < count; i++){
            int top = y + 16 + i * ROW;
            canvas.color(LIGHT);
            if(i == sel){
                canvas.box(x + 2, top, w - 4, ROW);
                canvas.color(DARK);
            }
            fitText(canvas, options[i], w - 10, shown, sizeof(shown));
            canvas.text(x + 5, top + 9, shown);
        }
        canvas.color(LIGHT);
    }
}
