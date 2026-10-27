#include "textScreen.h"
#include "listScreen.h"

namespace Ui {

    Result TextScreen::onButton(Button button, uint32_t nowMs){
        (void)nowMs;
        int last = lineCount() - LINES;
        if(button == Buttons::LEFT){
            return Result::back();
        }
        if(button == Buttons::UP && first > 0){
            first--;
        }else if(button == Buttons::DOWN && first < last){
            first++;
        }
        return Result::none();
    }

    void TextScreen::draw(Canvas& canvas, uint32_t nowMs){
        canvas.clear();
        drawTitle(canvas, title(), "");
        int n = lineCount();
        if(first > n - LINES){
            first = n > LINES ? n - LINES : 0;
        }
        int width = n > LINES ? canvas.width() - 4 : canvas.width();
        char text[40];
        for(int k = 0; k < LINES && first + k < n; k++){
            text[0] = 0;
            line(first + k, text, sizeof(text));
            int base = 22 + k * LINE_HEIGHT;
            scrollText(canvas, 0, base, base - LINE_HEIGHT + 2, LINE_HEIGHT + 1, width, text, nowMs - shownMs);
        }
        drawScrollbar(canvas, 13, LINES * LINE_HEIGHT, first, LINES, n);
    }
}
