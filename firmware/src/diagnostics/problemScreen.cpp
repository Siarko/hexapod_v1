#include "problemScreen.h"
#include <stdio.h>

void ProblemScreen::draw(U8G2& display, const Health::Monitor& health) const {
    const int ROW = 10;
    const int LINES = 4;
    char line[32];
    display.clearBuffer();
    display.setFont(u8g2_font_6x10_tf);
    // the title inverted: it reads as a popup, not as a mode's screen
    display.setDrawColor(1);
    display.drawBox(0, 0, display.getDisplayWidth(), 12);
    display.setDrawColor(0);
    snprintf(line, sizeof(line), "PROBLEMS %d", health.count());
    display.drawStr(2, 9, line);
    const char* hint = "P: close";
    display.drawStr(display.getDisplayWidth() - display.getStrWidth(hint) - 2, 9, hint);
    display.setDrawColor(1);
    int shown = 0, total = health.count();
    for(int p = 0; p < Health::PROBLEM_COUNT && shown < LINES; p++){
        if(!health.isActive((Health::Problem)p)){
            continue;
        }
        if(shown == LINES - 1 && total > LINES){
            snprintf(line, sizeof(line), "+%d more", total - shown);
        }else{
            health.describe((Health::Problem)p, line, sizeof(line));
        }
        display.drawStr(0, 23 + shown * ROW, line);
        shown++;
    }
}

void ProblemScreen::drawMarker(U8G2& display, const Health::Monitor& health, uint32_t nowMs){
    int n = health.count();
    if(n == 0){
        return;
    }
    char text[8];
    snprintf(text, sizeof(text), "!%d", n);
    display.setFont(u8g2_font_6x10_tf);
    int w = display.getStrWidth(text) + 3;
    int x = display.getDisplayWidth() - w, y = display.getDisplayHeight() - 11;
    bool filled = (nowMs / BLINK_MS) % 2 == 0;
    display.setDrawColor(filled ? 1 : 0);
    display.drawBox(x, y, w, 11);
    display.setDrawColor(1);
    if(!filled){
        display.drawFrame(x, y, w, 11);
    }
    display.setDrawColor(filled ? 0 : 1);
    display.drawStr(x + 2, y + 9, text);
    display.setDrawColor(1);
}
