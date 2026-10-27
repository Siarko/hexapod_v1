#ifndef UI_CANVAS_H2S_H
#define UI_CANVAS_H2S_H

#include <stdint.h>
#include <clib/u8g2.h>

/*
 * The OLED UI (docs/firmware.md "OLED UI"): widgets and screens driven by the on-board joystick. No Arduino
 * dependencies - the host tests draw with U8g2's C core into the same buffer the robot sends to its SH1106
 * (test/ui_test_canvas.h), so a screen is checked pixel by pixel without the board.
 */
namespace Ui {

    enum Font : uint8_t {
        /** 6 x 10 px: every screen's text (21 characters a row) */
        FONT_TEXT = 0,
        /** 5 x 7 px: small labels */
        FONT_SMALL
    };

    /** Light pixels (1), dark (0), inverted (2) */
    enum Color : uint8_t { DARK = 0, LIGHT = 1, INVERT = 2 };

    /** A thin wrapper over U8g2's C API (on the board: display.getU8g2()) - y of text is its baseline */
    class Canvas{
    public:
        explicit Canvas(u8g2_t* u8g2) : u8g2(u8g2){}

        int width() const { return u8g2_GetDisplayWidth(u8g2); }
        int height() const { return u8g2_GetDisplayHeight(u8g2); }
        void clear(){ u8g2_ClearBuffer(u8g2); }
        void font(Font f){ u8g2_SetFont(u8g2, f == FONT_SMALL ? u8g2_font_5x7_tf : u8g2_font_6x10_tf); }
        void color(Color c){ u8g2_SetDrawColor(u8g2, c); }
        /** @return the text's width */
        int text(int x, int y, const char* s){ return u8g2_DrawStr(u8g2, x, y, s); }
        int textWidth(const char* s){ return u8g2_GetStrWidth(u8g2, s); }
        void box(int x, int y, int w, int h){ u8g2_DrawBox(u8g2, x, y, w, h); }
        void frame(int x, int y, int w, int h){ u8g2_DrawFrame(u8g2, x, y, w, h); }
        void hLine(int x, int y, int w){ u8g2_DrawHLine(u8g2, x, y, w); }
        void vLine(int x, int y, int h){ u8g2_DrawVLine(u8g2, x, y, h); }
        void line(int x0, int y0, int x1, int y1){ u8g2_DrawLine(u8g2, x0, y0, x1, y1); }
        void pixel(int x, int y){ u8g2_DrawPixel(u8g2, x, y); }
        /** Drawing only inside x..x+w-1, y..y+h-1 until unclip() */
        void clip(int x, int y, int w, int h){
            u8g2_SetClipWindow(u8g2, x < 0 ? 0 : x, y < 0 ? 0 : y, x + w, y + h);
        }
        void unclip(){ u8g2_SetMaxClipWindow(u8g2); }
        void triangle(int x0, int y0, int x1, int y1, int x2, int y2){ u8g2_DrawTriangle(u8g2, x0, y0, x1, y1, x2, y2); }

        u8g2_t* raw(){ return u8g2; }

    private:
        u8g2_t* u8g2;
    };
}

#endif
