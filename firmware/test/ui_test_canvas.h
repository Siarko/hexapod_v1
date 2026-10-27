#ifndef UI_TEST_CANVAS_H2S_H
#define UI_TEST_CANVAS_H2S_H

#include <string>
#include "../src/ui/canvas.h"

/**
 * The robot's display (SH1106 128 x 64, full buffer) without the bus: U8g2's C core draws into its buffer, nothing is
 * ever sent. ascii() turns a region into '#' / '.' rows for the tests' expected pictures.
 */
class TestDisplay{
public:
    TestDisplay(){
        u8g2_Setup_sh1106_i2c_128x64_noname_f(&u8g2, U8G2_R0, u8x8_dummy_cb, u8x8_dummy_cb);
        // the setup function's buffer is one static array for every u8g2 set up with it: each display its own, or two
        // displays compared in a test would be the same pixels
        u8g2.tile_buf_ptr = pixels;   // u8g2_SetBufferPtr does this (defined only with U8G2_USE_DYNAMIC_ALLOC)
        canvas.clear();
    }
    TestDisplay(const TestDisplay&) = delete;
    TestDisplay& operator=(const TestDisplay&) = delete;

    Ui::Canvas& get(){ return canvas; }
    const uint8_t* buffer(){ return u8g2_GetBufferPtr(&u8g2); }

    bool lit(int x, int y){
        return (buffer()[(y / 8) * 128 + x] >> (y % 8)) & 1;
    }

    /** Rows y0..y1 (inclusive), columns x0..x1: '#' lit, '.' dark, a '\n' after each row */
    std::string ascii(int x0, int y0, int x1, int y1){
        std::string s;
        for(int y = y0; y <= y1; y++){
            for(int x = x0; x <= x1; x++){
                s += lit(x, y) ? '#' : '.';
            }
            s += '\n';
        }
        return s;
    }

    /** The whole screen (for printing while writing a test) */
    std::string ascii(){ return ascii(0, 0, 127, 63); }

    /** How many pixels are lit in a region */
    int count(int x0, int y0, int x1, int y1){
        int n = 0;
        for(int y = y0; y <= y1; y++){
            for(int x = x0; x <= x1; x++){
                n += lit(x, y);
            }
        }
        return n;
    }

private:
    uint8_t pixels[128 * 64 / 8] = {};
    u8g2_t u8g2;
    Ui::Canvas canvas = Ui::Canvas(&u8g2);
};

#endif
