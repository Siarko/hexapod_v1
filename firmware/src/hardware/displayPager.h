#ifndef DISPLAY_PAGER_H2S_H
#define DISPLAY_PAGER_H2S_H

#include <U8g2lib.h>

/*
 * Sends the OLED buffer one 8-pixel row of tiles per call instead of the whole 1 KB at once: the display
 * shares the I2C bus with the PCA9685 and the IMU, and a full sendBuffer() would take most of a 20 ms
 * control tick. 8 rows -> a new frame every 8 ticks (160 ms at 50 Hz).
 */
class DisplayPager{
public:
    /** True when the next sendRow() starts a frame - draw the new frame into the buffer first */
    bool startsFrame() const { return row == 0; }

    void sendRow(U8G2& display){
        display.updateDisplayArea(0, row, display.getBufferTileWidth(), 1);
        row = (row + 1) % display.getBufferTileHeight();
    }

private:
    uint8_t row = 0;
};

#endif
