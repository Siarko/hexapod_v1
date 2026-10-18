#ifndef DISPLAY_PAGER_H2S_H
#define DISPLAY_PAGER_H2S_H

#include <U8g2lib.h>

/*
 * Sends the OLED buffer a piece per control tick instead of the whole 1 KB at once: the display shares the
 * I2C bus with the PCA9685 and the IMU, and a full sendBuffer() would take most of a 20 ms control tick.
 * One frame = a tick for drawing (nothing sent) + every 8-pixel row of tiles in two halves (64 x 8 px,
 * ~2 ms on the bus): 17 ticks, a new frame every 340 ms at 50 Hz. Drawing (~2 ms) and sending never share
 * a tick.
 */
class DisplayPager{
public:
    /** True when this tick should draw the new frame into the buffer - sendPiece() sends nothing then */
    bool startsFrame() const { return slot == 0; }

    void sendPiece(U8G2& display){
        uint8_t width = display.getBufferTileWidth() / PIECES_PER_ROW;
        uint8_t pieces = display.getBufferTileHeight() * PIECES_PER_ROW;
        if(slot > 0){
            uint8_t piece = slot - 1;
            display.updateDisplayArea((piece % PIECES_PER_ROW) * width, piece / PIECES_PER_ROW, width, 1);
        }
        slot = (slot + 1) % (pieces + 1);
    }

private:
    static const uint8_t PIECES_PER_ROW = 2;
    /** 0 = draw, 1.. = the pieces in order */
    uint8_t slot = 0;
};

#endif
