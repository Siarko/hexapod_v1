#ifndef DISPLAY_PAGER_H2S_H
#define DISPLAY_PAGER_H2S_H

#include <U8g2lib.h>
#include "../ui/framePieces.h"

/*
 * Sends the OLED buffer a piece per control tick instead of the whole 1 KB at once: the display shares the I2C bus with
 * the PCA9685 and the IMU, and a full sendBuffer() would take most of a 20 ms control tick. Only the pieces that changed
 * since the last frame go out (Ui::FramePieces, 2026-10-27): an unchanged screen costs no bus time, a keyboard's cursor
 * move a few pieces. The pace: a frame at most every `frameTicks` ticks, up to `piecesPerTick` pieces a tick - walking
 * as before (a frame per 17 ticks = 340 ms, a piece a tick), the menu's screens fast (a frame per 2 ticks, 4 pieces).
 */
class DisplayPager{
public:
    void setPace(uint8_t frameTicks, uint8_t piecesPerTick){
        this->frameTicks = frameTicks;
        this->piecesPerTick = piecesPerTick;
    }

    /** Once per control tick, before the rest */
    void tick(){
        if(sinceFrame < 255){
            sinceFrame++;
        }
    }

    /** The last frame is out and its time is up: draw the next one now */
    bool startsFrame() const { return !pieces.hasPending() && sinceFrame >= frameTicks; }
    /** Pieces of the last frame still to send */
    bool hasPending() const { return pieces.hasPending(); }

    /** The new frame is in the buffer */
    void drawn(U8G2& display){
        pieces.compare(display.getBufferPtr());
        sinceFrame = 0;
    }

    /** Up to piecesPerTick changed pieces to the display */
    void sendPieces(U8G2& display){
        uint8_t width = display.getBufferTileWidth() / Ui::FramePieces::PIECES_PER_ROW;
        for(int n = 0; n < piecesPerTick; n++){
            int piece = pieces.take(display.getBufferPtr());
            if(piece < 0){
                return;
            }
            display.updateDisplayArea((piece % Ui::FramePieces::PIECES_PER_ROW) * width,
                                      piece / Ui::FramePieces::PIECES_PER_ROW, width, 1);
        }
    }

    /** The display lost what it showed (powered back on): the next frame is sent whole */
    void invalidate(){ pieces.invalidate(); }

private:
    Ui::FramePieces pieces;
    uint8_t frameTicks = 17;
    uint8_t piecesPerTick = 1;
    uint8_t sinceFrame = 255;
};

#endif
