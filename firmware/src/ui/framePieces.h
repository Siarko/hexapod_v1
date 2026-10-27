#ifndef UI_FRAME_PIECES_H2S_H
#define UI_FRAME_PIECES_H2S_H

#include <stdint.h>
#include <string.h>

namespace Ui {

    /**
     * Which parts of a drawn frame the display doesn't show yet. The SH1106's full buffer (128 x 64, 1 KB) is 8 rows of
     * tiles, each row 128 bytes; a piece is half a row: 64 x 8 px, PIECE_BYTES contiguous bytes - one I2C transfer of
     * ~2.5 ms. A copy of what was sent (the shadow) tells the changed pieces; an unchanged screen sends nothing.
     */
    class FramePieces{
    public:
        static const int PIECES_PER_ROW = 2;
        static const int ROWS = 8;
        static const int PIECES = PIECES_PER_ROW * ROWS;
        static const int PIECE_BYTES = 128 / PIECES_PER_ROW;

        /** The next compare marks every piece changed (after the display was cleared or turned on) */
        void invalidate(){ valid = false; }

        /** A new frame was drawn into buffer: mark the pieces that differ from what the display shows */
        void compare(const uint8_t* buffer){
            pending = 0;
            for(int p = 0; p < PIECES; p++){
                if(!valid || memcmp(buffer + p * PIECE_BYTES, shadow + p * PIECE_BYTES, PIECE_BYTES) != 0){
                    pending |= 1u << p;
                }
            }
            valid = true;
        }

        bool hasPending() const { return pending != 0; }
        int pendingCount() const { return __builtin_popcount(pending); }

        /**
         * The next changed piece to send, now counted as shown (its bytes into the shadow), -1 = none.
         * Its tiles: x = (piece % PIECES_PER_ROW) * 8 tiles, y = piece / PIECES_PER_ROW, 8 tiles wide, 1 high.
         */
        int take(const uint8_t* buffer){
            if(pending == 0){
                return -1;
            }
            int p = __builtin_ctz(pending);
            pending &= ~(1u << p);
            memcpy(shadow + p * PIECE_BYTES, buffer + p * PIECE_BYTES, PIECE_BYTES);
            return p;
        }

    private:
        uint8_t shadow[PIECES * PIECE_BYTES] = {};
        uint32_t pending = 0;
        bool valid = false;
    };
}

#endif
