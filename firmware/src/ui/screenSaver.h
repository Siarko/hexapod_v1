#ifndef UI_SCREEN_SAVER_H2S_H
#define UI_SCREEN_SAVER_H2S_H

#include <stdint.h>
#include "canvas.h"

namespace Ui {

    /**
     * The screen saver (user 2026-10-27: "żeby wiedzieć że ekran ogólnie działa tylko jest wygaszony ... takie sławne logo
     * DVD odbijające się od krawędzi ekranu"): "HEXAPOD" in a box drifting diagonally, bouncing off the edges; every
     * bounce toggles it between outlined and filled (the DVD logo changed its colour). Moving all the time, so no pixel
     * stays lit for long (OLED burn-in). One step per frame.
     */
    class ScreenSaver{
    public:
        static const int WIDTH = 50;
        static const int HEIGHT = 14;
        static constexpr const char* TEXT = "HEXAPOD";

        /** Start somewhere else each time (seed: e.g. the time) */
        void reset(uint32_t seed){
            x = 7 + seed % 61;
            y = 3 + (seed / 61) % 41;
            dx = seed & 1 ? 1 : -1;
            dy = seed & 2 ? 1 : -1;
            filled = false;
            bounces = 0;
        }

        /** One frame further: a pixel each way, a bounce at an edge */
        void step(int screenWidth, int screenHeight){
            x += dx;
            y += dy;
            bool bounced = false;
            if(x <= 0 || x + WIDTH >= screenWidth){
                dx = -dx;
                x = x <= 0 ? 0 : screenWidth - WIDTH;
                bounced = true;
            }
            if(y <= 0 || y + HEIGHT >= screenHeight){
                dy = -dy;
                y = y <= 0 ? 0 : screenHeight - HEIGHT;
                bounced = true;
            }
            if(bounced){
                filled = !filled;
                bounces++;
            }
        }

        void draw(Canvas& canvas){
            canvas.clear();
            canvas.font(FONT_TEXT);
            canvas.color(LIGHT);
            if(filled){
                canvas.box(x, y, WIDTH, HEIGHT);
                canvas.color(DARK);
            }else{
                canvas.frame(x, y, WIDTH, HEIGHT);
            }
            canvas.text(x + (WIDTH - canvas.textWidth(TEXT)) / 2, y + 11, TEXT);
            canvas.color(LIGHT);
        }

        int getX() const { return x; }
        int getY() const { return y; }
        bool isFilled() const { return filled; }
        int getBounces() const { return bounces; }

    private:
        int x = 20, y = 20;
        int dx = 1, dy = 1;
        bool filled = false;
        int bounces = 0;
    };
}

#endif
