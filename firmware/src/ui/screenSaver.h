#ifndef UI_SCREEN_SAVER_H2S_H
#define UI_SCREEN_SAVER_H2S_H

#include <math.h>
#include <stdint.h>
#include "canvas.h"

namespace Ui {

    /**
     * The screen saver (user 2026-10-27: "żeby wiedzieć że ekran ogólnie działa tylko jest wygaszony ... takie sławne logo
     * DVD odbijające się od krawędzi ekranu"; then: "obracający się sześciokąt (bo HEXapod...)"): a hexagon turning
     * while it drifts diagonally, bouncing off the edges; every bounce toggles it between outlined and filled (the DVD
     * logo changed its colour). Moving all the time, so no pixel stays lit for long (OLED burn-in). One step per frame.
     */
    class ScreenSaver{
    public:
        /** The hexagon's corners from its centre, px */
        static const int RADIUS = 12;
        static const int WIDTH = 2 * RADIUS + 1;
        static const int HEIGHT = 2 * RADIUS + 1;
        /** Turned per frame, rad (a turn per 100 frames: 4 s at the menu's 25 frames a second) */
        static constexpr float TURN = 2 * 3.14159265f / 100;

        /** Start somewhere else each time (seed: e.g. the time) */
        void reset(uint32_t seed){
            x = 7 + seed % 61;
            y = 3 + (seed / 61) % 41;
            dx = seed & 1 ? 1 : -1;
            dy = seed & 2 ? 1 : -1;
            filled = false;
            bounces = 0;
            angle = 0;
        }

        /** One frame further: a pixel each way, a bounce at an edge */
        void step(int screenWidth, int screenHeight){
            x += dx;
            y += dy;
            angle += TURN;
            if(angle > 2 * 3.14159265f){
                angle -= 2 * 3.14159265f;
            }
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
            canvas.color(LIGHT);
            int cx = x + RADIUS, cy = y + RADIUS;
            int px[6], py[6];
            for(int i = 0; i < 6; i++){
                float a = angle + i * (3.14159265f / 3);
                px[i] = cx + (int)lroundf(RADIUS * cosf(a));
                py[i] = cy + (int)lroundf(RADIUS * sinf(a));
            }
            for(int i = 0; i < 6; i++){
                int j = (i + 1) % 6;
                if(filled){
                    canvas.triangle(cx, cy, px[i], py[i], px[j], py[j]);
                }
                canvas.line(px[i], py[i], px[j], py[j]);
            }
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
        float angle = 0;
    };
}

#endif
