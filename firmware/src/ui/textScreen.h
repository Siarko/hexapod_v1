#ifndef UI_TEXT_SCREEN_H2S_H
#define UI_TEXT_SCREEN_H2S_H

#include "screen.h"

namespace Ui {

    /** Read-only lines under a title, LINES at a time (redrawn every frame - live values), UP / DOWN scroll, LEFT back */
    class TextScreen : public Screen{
    public:
        static const int LINES = 5;
        static const int LINE_HEIGHT = 10;

        Result onButton(Button button, uint32_t nowMs) override;
        void draw(Canvas& canvas, uint32_t nowMs) override;
        int repeatMask() const override { return Buttons::mask(Buttons::UP) | Buttons::mask(Buttons::DOWN); }
        bool isRightFree() const override { return true; }
        void onShow(uint32_t nowMs) override { first = 0; shownMs = nowMs; }
        void describe(Description& out) override {
            out.kind = "text";
            out.setTitle(title());
            char text[40];
            for(int i = 0; i < lineCount(); i++){
                text[0] = 0;
                line(i, text, sizeof(text));
                out.add(text);
            }
        }

    protected:
        virtual const char* title() = 0;
        virtual int lineCount() = 0;
        virtual void line(int i, char* out, int size) = 0;

    private:
        int first = 0;
        /** Lines too long scroll (all together, from when the screen was shown) */
        uint32_t shownMs = 0;
    };
}

#endif
