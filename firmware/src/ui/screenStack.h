#ifndef UI_SCREEN_STACK_H2S_H
#define UI_SCREEN_STACK_H2S_H

#include <string.h>
#include "screen.h"

namespace Ui {

    /**
     * The open screens, the root at the bottom (fixed depth, no allocation), plus a toast: a short message drawn over
     * everything for TOAST_MS - it takes no buttons, the screen below keeps working.
     */
    class ScreenStack{
    public:
        static const int DEPTH = 8;
        static const uint32_t TOAST_MS = 1500;

        /** Only the root open */
        void reset(Screen* root, uint32_t nowMs){
            count = 0;
            toastText[0] = 0;
            open(root, nowMs);
        }

        Screen* top() const { return count > 0 ? screens[count - 1] : nullptr; }
        int depth() const { return count; }

        void onButton(Button button, uint32_t nowMs){
            if(count > 0){
                apply(top()->onButton(button, nowMs), nowMs);
            }
        }

        void update(uint32_t nowMs){
            if(count > 0){
                apply(top()->update(nowMs), nowMs);
            }
            if(toastText[0] != 0 && nowMs - toastMs >= TOAST_MS){
                toastText[0] = 0;
            }
        }

        /** The top screen and the overlays' screens below it, then the toast */
        void draw(Canvas& canvas, uint32_t nowMs){
            int first = count - 1;
            while(first > 0 && screens[first]->isOverlay()){
                first--;
            }
            for(int i = first < 0 ? 0 : first; i < count; i++){
                screens[i]->draw(canvas, nowMs);
            }
            if(toastText[0] != 0){
                drawToast(canvas);
            }
        }

        void toast(const char* text, uint32_t nowMs){
            strncpy(toastText, text, sizeof(toastText) - 1);
            toastText[sizeof(toastText) - 1] = 0;
            toastMs = nowMs;
        }
        const char* toastShown() const { return toastText; }

        /** The top screen (a dialog itself, not what is under it) and the toast shown */
        void describe(Description& out){
            if(count > 0){
                top()->describe(out);
            }
            snprintf(out.toast, sizeof(out.toast), "%s", toastText);
        }

        int repeatMask() const { return count > 0 ? top()->repeatMask() : 0; }
        bool isRightFree() const { return count > 0 && top()->isRightFree(); }
        bool keepsAwake() const { return count > 0 && top()->keepsAwake(); }
        bool wantsLongPress() const { return count > 0 && top()->wantsLongPress(); }
        /** PRESS held towards a long press, 0..1 - the top screen shows it */
        void setHold(float progress){
            if(count > 0){
                top()->setHold(top()->wantsLongPress() ? progress : 0);
            }
        }

        void apply(Result r, uint32_t nowMs){
            if(r.message != nullptr){
                toast(r.message, nowMs);
            }
            switch(r.kind){
                case Result::BACK:
                    if(count > 1){
                        count--;
                        top()->onShow(nowMs);
                    }
                    break;
                case Result::PUSH:
                    open(r.screen, nowMs);
                    break;
                case Result::REPLACE:
                    if(count > 1){
                        count--;
                    }
                    open(r.screen, nowMs);
                    break;
                case Result::ROOT:
                    if(count > 1){
                        count = 1;
                        top()->onShow(nowMs);
                    }
                    break;
                default:
                    break;
            }
        }

    private:
        Screen* screens[DEPTH] = {};
        int count = 0;
        char toastText[24] = {};
        uint32_t toastMs = 0;

        void open(Screen* s, uint32_t nowMs){
            if(s == nullptr || count >= DEPTH){
                return;
            }
            screens[count++] = s;
            s->onShow(nowMs);
        }

        void drawToast(Canvas& canvas){
            canvas.font(FONT_TEXT);
            int w = canvas.textWidth(toastText) + 8;
            int x = (canvas.width() - w) / 2, y = 38;
            canvas.color(DARK);
            canvas.box(x - 1, y - 1, w + 2, 16);
            canvas.color(LIGHT);
            canvas.box(x, y, w, 14);
            canvas.color(DARK);
            canvas.text(x + 4, y + 11, toastText);
            canvas.color(LIGHT);
        }
    };
}

#endif
