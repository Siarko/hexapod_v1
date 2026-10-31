#ifndef UI_BUSY_SCREEN_H2S_H
#define UI_BUSY_SCREEN_H2S_H

#include "screen.h"

namespace Ui {

    /** Something that takes a while (a Wi-Fi scan), polled every tick by its BusyScreen */
    class BusyTask{
    public:
        /** @return none while still busy; when done what the screen does - back(), or replace(the results) */
        virtual Result busyUpdate(int id, uint32_t nowMs) = 0;
        /** LEFT: the user gave up waiting */
        virtual void busyCancelled(int id) = 0;
    };

    /** A text and a spinner while the task works; LEFT cancels */
    class BusyScreen : public Screen{
    public:
        void setup(BusyTask* task, int id, const char* text);

        Result onButton(Button button, uint32_t nowMs) override;
        Result update(uint32_t nowMs) override;
        void draw(Canvas& canvas, uint32_t nowMs) override;
        void describe(Description& out) override { out.kind = "busy"; out.setTitle(text); }

    private:
        BusyTask* task = nullptr;
        int id = 0;
        const char* text = "";
    };
}

#endif
