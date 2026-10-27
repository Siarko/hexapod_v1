#include "busyScreen.h"

namespace Ui {

    void BusyScreen::setup(BusyTask* t, int taskId, const char* message){
        task = t;
        id = taskId;
        text = message;
    }

    Result BusyScreen::onButton(Button button, uint32_t nowMs){
        (void)nowMs;
        if(button == Buttons::LEFT){
            if(task != nullptr){
                task->busyCancelled(id);
            }
            return Result::back();
        }
        return Result::none();
    }

    Result BusyScreen::update(uint32_t nowMs){
        return task != nullptr ? task->busyUpdate(id, nowMs) : Result::back();
    }

    void BusyScreen::draw(Canvas& canvas, uint32_t nowMs){
        canvas.clear();
        canvas.font(FONT_TEXT);
        canvas.color(LIGHT);
        canvas.text((canvas.width() - canvas.textWidth(text)) / 2, 22, text);
        // the spinner: 8 dots in a ring, one lit dot moving around (a step per 125 ms)
        static const int8_t DX[8] = {0, 6, 8, 6, 0, -6, -8, -6};
        static const int8_t DY[8] = {-8, -6, 0, 6, 8, 6, 0, -6};
        int cx = canvas.width() / 2, cy = 40;
        int lit = (nowMs / 125) % 8;
        for(int i = 0; i < 8; i++){
            if(i == lit){
                canvas.box(cx + DX[i] - 1, cy + DY[i] - 1, 3, 3);
            }else{
                canvas.pixel(cx + DX[i], cy + DY[i]);
            }
        }
        const char* hint = "L: cancel";
        canvas.text((canvas.width() - canvas.textWidth(hint)) / 2, 63, hint);
    }
}
