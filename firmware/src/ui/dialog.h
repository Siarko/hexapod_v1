#ifndef UI_DIALOG_H2S_H
#define UI_DIALOG_H2S_H

#include "screen.h"

namespace Ui {

    class DialogListener{
    public:
        /** @param choice the option picked, -1 = cancelled (LEFT) */
        virtual void onDialog(int id, int choice, uint32_t nowMs) = 0;
    };

    /**
     * A question with up to MAX_OPTIONS answers in a framed box over the screen below; the first option is selected
     * (put the safe one first: "No"). UP / DOWN pick, PRESS answers, LEFT cancels. Closes itself, then tells the
     * listener - which acts in its own update() / onShow() when it must open or close screens.
     */
    class Dialog : public Screen{
    public:
        static const int MAX_OPTIONS = 3;

        void setup(DialogListener* listener, int id, const char* question, const char* const* options, int count);

        Result onButton(Button button, uint32_t nowMs) override;
        void draw(Canvas& canvas, uint32_t nowMs) override;
        bool isOverlay() const override { return true; }
        void onShow(uint32_t nowMs) override { (void)nowMs; sel = 0; }
        void describe(Description& out) override {
            out.kind = "dialog";
            out.setTitle(question);
            for(int i = 0; i < count; i++){
                out.add(options[i]);
            }
            out.selected = sel;
        }

    private:
        DialogListener* listener = nullptr;
        int id = 0;
        const char* question = "";
        const char* options[MAX_OPTIONS] = {};
        int count = 0;
        int sel = 0;
    };
}

#endif
