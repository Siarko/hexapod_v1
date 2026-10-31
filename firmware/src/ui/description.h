#ifndef UI_DESCRIPTION_H2S_H
#define UI_DESCRIPTION_H2S_H

#include <stdio.h>
#include <string.h>

namespace Ui {

    /**
     * What a screen shows, as text (Screen::describe -> the remote `ui` message, robot.py ui): scripts find where they
     * are without decoding pixels. Filled only when asked (allocated for the request - not kept in RAM).
     */
    struct Description{
        static const int ROWS = 16;
        static const int TEXT = 24;
        /** "list", "text", "dialog", "busy", "keyboard", "screen" (anything else), "mode" (a mode's own screen) */
        const char* kind = "screen";
        char title[TEXT] = "";
        /** Rows given (at most ROWS) and how many the screen has */
        int count = 0;
        int total = 0;
        /** The selected row, -1 = none; a list's value being edited inline */
        int selected = -1;
        bool editing = false;
        char label[ROWS][TEXT] = {};
        char value[ROWS][TEXT] = {};
        bool greyed[ROWS] = {};
        char toast[TEXT] = "";
        /** The screen saver is on (the next button only wakes the display) */
        bool asleep = false;

        void setTitle(const char* text){ snprintf(title, sizeof(title), "%s", text != nullptr ? text : ""); }

        void add(const char* rowLabel, const char* rowValue = "", bool rowGreyed = false){
            total++;
            if(count < ROWS){
                snprintf(label[count], TEXT, "%s", rowLabel != nullptr ? rowLabel : "");
                snprintf(value[count], TEXT, "%s", rowValue != nullptr ? rowValue : "");
                greyed[count] = rowGreyed;
                count++;
            }
        }
    };
}

#endif
