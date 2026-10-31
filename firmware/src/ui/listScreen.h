#ifndef UI_LIST_SCREEN_H2S_H
#define UI_LIST_SCREEN_H2S_H

#include "screen.h"

namespace Ui {

    /** What a list row is and does */
    enum RowKind : uint8_t {
        /** ">" (an optional value before it) - PRESS or RIGHT opens it (activate) */
        ROW_SUBMENU,
        /** A box, filled when on - PRESS toggles */
        ROW_CHECKBOX,
        /**
         * One of a few values - PRESS edits it inline: RIGHT / UP +1, LEFT / DOWN -1 (adjust), PRESS keeps, holding PRESS
         * restores (user 2026-10-27: "<value>" looks like left / right)
         */
        ROW_CHOICE,
        /** A number in a range - edited like a choice */
        ROW_NUMBER,
        /** Text - PRESS opens the keyboard (activate) */
        ROW_TEXT,
        /** Text shown as stars (a password) */
        ROW_SECRET,
        /** PRESS does it (activate), the value is an optional mark */
        ROW_ACTION,
        /** Read only */
        ROW_INFO
    };

    struct Row{
        const char* label;
        RowKind kind;
        /** Shown right-aligned (cut to fit); a checkbox's state is `checked` */
        char value[34];
        bool checked;
        /** Greyed out (the label struck through), PRESS / RIGHT only show this as a toast; nullptr = usable */
        const char* disabledWhy;
    };

    /**
     * A scrolled list: the title, ROWS rows of ROW_HEIGHT px, the selected one inverted, the value right-aligned, a
     * scrollbar when the rows don't fit; UP / DOWN wrap around. Subclasses give the rows and what they do.
     */
    class ListScreen : public Screen{
    public:
        static const int ROWS = 4;
        static const int ROW_HEIGHT = 12;
        static const int TOP = 13;

        Result onButton(Button button, uint32_t nowMs) override;
        void draw(Canvas& canvas, uint32_t nowMs) override;
        int repeatMask() const override;
        bool wantsLongPress() const override { return edited >= 0; }
        bool isRightFree() const override;
        void onShow(uint32_t nowMs) override;
        void describe(Description& out) override;

        int selected() const { return sel; }
        void select(int i);
        /** The row being edited inline, -1 = none */
        int editing() const { return edited; }

    protected:
        virtual const char* title() = 0;
        /** Text at the title's right (the menu: the battery) */
        virtual void titleRight(char* out, int size){ (void)size; out[0] = 0; }
        virtual int rowCount() = 0;
        virtual void row(int i, Row& out) = 0;
        /** PRESS on a submenu / text / secret / action row, RIGHT on a submenu */
        virtual Result activate(int i, uint32_t nowMs){ (void)i; (void)nowMs; return Result::none(); }
        /** PRESS on a checkbox */
        virtual void toggle(int i){ (void)i; }
        /** UP (+1) / DOWN (-1) on a choice / number being edited */
        virtual void adjust(int i, int delta){ (void)i; (void)delta; }
        /** Inline editing starts (keep the value for a cancel) / ends: keep it, or restore it */
        virtual void editStarted(int i){ (void)i; }
        virtual void editEnded(int i, bool keep){ (void)i; (void)keep; }
        /** LEFT, not editing */
        virtual Result back(uint32_t nowMs){ (void)nowMs; return Result::back(); }

    private:
        int sel = 0;
        int first = 0;
        /** The selected row's long texts scroll: since when (a new selection starts again) */
        int scrollRow = -1;
        uint32_t scrollSinceMs = 0;
        int edited = -1;

        RowKind kindOf(int i);
        void scrollTo(int i);
    };

    /** src cut to at most maxWidth px ("..." at the end when cut) into out */
    void fitText(Canvas& canvas, const char* src, int maxWidth, char* out, int size);
    /** The title row: text, optional right text, the line under it */
    void drawTitle(Canvas& canvas, const char* title, const char* right);
    /**
     * The cancel icon filling up while PRESS is held (an inline edit): a 9 x 9 box filled from the bottom, an X over it
     * drawn inverted - readable empty and full. Not shown below HOLD_SHOWN (a short press doesn't flicker it)
     */
    void drawHold(Canvas& canvas, int x, int y, float progress, Color ink);
    const float HOLD_SHOWN = 0.1f;
    /**
     * Text in at most maxWidth px from x (baseline y; the row top..top+h clips it): fits = drawn as is (right-aligned:
     * ending at x + maxWidth); too long = moving through - a pause, scrolled to its end, a pause, again (elapsedMs since
     * it is shown). @return the width used
     */
    int scrollText(Canvas& canvas, int x, int y, int top, int h, int maxWidth, const char* text, uint32_t elapsedMs,
                   bool alignRight = false);

    /** A vertical scrollbar at the right edge: `shown` of `total` items from `first`, between y and y + h */
    void drawScrollbar(Canvas& canvas, int y, int h, int first, int shown, int total);
}

#endif
