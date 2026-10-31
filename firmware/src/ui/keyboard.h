#ifndef UI_KEYBOARD_H2S_H
#define UI_KEYBOARD_H2S_H

#include "screen.h"

namespace Ui {

    class TextListener{
    public:
        /** OK with a text of an allowed length */
        virtual void onText(int id, const char* text, uint32_t nowMs) = 0;
        /** Before onText: what is wrong with the text (a toast; the keyboard stays open), nullptr = fine */
        virtual const char* check(int id, const char* text){ (void)id; (void)text; return nullptr; }
    };

    /**
     * The on-screen keyboard (user 2026-10-27: "klawiatura wyświetlana na ekranie i obsługiwana joystickiem. Z podglądem
     * wpisywanego tekstu"):
     *
     *   MojaSiec_5G|      11/32     the text (its end when longer: "<" + the tail), the cursor blinking; empty: the title
     *   -------------------------
     *   a b c d e f g h i j         COLUMNS x GRID_ROWS keys of the current layer
     *   k l m n o p q r s t
     *   u v w x y z . - _ @
     *   Aa  #1  spc Del Esc OK      shift, the next layer, space, delete the last, cancel, done
     *
     * Four layers (abc, ABC, digits + symbols, more symbols) hold every printable ASCII character - any WPA2 password.
     * The cursor wraps at the edges and repeats while held; from the function row UP / DOWN return to the column it was
     * left from; it stays on a key after typing. Text is appended / deleted at its end only.
     */
    class Keyboard : public Screen{
    public:
        static const int COLUMNS = 10;
        static const int GRID_ROWS = 3;
        static const int LAYERS = 4;
        static const int MAX_LENGTH = 63;
        enum FunctionKey { KEY_SHIFT = 0, KEY_LAYER, KEY_SPACE, KEY_DELETE, KEY_CANCEL, KEY_OK, FUNCTION_KEYS };

        /**
         * @param title     shown while the text is empty
         * @param minLength OK refused below it (a toast says why), 0 = anything
         */
        void setup(TextListener* listener, int id, const char* title, const char* initial, int maxLength, int minLength);

        Result onButton(Button button, uint32_t nowMs) override;
        void draw(Canvas& canvas, uint32_t nowMs) override;
        int repeatMask() const override;
        void onShow(uint32_t nowMs) override { (void)nowMs; }

        const char* text() const { return buffer; }
        void describe(Description& out) override {
            out.kind = "keyboard";
            out.setTitle(title);
            out.add("text", buffer);
        }
        int layer() const { return currentLayer; }
        /** The cursor: GRID_ROWS = the function row */
        int cursorRow() const { return row; }
        int cursorColumn() const { return column; }
        /** The character of a layer's key */
        static char keyAt(int layer, int row, int column);

    private:
        TextListener* listener = nullptr;
        int id = 0;
        const char* title = "";
        char buffer[MAX_LENGTH + 1] = {};
        int length = 0;
        int maxLength = MAX_LENGTH;
        int minLength = 0;
        int currentLayer = 0;
        int row = 0;
        int column = 0;
        /** The grid column the function row was entered from */
        int gridColumn = 0;
        char message[24] = {};

        Result press(uint32_t nowMs);
        void append(char c);
        const char* functionLabel(int key) const;
    };
}

#endif
