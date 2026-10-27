#include "keyboard.h"
#include <stdio.h>
#include <string.h>

namespace Ui {

    /** The layers' keys, row after row */
    static const char* const KEYS[Keyboard::LAYERS] = {
        "abcdefghijklmnopqrstuvwxyz.-_@",
        "ABCDEFGHIJKLMNOPQRSTUVWXYZ.-_@",
        "1234567890!?#$%&*+=/,;:'\"()<>~",
        "1234567890[]{}\\|^`.-_@!?#$%&*+",
    };

    static const int GRID_X = 4, GRID_TOP = 13, CELL = 12;
    static const int FUNCTION_TOP = 51, FUNCTION_WIDTH = 21;

    char Keyboard::keyAt(int layer, int r, int c){
        return KEYS[layer][r * COLUMNS + c];
    }

    void Keyboard::setup(TextListener* l, int textId, const char* name, const char* initial, int maxLen, int minLen){
        listener = l;
        id = textId;
        title = name;
        maxLength = maxLen > MAX_LENGTH ? MAX_LENGTH : maxLen;
        minLength = minLen;
        strncpy(buffer, initial, maxLength);
        buffer[maxLength] = 0;
        length = strlen(buffer);
        currentLayer = 0;
        row = 0;
        column = 0;
        gridColumn = 0;
    }

    int Keyboard::repeatMask() const {
        return Buttons::mask(Buttons::UP) | Buttons::mask(Buttons::DOWN) | Buttons::mask(Buttons::LEFT)
            | Buttons::mask(Buttons::RIGHT);
    }

    Result Keyboard::onButton(Button button, uint32_t nowMs){
        bool functions = row == GRID_ROWS;
        switch(button){
            case Buttons::LEFT:
                column = functions ? (column + FUNCTION_KEYS - 1) % FUNCTION_KEYS : (column + COLUMNS - 1) % COLUMNS;
                break;
            case Buttons::RIGHT:
                column = functions ? (column + 1) % FUNCTION_KEYS : (column + 1) % COLUMNS;
                break;
            case Buttons::UP:
            case Buttons::DOWN: {
                bool up = button == Buttons::UP;
                if(functions){
                    row = up ? GRID_ROWS - 1 : 0;
                    column = gridColumn;
                }else if((up && row == 0) || (!up && row == GRID_ROWS - 1)){
                    gridColumn = column;
                    row = GRID_ROWS;
                    column = column * FUNCTION_KEYS / COLUMNS;
                }else{
                    row += up ? -1 : 1;
                }
                break;
            }
            case Buttons::PRESS:
                return press(nowMs);
            default:
                break;
        }
        return Result::none();
    }

    void Keyboard::append(char c){
        if(length < maxLength){
            buffer[length++] = c;
            buffer[length] = 0;
        }
    }

    Result Keyboard::press(uint32_t nowMs){
        if(row < GRID_ROWS){
            if(length >= maxLength){
                snprintf(message, sizeof(message), "max %d chars", maxLength);
                return Result::none().toast(message);
            }
            append(keyAt(currentLayer, row, column));
            return Result::none();
        }
        switch(column){
            case KEY_SHIFT:
                currentLayer = currentLayer == 0 ? 1 : 0;
                break;
            case KEY_LAYER:
                currentLayer = currentLayer < 2 ? 2 : currentLayer == 2 ? 3 : 0;
                break;
            case KEY_SPACE:
                append(' ');
                break;
            case KEY_DELETE:
                if(length > 0){
                    buffer[--length] = 0;
                }
                break;
            case KEY_CANCEL:
                return Result::back();
            case KEY_OK:
                if(length < minLength){
                    snprintf(message, sizeof(message), "min %d chars", minLength);
                    return Result::none().toast(message);
                }
                if(listener != nullptr){
                    const char* problem = listener->check(id, buffer);
                    if(problem != nullptr){
                        return Result::none().toast(problem);
                    }
                    listener->onText(id, buffer, nowMs);
                }
                return Result::back();
        }
        return Result::none();
    }

    const char* Keyboard::functionLabel(int key) const {
        switch(key){
            case KEY_SHIFT: return "Aa";
            case KEY_LAYER: return currentLayer < 2 ? "#1" : currentLayer == 2 ? "#+" : "ab";
            case KEY_SPACE: return "spc";
            case KEY_DELETE: return "Del";
            case KEY_CANCEL: return "Esc";
            default: return "OK";
        }
    }

    void Keyboard::draw(Canvas& canvas, uint32_t nowMs){
        canvas.clear();
        canvas.color(LIGHT);

        // the text: its end if it doesn't fit, "<" says that more is to the left
        char counter[12];
        snprintf(counter, sizeof(counter), "%d/%d", length, maxLength);
        canvas.font(FONT_SMALL);
        int counterWidth = canvas.textWidth(counter);
        canvas.text(canvas.width() - counterWidth, 8, counter);
        canvas.font(FONT_TEXT);
        int room = (canvas.width() - counterWidth - 4) / 6 - 1;   // characters, the cursor after them
        int cursorX;
        if(length == 0){
            canvas.font(FONT_SMALL);
            canvas.text(3, 8, title);
            canvas.font(FONT_TEXT);
            cursorX = 0;
        }else if(length <= room){
            cursorX = canvas.text(0, 9, buffer) + 1;
        }else{
            canvas.text(0, 9, "<");
            cursorX = 6 + canvas.text(6, 9, buffer + length - (room - 1)) + 1;
        }
        if((nowMs / 500) % 2 == 0){
            canvas.vLine(cursorX, 0, 10);
        }
        canvas.hLine(0, 11, canvas.width());

        char key[2] = {0, 0};
        for(int r = 0; r < GRID_ROWS; r++){
            for(int c = 0; c < COLUMNS; c++){
                int x = GRID_X + c * CELL, y = GRID_TOP + r * CELL;
                bool on = row == r && column == c;
                canvas.color(LIGHT);
                if(on){
                    canvas.box(x, y, CELL, CELL);
                    canvas.color(DARK);
                }
                key[0] = keyAt(currentLayer, r, c);
                canvas.text(x + 3, y + 9, key);
            }
        }
        canvas.color(LIGHT);
        canvas.hLine(0, FUNCTION_TOP - 2, canvas.width());
        for(int k = 0; k < FUNCTION_KEYS; k++){
            int x = 1 + k * FUNCTION_WIDTH;
            bool on = row == GRID_ROWS && column == k;
            canvas.color(LIGHT);
            if(on){
                canvas.box(x, FUNCTION_TOP, FUNCTION_WIDTH, canvas.height() - FUNCTION_TOP);
                canvas.color(DARK);
            }
            const char* label = functionLabel(k);
            canvas.text(x + (FUNCTION_WIDTH - canvas.textWidth(label)) / 2, FUNCTION_TOP + 10, label);
        }
        canvas.color(LIGHT);
    }
}
