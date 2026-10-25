package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.Vector2;
import processing.core.PApplet;
import processing.core.PConstants;

import java.util.ArrayDeque;
import java.util.function.ToIntFunction;

public class TextAlign extends GfxStyle {

    private int vertical = PConstants.CENTER, horizontal = PConstants.LEFT;

    @Override
    public void apply(PApplet sketch, Element element) {
        sketch.textAlign(this.horizontal, this.vertical);
    }

    @Override
    public String toString() {
        char v = (vertical == PConstants.TOP) ?'T' : (vertical == PConstants.CENTER) ? 'C' : 'B';
        char h = (horizontal == PConstants.LEFT) ?'L' : (horizontal == PConstants.CENTER) ? 'C' : 'R';
        return "TextAlign{" +
                "vert=" + v +
                ", hor=" + h +
                '}';
    }

    /** What a text cut short at the area's height ends with */
    public static final String ELLIPSIS = "...";

    public ArrayDeque<PositionedText> calculatePosition(PApplet sketch, String text, AABBInt area){
        ArrayDeque<PositionedText> result = new ArrayDeque<>();
        int textSize = (int) (sketch.textAscent()+sketch.textDescent());
        // only the lines that fit the area's height (at least one) - the rest would be drawn over what is below
        int maxLines = Math.max(1, textSize > 0 ? area.getSY() / textSize : 1);
        ArrayDeque<String> lines = layoutLines(text, area.getSX(), maxLines, s -> (int) sketch.textWidth(s));
        int lineCount = lines.size();
        int textHeight = Math.min(lineCount * textSize, area.getSY());
        int startYPosition = 0;
        if(vertical == PConstants.CENTER){startYPosition = (area.getSY()/2-textHeight/2);}
        if(vertical == PConstants.BOTTOM){startYPosition = (area.getSY()-textHeight);}
        for (String line : lines) {
            int lineWidth = (int) sketch.textWidth(line);
            Vector2<Integer> position = new Vector2<>();
            position.setY(startYPosition);
            startYPosition += textSize;
            if(horizontal == PConstants.LEFT){position.setX(0);}
            if(horizontal == PConstants.CENTER){position.setX(area.getSX()/2-lineWidth/2);}
            if(horizontal == PConstants.RIGHT){position.setX(area.getSX()-lineWidth);}
            result.add(new PositionedText(position, line));
        }
        return result;
    }

    /**
     * The text broken into lines of at most maxWidth: at "\n", else at the last space that fits (a word longer than
     * the width: inside it). More than maxLines: the first maxLines, the last ending with ELLIPSIS (within the width).
     * @param width a string's width as drawn (the sketch's textWidth)
     */
    public static ArrayDeque<String> layoutLines(String text, int maxWidth, int maxLines, ToIntFunction<String> width){
        ArrayDeque<String> lines = new ArrayDeque<>();
        boolean cut = false;
        for (String paragraph : text.split("\n", -1)) {
            String rest = paragraph;
            do {
                if (lines.size() == maxLines) {
                    cut = true;
                    break;
                }
                int end = fit(rest, maxWidth, width);
                lines.add(rest.substring(0, end).stripTrailing());
                rest = rest.substring(end).stripLeading();
            } while (!rest.isEmpty());
            if (cut) {
                break;
            }
        }
        if (cut) {
            String last = lines.removeLast();
            while (!last.isEmpty() && width.applyAsInt(last + ELLIPSIS) > maxWidth) {
                last = last.substring(0, last.length() - 1);
            }
            lines.add(last.stripTrailing() + ELLIPSIS);
        }
        return lines;
    }

    /** How many characters of s start its first line: all if they fit, else up to the last space that fits, else as many as fit (at least one) */
    private static int fit(String s, int maxWidth, ToIntFunction<String> width) {
        if (width.applyAsInt(s) <= maxWidth) {
            return s.length();
        }
        int chars = 1;
        while (chars < s.length() && width.applyAsInt(s.substring(0, chars + 1)) <= maxWidth) {
            chars++;
        }
        int space = s.lastIndexOf(' ', chars);
        return space > 0 ? space : chars;
    }

    public int getVertical() {
        return vertical;
    }

    public TextAlign setVertical(int vertical) {
        this.vertical = vertical;
        return this;
    }

    public int getHorizontal() {
        return horizontal;
    }

    public TextAlign setHorizontal(int horizontal) {
        this.horizontal = horizontal;
        return this;
    }

    public class PositionedText{
        public String line;
        public Vector2<Integer> position;

        public PositionedText(Vector2<Integer> position, String line) {
            this.line = line;
            this.position = position;
        }
    }
}
