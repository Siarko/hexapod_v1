package pl.siarko.sketch.uiLib.style;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.Vector2;
import processing.core.PApplet;
import processing.core.PConstants;

import java.util.ArrayDeque;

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

    public ArrayDeque<PositionedText> calculatePosition(PApplet sketch, String text, AABBInt area){
        ArrayDeque<PositionedText> result = new ArrayDeque<>();
        ArrayDeque<String> lines = this.breakText(sketch, text, area.getSX());
        int lineCount = lines.size();
        int textSize = (int) (sketch.textAscent()+sketch.textDescent());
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

    protected ArrayDeque<String> breakText(PApplet sketch, String s, int maxWidth){
        int textWidth = (int) sketch.textWidth(s);
        ArrayDeque<String> result = new ArrayDeque<>();
        if(textWidth <= maxWidth && !s.contains("\n")){
            result.add(s);
            return result;
        }

        StringBuilder stringBuilder = new StringBuilder();
        for(int i = 0; i < s.length(); i++){
            String nextChar = s.substring(i, i+1);
            boolean skipChar = (nextChar.equals("\n"));
            boolean lineBreak = (sketch.textWidth(stringBuilder.toString()+nextChar) > maxWidth || skipChar);
            if(lineBreak){
                result.add(stringBuilder.toString());
                stringBuilder = new StringBuilder();
            }
            if(!skipChar){
                stringBuilder.append(nextChar);
            }
        }
        result.add(stringBuilder.toString());
        return result;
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
