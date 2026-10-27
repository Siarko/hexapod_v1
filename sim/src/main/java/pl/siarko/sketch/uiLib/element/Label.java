package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.style.TextSize;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.core.PConstants;

import java.util.ArrayDeque;

public class Label extends Element{

    protected String text = "Label";

    public Label(){
        this.getStyleContainer().set(new Text(), true);
    }

    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        //background rectangle
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        //get text size style
        TextSize textSize = this.getCalculatedStyle(TextSize.class);
        //get text alignment style
        TextAlign textAlign = this.getCalculatedStyle(TextAlign.class);
        //apply text size style
        textSize.applyWrapper(sketch, this);

        //calculate text position based on BB and alignment style
        ArrayDeque<TextAlign.PositionedText> positionedTexts = textAlign.calculatePosition(sketch, this.shownText(), area);
        //set native text alignment - asumed by textAlign style calculations
        sketch.textAlign(PConstants.LEFT, PConstants.TOP);
        this.drawText(sketch, area, positionedTexts);
    }

    protected void drawText(PApplet sketch, AABBInt area, ArrayDeque<TextAlign.PositionedText> positionedTexts){
        //apply text color style
        this.getStyleContainer().apply(new Selector().getByType(Text.class).getByFlavour());
        //draw text lines
        for (TextAlign.PositionedText positionedText : positionedTexts) {
            sketch.text(positionedText.line, area.getPX()+positionedText.position.getX(), area.getPY()+positionedText.position.getY());
        }
    }

    public String get() {
        return text;
    }

    /** What is drawn - the text itself (Input: stars when masked) */
    protected String shownText() {
        return text;
    }

    public Label set(String text) {
        this.text = text;
        return this;
    }

}
