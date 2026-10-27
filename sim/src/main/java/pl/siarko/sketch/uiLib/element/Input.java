package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.element.validation.IInputValidator;
import pl.siarko.sketch.uiLib.io.event.ElementEvent;
import pl.siarko.sketch.uiLib.io.event.IElementEventType;
import pl.siarko.sketch.uiLib.io.event.IKeyEventHandler;
import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.style.color.Background;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.core.PConstants;
import processing.core.PVector;
import processing.event.KeyEvent;
import processing.event.MouseEvent;

import java.awt.*;
import java.util.ArrayDeque;

public class Input extends Label implements IKeyEventHandler {

    public static final String PROPERTY_PLACEHOLDER = "placeholder";
    public static final String PROPERTY_ERROR_CIRCLE = "error_circle";

    /**
     * Amount of time in ms between blinks
    * */
    protected int blinkInterval = 500;
    /**
     * Amount of time in ms when cursor is visible
     */
    protected int blinkTime = 600;
    /**
     * Size of cursor in px
     */
    protected int cursorSize = 2;
    /**
     * Internal variable - contains time when cursor was last blinking in ms
     */
    protected long lastBlinkTime = 0;
    /**
     * Placeholder contents (disappears when focused)
     */
    protected String placeholder = "";
    /**
     * Error string
     */
    protected String error = "";

    protected IInputValidator validator = null;
    /**
     * Shows a star per character instead of the text (a password; XML {@code <masked>true</masked>}) - get() still
     * gives the text
     */
    protected boolean masked = false;

    public Input(){
        this.keyEventManager.addHandler(this);
        this.set("");
        this.getStyleContainer()
                .set(new Text(new Color(50,50,50)).setFlavour(PROPERTY_PLACEHOLDER), true)
                .set(new Text(new Color(50,50,50)).addModifier(Element.FLAG_DISABLED), true)
                .set(new Background(new Color(168, 29, 11)).setFlavour(PROPERTY_ERROR_CIRCLE), true);
    }

    /**
     * Draws error circle if required
     * @param sketch PApplet object
     * @param area for this child to draw
     */
    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        AABBInt newArea = new AABBInt(area);
        if(this.getError().length() > 0){
            int warningSize = 15;
            int warningPadding = 2;
            int warnX = area.getPX()+(warningSize)/2+warningPadding;
            int warnY = area.getPY()+(area.getSY()/2);
            sketch.push();
            this.getStyleContainer().apply(new Selector().getByFlavour(PROPERTY_ERROR_CIRCLE));
            sketch.circle(warnX, warnY, warningSize);
            sketch.pop();
            newArea.setPX(area.getPX()+warningSize+warningPadding*2);
            newArea.setSX(area.getSX()-(warningSize+warningPadding*2));
        }
        super.draw(sketch, newArea);
    }

    /**
     * @return error message
     */
    public String getError() {
        if(this.error == null){
            return "";
        }
        return this.error;
    }

    /**
     * @param error message
     * @return
     */
    public Input setError(String error){
        this.error = error;
        return this;
    }

    /**
     * Draws placeholder text and blinking cursor
     * @param sketch PApplet
     * @param area original area passed by draw()
     * @param positionedTexts text lines and their positions in element (relative)
     */
    @Override
    protected void drawText(PApplet sketch, AABBInt area, ArrayDeque<TextAlign.PositionedText> positionedTexts) {
        if(this.get().length() == 0){
            this.drawPlaceholder(sketch, area);
        }
        super.drawText(sketch, area, positionedTexts);
        if(this.hasFlag(Element.FLAG_FOCUSED) && this.isInteractive()){
            TextAlign.PositionedText lastLine = positionedTexts.getLast();
            int textLen = (int) sketch.textWidth(lastLine.line);
            this.drawCursor(sketch, area.getPX()+lastLine.position.getX()+textLen, area.getPY()+lastLine.position.getY());
        }
    }

    /**
     * Pretty self explanatory
     * @param sketch
     * @param area
     */
    private void drawPlaceholder(PApplet sketch, AABBInt area) {
        //get text alignment style
        TextAlign textAlign = this.getCalculatedStyle(TextAlign.class);
        ArrayDeque<TextAlign.PositionedText> positionedTexts = textAlign.calculatePosition(sketch, this.getPlaceholder(), area);
        //apply text color style
        this.getStyleContainer().apply(new Selector().getByType(Text.class).getByFlavour(PROPERTY_PLACEHOLDER));
        //draw text lines
        for (TextAlign.PositionedText positionedText : positionedTexts) {
            sketch.text(positionedText.line, area.getPX()+positionedText.position.getX(), area.getPY()+positionedText.position.getY());
        }
    }

    /**
     * Handling key input
     * Right now handles only typing and removing
     * @param event
     * @return
     */
    @Override
    public boolean handleKeyEvent(KeyEvent event) {
        if(event.getAction() != KeyEvent.PRESS){return false;}
        if(event.getKey() != PConstants.CODED && !Character.isISOControl(event.getKey())){
            this.addChars(String.valueOf(event.getKey()));
        }else{
            if(event.getKeyCode() == 8){
                //backspace
                int len = get().length();
                if(len > 0){
                    this.set(this.get().substring(0, len-1));
                }
            }
        }
        return true;
    }

    protected boolean getCursorBlinkState(){
        long now = System.currentTimeMillis();
        if(this.lastBlinkTime == 0){this.lastBlinkTime = now;}
        long diff = now-lastBlinkTime;
        if(diff <= this.blinkTime){
            return true;
        }else{
            if(diff >= this.blinkTime+this.blinkInterval){
                lastBlinkTime = now;
            }
            return false;
        }
    }
    protected void drawCursor(PApplet sketch, int x, int y){
        if(this.getCursorBlinkState()){
            int height = (int) (sketch.textAscent()+sketch.textDescent());
            sketch.strokeWeight(this.cursorSize);
            sketch.line(x,y,x, y+height);
        }
    }

    public String getPlaceholder() {
        return placeholder;
    }

    public Input setPlaceholder(String placeholder) {
        this.placeholder = placeholder;
        return this;
    }

    public Label addChars(String characters){
        if(this.validator != null && !this.validator.validate(this.get(), characters)){
            return this;
        }
        this.set(this.get()+characters);
        return this;
    }

    public boolean isMasked() {
        return masked;
    }

    public Input setMasked(boolean masked) {
        this.masked = masked;
        return this;
    }

    @Override
    protected String shownText() {
        return masked ? "*".repeat(get().length()) : get();
    }

    public Input setInputValidator(IInputValidator inputValidator) {
        this.validator = inputValidator;
        return this;
    }

    @Override
    public Input set(String text) {
        super.set(text);
        this.sendTextEvent();
        return this;
    }

    private void sendTextEvent() {
        this.receiveElementEvent(new ElementEvent(this, EVENT.TEXT_UPDATE));
    }

    public enum EVENT implements IElementEventType {
        TEXT_UPDATE
    }
}
