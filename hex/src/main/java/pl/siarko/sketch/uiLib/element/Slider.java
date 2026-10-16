package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.io.event.IEventHandler;
import pl.siarko.sketch.uiLib.io.event.IOEvent;
import pl.siarko.sketch.uiLib.style.TextAlign;
import pl.siarko.sketch.uiLib.style.color.Background;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.Vector2;
import processing.core.PApplet;
import processing.core.PConstants;
import processing.event.MouseEvent;

import java.awt.*;
import java.util.ArrayDeque;

public class Slider extends Label {

    public static String PROPERTY_INNER = "inner";

    private float minValue = 0, maxValue = 100, value = 0;

    private Vector2<Integer> lastMouseClick = null;
    private float mouseWheelResolution = 1f;
    private IEventHandler changeHandler = null;

    public Slider(){
        this.getStyleContainer()
                .set(new Background(), true)
                .set(new Text(new Color(255,255,255)), true)
                .set(new TextAlign().setHorizontal(PConstants.CENTER).setVertical(PConstants.CENTER), true)
                .set(new Background(new Color(21, 123, 147)).setFlavour(PROPERTY_INNER), true)
                .set(new Background(new Color(83, 83, 83)).addModifier("hover"), true)
                .set(new Background(new Color(45, 156, 184)).addModifier("hover").setFlavour(PROPERTY_INNER), true);
        this.setValue(this.getValue());
    }

    @Override
    protected void drawText(PApplet sketch, AABBInt area, ArrayDeque<TextAlign.PositionedText> positionedTexts) {
        if(lastMouseClick != null){
            this.updateValue(area);
        }
        int innerWidth = (int) PApplet.map(this.getValue(), getMinValue(), getMaxValue(), 0, area.getSX());
        this.getStyleContainer().apply(new Selector().getByType(Background.class).getByFlavour(PROPERTY_INNER));
        sketch.rect(area.getPX(), area.getPY(), innerWidth, area.getSY());

        super.drawText(sketch, area, positionedTexts);
    }

    private void updateValue(AABBInt area) {
        this.setValue(PApplet.map(
                lastMouseClick.getX(),
                area.getPX(),
                area.getPX()+area.getSX(),
                minValue,
                maxValue
        ));
        lastMouseClick = null;
        this.callUpdateHandler();
    }

    public float getMouseWheelResolution() {
        return mouseWheelResolution;
    }

    public Slider setMouseWheelResolution(float mouseWheelResolution) {
        this.mouseWheelResolution = mouseWheelResolution;
        return this;
    }

    public IEventHandler getChangeHandler() {
        return changeHandler;
    }

    public Slider setChangeHandler(IEventHandler changeHandler) {
        this.changeHandler = changeHandler;
        return this;
    }

    public float getValue() {
        return value;
    }

    public Slider setValue(float value) {
        this.value = value;
        if(this.value < this.getMinValue()){
            this.value = this.getMinValue();
        }else if(this.value > this.getMaxValue()){
            this.value = this.getMaxValue();
        }
        this.set(String.valueOf(Math.round(this.getValue()*100f)/100f));
        return this;
    }

    public float getMinValue() {
        return minValue;
    }

    public Slider setMinValue(float minValue) {
        this.minValue = minValue;
        return this;
    }

    public float getMaxValue() {
        return maxValue;
    }

    public Slider setMaxValue(float maxValue) {
        this.maxValue = maxValue;
        return this;
    }

    protected void callUpdateHandler(){
        if(this.changeHandler != null){
            this.changeHandler.handle(new IOEvent(this));
        }
    }

    @Override
    protected void mouseEvent(MouseEvent event) {
        if(event.getAction() == MouseEvent.CLICK || event.getAction() == MouseEvent.DRAG){
            this.lastMouseClick = new Vector2<>(event.getX(), event.getY());
        }
        if(event.getAction() == MouseEvent.WHEEL){
            this.setValue(this.getValue()+-1*mouseWheelResolution*event.getCount());
            this.callUpdateHandler();
        }
    }
}
