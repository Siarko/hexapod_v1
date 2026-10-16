package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.style.BorderWeight;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.core.PVector;
import processing.event.MouseEvent;

public class Joystick extends Element {

    public static final String INNER_CIRCLE = "innerCircle";

    private PVector values = new PVector();

    /**
     * Hehe
     * Minimal value that is treated as 0 when returning values
     * Nice for real physical joysticks setting values on this one etc..
     */
    private float deadSpace = 0;

    /**
     * If true - joystick will return to center on mouse up
     */
    private boolean springy = true;

    public Joystick(){
        this.getStyleContainer().set(new BorderWeight(1));
    }

    @Override
    public void draw(PApplet sketch, AABBInt area) {
        sketch.rectMode(PApplet.CORNER);
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());
        PVector stickPosition = this.getStickPosition(area);
        this.getStyleContainer().apply(new Selector().getByFlavour(INNER_CIRCLE));
        sketch.circle(stickPosition.x, stickPosition.y, 5);
    }

    private PVector getStickPosition(AABBInt area){
        PVector center = new PVector(area.getPX()+(area.getSX()/2f), area.getPY()+(area.getSY()/2f));
        PVector scaledValues = new PVector(area.getSX()/2f*(values.x/100), -area.getSY()/2f*(values.y/100));
        return new PVector(center.x+scaledValues.x, center.y + scaledValues.y);
    }

    public Joystick setValues(PVector values) {
        this.values = values;
        return this;
    }

    public Joystick setValueX(float value){
        this.values.x = value;
        return this;
    }

    public Joystick setValueY(float value){
        this.values.y = value;
        return this;
    }

    public PVector getValues(){
        return new PVector(this.getValueX(), this.getValueY());
    }

    public float getValueX(){
        return (Math.abs(this.values.x) >= deadSpace) ? this.values.x : 0;
    }

    public float getValueY(){
        return (Math.abs(this.values.y) >= deadSpace) ? this.values.y : 0;
    }

    @Override
    protected void mouseEvent(MouseEvent event) {
        if(event.getAction() == MouseEvent.RELEASE || event.getAction() == MouseEvent.EXIT){
            if(this.springy){
                this.setValues(new PVector());
            }
            return;
        }
        if(event.getAction() == MouseEvent.CLICK || event.getAction() == MouseEvent.DRAG){
            AABBInt mouseBounds = this.getMouseEventBounds();
            PVector inElementPosition = new PVector(
                    event.getX() - mouseBounds.getPX(),
                    event.getY() - mouseBounds.getPY()
            );
            PVector values = new PVector(
                    (PApplet.map(inElementPosition.x, 0, mouseBounds.getSX(), -100, 100)),
                    (PApplet.map(inElementPosition.y, 0, mouseBounds.getSY(), 100, -100))
            );
            this.setValues(values);
        }
    }
}
