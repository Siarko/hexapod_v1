package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.io.event.IElementEventType;
import pl.siarko.sketch.uiLib.io.event.IEventHandler;
import pl.siarko.sketch.uiLib.io.event.IOEvent;
import pl.siarko.sketch.uiLib.style.BorderWeight;
import pl.siarko.sketch.uiLib.style.LineWeight;
import pl.siarko.sketch.uiLib.style.color.Background;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;
import processing.event.MouseEvent;

import java.awt.*;

public class Checkbox extends Element {

    public static final String FLAG_CHECKED = "checked";
    public static final String PROPERTY_INNER = "inner";

    private boolean checked = false;

    private IEventHandler handler;

    public Checkbox(){
        this.getStyleContainer()
                .set(new Background(new Color(68, 68, 68)))
                .set(new BorderWeight().setWeight(1))
                .set(new Background(new Color(85, 84, 84)).addModifier("hover"))
                .set(new Text(new Color(118, 118, 118)))
                .set(new Background(new Color(255,255,255)).setFlavour(PROPERTY_INNER))
                .set(new LineWeight().setWeight(1))
                .set(new LineWeight().setWeight(3).setFlavour(PROPERTY_INNER))
                .set(new Text(new Color(255,255,255)).addModifier(FLAG_CHECKED));
    }

    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        Selector strokeSelector = new Selector().getByType(Text.class);
        if (this.isChecked()) {
            strokeSelector.getByModifier(FLAG_CHECKED);
        }
        Text style = (Text) this.getStyleContainer().getOne(strokeSelector);
        sketch.stroke(style.getR(), style.getG(), style.getB());
        this.getStyleContainer().apply(new Selector().getByType(LineWeight.class));
        sketch.rect(area.getPX(), area.getPY(), area.getSX(), area.getSY());

        if(isChecked()){
            AABBInt checkMiddleArea = this.getSquareMiddleArea(area);
            this.drawCheckMark(sketch, checkMiddleArea);
        }
    }

    private AABBInt getSquareMiddleArea(AABBInt area) {
        AABBInt result = new AABBInt(area);
        float diff = area.getSY()-area.getSX();
        if(area.getSX() < area.getSY()){
            result.setSY(area.getSX());
            result.setPY((int)(area.getPY()+diff/2f));
        }else{
            diff = area.getSX()-area.getSY();
            result.setSX(area.getSY());
            result.setPX((int)(area.getPX()+diff/2f));
        }
        return result;
    }

    public void drawCheckMark(PApplet sketch, AABBInt area){
        this.getStyleContainer().apply(new Selector().getByType(LineWeight.class).getByFlavour(PROPERTY_INNER));
        float minX = area.getPX()+area.getSX()*0.1f;
        float minY = area.getPY()+area.getSY()*0.9f;
        sketch.line(minX, area.getPY()+area.getSY()/2f, area.getPX()+area.getSX()/2f, minY);
        sketch.line(area.getPX()+area.getSX()/2f, minY, area.getPX()+area.getSX(), area.getPY());
    }

    public boolean isChecked() {
        return checked;
    }

    public Checkbox setChecked(boolean checked) {
        if(this.checked != checked){
            this.checked = checked;
            if(this.checked){
                this.addFlag(FLAG_CHECKED);
            }else{
                this.removeFlag(FLAG_CHECKED);
            }
            this.callOnChange();
            this.sendElementEvent();
        }
        return this;
    }

    public IEventHandler getOnChange() {
        return handler;
    }

    public Checkbox setOnChange(IEventHandler handler) {
        this.handler = handler;
        return this;
    }

    protected void sendElementEvent(){
        if(this.getView() == null){ return;}
        if(this.checked){
            this.getView().broadcastEvent(this, EVENT.CHECK);
        }else{
            this.getView().broadcastEvent(this, EVENT.UNCHECK);
        }
    }

    private void callOnChange(){
        if(this.getOnChange() != null){
            this.getOnChange().handle(new IOEvent(this));
        }
    }

    @Override
    protected void mouseEvent(MouseEvent event) {
        if(event.getAction() == MouseEvent.CLICK){
            this.getView().broadcastEvent(this, EVENT.CLICK);
            this.setChecked(!this.isChecked());
        }
    }

    public enum EVENT implements IElementEventType {
        CLICK, CHECK, UNCHECK
    }
}
