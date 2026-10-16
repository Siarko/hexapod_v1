package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.element.virtual.RadioGroup;
import pl.siarko.sketch.uiLib.element.virtual.RadioGroupManager;
import pl.siarko.sketch.uiLib.style.LineWeight;
import pl.siarko.sketch.uiLib.style.color.Background;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PApplet;

import java.util.ArrayDeque;
import java.util.ArrayList;

public class Radio extends Checkbox {


    private RadioGroup group = null;

    @Override
    protected void draw(PApplet sketch, AABBInt area) {
        float radius = Math.min(area.getSX(), area.getSY());
        Selector strokeSelector = new Selector().getByType(Text.class);
        if (this.isChecked()) {
            strokeSelector.getByModifier(FLAG_CHECKED);
        }
        Text style = (Text) this.getStyleContainer().getOne(strokeSelector);
        sketch.stroke(style.getR(), style.getG(), style.getB());
        sketch.circle(area.getPX()+area.getSX()/2f, area.getPY()+area.getSY()/2f, radius);
        if(isChecked()){
            this.getStyleContainer().apply(new Selector().getByType(LineWeight.class));
            this.getStyleContainer().apply(new Selector().getByType(Background.class).getByFlavour(PROPERTY_INNER));
            sketch.circle(area.getPX()+area.getSX()/2f, area.getPY()+area.getSY()/2f, radius/2f);
        }
    }

    public String getGroupName() {
        return this.group.getName();
    }

    public RadioGroup getGroup(){
        return this.group;
    }

    public Radio setGroupName(String groupName) {
        this.group = RadioGroupManager.getInstance().getGroup(groupName);
        group.connect(this);
        return this;
    }

    @Override
    public Radio setChecked(boolean checked) {
        if(checked){
            this.uncheckAllGrouped();
        }
        super.setChecked(checked);
        this.group.dispatchChange(this.id);
        return this;
    }

    /**
     * @return Checked Radio element from current group
     */
    public Radio getCheckedElement(){
        if(this.group == null){ return null;}
        ArrayDeque<Radio> groupRadios = this.group.getAll();
        for (Radio radio: groupRadios) {
            if(radio.isChecked()){
                return radio;
            }
        }
        return null;
    }

    /**
     * Uncheck all other radio buttons in this group
     */
    protected void uncheckAllGrouped(){
        if(this.group == null){
            return;
        }
        ArrayDeque<Radio> radios = this.group.getAll();
        for (Radio radio: radios) {
            if(radio.equals(this)){continue;}
            radio.setChecked(false);
        }
    }
}
