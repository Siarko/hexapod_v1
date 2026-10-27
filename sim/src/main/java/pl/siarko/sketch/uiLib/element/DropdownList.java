package pl.siarko.sketch.uiLib.element;

import pl.siarko.sketch.uiLib.io.event.IEventHandler;
import pl.siarko.sketch.uiLib.io.event.IOEvent;
import pl.siarko.sketch.uiLib.style.color.Background;
import pl.siarko.sketch.uiLib.style.BorderWeight;
import pl.siarko.sketch.uiLib.style.color.Text;
import pl.siarko.sketch.uiLib.style.container.Selector;
import pl.siarko.sketch.uiLib.view.IDrawable;
import pl.siarko.sketch.util.AABBInt;
import pl.siarko.sketch.util.Vector2;
import pl.siarko.sketch.util.unit.Percent;
import processing.core.PApplet;
import processing.event.MouseEvent;

import java.util.ArrayDeque;
import java.util.ArrayList;

public class DropdownList extends Button implements IDrawable{

    public static final String PROPERTY_LIST = "list";
    public static final String PROPERTY_ARROW = "arrow";

    private boolean open = false;

    private ArrayDeque<DropdownListOption> options = new ArrayDeque<>();
    private AABBInt lastArea;
    private AABBInt listBounds = null;
    private IEventHandler onOptionSelect = null;

    private boolean setLabelOnSelect = true;
    private boolean closeOnSelect = true;
    private int optionHeight = 20;
    private String value = "";

    private boolean ready = false;

    public DropdownList() {
        this.text = "Select";
        this.getStyleContainer()
                .set(new BorderWeight(1).setFlavour(PROPERTY_LIST), true)
                .set(new Background().setFlavour(PROPERTY_LIST), true);
    }

    @Override
    public void draw(PApplet sketch, AABBInt area) {
        this.getView().addTopRenderer(this);
        this.parseDefault();
        lastArea = area;
        super.draw(sketch, area);
        this.getStyleContainer().apply(new Selector().getByType(Text.class).getByFlavour(PROPERTY_ARROW).getByModifiers());
        this.drawTriangle(sketch, area);
    }

    private void drawTriangle(PApplet sketch, AABBInt area) {
        sketch.push();
        int base = new Percent(30).multiply(area.getSY());
        int padding = new Percent(30).multiply(area.getSY());
        int h = (int) (PApplet.sqrt(3)/2f*base);
        int startX = area.getPX()+area.getSX()-padding;
        int startY = area.getPY()+area.getSY()-padding-h/2;
        Vector2<Integer> middle = new Vector2<>(startX-base/2, startY-h/2);
        if(!this.isOpen()){
            sketch.translate(middle.getX(), middle.getY());
            sketch.rotate(PApplet.radians(180));
            sketch.translate(-middle.getX(), -middle.getY());
        }
        sketch.triangle(
                startX, startY,
                startX-base, startY,
                startX-base/2f, startY-h
        );
        sketch.pop();

    }

    private void drawList(PApplet sketch, AABBInt area) {
        this.listBounds = this.createListBounds(sketch, area);
        this.getStyleContainer().apply(new Selector().getByFlavour(PROPERTY_LIST));
        sketch.rect(listBounds.getPX(), listBounds.getPY(), listBounds.getSX(), listBounds.getSY());

        int offset = 0;
        for (DropdownListOption option : options) {
            AABBInt buttonArea = new AABBInt(listBounds.getPX(), listBounds.getPY()+offset, listBounds.getSX(), optionHeight);
            option.drawWrapper(sketch, buttonArea);
            offset += optionHeight;
        }
    }

    private AABBInt createListBounds(PApplet sketch, AABBInt area) {
        int listHeight = optionHeight*this.options.size();
        int maxWordLen = this.getMaxOptionLen(sketch);
        int width = (Math.max(area.getSX(), maxWordLen));
        int startY = area.getPY()+area.getSY();
        int startX = area.getPX();
        if(startY+listHeight > sketch.height){
            startY = startY-listHeight-area.getSY();
        }
        if(startX+width > sketch.width){
            startX = startX-(width-area.getSX());
        }

        return new AABBInt(startX, startY,width,listHeight);
    }

    private int getMaxOptionLen(PApplet sketch) {
        int max = 0;
        for (DropdownListOption option : options) {
            int l = (int) sketch.textWidth(option.text)+10;
            if(l > max){ max = l; }
        }
        return max;
    }

    public void setOpen(boolean state){
        this.open = state;
        if(state){
            this.setOptionListParent();
        }
    }

    private void setOptionListParent() {
        for (DropdownListOption option : this.options) {
            option.setDropdownListParent(this);
        }
    }

    public boolean isOpen(){
        return open;
    }

    public boolean isSetLabelOnSelect() {
        return setLabelOnSelect;
    }

    public DropdownList setSetLabelOnSelect(boolean setLabelOnSelect) {
        this.setLabelOnSelect = setLabelOnSelect;
        return this;
    }

    public ArrayDeque<DropdownListOption> getOptions() {
        return options;
    }

    public void addOption(String label, String value, IEventHandler handler) {
        this.options.add(new DropdownListOption(label, value, handler).setDropdownListParent(this));
    }
    public void addOption(String label, String value) {
        this.addOption(label, value, null);
    }

    public DropdownList onOptionSelect(IEventHandler onOptionSelect) {
        this.onOptionSelect = onOptionSelect;
        return this;
    }

    public boolean isCloseOnSelect() {
        return closeOnSelect;
    }

    public DropdownList setCloseOnSelect(boolean closeOnSelect) {
        this.closeOnSelect = closeOnSelect;
        return this;
    }

    public int getOptionHeight() {
        return optionHeight;
    }

    public DropdownList setOptionHeight(int optionHeight) {
        this.optionHeight = optionHeight;
        return this;
    }

    public String getValue() {
        return value;
    }

    public DropdownList setValue(String value) {
        this.value = value;
        return this;
    }

    /**
     * Picks the option with this value from code (docs/uilib.md U14): the value, and the label like a click does (when
     * setLabelOnSelect) - the select handler is not called, the XML default no longer applies.
     * @return false: no option has this value (nothing changed)
     */
    public boolean select(String value) {
        for (DropdownListOption option : this.options) {
            if (option.getValue().equals(value)) {
                this.ready = true;
                this.value = value;
                if (this.setLabelOnSelect) {
                    this.setText(option.text);
                }
                return true;
            }
        }
        return false;
    }

    @Override
    protected void callClickHandler(IOEvent event) {
        this.setOpen(!this.isOpen());
        super.callClickHandler(event);
    }

    @Override
    protected void mouseEvent(MouseEvent event) {
        if(!this.passEventToOptions(event)){
            super.mouseEvent(event);
        }
    }

    private boolean passEventToOptions(MouseEvent event) {
        if(this.isOpen()){
            for (DropdownListOption option : this.options) {
                if(option.receiveChildMouseEvent(event, this)){
                    return true;
                }
            }
        }
        return false;
    }

    @Override
    public void drawOnTop(PApplet sketch) {
        if(isOpen()){
            this.drawList(sketch, lastArea);
        }
    }

    @Override
    public boolean receiveTopMouseEvent(MouseEvent event) {
        if(this.isInListBounds(event.getX(), event.getY())){
            return this.passEventToOptions(event);
        }
        return false;
    }

    @Override
    public boolean isMouseInBounds(int x, int y) {
        if(this.isOpen()){
            return super.isMouseInBounds(x, y) || this.isInListBounds(x,y);
        }
        return super.isMouseInBounds(x, y);
    }

    protected boolean isInListBounds(int x, int y){
        if(this.listBounds == null){ return false; }
        return this.listBounds.isPixelInBound(x,y);
    }

    protected void onOptionSelected(IOEvent event) {
        DropdownListOption selected = (DropdownListOption) event.getInitiator();
        this.setValue(selected.getValue());
        if(this.setLabelOnSelect){
            this.setText(selected.text);
        }
        if(this.closeOnSelect){
            this.setOpen(false);
        }
        if(this.onOptionSelect != null){
            this.onOptionSelect.handle(event);
        }
    }

    protected void parseDefault(){
        if(!this.ready){
            this.ready = true;
            for (DropdownListOption option : this.options) {
                if(option.isDefault()){
                    this.onOptionSelected(new IOEvent(option));
                    break;
                }
            }
        }
    }

    @Override
    public Element getById(String id) {
        if(this.getId().equals(id)){
            return this;
        }
        for (DropdownListOption option : this.options) {
            Element e = option.getById(id);
            if(e != null){
                return e;
            }
        }
        return null;
    }

    @Override
    public ArrayList<Element> getByAttribute(String name, String value) {
        ArrayList<Element> result = new ArrayList<>();
        for (DropdownListOption option : this.options) {
            ArrayList<Element> e = option.getByAttribute(name, value);
            if(e != null){
                result.addAll(e);
            }
        }
        return result;
    }
}
