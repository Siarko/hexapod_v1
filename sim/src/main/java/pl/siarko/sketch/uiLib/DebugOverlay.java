package pl.siarko.sketch.uiLib;

import pl.siarko.sketch.uiLib.element.Element;
import pl.siarko.sketch.uiLib.style.GfxStyle;
import pl.siarko.sketch.uiLib.style.color.AbstractColor;
import pl.siarko.sketch.uiLib.style.container.StyleContainer;
import processing.core.PApplet;
import processing.core.PConstants;
import processing.core.PGraphics;

import java.util.ArrayDeque;
import java.util.Map;

public class DebugOverlay {
    private ArrayDeque<Element> debugElements = new ArrayDeque<>();
    private ArrayDeque<DebugLine> debugLines = new ArrayDeque<>();
    private PGraphics buffer = null;

    private boolean enabled = true;

    public void add(Element element){
        // Elements are added every frame - don't collect them when nothing will draw and clear them
        if(this.isEnabled()){
            this.debugElements.add(element);
        }
    }

    public void draw(PApplet sketch) {
        if(!this.isEnabled() || this.debugElements.isEmpty()){
            this.flush();
            return;
        }
        // Create the buffer once (or on window resize) - creating it every frame is very slow
        if(this.buffer == null || this.buffer.width != sketch.width || this.buffer.height != sketch.height){
            this.buffer = sketch.createGraphics(sketch.width, sketch.height);
        }
        int indent = 0;
        for (Element e : this.debugElements) {
            this.addDebugLine(new DebugLine(indent, "element", e));
            indent++;
            for (Map.Entry<String, StyleContainer.Style> entry: e.getStyleContainer().getAllStyles().entrySet()) {
                GfxStyle style = entry.getValue().getGfxStyle();
                this.addDebugLine(new DebugLine(indent, "style", style));
            }
            for (String flag : e.getFlags()) {
                this.addDebugLine(new DebugLine(indent, "flag", flag));
            }
        }
        this.drawLines(sketch);
        this.flush();
    }

    private void addDebugLine(DebugLine line){
        this.debugLines.add(line);
    }

    public void flush(){
        this.debugElements.clear();
        this.debugLines.clear();
    }

    public boolean isEnabled() {
        return enabled;
    }

    public DebugOverlay setEnabled(boolean enabled) {
        this.enabled = enabled;
        return this;
    }

    private class DebugLine{
        public int indent;
        public String type;
        public Object data;

        public DebugLine(int indent, String type, Object object){
            this.indent = indent;
            this.type = type;
            this.data = object;
        }
    }

    private void drawLines(PApplet sketch) {
        int x, y = 5;
        this.buffer.beginDraw();
        this.buffer.clear();
        this.buffer.textSize(15);
        this.buffer.textAlign(PConstants.LEFT, PConstants.TOP);
        int textSize = (int) (this.buffer.textAscent()+this.buffer.textDescent());
        for (DebugLine line : this.debugLines) {
            x = line.indent*10 + 5;
            if(line.type.equals("element")){
                Element element = (Element) line.data;
                String name = element.getClass().getSimpleName();
                this.buffer.fill(255);
                this.buffer.text(name, x, y);
                if(element.getId().length() > 0){
                    int nx = (int) this.buffer.textWidth(name);
                    this.buffer.fill(180);
                    this.buffer.text("#"+element.getId(), x+nx, y);
                }
            }
            if(line.type.equals("style")){
                this.buffer.fill(200, 100, 10);
                if(line.data instanceof AbstractColor){
                    AbstractColor c = (AbstractColor) line.data;
                    String name = c.toString().split("\\{")[0];
                    this.buffer.text(name, x+textSize+5, y);
                    this.buffer.fill(c.getR(), c.getG(), c.getB(), c.getAlpha());
                    this.buffer.strokeWeight(1);
                    this.buffer.stroke(100);
                    this.buffer.rect(x, y, textSize, textSize);
                    this.buffer.strokeWeight(0);
                }else{
                    this.buffer.text(line.data.toString(), x, y);
                }
            }
            if(line.type.equals("flag")){
                this.buffer.fill(10, 200, 10);
                this.buffer.text((String) line.data, x, y);
            }
            y += textSize;
        }
        this.buffer.endDraw();

        sketch.push();
        sketch.fill(0);
        sketch.strokeWeight(0);
        sketch.rect(sketch.mouseX+10, sketch.mouseY+10, 300, y);
        sketch.image(this.buffer, sketch.mouseX+10, sketch.mouseY+10);
        sketch.pop();
    }
}
