package pl.siarko.sketch.models;

import pl.siarko.sketch.render.IRenderJob;
import pl.siarko.sketch.util.events.EventController;
import pl.siarko.sketch.util.events.IEventReceiver;
import processing.core.PApplet;
import processing.core.PVector;

public class Environment implements IRenderJob {

    //cols and rows
    public static int size = 50;
    //spacing between lines
    public static int spacing = 100;

    public static float translationZ = 0;

    @Override
    public void render(PApplet sketch) {
        PVector lightDir1 = new PVector(-1,-1,-1).normalize();
        sketch.background(0);
        sketch.directionalLight(255, 255, 255, lightDir1.x, lightDir1.y, lightDir1.z);
        sketch.ambientLight(100,100,100);

        float translationSide = (float)(size*spacing)/2f;
        sketch.push();
        sketch.strokeWeight(1);
        sketch.stroke(50,50,50);
        sketch.translate(-translationSide, -translationSide, translationZ);
        for(int y = 0; y < size; y++){
            for(int x = 0; x < size; x++){
                sketch.line(x*spacing,y*spacing,0, x*(spacing), (size-1)*spacing, 0);
            }
            sketch.line(0,y*spacing,0, (size-1)*spacing, y*spacing, 0);
        }
        sketch.pop();
    }

    @Override
    public Class<? extends IRenderJob>[] getRenderDependencies() {
        return new Class[0];
    }
}
