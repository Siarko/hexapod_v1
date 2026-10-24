package pl.siarko.sketch.models;

import pl.siarko.sketch.render.IRenderJob;
import processing.core.PApplet;
import processing.core.PVector;

public class Environment implements IRenderJob {

    // cols and rows
    private static final int SIZE = 50;
    // spacing between lines
    private static final int SPACING = 100;

    private static final float TRANSLATION_Z = 0;

    @Override
    public void render(PApplet sketch) {
        PVector lightDir1 = new PVector(-1,-1,-1).normalize();
        sketch.background(0);
        sketch.directionalLight(255, 255, 255, lightDir1.x, lightDir1.y, lightDir1.z);
        sketch.ambientLight(100,100,100);

        float translationSide = (float)(SIZE*SPACING)/2f;
        sketch.push();
        sketch.strokeWeight(1);
        sketch.stroke(50,50,50);
        sketch.translate(-translationSide, -translationSide, TRANSLATION_Z);
        for(int i = 0; i < SIZE; i++){
            sketch.line(i*SPACING, 0, 0, i*SPACING, (SIZE-1)*SPACING, 0);
            sketch.line(0, i*SPACING, 0, (SIZE-1)*SPACING, i*SPACING, 0);
        }
        sketch.pop();
    }

    @Override
    public Class<? extends IRenderJob>[] getRenderDependencies() {
        return new Class[0];
    }
}
