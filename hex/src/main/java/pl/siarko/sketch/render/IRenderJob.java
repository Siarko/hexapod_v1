package pl.siarko.sketch.render;

import processing.core.PApplet;

public interface IRenderJob {
    void render(PApplet sketch);

    Class<? extends IRenderJob>[] getRenderDependencies();
}
