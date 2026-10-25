package pl.siarko.sketch.ui.stats;

import pl.siarko.sketch.uiLib.element.Icon;
import processing.core.PApplet;

/**
 * The stats panel's icons (uiLib Icon shapes): drawn into a square (x, y, size) in the icon's colour - fill and stroke
 * are set, a shape that wants an outline calls noFill() itself.
 */
public final class StatsIcons {

    private StatsIcons() {
    }

    public static void register() {
        Icon.register("battery", (g, x, y, s) -> {
            g.noFill();
            g.rect(x, y + s * 0.25f, s * 0.82f, s * 0.5f);
            g.fill(g.g.strokeColor);
            g.rect(x + s * 0.82f, y + s * 0.4f, s * 0.12f, s * 0.2f);
            g.rect(x + s * 0.12f, y + s * 0.36f, s * 0.4f, s * 0.28f);
        });
        Icon.register("clock", (g, x, y, s) -> {
            g.noFill();
            g.ellipse(x + s / 2, y + s / 2, s, s);
            g.line(x + s / 2, y + s / 2, x + s / 2, y + s * 0.18f);
            g.line(x + s / 2, y + s / 2, x + s * 0.75f, y + s * 0.62f);
        });
        Icon.register("antenna", (g, x, y, s) -> {
            g.noFill();
            float cx = x + s / 2, cy = y + s * 0.85f;
            for (int k = 1; k <= 3; k++) {
                float r = s * 0.3f * k;
                g.arc(cx, cy, r, r, PApplet.PI * 1.2f, PApplet.PI * 1.8f);
            }
            g.fill(g.g.strokeColor);
            g.ellipse(cx, cy, s * 0.15f, s * 0.15f);
        });
        Icon.register("record", (g, x, y, s) -> {
            g.noStroke();
            g.fill(220, 40, 40);
            g.ellipse(x + s / 2, y + s / 2, s * 0.7f, s * 0.7f);
        });
        Icon.register("body", (g, x, y, s) -> {
            g.noFill();
            g.beginShape();
            for (int k = 0; k < 6; k++) {
                float a = PApplet.PI / 3 * k;
                g.vertex(x + s / 2 + PApplet.cos(a) * s / 2, y + s / 2 + PApplet.sin(a) * s * 0.4f);
            }
            g.endShape(PApplet.CLOSE);
        });
        Icon.register("speed", (g, x, y, s) -> {
            g.line(x, y + s / 2, x + s * 0.9f, y + s / 2);
            g.line(x + s * 0.9f, y + s / 2, x + s * 0.55f, y + s * 0.2f);
            g.line(x + s * 0.9f, y + s / 2, x + s * 0.55f, y + s * 0.8f);
        });
        Icon.register("margin", (g, x, y, s) -> {
            g.noFill();
            g.triangle(x + s / 2, y, x, y + s, x + s, y + s);
            g.fill(g.g.strokeColor);
            g.ellipse(x + s / 2, y + s * 0.68f, s * 0.2f, s * 0.2f);
        });
        Icon.register("level", (g, x, y, s) -> {
            g.noFill();
            g.rect(x, y + s * 0.3f, s, s * 0.4f, s * 0.2f);
            g.line(x + s * 0.35f, y + s * 0.3f, x + s * 0.35f, y + s * 0.7f);
            g.line(x + s * 0.65f, y + s * 0.3f, x + s * 0.65f, y + s * 0.7f);
            g.fill(g.g.strokeColor);
            g.ellipse(x + s / 2, y + s / 2, s * 0.22f, s * 0.22f);
        });
        Icon.register("target", (g, x, y, s) -> {
            g.noFill();
            g.ellipse(x + s / 2, y + s / 2, s * 0.8f, s * 0.8f);
            g.line(x + s / 2, y, x + s / 2, y + s);
            g.line(x, y + s / 2, x + s, y + s / 2);
        });
        Icon.register("servo", (g, x, y, s) -> {
            g.noFill();
            g.ellipse(x + s / 2, y + s / 2, s * 0.55f, s * 0.55f);
            for (int k = 0; k < 6; k++) {
                float a = PApplet.PI / 3 * k;
                g.line(x + s / 2 + PApplet.cos(a) * s * 0.28f, y + s / 2 + PApplet.sin(a) * s * 0.28f,
                        x + s / 2 + PApplet.cos(a) * s * 0.5f, y + s / 2 + PApplet.sin(a) * s * 0.5f);
            }
        });
        Icon.register("step", (g, x, y, s) -> {
            g.noFill();
            g.arc(x + s / 2, y + s * 0.85f, s * 0.9f, s * 1.3f, PApplet.PI, PApplet.TWO_PI);
            g.line(x, y + s * 0.85f, x + s, y + s * 0.85f);
        });
    }
}
