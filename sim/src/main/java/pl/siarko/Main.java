package pl.siarko;

import pl.siarko.di.ObjectManager;
import pl.siarko.iktests.IkTest;
import processing.core.PApplet;
import pl.siarko.sketch.Hex;

public class Main {
    public static void main(String[] args) {
        String[] processingArgs = {"Hex"};
        Hex hex = ObjectManager.getInstance().get(Hex.class);
        PApplet.runSketch(processingArgs, hex);
    }

}
