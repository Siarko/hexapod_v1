package pl.siarko.sketch.models.modelLoader;

import processing.core.PApplet;

import java.awt.*;
import java.util.HashMap;

public class ModelLoader {

    private static final String modelDir = "assets/models";

    private static HashMap<String, STL> cache = new HashMap<>();

    public static STL loadSTL(PApplet sketch, String fileName){
        return loadSTL(sketch, fileName, new Color(255,255,255));
    }
    public static STL loadSTL(PApplet sketch, String fileName, Color color){
        String path = modelDir + "/" + fileName + ".stl";
        if(!cache.containsKey(path)){
            cache.put(path, new STL(sketch, path, color));
        }
        return cache.get(path);
    }
}
