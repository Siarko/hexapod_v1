package pl.siarko.sketch.util;

import pl.siarko.sketch.util.unit.Percent;
import pl.siarko.sketch.util.unit.Pixel;
import pl.siarko.sketch.util.unit.Unit;

public class AABBUnit {
    private Vector2<Unit> position = null, size = null;

    public AABBUnit(int posX, int posY, Unit sizeX, Unit sizeY) {
        this.position = new Vector2<>(new Pixel(posX), new Pixel(posY));
        this.size = new Vector2<>(sizeX, sizeY);
    }

    public AABBUnit(Unit posX, Unit posY, Unit sizeX, Unit sizeY) {
        this.position = new Vector2<>(posX, posY);
        this.size = new Vector2<>(sizeX, sizeY);
    }

    public AABBInt calculate(AABBInt parent) {
        AABBInt result = new AABBInt();
        if (size.getX() instanceof Percent) {
            result.setSX(((Percent) size.getX()).multiply(parent.getSX()));
        }else{
            result.setSX(size.getX().get());
        }
        if (size.getY() instanceof Percent) {
            result.setSY(((Percent) size.getY()).multiply(parent.getSY()));
        }else{
            result.setSY(size.getY().get());
        }
        if (position.getX() instanceof Percent) {
            result.setPX(parent.getPX()+((Percent) position.getX()).multiply(parent.getSX()-result.getSX()));
        } else {
            result.setPX(position.getX().get()+parent.getPX());
        }
        if (position.getY() instanceof Percent) {
            result.setPY(parent.getPY()+((Percent) position.getY()).multiply(parent.getSY()-result.getSY()));
        } else {
            result.setPY(position.getY().get()+parent.getPY());
        }
        return result;
    }

    public boolean isPixelInBound(AABBInt parent, int x, int y){
        return this.calculate(parent).isPixelInBound(x,y);
    }
    
    public Vector2<Unit> getPosition(){
        return position;
    }
    
    public Vector2<Unit> getSize(){
        return size;
    }
    
    public Unit getPX(){ return this.position.getX(); }
    public Unit getPY(){ return this.position.getY(); }
    public Unit getSX(){ return this.size.getX(); }
    public Unit getSY(){ return this.size.getY(); }

    public AABBUnit setPX(Unit value){
        this.position.setX(value);
        return this;
    }
    public AABBUnit setPY(Unit value){
        this.position.setY(value);
        return this;
    }
    public AABBUnit setSX(Unit value){
        this.size.setX(value);
        return this;
    }
    public AABBUnit setSY(Unit value){
        this.size.setY(value);
        return this;
    }
}
