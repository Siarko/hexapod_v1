package pl.siarko.sketch.util;

public class AABBInt {

    Vector2<Integer> position, size;

    public AABBInt(Vector2<Integer> position, Vector2<Integer> size) {
        this.position = position;
        this.size = size;
    }

    public AABBInt(int posX, int posY, int width, int height) {
        this(new Vector2<>(posX, posY), new Vector2<>(width, height));
    }

    public AABBInt() {
        this(new Vector2<>(), new Vector2<>());
    }

    public AABBInt(AABBInt area) {
        this(area.getPX(), area.getPY(), area.getSX(), area.getSY());
    }

    public boolean isPixelInBound(int x, int y){
        int ex = position.getX()+size.getX();
        int ey = position.getY()+size.getY();
        return (position.getX() <= x && position.getY() <= y && ex > x && ey > y);
    }

    public Vector2<Integer> getPosition() {
        return this.position;
    }

    public AABBInt setPosition(Vector2<Integer> position) {
        this.position = position;
        return this;
    }

    public int getPX() {
        return this.position.getX();
    }

    public int getPY() {
        return this.position.getY();
    }

    public AABBInt setPX(int px) {
        this.position.setX(px);
        return this;
    }

    public AABBInt setPY(int py) {
        this.position.setY(py);
        return this;
    }

    public Vector2<Integer> getSize() {
        return this.size;
    }

    public AABBInt setSize(Vector2<Integer> size) {
        this.size = size;
        return this;
    }

    public int getSX() {
        return this.size.getX();
    }

    public int getSY() {
        return this.size.getY();
    }

    public AABBInt setSX(int sx) {
        this.size.setX(sx);
        return this;
    }

    public AABBInt setSY(int sy) {
        this.size.setY(sy);
        return this;
    }

}
