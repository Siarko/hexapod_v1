package pl.siarko.sketch.util;

public class Vector2<T> {
    private T x = null;
    private T y = null;

    public Vector2(){ }

    public Vector2(T x, T y){
        this.x = x;
        this.y = y;
    }

    public Vector2<T> setX(T x){
        this.x = x;
        return this;
    }

    public Vector2<T> setY(T y){
        this.y = y;
        return this;
    }

    public T getX(){
        return this.x;
    }

    public T getY(){
        return this.y;
    }
}
