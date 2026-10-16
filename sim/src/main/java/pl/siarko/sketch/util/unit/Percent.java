package pl.siarko.sketch.util.unit;

public class Percent extends Unit {
    public Percent(int value) {
        super(value, "%");
    }

    public int multiply(int value){
        return (int)((float)value*(this.get()/100f));
    }
}
