package pl.siarko.sketch.util.unit;

public abstract class Unit {

    private int value;
    private String unitSuffix;

    protected Unit(int value, String unitSuffix) {
        this.value = value;
        this.unitSuffix = unitSuffix;
    }

    public int get(){
        return this.value;
    }

    public Unit set(int value){
        this.value = value;
        return this;
    }

    public String getUnitSuffix(){
        return this.unitSuffix;
    }

    public static Unit fromString(String value){
        if(value == null){
            return null;
        }
        if(value.equals("auto")){
            return new Auto();
        }
        if(value.endsWith("%")){
            return new Percent(Integer.parseInt(value.split("%")[0]));
        }else{
            return new Pixel(Integer.parseInt(value));
        }
    }
}
