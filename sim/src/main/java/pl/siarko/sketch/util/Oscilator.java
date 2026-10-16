package pl.siarko.sketch.util;

public class Oscilator {

    private boolean dir = true;
    private float value = 0, min = 0, max, increment = 0.1f;
    /* TODO Refactor and Implement sine movement */
    private CURVE_TYPE curveType = CURVE_TYPE.TRIANGLE;

    public Oscilator(){}
    public Oscilator(float min, float max, float increment){
        this.setMin(min);
        this.setMax(max);
        this.setIncrement(increment);
    }

    public Oscilator setMax(float value){
        this.max = value;
        return this;
    }

    public Oscilator setMin(float value){
        this.min = value;
        return this;
    }

    public Oscilator setIncrement(float value){
        this.increment = value;
        return this;
    }

    public float get(){
        if(dir){
            value += increment;
            if(value >= max){
                dir = false;
                value = max;
            }
        }else{
            value -= increment;
            if(value <= min){
                dir = true;
                value = min;
            }
        }

        return value;
    }

    public Oscilator setCurveType(CURVE_TYPE curveType) {
        this.curveType = curveType;
        return this;
    }

    public enum CURVE_TYPE{
        TRIANGLE, SINE
    }
}
