package pl.siarko.sketch.uiLib.io.event;


public class IOEvent {

    private Object initiator;

    public IOEvent(Object initiator){
        this.initiator = initiator;
    }

    public Object getInitiator() {
        return initiator;
    }

}
