package pl.siarko.sketch.util.events;

import java.util.ArrayList;

public class EventController<ReceiverType extends IEventReceiver<DataType>, DataType> {

    private ArrayList<ReceiverType> handlers = new ArrayList<>();

    public void addHandler(ReceiverType handler){
        this.handlers.add(handler);
    }

    public void broadcast(DataType data){
        for (ReceiverType handler : this.handlers) {
            handler.handle(data);
        }
    }
}
