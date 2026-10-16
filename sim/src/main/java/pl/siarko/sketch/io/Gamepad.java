package pl.siarko.sketch.io;

import de.ralleytn.plugins.jinput.xinput.XInputEnvironmentPlugin;
import net.java.games.input.*;

import java.util.HashMap;
import java.util.concurrent.PriorityBlockingQueue;

public class Gamepad {

    private Controller gamepad = null;

    private HashMap<Component.Identifier, IGamepadEventHandler> handlers = new HashMap<>();
    private PriorityBlockingQueue<Event> eventQueue = new PriorityBlockingQueue<>();
    private HashMap<Component.Identifier, Float> valueHistory = new HashMap<>();
    private boolean initialized = false;

    public void initialize() {
        ControllerEnvironment env = new XInputEnvironmentPlugin();

        if (!env.isSupported()) {
            env = ControllerEnvironment.getDefaultEnvironment();
        }
        Controller[] controllers = env.getControllers();
        for (Controller c : controllers) {
            if (c.getType().equals(Controller.Type.GAMEPAD)) {
                gamepad = c;
                break;
            }
        }
        initialized = true;
    }

    public void checkEvents() {
        if (gamepad == null) {
            return;
        }
        if (!gamepad.poll()) {
            gamepad = null;
        } else {
            EventQueue eventQueue = gamepad.getEventQueue();
            Event event = new Event();
            while (eventQueue.getNextEvent(event)) {
                Component comp = event.getComponent();
                float value = event.getValue();
                if(this.handlers.containsKey(comp.getIdentifier())){
                    this.handlers.get(comp.getIdentifier()).handle(event, value);
                }
                this.valueHistory.put(comp.getIdentifier(), value);
            }
        }
    }

    public float getLastValue(Component.Identifier identifier){
        return getLastValue(identifier, 0);
    }

    public float getLastValue(Component.Identifier identifier, float defaultValue){
        if(this.valueHistory.containsKey(identifier)){
            return this.valueHistory.get(identifier);
        }
        return defaultValue;
    }

    public void setOnEvent(Component.Identifier identifier, IGamepadEventHandler handler){
        this.handlers.put(identifier, handler);
    }

    public boolean isInitialized() {
        return initialized;
    }

    public interface IGamepadEventHandler{
        void handle(Event event, float value);
    }
}
