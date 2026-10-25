package pl.siarko.sketch;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.gait.GaitPlanner;
import pl.siarko.sketch.io.RobotProtocol;
import pl.siarko.sketch.kinematics.gait.FreeGait;
import pl.siarko.sketch.kinematics.gait.GaitController;
import pl.siarko.sketch.kinematics.gait.GaitDump;
import pl.siarko.sketch.kinematics.gait.IGait;
import pl.siarko.sketch.uiLib.container.Container;
import pl.siarko.sketch.uiLib.element.*;
import pl.siarko.sketch.util.Camera;
import pl.siarko.sketch.uiLib.view.View;
import pl.siarko.sketch.util.AABBInt;
import processing.core.PVector;
import processing.data.JSONArray;
import processing.data.JSONObject;
import processing.event.Event;
import processing.event.KeyEvent;
import processing.event.MouseEvent;

import java.io.IOException;
import java.io.OutputStream;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

/**
 * Control port for automated testing of the running simulator (user 2026-10-23: "a way to drive the whole app
 * without me, at the level of the app, not the system"). Off unless started with -Dsim.control=PORT; listens on
 * 127.0.0.1 only. POST /cmd with a JSON command -> a JSON reply; `sim/tools/simctl.py` is the client.
 *
 * Input goes in as the user's would: clicks are Processing mouse events at the element's place on the screen
 * (the GUI handles them as real clicks), keys are Processing key events, the on-screen joysticks are set every frame.
 * Commands run on the draw thread at the end of a frame (uiLib and the gaits are not thread safe); some take several
 * frames (a dropdown opens, then its option is clicked) - the reply comes when they are done.
 *
 * Commands ({"cmd": ..., ...}): ping; state; ui [id]; click id; check id on; select id value; slider id value;
 * input id text; key key [mods] (key: a character or ctrl / alt / shift / enter / backspace; mods: "ctrl,alt");
 * keydown / keyup (same, one half); mouse action x y [mods] [button] (press, release, click, drag, move, wheel);
 * sticks lx ly rx ry (-100..100, held until changed; "off" = let go); frames n; screenshot path; legs (GaitDump);
 * camera [yaw pitch fov dist x y]; render path [width height schematic] (the scene, no panels); pause on|off,
 * step n, reset (the Free gait: exact ticks, from the start again).
 */
final class SimControl {

    private static final long REPLY_TIMEOUT_S = 20;

    /** A command running on the draw thread: true when done (the reply is set) */
    private interface Step {
        boolean frame();
    }

    private final Hex hex;
    private final ConcurrentLinkedQueue<Runnable> incoming = new ConcurrentLinkedQueue<>();
    private final List<Step> running = new ArrayList<>();
    /** Steps scheduled while the running ones go (a select opens the list, then schedules the option's click) */
    private final List<Step> scheduled = new ArrayList<>();
    /** Joystick values held by `sticks` (null = not overridden) */
    private float[] sticks;
    private int frame;
    /** Modifier keys held by keydown, added to injected mouse events */
    private int heldModifiers;

    private SimControl(Hex hex) {
        this.hex = hex;
    }

    /** Started when -Dsim.control=PORT is set, else null */
    static SimControl startIfRequested(Hex hex) {
        String port = System.getProperty("sim.control");
        if (port == null || port.isEmpty()) {
            return null;
        }
        SimControl control = new SimControl(hex);
        try {
            HttpServer server = HttpServer.create(new InetSocketAddress(InetAddress.getLoopbackAddress(),
                    Integer.parseInt(port)), 0);
            server.createContext("/cmd", control::handle);
            server.setExecutor(Executors.newSingleThreadExecutor(r -> {
                Thread t = new Thread(r, "sim-control");
                t.setDaemon(true);
                return t;
            }));
            server.start();
            System.out.println("Simulator control port: http://127.0.0.1:" + port + "/cmd");
        } catch (IOException | NumberFormatException e) {
            System.err.println("Simulator control port not started: " + e);
            return null;
        }
        return control;
    }

    // ------------------------------------------------------------------ HTTP thread

    private void handle(HttpExchange exchange) throws IOException {
        JSONObject reply;
        try {
            String body = new String(exchange.getRequestBody().readAllBytes(), StandardCharsets.UTF_8);
            JSONObject command = JSONObject.parse(body);
            CompletableFuture<JSONObject> result = new CompletableFuture<>();
            incoming.add(() -> start(command, result));
            reply = result.get(REPLY_TIMEOUT_S, TimeUnit.SECONDS);
        } catch (Exception e) {
            reply = error(e.toString());
        }
        byte[] bytes = reply.toString().getBytes(StandardCharsets.UTF_8);
        exchange.getResponseHeaders().add("Content-Type", "application/json");
        exchange.sendResponseHeaders(200, bytes.length);
        try (OutputStream out = exchange.getResponseBody()) {
            out.write(bytes);
        }
    }

    // ------------------------------------------------------------------ draw thread

    /** Start of a frame, before the sketch reads its input: the held sticks */
    void beforeFrame() {
        frame++;
        if (sticks != null) {
            joystick("joyLeft").setValues(new PVector(sticks[0], sticks[1]));
            joystick("joyRight").setValues(new PVector(sticks[2], sticks[3]));
        }
    }

    /** End of a frame (everything drawn): new commands start, running ones go on */
    void afterFrame() {
        Runnable r;
        while ((r = incoming.poll()) != null) {
            r.run();
        }
        running.removeIf(Step::frame);
        running.addAll(scheduled);
        scheduled.clear();
    }

    private void start(JSONObject c, CompletableFuture<JSONObject> result) {
        try {
            String cmd = c.getString("cmd", "");
            switch (cmd) {
                case "ping" -> result.complete(ok().setInt("frame", frame));
                case "state" -> result.complete(state());
                case "ui" -> result.complete(ui(c.getString("id", null)));
                case "click" -> clickAndReply(element(c.getString("id")), result);
                case "check" -> check((Checkbox) element(c.getString("id")), c.getBoolean("on", true), result);
                case "select" -> select((DropdownList) element(c.getString("id")), c.getString("value"), result);
                case "slider" -> slider((Slider) element(c.getString("id")), c.getFloat("value"), result);
                case "input" -> input((Input) element(c.getString("id")), c.getString("text"), result);
                case "key" -> {
                    key(c.getString("key"), modifiers(c.getString("mods", "")), true, true);
                    afterFrames(1, result, () -> result.complete(ok()));
                }
                case "keydown", "keyup" -> {
                    boolean down = cmd.equals("keydown");
                    key(c.getString("key"), modifiers(c.getString("mods", "")), down, !down);
                    afterFrames(1, result, () -> result.complete(ok()));
                }
                case "mouse" -> {
                    mouse(mouseAction(c.getString("action")), c.getInt("x"), c.getInt("y"),
                            modifiers(c.getString("mods", "")) | heldModifiers, c.getInt("button", 37), c.getInt("count", 1));
                    afterFrames(1, result, () -> result.complete(ok()));
                }
                case "sticks" -> {
                    sticks(c);
                    result.complete(ok());
                }
                case "frames" -> afterFrames(Math.max(1, c.getInt("n", 1)), result, () -> result.complete(ok().setInt("frame", frame)));
                case "pause", "step", "reset" -> freeGait(cmd, c, result);
                case "legs" -> result.complete(ok().setJSONObject("dump",
                        GaitDump.dump(hex.gaitController.getActiveGait(), hex.robotLink)));
                case "camera" -> {
                    camera(c);
                    afterFrames(1, result, () -> result.complete(cameraState()));
                }
                case "window" -> {
                    // the window's size (the layout at another size: the scrolling left panel...)
                    hex.getSurface().setSize(c.getInt("width"), c.getInt("height"));
                    afterFrames(5, result, () -> result.complete(ok().setInt("width", hex.width).setInt("height", hex.height)));
                }
                case "render" -> result.complete(render(c));
                case "screenshot" -> {
                    String path = c.getString("path");
                    hex.saveFrame(path);   // the frame just drawn
                    result.complete(ok().setString("path", path));
                }
                default -> result.complete(error("unknown command '" + cmd + "'"));
            }
        } catch (RuntimeException e) {
            e.printStackTrace();   // the log (simctl.py launch: target/simctl.log)
            result.complete(error(e.toString()));
        }
    }

    /** Tick / untick a checkbox: a click if it differs */
    private void check(Checkbox box, boolean on, CompletableFuture<JSONObject> result) {
        if (box.isChecked() == on) {
            result.complete(ok().setBoolean("changed", false));
        } else {
            clickAndReply(box, result);
        }
    }

    /** The on-screen joysticks held at lx ly rx ry (applied every frame), or released ("off" / no values) */
    private void sticks(JSONObject c) {
        if (c.getString("off", null) != null || !c.hasKey("lx")) {
            sticks = null;
            joystick("joyLeft").setValues(new PVector());
            joystick("joyRight").setValues(new PVector());
        } else {
            sticks = new float[]{c.getFloat("lx"), c.getFloat("ly"), c.getFloat("rx"), c.getFloat("ry")};
        }
    }

    /** pause on|off, step n, reset of the Free gait - the reply after the next frame (it runs the steps) */
    private void freeGait(String cmd, JSONObject c, CompletableFuture<JSONObject> result) {
        if (!(hex.gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait free)) {
            throw new IllegalStateException("no Free gait");
        }
        switch (cmd) {
            case "reset" -> free.restart();
            case "pause" -> free.setPaused(c.getBoolean("on", true));
            default -> free.step(c.getInt("n", 1));
        }
        afterFrames(1, result, () -> result.complete(ok().setBoolean("paused", free.isPaused()).setLong("ticks", free.getTicks())));
    }

    /** The scene into a PNG (width x height, the window's by default), drawn offscreen */
    private JSONObject render(JSONObject c) {
        String path = c.getString("path");
        int w = c.getInt("width", hex.width), h = c.getInt("height", hex.height);
        hex.renderTo(path, w, h, c.getBoolean("schematic", false));
        return ok().setString("path", path).setInt("width", w).setInt("height", h);
    }

    /** Runs `then` after n more frames; an exception in it is the command's error reply, the drawing goes on */
    private void afterFrames(int n, CompletableFuture<JSONObject> result, Runnable then) {
        int end = frame + n;
        scheduled.add(() -> {
            if (frame < end) {
                return false;
            }
            try {
                then.run();
            } catch (RuntimeException e) {
                result.complete(error(e.toString()));
            }
            return true;
        });
    }

    // ------------------------------------------------------------------ GUI

    private Element element(String id) {
        Element e = hex.gui.getById(id);
        if (e == null) {
            throw new IllegalArgumentException("no element '" + id + "'");
        }
        return e;
    }

    private Joystick joystick(String id) {
        return (Joystick) element(id);
    }

    /** Centre of an element on the screen; it must have been drawn (shown) */
    private static int[] centre(Element e) {
        AABBInt b = e.getMouseEventBounds();
        if (b == null || !e.isActive()) {
            throw new IllegalStateException("element '" + e.getId() + "' is not shown");
        }
        return new int[]{b.getPX() + b.getSX() / 2, b.getPY() + b.getSY() / 2};
    }

    /** A left click as Processing delivers one: press, release, click */
    private void click(int x, int y) {
        mouse(MouseEvent.MOVE, x, y, heldModifiers, 0, 0);
        mouse(MouseEvent.PRESS, x, y, heldModifiers, 37, 1);
        mouse(MouseEvent.RELEASE, x, y, heldModifiers, 37, 1);
        mouse(MouseEvent.CLICK, x, y, heldModifiers, 37, 1);
    }

    private void clickAndReply(Element e, CompletableFuture<JSONObject> result) {
        int[] at = centre(e);
        click(at[0], at[1]);
        afterFrames(2, result, () -> result.complete(ok().setInt("x", at[0]).setInt("y", at[1])));
    }

    /** Open the list, then click the option (its place is known once the open list was drawn) */
    private void select(DropdownList list, String value, CompletableFuture<JSONObject> result) {
        DropdownListOption option = null;
        for (DropdownListOption o : list.getOptions()) {
            if (o.getValue().equals(value)) {
                option = o;
            }
        }
        if (option == null) {
            throw new IllegalArgumentException("'" + list.getId() + "' has no option '" + value + "'");
        }
        DropdownListOption chosen = option;
        if (!list.isOpen()) {
            int[] at = centre(list);
            click(at[0], at[1]);
        }
        afterFrames(2, result, () -> {
            try {
                int[] at = centre(chosen);
                click(at[0], at[1]);
                afterFrames(2, result, () -> result.complete(ok().setString("value", list.getValue())));
            } catch (RuntimeException e) {
                result.complete(error(e.toString()));
            }
        });
    }

    /** A click where the slider shows the value (it takes the click's place on its next draw) */
    private void slider(Slider slider, float value, CompletableFuture<JSONObject> result) {
        AABBInt b = slider.getMouseEventBounds();
        centre(slider);   // shown?
        float share = (value - slider.getMinValue()) / (slider.getMaxValue() - slider.getMinValue());
        int x = Math.round(b.getPX() + Math.max(0, Math.min(1, share)) * b.getSX());
        click(x, b.getPY() + b.getSY() / 2);
        afterFrames(2, result, () -> result.complete(ok().setFloat("value", slider.getValue())));
    }

    /** Focus the field by a click, clear it, type the text */
    private void input(Input field, String text, CompletableFuture<JSONObject> result) {
        int[] at = centre(field);
        click(at[0], at[1]);
        afterFrames(1, result, () -> {
            for (int k = field.get().length(); k > 0; k--) {
                key("backspace", 0, true, true);
            }
            for (char ch : text.toCharArray()) {
                key(String.valueOf(ch), 0, true, true);
            }
            afterFrames(2, result, () -> result.complete(ok().setString("text", field.get())));
        });
    }

    // ------------------------------------------------------------------ events

    private void mouse(int action, int x, int y, int modifiers, int button, int count) {
        hex.postEvent(new MouseEvent(null, System.currentTimeMillis(), action, modifiers, x, y, button, count));
    }

    private static int mouseAction(String name) {
        return switch (name) {
            case "press" -> MouseEvent.PRESS;
            case "release" -> MouseEvent.RELEASE;
            case "click" -> MouseEvent.CLICK;
            case "drag" -> MouseEvent.DRAG;
            case "move" -> MouseEvent.MOVE;
            case "wheel" -> MouseEvent.WHEEL;
            default -> throw new IllegalArgumentException("mouse action '" + name + "'");
        };
    }

    private static int modifiers(String list) {
        int m = 0;
        for (String s : list.split(",")) {
            switch (s.trim()) {
                case "ctrl" -> m |= Event.CTRL;
                case "alt" -> m |= Event.ALT;
                case "shift" -> m |= Event.SHIFT;
                case "" -> { }
                default -> throw new IllegalArgumentException("modifier '" + s + "'");
            }
        }
        return m;
    }

    /** A key: a character, or ctrl / alt / shift (coded, held by keydown) / enter / backspace */
    private void key(String name, int modifiers, boolean press, boolean release) {
        char key;
        int code;
        int modifierBit = 0;
        switch (name) {
            case "ctrl" -> { key = processing.core.PConstants.CODED; code = 17; modifierBit = Event.CTRL; }
            case "alt" -> { key = processing.core.PConstants.CODED; code = 18; modifierBit = Event.ALT; }
            case "shift" -> { key = processing.core.PConstants.CODED; code = 16; modifierBit = Event.SHIFT; }
            case "enter" -> { key = '\n'; code = 10; }
            case "backspace" -> { key = 8; code = 8; }
            default -> {
                if (name.length() != 1) {
                    throw new IllegalArgumentException("key '" + name + "'");
                }
                key = name.charAt(0);
                code = Character.toUpperCase(key);
            }
        }
        long now = System.currentTimeMillis();
        if (press) {
            heldModifiers |= modifierBit;
            hex.postEvent(new KeyEvent(null, now, KeyEvent.PRESS, modifiers | heldModifiers, key, code, false));
            if (key != processing.core.PConstants.CODED) {
                hex.postEvent(new KeyEvent(null, now, KeyEvent.TYPE, modifiers | heldModifiers, key, 0, false));
            }
        }
        if (release) {
            hex.postEvent(new KeyEvent(null, now, KeyEvent.RELEASE, modifiers | heldModifiers, key, code, false));
            heldModifiers &= ~modifierBit;
        }
    }

    // ------------------------------------------------------------------ camera

    /**
     * Sets what is given: yaw / pitch / fov in degrees, dist = how far the view is pushed towards the robot (the
     * translation's z, the start view 300), x / y = the view panned (screen units); any mouse spin stops
     */
    private void camera(JSONObject c) {
        Camera camera = hex.camera;
        camera.setYawSpin(0);
        camera.setPitchSpin(0);
        if (c.hasKey("yaw")) {
            camera.setYaw((float) Math.toRadians(c.getFloat("yaw")));
        }
        if (c.hasKey("pitch")) {
            camera.setPitch((float) Math.toRadians(c.getFloat("pitch")));
        }
        if (c.hasKey("fov")) {
            camera.setFOV(c.getFloat("fov"));
        }
        PVector t = camera.getTranslation();
        camera.setTranslation(c.getFloat("x", t.x), c.getFloat("y", t.y), c.getFloat("dist", t.z));
    }

    private JSONObject cameraState() {
        Camera camera = hex.camera;
        PVector t = camera.getTranslation();
        return ok().setFloat("yaw", (float) Math.toDegrees(camera.getYaw())).setFloat("pitch", (float) Math.toDegrees(camera.getPitch()))
                .setFloat("fov", camera.getFOV()).setFloat("dist", t.z).setFloat("x", t.x).setFloat("y", t.y);
    }

    // ------------------------------------------------------------------ state

    private JSONObject state() {
        JSONObject s = ok();
        s.setInt("frame", frame);
        s.setFloat("fps", hex.frameRate);
        s.setInt("width", hex.width);
        s.setInt("height", hex.height);
        s.setString("mode", hex.uiGaitControls.getView().getMode().name());
        IGait active = hex.gaitController.getActiveGait();
        s.setString("activeGait", active.getId().name());
        BodyPose pose = active.getBodyPose();
        if (pose != null) {
            s.setJSONObject("pose", new JSONObject().setFloat("x", pose.x).setFloat("y", pose.y).setFloat("z", pose.z)
                    .setFloat("yaw", pose.yaw).setFloat("roll", pose.roll).setFloat("pitch", pose.pitch));
        }
        BodyPose drawn = active.getDrawnPose();
        if (drawn != null) {
            s.setJSONObject("drawnPose", new JSONObject().setFloat("x", drawn.x).setFloat("y", drawn.y)
                    .setFloat("z", drawn.z).setFloat("yaw", drawn.yaw));
        }
        if (hex.gaitController.getGaitById(GaitController.GAIT_ID.FREE) instanceof FreeGait free) {
            GaitPlanner p = free.getPlanner();
            JSONArray phases = new JSONArray();
            for (int i = 0; i < p.getLegCount(); i++) {
                phases.append(p.getPhase(i).name());
            }
            s.setJSONObject("free", new JSONObject().setString("posture", p.getPosture().name())
                    .setBoolean("quadruped", p.isQuadruped()).setBoolean("dancing", free.isDancing())
                    .setFloat("speedScale", p.getSpeedScale()).setFloat("stabilityMargin", p.getStabilityMargin())
                    .setBoolean("paused", free.isPaused()).setLong("ticks", free.getTicks())
                    .setFloat("x", p.getPose().x).setFloat("y", p.getPose().y).setFloat("z", p.getPose().z)
                    .setJSONArray("phases", phases));
        }
        s.setJSONObject("robot", new JSONObject().setBoolean("connected", hex.robotLink.isConnected())
                .setBoolean("stateFresh", hex.robotLink.isStateFresh()).setString("mode", hex.robotLink.getMode())
                .setString("status", hex.robotLink.describe()).setBoolean("controlling", hex.robotLink.isControlling())
                .setBoolean("hasControl", hex.robotLink.hasControl())
                .setLong("samplesReceived", hex.robotLink.getSamplesReceived())
                .setInt("samplesQueued", hex.robotLink.getSamplesQueued()));
        JSONObject limits = hex.robotLink.getLimits();
        if (limits != null) {
            // the robot's ranges and what differs from the simulator's own ("" = nothing)
            s.getJSONObject("robot").setJSONObject("limits", limits).setString("limitsDiffer", RobotProtocol.limitsDiffer(limits))
                    .setString("protocolMismatch", RobotProtocol.protocolMismatch(limits));
        }
        s.setBoolean("sticksHeld", sticks != null);
        return s;
    }

    /** Elements with an id (or one): type, shown, text / checked / value, bounds */
    private JSONObject ui(String only) {
        JSONArray list = new JSONArray();
        for (View view : hex.gui.getViews()) {
            collect(view, view.isActive(), only, list);
        }
        return ok().setJSONArray("elements", list);
    }

    private static void collect(Element e, boolean shown, String only, JSONArray out) {
        boolean visible = shown && e.isActive();
        if (!e.getId().isEmpty() && (only == null || only.equals(e.getId()))) {
            JSONObject o = new JSONObject().setString("id", e.getId()).setString("type", e.getClass().getSimpleName())
                    .setBoolean("shown", visible && e.getMouseEventBounds() != null);
            if (e instanceof Checkbox box) {
                o.setBoolean("checked", box.isChecked());
            } else if (e instanceof Slider slider) {
                o.setFloat("value", slider.getValue()).setFloat("min", slider.getMinValue()).setFloat("max", slider.getMaxValue());
            } else if (e instanceof DropdownList list) {
                JSONArray options = new JSONArray();
                for (DropdownListOption option : list.getOptions()) {
                    options.append(option.getValue());
                }
                o.setString("value", list.getValue()).setJSONArray("options", options);
            } else if (e instanceof Joystick joy) {
                o.setFloat("x", joy.getValueX()).setFloat("y", joy.getValueY());
            } else if (e instanceof Label label) {
                o.setString("text", label.get());
            }
            AABBInt b = e.getMouseEventBounds();
            if (b != null) {
                o.setJSONArray("bounds", new JSONArray().append(b.getPX()).append(b.getPY()).append(b.getSX()).append(b.getSY()));
            }
            out.append(o);
        }
        if (e instanceof Container container) {
            for (Element child : container.getChildren()) {
                collect(child, visible, only, out);
            }
        }
    }

    private static JSONObject ok() {
        return new JSONObject().setBoolean("ok", true);
    }

    private static JSONObject error(String message) {
        return new JSONObject().setBoolean("ok", false).setString("error", message);
    }
}
