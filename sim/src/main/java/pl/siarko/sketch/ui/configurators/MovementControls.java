package pl.siarko.sketch.ui.configurators;

import net.java.games.input.Component;
import pl.siarko.sketch.io.Gamepad;
import pl.siarko.sketch.uiLib.GUI;
import pl.siarko.sketch.uiLib.element.Button;
import pl.siarko.sketch.uiLib.element.Joystick;
import pl.siarko.sketch.util.Camera;
import processing.core.PApplet;
import processing.core.PVector;

public class MovementControls extends AbstractUiConfigurator {

    private Gamepad gamepad;

    PVector camGamepadTranslation = new PVector();
    PVector camGamepadRotation = new PVector();

    Joystick joyRight, joyLeft;
    /** Stick mode TILT: the right stick tilts the body (roll / pitch) instead of sideways / height */
    private boolean tiltMode = false;
    private Button stickModeButton;

    GUI gui;

    public MovementControls(GUI gui, Gamepad gamepad){
        this.gui = gui;
        this.setGamepad(gamepad);
        joyLeft = (Joystick)gui.getById("joyLeft");
        joyRight = (Joystick)gui.getById("joyRight");
    }

    public MovementControls setGamepad(Gamepad gamepad) {
        this.gamepad = gamepad;
        if(!this.gamepad.isInitialized()){
            gamepad.initialize();
        }
        return this;
    }

    @Override
    public void configure(){
        ((Button)gui.getById("resetLeftJoystick")).setOnClick(event -> joyLeft.setValues(new PVector()));
        ((Button)gui.getById("resetRightJoystick")).setOnClick(event -> joyRight.setValues(new PVector()));
        stickModeButton = (Button) gui.getById("stickModeBtn");
        stickModeButton.setOnClick(event -> setTiltMode(!tiltMode));
        this.initializeGamepad();
    }

    /** The button's text for a mode (Blackbox: the recording's - the user's own mode stays as it was) */
    public void showTiltMode(boolean on) {
        stickModeButton.setText(on ? "Right: TILT" : "Right: height / crab");
    }

    public boolean isTiltMode() {
        return tiltMode;
    }

    public void setTiltMode(boolean on) {
        tiltMode = on;
        showTiltMode(on);
    }

    public void initializeGamepad(){
        if(!gamepad.isInitialized() || joyLeft == null || joyRight == null){
            // only with a broken gui.xml (no joyLeft / joyRight)
            throw new IllegalStateException("Gamepad or joysticks not initialized (MovementControls)");
        }
        // button 3 (Y on an Xbox-style pad): the right stick tilts the body / walks sideways + height
        gamepad.setOnEvent(Component.Identifier.Button._3, (event, value) -> {
            if (value == 1) {
                setTiltMode(!tiltMode);
            }
        });
        gamepad.setOnEvent(Component.Identifier.Axis.RX, (event, value) -> {
            if(gamepad.getLastValue(Component.Identifier.Button._5, 0) != 0){
                camGamepadRotation.x = value;
            }else{
                joyRight.setValueX(PApplet.map(value, -1, 1, -100, 100));
            }
        });
        gamepad.setOnEvent(Component.Identifier.Axis.RY, (event, value) -> {
            if(gamepad.getLastValue(Component.Identifier.Button._5, 0) != 0){
                camGamepadRotation.y = -value;
            }else{
                joyRight.setValueY(PApplet.map(value, -1, 1, -100, 100));
            }
        });
        gamepad.setOnEvent(Component.Identifier.Axis.X, (event, value) -> {
            if(gamepad.getLastValue(Component.Identifier.Button._4, 0) != 0){
                camGamepadTranslation.x = -value;
            }else{
                if(Math.abs(value) > 0.1f){
                    joyLeft.setValueX(PApplet.map(value, -1, 1, -100, 100));
                }else{
                    joyLeft.setValueX(0);
                }
            }
        });
        gamepad.setOnEvent(Component.Identifier.Axis.Y, (event, value) -> {
            if(gamepad.getLastValue(Component.Identifier.Button._4, 0) != 0){
                camGamepadTranslation.y = value;
            }else{
                if(Math.abs(value) > 0.1f){
                    joyLeft.setValueY(PApplet.map(value, -1, 1, -100, 100));
                }else{
                    joyLeft.setValueY(0);
                }
            }
        });
    }

    public void updateGamePadCamera(Camera camera) {
        if(gamepad.getLastValue(Component.Identifier.Button._4, 0) == 1){
            float camGamepadTranMult = 4;
            if(Math.abs(camGamepadTranslation.x) < 0.08){camGamepadTranslation.x = 0;}
            if(Math.abs(camGamepadTranslation.y) < 0.08){camGamepadTranslation.y = 0;}
            if(Math.abs(camGamepadTranslation.z) < 0.08){camGamepadTranslation.z = 0;}
            camera.translate(camGamepadTranslation.x*camGamepadTranMult, camGamepadTranslation.y*camGamepadTranMult, camGamepadTranslation.z*camGamepadTranMult);
        }
        if(gamepad.getLastValue(Component.Identifier.Button._5, 0) == 1){
            if(Math.abs(camGamepadRotation.x) < 0.1){camGamepadRotation.x = 0;}
            if(Math.abs(camGamepadRotation.y) < 0.1){camGamepadRotation.y = 0;}
            camera.performSpin(camGamepadRotation.x/100, camGamepadRotation.y/100);
        }
    }
}
