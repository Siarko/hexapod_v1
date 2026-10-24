package pl.siarko.sketch.util;
import pl.siarko.di.ObjectManager;
import pl.siarko.sketch.io.handlers.IMouseEventHandler;
import processing.core.PApplet;
import processing.core.PMatrix3D;
import processing.core.PVector;
import processing.event.MouseEvent;
import processing.opengl.PGraphics3D;

import java.awt.Toolkit;

import static processing.core.PConstants.LEFT;
import static processing.core.PConstants.RIGHT;
import static processing.core.PConstants.CENTER;

// *** Getting Started ***
//Camera cam;
//void settings() { 
//  size(1200, 800, P3D);
//  smooth();
//}
//void setup() {
//  cam = new Camera();
//  fill(128);
//}
//void draw() {
//  background(255);
//  lights();
//  cam.focus();
//  box(100);
//}
// **********************


public class Camera implements IMouseEventHandler {

    final float screenDPI = Toolkit.getDefaultToolkit().getScreenResolution();
    final float spinThreshhold = 0.0001f;

    int pheight;
    int pwidth;

    float fov;
    float focusDist;

    boolean cameraDraggingEnabled;
    boolean pitchLockEnabled;

    float yaw;
    float pitch;
    float yawSpin;
    float pitchSpin;

    PVector translation = new PVector();

    float dragSensitivity;
    float spinFriction;

    long lastFocus;
    long accumulator;

    private static Camera instance = null;
    private final PApplet pApplet;

    /**
    * Singleton creator
    * */
    public static Camera getInstance(PApplet applet){
        if(Camera.instance == null){
            Camera.instance = new Camera(applet);
        }
        return Camera.instance;
    }

    /**
    * Private constructor - use getInstance
    * */
    public Camera(PApplet pApplet) {
        this.pApplet = pApplet;
    }

    public void initialize(){
        setFOV(60);

        setCameraDraggingEnabled(true);
        setDragSensitivity(0.25f);
        setSpinFriction(0.05f);
        setPitchLockEnabled(true);

        lastFocus = System.currentTimeMillis();
    }

    public PVector getPos() {
        return new PVector(focusDist * PApplet.sin(-yaw) * PApplet.cos(pitch),
                focusDist * PApplet.sin(pitch),
                focusDist * PApplet.cos(-yaw) * PApplet.cos(pitch));
    }

    public void setFOV(float newFOV) {
        fov = PApplet.max(30, PApplet.min(110, newFOV));
        update(true);
    }

    public float getYaw() {
        return yaw;
    }

    public float getPitch() {
        return pitch;
    }

    public float getFOV() {
        return fov;
    }

    public void setYaw(float newYaw) {
        yaw = newYaw;
    }

    public void setPitch(float newPitch) {
        pitch = newPitch;
    }

    public void setYawSpin(float spin) {
        yawSpin = spin;
    }

    public void setPitchSpin(float spin) {
        pitchSpin = spin;
    }

    public PVector getTranslation(){
        return this.translation;
    }

    public void setTranslation(float x, float y, float z){
        this.translation.set(x, y, z);
    }

    public void translate(float x, float y, float z){
        this.translation.x += x;
        this.translation.y += y;
        this.translation.z += z;
    }

    public void setCameraDraggingEnabled(boolean state) {

        cameraDraggingEnabled = state;

        if(!cameraDraggingEnabled) {
            yawSpin = 0;
            pitchSpin = 0;
        }
    }

    public void setPitchLockEnabled(boolean state) {
        pitchLockEnabled = state;
    }

    public void setSpinFriction(float friction) {
        spinFriction = friction;
    }

    public void setDragSensitivity(float sensitivity) {
        dragSensitivity = sensitivity;
    }

    /**
     * Call this in update() function after lights and camera translations
     * But before everything else
     */
    public void update() {
        update(false);
    }

    private void update(boolean force) {

        if(force || windowSizeChanged()) {
            applyProjection();
        }

        if(cameraDraggingEnabled){
            spinCamera();
        }

        pApplet.rotateZ(-PApplet.PI);
        pApplet.rotateX(pitch);
        pApplet.rotateY(yaw);

        lastFocus = System.currentTimeMillis();
    }


    /**
     * The eye and the perspective for the current size (pApplet.width / height). camera() resets the matrix: call it
     * before any translation of the frame - update() does it on its own when the size changed, after the translation
     * the caller made (that frame lost it); a picture of another size (Hex.renderTo) calls it first.
     */
    public void applyProjection() {
        float radFOV =  PApplet.PI * fov/180;
        float aspectRatio = 1f * pApplet.width / pApplet.height;
        focusDist = PApplet.min(pApplet.width, pApplet.height)/2f / PApplet.tan(radFOV/2);

        pApplet.camera(0, 0, focusDist, 0, 0, 0, 0, 1, 0);
        pApplet.perspective(radFOV, aspectRatio, PApplet.abs(focusDist)/10, 3000);

        pheight = pApplet.height;
        pwidth = pApplet.width;
    }

    /**
    * call this on mouse button press + MouseEvent.DRAG
    * */
    public void performSpin() {

        if(!cameraDraggingEnabled)
            return;

        float spinX = dragSensitivity * (pApplet.mouseX-pApplet.pmouseX) / (screenDPI);
        float spinY = dragSensitivity * (pApplet.mouseY-pApplet.pmouseY) / (screenDPI);

        yawSpin   = -PApplet.PI * spinX;
        pitchSpin =  PApplet.PI * spinY;
    }
    public void performSpin(float spinX, float spinY) {

        if(spinX != 0) {
            yawSpin   = -PApplet.PI * spinX;
        }
        if(spinY != 0){
            pitchSpin =  PApplet.PI * spinY;
        }
    }
    private void spinCamera() {

        if(yawSpin == 0 && pitchSpin == 0)
            return;

        accumulator += System.currentTimeMillis() - lastFocus;

        while(accumulator > 1000/60) {

            yaw += yawSpin;
            pitch += pitchSpin;

            yawSpin *= 1-spinFriction;
            pitchSpin *= 1-spinFriction;

            accumulator -= 1000/60;
        }

        if(PApplet.abs(yaw) > PApplet.PI)
            yaw = -Math.signum(yaw) * (PApplet.TWO_PI - PApplet.abs(yaw));

        if(pitchLockEnabled) {
            if(PApplet.abs(pitch) > PApplet.HALF_PI)
                pitch = Math.signum(pitch) * PApplet.HALF_PI;

        }else if((PApplet.abs(pitch) > PApplet.PI))
            pitch = -Math.signum(pitch) * (PApplet.TWO_PI - PApplet.abs(pitch));

        if(pApplet.mousePressed)
            stopSpin();

        if(PApplet.abs(yawSpin) < spinThreshhold)
            yawSpin = 0;
        if(PApplet.abs(pitchSpin) < spinThreshhold)
            pitchSpin = 0;
    }

    private void stopSpin() {
        yawSpin = 0;
        pitchSpin = 0;
    }

    private boolean windowSizeChanged() {
        return pheight != pApplet.height || pwidth != pApplet.width;
    }

    public static PVector getUnProjectedPointOnPlane(float screen_x, float screen_y, PVector floorPosition, PVector floorNormal) {

        PVector f = floorPosition.get(); // Position of the floor
        PVector n = floorNormal.get(); // The direction of the floor ( normal vector )
        PVector w = unProject(screen_x, screen_y, -1.0f); // 3 -dimensional coordinate corresponding to a point on the screen
        PVector e = getEyePosition(); // Viewpoint position

        // Computing the intersection of
        f.sub(e);
        w.sub(e);
        w.mult( n.dot(f)/n.dot(w) );
        w.add(e);

        return w;
    }

    public static PVector getEyePosition() {
        Camera camera = ObjectManager.getInstance().get(Camera.class);
        PMatrix3D mat = (PMatrix3D)camera.pApplet.getMatrix(); //Get the model view matrix
        mat.invert();
        return new PVector( mat.m03, mat.m13, mat.m23 );
    }

    public static PVector unProject(float winX, float winY, float winZ) {
        PMatrix3D mat = getMatrixLocalToWindow();
        mat.invert();

        float[] in = {winX, winY, winZ, 1.0f};
        float[] out = new float[4];
        mat.mult(in, out);  // Do not use PMatrix3D.mult(PVector, PVector)

        if (out[3] == 0 ) {
            return null;
        }

        return new PVector(out[0]/out[3], out[1]/out[3], out[2]/out[3]);
    }


    public static PMatrix3D getMatrixLocalToWindow() {
        Camera camera = ObjectManager.getInstance().get(Camera.class);
        PMatrix3D projection = ((PGraphics3D)camera.pApplet.g).projection;
        PMatrix3D modelview = ((PGraphics3D)camera.pApplet.g).modelview;

        // viewport transf matrix
        PMatrix3D viewport = new PMatrix3D();
        viewport.m00 = viewport.m03 = camera.pApplet.width/2f;
        viewport.m11 = -camera.pApplet.height/2f;
        viewport.m13 =  camera.pApplet.height/2f;

        // Calculate the transformation matrix to the window coordinate system from the local coordinate system
        viewport.apply(projection);
        viewport.apply(modelview);
        return viewport;
    }


    @Override
    public boolean mouseEvent(MouseEvent event) {
        //key is pressed -> don't do anything
        if(pApplet.keyPressed){
            return false;
        }
        //mouse wheel
        if(event.getAction() == 8){
            this.translate(0,0,-event.getCount()*5);
        }else if(event.getAction() == 4){ //mouse dragged
            int button = event.getButton();
            if (button == LEFT) {
                this.performSpin();
            }
            if (button==RIGHT) {
                this.translate((this.pApplet.mouseX-this.pApplet.pmouseX)*0.5f, (this.pApplet.mouseY-this.pApplet.pmouseY)*0.5f, 0);
            }
            if (button==CENTER) {
                this.translate(0,0, this.pApplet.pmouseY-this.pApplet.mouseY);
            }
        }
        return false;
    }
}

