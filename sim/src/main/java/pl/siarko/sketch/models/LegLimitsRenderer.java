package pl.siarko.sketch.models;

import pl.siarko.di.AutoDependency;
import pl.siarko.sketch.kinematics.LegMovementAreaResolver;
import pl.siarko.sketch.render.IRenderJob;
import pl.siarko.sketch.ui.PlaneSelectionManager;
import pl.siarko.sketch.ui.configurators.GaitControls;
import processing.core.PApplet;
import processing.core.PConstants;
import processing.core.PVector;

import java.awt.*;

import static controlP5.ControlP5Constants.PI;
import static pl.siarko.sketch.Config.*;
import static processing.core.PConstants.OPEN;

public class LegLimitsRenderer implements IRenderJob {

    private HexLeg leg;
    @AutoDependency
    private PlaneSelectionManager planeSelectionManager;
    @AutoDependency
    private GaitControls gaitControlsConfigurator;
    @AutoDependency
    private LegMovementAreaResolver legMovementAreaResolver;

    public LegLimitsRenderer(HexLeg parent) {
        this.leg = parent;
    }

    @Override
    public void render(PApplet sketch) {
        if(this.planeSelectionManager.isVerticalSelected(this.leg)){
            this.drawVerticalPlane(sketch);
        }
        if (this.gaitControlsConfigurator.isShowAllLegLimits() ||
                this.planeSelectionManager.isHorizontalSelected(this.leg)) {
            this.drawHorizontalPlane(sketch);
        }

        this.drawTargetPointers(sketch);
    }

    private void drawVerticalPlane(PApplet sketch) {
        PVector translation = leg.getDrawingTranslations();
        Color color = leg.getBBColor().brighter();
        boolean invert = translation.x > 0;
        float rotation = leg.getJointRotation(HexLeg.Joint.COXA);

        sketch.push();
        sketch.rotateZ((float) (rotation + (!invert ? 0 : Math.PI)));
        sketch.rotateX(PApplet.radians(270));

        sketch.noFill();

        sketch.stroke(color.getRed(), color.getGreen(), color.getBlue());
        //MAXIMUM - OUTSIDE
        final float OUTSIDE_MEET_ANGLE = PI / 2 - (PI - MAX_SERVO_ANGLE) / 2;
        sketch.arc(COXA_L / 10, 0, (FEMUR_L + TIBIA_L) / 5, (FEMUR_L + TIBIA_L) / 5, -MAX_SERVO_ANGLE / 2, OUTSIDE_MEET_ANGLE, OPEN);
        float ox = (float) (Math.cos(MAX_SERVO_ANGLE / 2) * FEMUR_L);
        float a = COXA_L + ox;
        float asq = (float) Math.pow(a, 2), csq = (float) Math.pow(TIBIA_L, 2);
        float bsq = csq - asq;
        float ang = (float) Math.acos((asq + csq - bsq) / (2 * a * TIBIA_L));
        float oy = (float) (Math.sin(MAX_SERVO_ANGLE / 2) * FEMUR_L);
        sketch.arc((COXA_L + ox) / 10, oy / 10, TIBIA_L / 5, TIBIA_L / 5, OUTSIDE_MEET_ANGLE, PI - ang, OPEN);

        //MINIMUM - INSIDE
        //CALCULATE MINIMAL BENT LEG LENGTH
        float angle = (float) (Math.PI - MAX_SERVO_ANGLE);
        float minLength = (float) Math.sqrt(Math.pow(FEMUR_L, 2) + Math.pow(TIBIA_L, 2) - 2 * FEMUR_L * TIBIA_L * Math.cos(angle));
        ox = (float) (Math.cos(-MAX_SERVO_ANGLE / 2) * FEMUR_L);
        oy = (float) (Math.sin(-MAX_SERVO_ANGLE / 2) * FEMUR_L);
        sketch.arc((COXA_L + ox) / 10, oy / 10, TIBIA_L / 5, TIBIA_L / 5, -MAX_SERVO_ANGLE / 2, PI / 2 - (PI - MAX_SERVO_ANGLE) / 2, OPEN);
        sketch.arc(COXA_L / 10, 0, minLength / 5, minLength / 5, PI / 5, PI - ang);

        sketch.pop();
    }

    public void drawHorizontalPlane(PApplet sketch) {
        sketch.push();
        //Min and Max arcs
        sketch.translate(0, 0, leg.getLastCorrectTarget().z / 10);
        PVector border = this.legMovementAreaResolver.getLengthBounds(leg.getTarget().z);
        float maxTop = leg.getCoxa().getMaxTopRotation();
        float maxBottom = leg.getCoxa().getMaxBottomRotation();
        sketch.noFill();
        sketch.stroke(leg.getBBColor().getRed(), leg.getBBColor().getGreen(), leg.getBBColor().getBlue());
        PVector lineStart = new PVector(border.x, 0, 0).rotate(maxTop).div(10);
        PVector lineEnd = new PVector(border.y, 0, 0).rotate(maxTop).div(10);
        sketch.line(lineStart.x, lineStart.y, lineEnd.x, lineEnd.y);
        lineStart.rotate(-maxTop).rotate(maxBottom);
        lineEnd.rotate(-maxTop).rotate(maxBottom);
        sketch.line(lineStart.x, lineStart.y, lineEnd.x, lineEnd.y);
        sketch.arc(0, 0, border.x / 5, border.x / 5, maxTop, maxBottom, PConstants.OPEN);
        sketch.arc(0, 0, border.y / 5, border.y / 5, maxTop, maxBottom, PConstants.OPEN);
        sketch.pop();
    }

    private void drawTargetPointers(PApplet sketch) {
        PVector targetScaled = leg.getTarget().copy();
        PVector correctTargetScaled = leg.getLastCorrectTarget().copy();
        targetScaled.div(10);
        correctTargetScaled.div(10);
        //lastTargetRotated.rotate(this.originRotation);

        sketch.push();
        sketch.strokeWeight(1);
        //lastTarget line
        sketch.stroke(255, 0, 0);

        sketch.line(0, 0, 0, targetScaled.x, targetScaled.y, targetScaled.z);
        //lastTargetNormalized line
        sketch.stroke(0, 200, 0);
        sketch.line(0, 0, 0, correctTargetScaled.x, correctTargetScaled.y, correctTargetScaled.z);
        //balls
        sketch.strokeWeight(0);
        //walker target
        /*if(this.movementService.getTargetPosition() != null){
            sketch.push();
            sketch.stroke(this.BBDarkerColor.getRed(), this.BBDarkerColor.getGreen(), this.BBDarkerColor.getBlue());
            sketch.strokeWeight(1);
            sketch.fill(this.BBDarkerColor.getRed(), this.BBDarkerColor.getGreen(), this.BBDarkerColor.getBlue());
            sketch.line(
                    targetScaled.x, targetScaled.y, targetScaled.z,
                    this.movementService.getTargetPosition().x/10,this.movementService.getTargetPosition().y/10,this.movementService.getTargetPosition().z/10
            );
            sketch.translate(this.movementService.getTargetPosition().x/10,this.movementService.getTargetPosition().y/10,this.movementService.getTargetPosition().z/10);
            sketch.sphere(3);
            sketch.pop();
        }*/
        //lastTarget ball (red)
        sketch.translate(targetScaled.x, targetScaled.y, targetScaled.z);
        sketch.fill(255, 0, 0);
        sketch.sphere(5);
        sketch.translate(-targetScaled.x, -targetScaled.y, -targetScaled.z);
        //lastTargetNormalized ball (green)
        sketch.translate(correctTargetScaled.x, correctTargetScaled.y, correctTargetScaled.z);
        sketch.fill(0, 200, 0);
        sketch.sphere(5);
        sketch.pop();
    }

    @Override
    public Class<? extends IRenderJob>[] getRenderDependencies() {
        return new Class[0];
    }
}
