package pl.siarko.sketch.kinematics.gait;

import pl.siarko.di.AutoDependency;
import pl.siarko.robot.BodyPose;
import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.RobotGeometry;
import pl.siarko.sketch.kinematics.gait.event.ILegMovedEvent;
import pl.siarko.sketch.models.HexLeg;
import processing.core.PVector;

import java.util.ArrayDeque;

/**
 * Every leg set by hand: geometric joint angles of all legs (planner order), changed by the joint sliders
 * of the selected leg, by the sticks (left = the foot in the body's horizontal plane, right Y = up / down)
 * or by the old mouse plane selection. No gait, no balance - the robot's manual mode is the same puppet:
 * connected and controlling, these angles go to the robot (RobotLink, manualPose). Starts from the pose the
 * legs are in.
 */
public class ManualControlGait implements IGait {

    /** Foot speed at full stick, mm/s */
    public static final float FOOT_SPEED = 50;
    /** Joysticks within this (of 100) count as 0 */
    private static final float DEADZONE = 5;

    private final int legCount = RobotGeometry.LEG_COUNT;
    private final float[] joints = new float[legCount * 3];
    private final BodyPose pose = new BodyPose();
    private int activeLegId = 0;
    private HexLeg activeLeg = null;
    private long lastNanos = 0;
    private float leftX, leftY, rightY;

    private final JointAngles angles = new JointAngles();
    private final float[] foot = new float[3];
    private final float[] body = new float[3];

    @AutoDependency
    MovementController movementController;

    private final ArrayDeque<ILegMovedEvent> legMovedEventHandlers = new ArrayDeque<>();
    private final ArrayDeque<Runnable> jointsChangedHandlers = new ArrayDeque<>();

    @Override
    public GaitController.GAIT_ID getId() {
        return GaitController.GAIT_ID.MANUAL;
    }

    @Override
    public boolean usesParableWalk() {
        return false;
    }

    /** Start from the legs as they are drawn now and the given body pose (null = keep) */
    public void startFromLegs(BodyPose bodyPose) {
        for (int i = 0; i < legCount; i++) {
            movementController.getLeg(i).getAngles(angles);
            setLeg(i, angles);
        }
        if (bodyPose != null) {
            pose.set(bodyPose);
        }
        jointsChanged();
    }

    /** Start from these angles (the robot's), legs in the planner order */
    public void startFrom(float[] robotJoints, BodyPose bodyPose) {
        System.arraycopy(robotJoints, 0, joints, 0, joints.length);
        pose.set(bodyPose);
        jointsChanged();
    }

    /** Sticks -100..100 (left x / y: foot right / forward in the body frame, right y: foot up) */
    public void setSticks(float leftX, float leftY, float rightY) {
        this.leftX = Math.abs(leftX) < DEADZONE ? 0 : leftX / 100;
        this.leftY = Math.abs(leftY) < DEADZONE ? 0 : leftY / 100;
        this.rightY = Math.abs(rightY) < DEADZONE ? 0 : rightY / 100;
    }

    /** Every frame while manual control is selected: the sticks move the selected leg's foot */
    public void update() {
        long now = System.nanoTime();
        float dt = lastNanos == 0 ? 0 : Math.min(0.1f, (now - lastNanos) / 1e9f);
        lastNanos = now;
        if (dt == 0 || (leftX == 0 && leftY == 0 && rightY == 0)) {
            return;
        }
        // foot of the selected leg in the body frame, moved, back to the leg frame
        int i = activeLegId;
        getLeg(i, angles);
        LegKinematics.DEFAULT.forward(angles, foot);
        Frames.legToBody(RobotGeometry.LEGS[i], foot[0], foot[1], foot[2], body);
        float step = FOOT_SPEED * dt;
        Frames.bodyToLeg(RobotGeometry.LEGS[i], body[0] + leftX * step, body[1] + leftY * step, body[2] + rightY * step, foot);
        if (LegKinematics.DEFAULT.inverse(foot[0], foot[1], foot[2], angles)) {
            setLeg(i, angles);
            jointsChanged();
        }
    }

    @Override
    public void advance(PVector direction, float rotation, MovementController movementController) {
        update();
        for (int i = 0; i < legCount; i++) {
            movementController.getLeg(i).setAngles(getLeg(i, angles));
        }
    }

    @Override
    public BodyPose getBodyPose() {
        return pose;
    }

    /** All angles, legs in the planner order, coxa / femur / tibia, rad (the array itself - don't change it) */
    public float[] getJoints() {
        return joints;
    }

    public JointAngles getLeg(int i, JointAngles out) {
        return out.set(joints[i * 3], joints[i * 3 + 1], joints[i * 3 + 2]);
    }

    private void setLeg(int i, JointAngles a) {
        joints[i * 3] = a.coxa;
        joints[i * 3 + 1] = a.femur;
        joints[i * 3 + 2] = a.tibia;
    }

    /** One joint of the selected leg (0 coxa, 1 femur, 2 tibia), rad */
    public void setJoint(int joint, float value) {
        joints[activeLegId * 3 + joint] = value;
        jointsChanged();
    }

    public float getJoint(int joint) {
        return joints[activeLegId * 3 + joint];
    }

    public void useLeg(int legId) {
        this.activeLegId = legId;
        this.activeLeg = movementController.getLeg(legId);
        jointsChanged();
    }

    public int getActiveLegId() {
        return activeLegId;
    }

    public HexLeg getActiveLeg() {
        return activeLeg;
    }

    /** The old mouse plane selection: the selected leg's foot to this point (leg frame) */
    public void setTarget(PVector target) {
        if (LegKinematics.DEFAULT.inverse(target.x, target.y, target.z, angles)) {
            setLeg(activeLegId, angles);
            jointsChanged();
            for (ILegMovedEvent handler : legMovedEventHandlers) {
                handler.handle(target);
            }
        }
    }

    /**
     * @param handler gets new successful selected target
     */
    public void registerLegMovedEventHandler(ILegMovedEvent handler) {
        this.legMovedEventHandlers.add(handler);
    }

    /** The angles changed (sliders follow them) */
    public void onJointsChanged(Runnable handler) {
        jointsChangedHandlers.add(handler);
    }

    private void jointsChanged() {
        for (Runnable handler : jointsChangedHandlers) {
            handler.run();
        }
    }
}
