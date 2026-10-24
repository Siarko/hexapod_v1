package pl.siarko.sketch.kinematics;

import pl.siarko.robot.Frames;
import pl.siarko.robot.JointAngles;
import pl.siarko.robot.LegKinematics;
import pl.siarko.robot.LegMount;
import pl.siarko.robot.RobotGeometry;

/**
 * Static joint load: the torque each joint holds against the robot's weight, standing still (no dynamics,
 * no friction, the legs' own mass ignored). The weight is shared by the feet on the floor - the minimum norm
 * distribution that balances the force and the moments about the centre of mass (a statically indeterminate
 * stance has no exact answer; this is the usual estimate), feet that would have to pull are dropped. Each
 * foot pushes straight up (world); a joint's torque = (foot - joint axis) x force about the axis.
 * The body lying on the floor (height <= restHeight) loads nothing.
 * Simulator only, outside the portable core (user, 2026-10-20): the robot's telemetry and black box already carry everything it needs
 * (joint angles, phases, height, tilt) - no load on the ESP32.
 */
public final class JointLoad {

    public static final float GRAVITY = 9.81f;
    /** Feet higher than this above the lowest one are in the air (manual mode has no phases), mm */
    public static final float FOOT_CONTACT = 10;
    /** Regularisation of the distribution (collinear feet), relative to the moment terms */
    private static final float EPSILON = 1e-6f;

    private final LegKinematics kinematics;
    private final LegMount[] legs;
    private final int legCount;
    private final float massKg;
    private final float restHeight;

    /** Torque per joint, N m (signed: about the coxa axis up, femur / tibia axis = the leg's left) */
    private final float[] torque;
    /** Vertical force per foot, N */
    private final float[] force;

    private final JointAngles angles = new JointAngles();
    private final float[] p = new float[3];
    private final float[] u, v, z;
    private final boolean[] contact;

    public JointLoad(LegKinematics kinematics, LegMount[] legs, float massKg, float restHeight) {
        this.kinematics = kinematics;
        this.legs = legs;
        this.legCount = legs.length;
        this.massKg = massKg;
        this.restHeight = restHeight;
        torque = new float[legCount * 3];
        force = new float[legCount];
        u = new float[legCount];
        v = new float[legCount];
        z = new float[legCount];
        contact = new boolean[legCount];
    }

    /** The robot: RobotGeometry, its mass, the planner's rest height */
    public static JointLoad robot() {
        return new JointLoad(LegKinematics.DEFAULT, RobotGeometry.LEGS, RobotGeometry.MASS_KG, RobotGeometry.BODY_REST_HEIGHT);
    }

    /**
     * @param joints   geometric joint angles, legs in the planner order, coxa / femur / tibia, rad
     * @param swinging bit i = leg i in the air
     * @param height   body height above the floor, mm
     */
    public void compute(float[] joints, int swinging, float height, float roll, float pitch) {
        java.util.Arrays.fill(torque, 0);
        java.util.Arrays.fill(force, 0);
        if (!(height > restHeight)) {
            return;
        }
        float cr = (float) Math.cos(roll), sr = (float) Math.sin(roll);
        float cp = (float) Math.cos(pitch), sp = (float) Math.sin(pitch);
        // feet in the level body frame (z = up): u, v horizontal from the centre of mass (the body origin)
        float lowest = Float.MAX_VALUE;
        for (int i = 0; i < legCount; i++) {
            footLevel(i, joints, cr, sr, cp, sp);
            u[i] = p[0];
            v[i] = p[1];
            z[i] = p[2];
            if ((swinging & (1 << i)) == 0) {
                lowest = Math.min(lowest, p[2]);
            }
        }
        int count = 0;
        for (int i = 0; i < legCount; i++) {
            contact[i] = (swinging & (1 << i)) == 0 && z[i] <= lowest + FOOT_CONTACT;
            if (contact[i]) {
                count++;
            }
        }
        if (count == 0) {
            return;
        }
        distribute(massKg * GRAVITY);
        // up in the body frame: the force direction
        Frames.levelToBody(cr, sr, cp, sp, 0, 0, 1, p);
        float upX = p[0], upY = p[1], upZ = p[2];
        for (int i = 0; i < legCount; i++) {
            if (force[i] > 0) {
                legTorques(i, joints, upX, upY, upZ, force[i]);
            }
        }
    }

    /** Foot of leg i in the level body frame -> p */
    private void footLevel(int i, float[] joints, float cr, float sr, float cp, float sp) {
        angles.set(joints[i * 3], joints[i * 3 + 1], joints[i * 3 + 2]);
        kinematics.forward(angles, p);
        Frames.legToBody(legs[i], p[0], p[1], p[2], p);
        Frames.bodyToLevel(cr, sr, cp, sp, p[0], p[1], p[2], p);
    }

    /**
     * Minimum norm vertical forces of the contact feet: sum = weight, sum f*u = sum f*v = 0 (the centre of
     * mass at the origin); a negative force (that foot would pull) -> the foot carries nothing, solve again
     */
    private void distribute(float weight) {
        for (int round = 0; round < legCount; round++) {
            double n = 0, su = 0, sv = 0, suu = 0, suv = 0, svv = 0;
            for (int i = 0; i < legCount; i++) {
                if (contact[i]) {
                    n++;
                    su += u[i];
                    sv += v[i];
                    suu += u[i] * u[i];
                    suv += u[i] * v[i];
                    svv += v[i] * v[i];
                }
            }
            double e = EPSILON * (suu + svv + 1);
            // (A A^T) lambda = (weight, 0, 0), A rows: 1, u_i, v_i - the first column of the inverse
            double a = n, b = su, c = sv, d = suu + e, f = suv, g = svv + e;
            double det = a * (d * g - f * f) - b * (b * g - f * c) + c * (b * f - d * c);
            double l0 = weight * (d * g - f * f) / det;
            double l1 = weight * -(b * g - c * f) / det;
            double l2 = weight * (b * f - c * d) / det;
            int worst = -1;
            float worstForce = 0;
            for (int i = 0; i < legCount; i++) {
                force[i] = contact[i] ? (float) (l0 + l1 * u[i] + l2 * v[i]) : 0;
                if (force[i] < worstForce) {
                    worstForce = force[i];
                    worst = i;
                }
            }
            if (worst < 0) {
                return;
            }
            contact[worst] = false;
        }
    }

    /** Torques of leg i's joints for an upward force (body frame direction up*, N) on its foot */
    private void legTorques(int i, float[] joints, float upX, float upY, float upZ, float f) {
        // the force in the leg frame (its frame is the body frame turned by frameAngle about z)
        float ca = (float) Math.cos(legs[i].frameAngle), sa = (float) Math.sin(legs[i].frameAngle);
        float fx = (upX * ca + upY * sa) * f;
        float fy = (-upX * sa + upY * ca) * f;
        float fz = upZ * f;
        float coxa = joints[i * 3], femur = joints[i * 3 + 1], tibia = joints[i * 3 + 2];
        float cos = (float) Math.cos(coxa), sin = (float) Math.sin(coxa);
        // in the leg's vertical plane: r = horizontal distance from the coxa axis, h = height
        float r1 = kinematics.getCoxa(), h1 = 0;
        float r2 = r1 + kinematics.getFemur() * (float) Math.cos(femur);
        float h2 = -kinematics.getFemur() * (float) Math.sin(femur);
        float r3 = r2 + kinematics.getTibia() * (float) Math.cos(femur + tibia);
        float h3 = h2 - kinematics.getTibia() * (float) Math.sin(femur + tibia);
        // the force split into along the leg (radial), sideways (tangential) and up
        float fr = fx * cos + fy * sin;
        float ft = -fx * sin + fy * cos;
        // coxa: about z, the foot at radius r3 - only the sideways part turns it
        torque[i * 3] = r3 * ft;
        // femur / tibia: about the horizontal axis across the leg (left of the leg direction)
        torque[i * 3 + 1] = pitchTorque(r3 - r1, h3 - h1, fr, fz);
        torque[i * 3 + 2] = pitchTorque(r3 - r2, h3 - h2, fr, fz);
    }

    /** Torque about the axis across the leg (pointing to its left) of force (fr, fz) at (dr, dh) from it */
    private static float pitchTorque(float dr, float dh, float fr, float fz) {
        // axis = z x radial; torque . axis = dh * fr - dr * fz
        return dh * fr - dr * fz;
    }

    /** Torque of a joint, N m */
    public float getTorque(int leg, int joint) {
        return torque[leg * 3 + joint] / 1000;   // N mm -> N m
    }

    /** |torque| / the servo's stall torque */
    public float getShare(int leg, int joint) {
        return Math.abs(getTorque(leg, joint)) / RobotGeometry.SERVO_STALL_TORQUE;
    }

    /** Vertical force on a foot, N */
    public float getForce(int leg) {
        return force[leg];
    }

    /** Index (leg * 3 + joint) of the most loaded joint */
    public int getWorstJoint() {
        int worst = 0;
        for (int k = 1; k < torque.length; k++) {
            if (Math.abs(torque[k]) > Math.abs(torque[worst])) {
                worst = k;
            }
        }
        return worst;
    }
}
