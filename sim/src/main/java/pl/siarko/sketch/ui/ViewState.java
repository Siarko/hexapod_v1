package pl.siarko.sketch.ui;

import pl.siarko.sketch.kinematics.gait.GaitController;

import java.util.function.BooleanSupplier;

/**
 * What the simulator shows and does, derived in one place from the mode list (Walk / Manual / Blackbox) and the
 * connection: the gait drawn, whether the robot follows the mode, which buttons make sense. Connected, the robot is
 * always drawn from its telemetry (gait ROBOT) - except Blackbox, which replays a recording (connected or not).
 * No Processing - unit tested.
 */
public final class ViewState {

    /** The Mode list */
    public enum Mode { WALK, MANUAL, BLACKBOX }

    private final BooleanSupplier connected;
    private Mode mode = Mode.WALK;
    /** The gait Walk simulates */
    private final GaitController.GAIT_ID walkGait = GaitController.GAIT_ID.FREE;

    /** @param connected whether the robot link is up now */
    public ViewState(BooleanSupplier connected) {
        this.connected = connected;
    }

    public Mode getMode() {
        return mode;
    }

    public void setMode(Mode mode) {
        this.mode = mode;
    }

    /** What the list picked: the walk gait, MANUAL or REPLAY */
    public GaitController.GAIT_ID selectedGait() {
        return switch (mode) {
            case MANUAL -> GaitController.GAIT_ID.MANUAL;
            case BLACKBOX -> GaitController.GAIT_ID.REPLAY;
            default -> walkGait;
        };
    }

    /** The gait drawn: connected the robot's (ROBOT), except a replay */
    public GaitController.GAIT_ID shownGait() {
        return connected.getAsBoolean() && mode != Mode.BLACKBOX ? GaitController.GAIT_ID.ROBOT : selectedGait();
    }

    public boolean isReplay() {
        return mode == Mode.BLACKBOX;
    }

    public boolean isManual() {
        return mode == Mode.MANUAL;
    }

    /** Connected and controlling, the robot takes Walk / Manual over (setMode); Blackbox leaves it as it is */
    public boolean robotFollowsMode() {
        return mode != Mode.BLACKBOX;
    }

    /**
     * STAND UP / LIE DOWN acts on the local gait, or on the robot when controlling it - connected without control, or
     * replaying a recording, it would do nothing
     */
    public boolean postureButtonUseful(boolean controlling) {
        return (!connected.getAsBoolean() && mode != Mode.BLACKBOX) || controlling;
    }
}
