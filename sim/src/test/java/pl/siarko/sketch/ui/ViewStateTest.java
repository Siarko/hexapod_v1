package pl.siarko.sketch.ui;

import org.junit.jupiter.api.Test;
import pl.siarko.sketch.kinematics.gait.GaitController.GAIT_ID;

import static org.junit.jupiter.api.Assertions.*;

class ViewStateTest {

    private boolean connected = false;
    private final ViewState view = new ViewState(() -> connected);

    @Test
    void notConnectedShowsWhatTheListPicked() {
        assertEquals(GAIT_ID.FREE, view.shownGait());
        view.setMode(ViewState.Mode.MANUAL);
        assertEquals(GAIT_ID.MANUAL, view.shownGait());
        assertTrue(view.isManual());
        view.setMode(ViewState.Mode.BLACKBOX);
        assertEquals(GAIT_ID.REPLAY, view.shownGait());
        assertTrue(view.isReplay());
        assertFalse(view.robotFollowsMode());
    }

    @Test
    void connectedShowsTheRobotExceptARecording() {
        connected = true;
        assertEquals(GAIT_ID.ROBOT, view.shownGait());
        view.setMode(ViewState.Mode.MANUAL);
        assertEquals(GAIT_ID.ROBOT, view.shownGait());
        assertEquals(GAIT_ID.MANUAL, view.selectedGait());
        view.setMode(ViewState.Mode.BLACKBOX);
        assertEquals(GAIT_ID.REPLAY, view.shownGait());
    }

    @Test
    void thePostureButtonOnlyWhereItActs() {
        assertTrue(view.postureButtonUseful(false));          // the local gait
        view.setMode(ViewState.Mode.BLACKBOX);
        assertFalse(view.postureButtonUseful(false));         // a recording
        connected = true;
        view.setMode(ViewState.Mode.WALK);
        assertFalse(view.postureButtonUseful(false));         // watching the robot
        assertTrue(view.postureButtonUseful(true));           // controlling it
    }
}
