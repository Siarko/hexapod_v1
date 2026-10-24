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

    /** The label at the top edge says what the 3D view shows */
    @Test
    void describesWhatIsShown() {
        boolean[] connected = {false};
        ViewState view = new ViewState(() -> connected[0]);
        assertEquals("SIMULATION - free gait", view.describeShown(null, false, null));
        view.setMode(ViewState.Mode.MANUAL);
        assertEquals("SIMULATION - manual", view.describeShown(null, false, null));
        connected[0] = true;
        assertEquals("ROBOT over Wi-Fi 192.168.4.1 - watching", view.describeShown("Wi-Fi 192.168.4.1", false, null));
        assertEquals("ROBOT over serial ttyUSB0 - controlled from here", view.describeShown("serial ttyUSB0", true, null));
        view.setMode(ViewState.Mode.BLACKBOX);
        assertEquals("RECORDING 00039.hbb", view.describeShown("serial ttyUSB0", true, "00039.hbb"));
        assertEquals("RECORDING - none loaded", view.describeShown(null, false, null));
    }
}
