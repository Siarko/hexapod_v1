package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
import processing.data.JSONObject;

import static org.junit.jupiter.api.Assertions.*;

/** The log panel's lines: the robot's event message in the black box's words, the levels, the link's own notes */
class LogEntryTest {

    @Test
    void anEventMessageBecomesALine() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse("{\"type\":\"event\",\"data\":{\"ms\":5000,\"code\":10,\"a\":1,\"b\":0,\"text\":\"\"}}"));
        LogEntry e = link.pollLog();
        assertNotNull(e);
        assertEquals(5000, e.robotMs());
        assertEquals(LogEntry.Level.ERROR, e.level());   // the controller lost
        assertFalse(e.text().isEmpty());
        assertNull(link.pollLog());
    }

    @Test
    void theRemotesClockIsNotALine() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse("{\"type\":\"event\",\"data\":{\"ms\":1,\"code\":5,\"a\":0,\"b\":0,\"text\":\"\"}}"));
        assertNull(link.pollLog());
    }

    @Test
    void levels() {
        BlackboxFile.Event e = new BlackboxFile.Event();
        e.code = BlackboxFile.EV_MARK;
        assertEquals(LogEntry.Level.MARK, LogEntry.levelOf(e));
        e.code = BlackboxFile.EV_IMU_LEVEL;
        e.a = 0;
        assertEquals(LogEntry.Level.WARN, LogEntry.levelOf(e));
        e.a = 1;
        assertEquals(LogEntry.Level.GOOD, LogEntry.levelOf(e));
        e.code = BlackboxFile.EV_MODE_REQUEST;
        e.b = 0;
        assertEquals(LogEntry.Level.WARN, LogEntry.levelOf(e));   // refused
    }

    @Test
    void theControlChangesAreNoted() {
        RobotLink link = new RobotLink(new ConnectionManager());
        link.handle(JSONObject.parse("{\"type\":\"tokenInfo\",\"data\":{\"token\":1}}"));
        assertEquals("control: this simulator", link.pollLog().text());
        link.handle(JSONObject.parse("{\"type\":\"tokenInfo\",\"data\":{\"token\":1}}"));
        assertNull(link.pollLog());   // no change, no line
    }
}
