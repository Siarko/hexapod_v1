package pl.siarko.sketch.io;

/**
 * A line of the log panel (LogControls): the robot's events (its "event" message, a recording's) and the simulator's
 * own (the link). @param wallMs local time it was noted (live), or 0 @param robotMs the robot's millis (-1 none)
 */
public record LogEntry(long wallMs, long robotMs, String text, Level level) {

    public enum Level { INFO, GOOD, WARN, ERROR, MARK }

    /** A robot / recording event as a line (the same words as a recording's - BlackboxFile.Event.describe) */
    public static LogEntry of(BlackboxFile.Event e, long wallMs) {
        return new LogEntry(wallMs, e.ms, e.describe(), levelOf(e));
    }

    /** How serious a robot event is */
    public static Level levelOf(BlackboxFile.Event e) {
        return switch (e.code) {
            case BlackboxFile.EV_RESET, BlackboxFile.EV_CONTROLLER_LOST, BlackboxFile.EV_SERVOS_OFF -> Level.ERROR;
            case BlackboxFile.EV_GAIT_START -> e.a != 0 ? Level.GOOD : Level.ERROR;
            case BlackboxFile.EV_IMU_STATE -> e.a != 0 ? Level.ERROR : Level.GOOD;
            case BlackboxFile.EV_IMU_LEVEL -> e.a != 0 ? Level.GOOD : Level.WARN;
            case BlackboxFile.EV_MODE_REQUEST -> e.b != 0 ? Level.INFO : Level.WARN;
            case BlackboxFile.EV_INVALID_LEGS -> Level.WARN;
            case BlackboxFile.EV_MARK -> Level.MARK;
            case BlackboxFile.EV_HEALTH -> e.b != 0 ? Level.ERROR : Level.GOOD;
            case BlackboxFile.EV_LINK -> e.a == 2 || e.a == 3 || e.a == 5 ? Level.WARN : Level.INFO;
            default -> Level.INFO;
        };
    }

    /** Not worth a line (the remote's clock) */
    public static boolean hidden(BlackboxFile.Event e) {
        return e.code == BlackboxFile.EV_CLOCK;
    }
}
