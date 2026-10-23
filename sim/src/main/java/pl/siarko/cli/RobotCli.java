package pl.siarko.cli;

import processing.data.JSONObject;

import java.io.PrintStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The robot from the command line (docs/simulator.md "Robot CLI"; launcher: sim/tools/robot.py): connects through the
 * simulator's connection code, runs one command, waits for its answer and exits - 0 done, 1 refused / failed,
 * 2 no connection. No Processing window.
 */
public class RobotCli {

    static final String USAGE = """
            sim/tools/robot.py [--wifi [HOST]] [--keep] COMMAND [ARGS]

            Link: the USB serial port (default; the highest control priority) or --wifi (the robot's WebSocket,
            HOST default 192.168.4.1; the simulator's priority). The serial port is free only while the GUI
            simulator is not connected over it.

            Robot:
              state                     the robot's state (robotState JSON: mode, posture, battery, controller...)
              mode walk|manual|menu     switch the robot (takes the control token; menu = like holding PRESS:
                                        servo commands stop, the servos keep their position)
              take | free               take / give up the control token
              mark [TEXT]               a mark in the black box recording
              reset                     restart the board (the robot only accepts it in the menu)
              watch [SECONDS]           state changes and the robot's log until Ctrl+C / SECONDS
              send JSON [SECONDS]       a raw message; prints what comes back for SECONDS (default 1)
            A command that took the token gives it up before exiting, unless --keep (a serial client never
            disconnects - the phone would stay locked out).
            """;

    /** The commands' output; System.out goes to stderr (the connection code prints what it does there) */
    static final PrintStream OUT = System.out;

    public static void main(String[] args) {
        System.setOut(System.err);
        System.exit(run(args));
    }

    static int run(String[] args) {
        List<String> rest = new ArrayList<>(List.of(args));
        String host = null;
        boolean keep = false;
        for (int i = 0; i < rest.size(); ) {
            String a = rest.get(i);
            if (a.equals("--wifi")) {
                rest.remove(i);
                host = i < rest.size() && !rest.get(i).startsWith("-") && rest.get(i).contains(".") ? rest.remove(i) : "192.168.4.1";
            } else if (a.equals("--keep")) {
                rest.remove(i);
                keep = true;
            } else if (a.equals("-h") || a.equals("--help")) {
                OUT.print(USAGE);
                return 0;
            } else {
                i++;
            }
        }
        if (rest.isEmpty()) {
            System.err.print(USAGE);
            return 1;
        }
        String command = rest.remove(0);
        try (RobotSession session = new RobotSession(host)) {
            session.open();
            new RobotCommands(session, keep).run(command, rest);
            return 0;
        } catch (CliException e) {
            System.err.println(e.getMessage());
            return e.getExitCode();
        }
    }

    /** "walk h80 7.42V" - one line about a robotState */
    static String describe(JSONObject s) {
        StringBuilder sb = new StringBuilder(s.getString("mode", "?"));
        if (s.hasKey("posture")) {
            sb.append(' ').append(s.getString("posture")).append(" h").append(Math.round(s.getFloat("height", 0)));
        }
        sb.append(s.isNull("battery") ? " battery -" : String.format(Locale.ROOT, " %.2fV", s.getFloat("battery", 0)));
        sb.append(" | controller ").append(s.getString("controller", "?"));
        if (s.hasKey("blackbox")) {
            JSONObject b = s.getJSONObject("blackbox");
            sb.append(" | black box ").append(b.getString("state", "?"));
            if (b.getString("state", "").equals("recording")) {
                sb.append(String.format(Locale.ROOT, " %05d.hbb %d KB", b.getInt("file", 0), b.getInt("kb", 0)));
            }
        }
        return sb.toString();
    }
}
