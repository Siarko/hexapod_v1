package pl.siarko.cli;

import pl.siarko.cli.files.FileCommands;
import pl.siarko.cli.files.HttpFiles;
import pl.siarko.cli.files.SerialFiles;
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
            sim/tools/robot.py [--wifi [IP] | --wifi=HOST] [--keep] COMMAND [ARGS]   (options also after it)

            Link: the USB serial port (default; the highest control priority) or --wifi (the robot's WebSocket /
            HTTP, default 192.168.4.1; the simulator's priority). The serial port is free only while the GUI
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
              limits [FILE]             the servo travel the robot plans with (servoLimits JSON) - for
                                        tools/gaitrun.py --limits FILE
              screen [PNG]              what the OLED shows (on the terminal; PNG: a 4x picture)
              ui                        the OLED's screen as text: title, rows (the selected one marked), toast
              memreport                 what each step of the robot's start took from the heap
              settings [--show]         the robot's settings (Wi-Fi, battery, display) and its link; --show:
                                        the passwords (takes the control token)
              settings set KEY=VALUE... change them (keys as listed; takes the token; the robot in the menu or
                                        lying in walk mode; a Wi-Fi key restarts its Wi-Fi)
              settings scan             the Wi-Fi networks around the robot (~8 s)
              settings export NAME      the configuration to the SD card: /config/NAME.json (the settings with
                                        the passwords, the servo offsets, the pads' buttons)
              settings import NAME      that file back (edit it here: get / put; offsets / pads: the menu only)
              settings exports          the exports on the card
              press BUTTON... [--screen [PNG]] [--ui]
                                        the on-board joystick: up down left right press longPress (takes the
                                        control token); --screen / --ui: the OLED after the presses
            Memory tests (the board on USB, the servo battery unplugged; docs/simulator.md Memory tests):
              memtest list              the scenarios
              memtest run [NAME...|all] [--strict] [--keep-going] [--repeat N]
                                        each: the board restarted into its Wi-Fi mode, the scenario run, every
                                        robotState's heap judged (sim/memtest/limits.json); results in
                                        sim/memtest/results; the robot's settings put back at the end
            A command that took the token gives it up before exiting, unless --keep (a serial client never
            disconnects - the phone would stay locked out).

            SD card (the same over both links; -h: sizes in KB / MB):
              ls [DIR] [-h]             a directory (default /)
              tree [DIR] [-h]           everything below DIR
              get REMOTE [LOCAL]        download a file (default: its name, here)
              put LOCAL [REMOTE]        upload a file (default /<its name>; parents created; .part + rename)
              rm REMOTE                 a file or an empty directory
              mkdir REMOTE              with its parents
              push LOCAL_DIR [REMOTE]   upload a directory tree (e.g. push firmware/sdcard = the web app)
              pull [REMOTE] [LOCAL_DIR] download a tree (default / -> ./sdcard)
              blackbox list [-h]        the recordings: start, length, size
              blackbox pull [DIR]       download them (default firmware/blackbox; a recording already here
                                        is skipped, a different one with a taken name -> 00001-1.hbb)
            The file being recorded can't be written or removed. Over serial ~14 KB/s up, ~65 KB/s down;
            over Wi-Fi ~180 KB/s.
            """;

    private static final String DEFAULT_HOST = "192.168.4.1";
    private static final java.util.regex.Pattern IPV4 = java.util.regex.Pattern.compile("\\d{1,3}(\\.\\d{1,3}){3}");

    /** The commands' output; System.out goes to stderr (the connection code prints what it does there) */
    static final PrintStream OUT = System.out;

    public static void main(String[] args) {
        System.setOut(System.err);
        System.exit(run(args));
    }

    static int run(String[] args) {
        List<String> rest = new ArrayList<>();
        String host = null;
        boolean keep = false;
        // --wifi / --keep anywhere; -h before the command = help, after a file command = sizes in KB / MB
        for (int i = 0; i < args.length; i++) {
            String a = args[i];
            if (a.equals("--wifi")) {
                host = i + 1 < args.length && IPV4.matcher(args[i + 1]).matches() ? args[++i] : DEFAULT_HOST;
            } else if (a.startsWith("--wifi=")) {
                host = a.substring(7);
            } else if (a.equals("--keep")) {
                keep = true;
            } else if (a.equals("--help") || a.equals("-h") && (rest.isEmpty() || !FileCommands.COMMANDS.contains(rest.get(0)))) {
                OUT.print(USAGE);
                return 0;
            } else if (a.equals("--show") && !rest.isEmpty() && rest.get(0).equals("settings")) {
                rest.add(a);   // settings' own option
            } else if ((a.equals("--screen") || a.equals("--ui")) && !rest.isEmpty() && rest.get(0).equals("press")) {
                rest.add(a);   // press's own option
            } else if (a.startsWith("--") && !rest.isEmpty() && rest.get(0).equals("memtest")) {
                rest.add(a);   // memtest's own options
            } else if (a.startsWith("--")) {
                System.err.println("unknown option " + a);
                return 1;
            } else {
                rest.add(a);
            }
        }
        if (rest.isEmpty()) {
            System.err.print(USAGE);
            return 1;
        }
        String command = rest.remove(0);
        try {
            if (FileCommands.COMMANDS.contains(command) && host != null) {
                // over Wi-Fi the HTTP file API - no WebSocket needed
                new FileCommands(new HttpFiles(host), OUT).run(command, rest);
                return 0;
            }
            try (RobotSession session = new RobotSession(host)) {
                session.open();
                if (FileCommands.COMMANDS.contains(command)) {
                    new FileCommands(new SerialFiles(session), OUT).run(command, rest);
                } else if (command.equals("memtest")) {
                    new pl.siarko.cli.memtest.MemTest(session, OUT).run(rest);
                } else {
                    new RobotCommands(session, keep).run(command, rest);
                }
                return 0;
            }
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
