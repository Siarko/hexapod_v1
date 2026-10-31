package pl.siarko.cli.memtest;

import java.util.ArrayList;
import java.util.List;

/**
 * One memory test: the robot booted fresh into wifiMode, then body runs while every robotState is sampled.
 * pc = the PC's Wi-Fi joins the robot (hotspot) / the robot joins the PC's hotspot (wifi) first - Context.robotIp.
 * margin = harsher than a phone would be: reported, fails the run only with --strict.
 */
record Scenario(String name, String wifiMode, boolean pc, boolean margin, String description, Body body) {

    interface Body {
        void run(Context c) throws MemTestException;
    }

    /** What a scenario's body works with */
    static final class Context {
        final Board board;
        final HeapMonitor monitor;
        /** The robot's IP on the PC's Wi-Fi (the Wi-Fi scenarios; null in the others) */
        String robotIp;
        /** The PC's Wi-Fi (the pc scenarios) */
        WifiHost wifi;
        /** The robot's hotspot (to join it again: rejoin) */
        String apName, apPass;
        private final List<String> failures = new ArrayList<>();

        Context(Board board, HeapMonitor monitor) {
            this.board = board;
            this.monitor = monitor;
        }

        /** Something the scenario did failed (an HTTP error, a WebSocket dropped...): the scenario fails */
        void fail(String why) {
            synchronized (failures) {
                if (failures.size() < 20) {
                    failures.add(why);
                } else if (failures.size() == 20) {
                    failures.add("...");
                }
            }
        }

        List<String> failures() {
            synchronized (failures) {
                return new ArrayList<>(failures);
            }
        }

        void sleep(long ms) {
            Board.sleep(ms);
        }
    }
}
