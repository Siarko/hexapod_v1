package pl.siarko.cli.memtest;

import processing.data.JSONArray;
import processing.data.JSONObject;

import java.util.Set;
import java.util.TreeSet;
import java.util.function.Consumer;

/**
 * Every robotState during a scenario (every 200 ms over serial): the 8-bit heap's free / largest block / minimum
 * since boot, failed allocations, overruns, problems raised, restarts (the uptime going back).
 */
final class HeapMonitor implements Consumer<JSONObject> {

    /** What a scenario's window saw */
    record Summary(int samples, int minFreeKb, int minBlockKb, int lastFreeKb, int watermarkKb, int fails, int failMax,
                   int overruns, int restarts, Set<String> problems, int[] minStackB) {
        /** The watched tasks, in robotState stackFreeB's order */
        static final String[] TASKS = {"loop", "web", "blackbox", "asyncTcp", "imu"};
        /** A scenario whose setup failed: nothing measured */
        static final Summary EMPTY = new Summary(0, 0, 0, 0, 0, 0, 0, 0, 0, new TreeSet<>(), new int[]{-1, -1, -1, -1, -1});
    }

    private int samples, minFree, minBlock, lastFree, watermark, fails, failMax, restarts;
    private int firstOverruns = -1, lastOverruns;
    private long lastUptime = -1;
    private final Set<String> problems = new TreeSet<>();
    private final int[] minStack = new int[HeapMonitor.Summary.TASKS.length];
    private boolean running;

    synchronized void start() {
        samples = 0;
        minFree = minBlock = watermark = Integer.MAX_VALUE;
        lastFree = 0;
        fails = failMax = restarts = 0;
        firstOverruns = -1;
        lastOverruns = 0;
        lastUptime = -1;
        problems.clear();
        java.util.Arrays.fill(minStack, -1);
        running = true;
    }

    @Override
    public synchronized void accept(JSONObject message) {
        if (!running || !message.getString("type", "").equals("robotState")) {
            return;
        }
        JSONObject d = message.getJSONObject("data");
        if (d == null || !d.hasKey("heap8Kb")) {
            return;
        }
        samples++;
        lastFree = d.getInt("heap8Kb");
        minFree = Math.min(minFree, lastFree);
        int block = d.getInt("heapLargestKb", 0);
        if (block > 0) {   // 0 = not measured yet (the board measures it once a second)
            minBlock = Math.min(minBlock, block);
        }
        watermark = Math.min(watermark, d.getInt("heapMinKb", Integer.MAX_VALUE));
        fails = Math.max(fails, d.getInt("heapFails", 0));
        failMax = Math.max(failMax, d.getInt("heapFailMax", 0));
        int overruns = d.getInt("overruns", 0);
        if (firstOverruns < 0) {
            firstOverruns = overruns;
        }
        lastOverruns = overruns;
        long uptime = d.getLong("uptimeS", 0);
        if (lastUptime >= 0 && uptime < lastUptime) {
            restarts++;
            firstOverruns = overruns;   // counted again from the new boot
        }
        lastUptime = uptime;
        JSONArray stacks = d.getJSONArray("stackFreeB");
        for (int i = 0; stacks != null && i < Math.min(stacks.size(), minStack.length); i++) {
            int free = stacks.getInt(i);
            if (free >= 0 && (minStack[i] < 0 || free < minStack[i])) {
                minStack[i] = free;
            }
        }
        JSONArray p = d.getJSONArray("problems");
        for (int i = 0; p != null && i < p.size(); i++) {
            problems.add(p.getString(i));
        }
    }

    synchronized Summary stop() {
        running = false;
        boolean any = samples > 0;
        return new Summary(samples, any ? minFree : 0, minBlock == Integer.MAX_VALUE ? 0 : minBlock, lastFree, any ? watermark : 0, fails, failMax,
                firstOverruns < 0 ? 0 : lastOverruns - firstOverruns, restarts, new TreeSet<>(problems), minStack.clone());
    }

    /** Free now (the last sample) - the scenarios' own checks */
    synchronized int lastFreeKb() {
        return lastFree;
    }
}
