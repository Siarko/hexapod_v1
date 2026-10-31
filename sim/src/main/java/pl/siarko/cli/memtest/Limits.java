package pl.siarko.cli.memtest;

import processing.data.JSONObject;

import java.io.File;
import java.util.List;

/**
 * The pass limits (sim/memtest/limits.json): {"default": {...}, "scenarios": {"name": {...}}} - minFreeKb / minBlockKb
 * (the 8-bit heap sampled every robotState; the defaults = the firmware's own lowMemory: 12 / 6 KB), maxOverruns. A
 * scenario's own entry overrides the default per key.
 */
final class Limits {
    static final int DEFAULT_MIN_FREE_KB = 12, DEFAULT_MIN_BLOCK_KB = 6, DEFAULT_MAX_OVERRUNS = 10;
    /** A task's stack never this close to its end, bytes (the stacks were cut to what they use: 2026-10-31) */
    static final int DEFAULT_MIN_STACK_B = 1024;
    /** Problems that fail a scenario (the others are only reported; "restarted" follows the test's own restart) */
    static final List<String> FATAL_PROBLEMS = List.of("lowMemory", "wifiStarved");

    private final JSONObject json;

    private Limits(JSONObject json) {
        this.json = json;
    }

    static Limits load(File file) {
        if (file != null && file.isFile()) {
            JSONObject j = processing.data.JSONObject.parse(readText(file));
            if (j != null) {
                return new Limits(j);
            }
        }
        return new Limits(new JSONObject());
    }

    static Limits of(JSONObject json) {
        return new Limits(json);
    }

    int minFreeKb(String scenario) {
        return get(scenario, "minFreeKb", DEFAULT_MIN_FREE_KB);
    }

    int minBlockKb(String scenario) {
        return get(scenario, "minBlockKb", DEFAULT_MIN_BLOCK_KB);
    }

    int minStackB(String scenario) {
        return get(scenario, "minStackB", DEFAULT_MIN_STACK_B);
    }

    int maxOverruns(String scenario) {
        return get(scenario, "maxOverruns", DEFAULT_MAX_OVERRUNS);
    }

    private int get(String scenario, String key, int fallback) {
        JSONObject scenarios = json.getJSONObject("scenarios");
        if (scenarios != null && scenarios.hasKey(scenario) && scenarios.getJSONObject(scenario).hasKey(key)) {
            return scenarios.getJSONObject(scenario).getInt(key);
        }
        JSONObject d = json.getJSONObject("default");
        return d != null && d.hasKey(key) ? d.getInt(key) : fallback;
    }

    /** Why a scenario failed (empty: it passed) */
    List<String> judge(String scenario, HeapMonitor.Summary s, List<String> clientFailures) {
        List<String> why = new java.util.ArrayList<>(clientFailures);
        if (s.samples() == 0) {
            why.add("no robotState with the memory fields (firmware before 2026-10-31?)");
            return why;
        }
        if (s.restarts() > 0) {
            why.add("the board restarted " + s.restarts() + "x");
        }
        if (s.fails() > 0) {
            why.add(s.fails() + " failed allocations (the biggest " + s.failMax() + " B)");
        }
        if (s.minFreeKb() < minFreeKb(scenario)) {
            why.add("free heap " + s.minFreeKb() + " KB < " + minFreeKb(scenario));
        }
        if (s.minBlockKb() < minBlockKb(scenario)) {
            why.add("largest block " + s.minBlockKb() + " KB < " + minBlockKb(scenario));
        }
        for (String p : s.problems()) {
            if (FATAL_PROBLEMS.contains(p)) {
                why.add("problem " + p);
            }
        }
        for (int i = 0; s.minStackB() != null && i < s.minStackB().length; i++) {
            if (s.minStackB()[i] >= 0 && s.minStackB()[i] < minStackB(scenario)) {
                why.add(HeapMonitor.Summary.TASKS[i] + " stack: " + s.minStackB()[i] + " B left < " + minStackB(scenario));
            }
        }
        if (s.overruns() > maxOverruns(scenario)) {
            why.add(s.overruns() + " loop overruns > " + maxOverruns(scenario));
        }
        return why;
    }

    static String readText(File f) {
        try {
            return java.nio.file.Files.readString(f.toPath());
        } catch (java.io.IOException e) {
            return "";
        }
    }
}
