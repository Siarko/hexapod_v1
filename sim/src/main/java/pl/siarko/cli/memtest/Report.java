package pl.siarko.cli.memtest;

import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.File;
import java.io.PrintStream;
import java.util.List;
import java.util.Locale;

/**
 * The run's results: a table on the terminal, the JSON in sim/memtest/results/<date>-<git>.json, each scenario
 * compared with its result in the newest earlier file.
 */
final class Report {

    record Result(Scenario scenario, HeapMonitor.Summary summary, List<String> why, long durationMs) {
        boolean passed() {
            return why.isEmpty();
        }
    }

    private Report() {}

    static JSONObject toJson(List<Result> results, String git) {
        JSONObject root = new JSONObject();
        root.setString("date", java.time.LocalDateTime.now().withNano(0).toString());
        root.setString("git", git);
        JSONArray list = new JSONArray();
        for (Result r : results) {
            JSONObject o = new JSONObject();
            HeapMonitor.Summary s = r.summary();
            o.setString("name", r.scenario().name());
            o.setString("wifiMode", r.scenario().wifiMode());
            o.setBoolean("margin", r.scenario().margin());
            o.setBoolean("passed", r.passed());
            o.setInt("minFreeKb", s.minFreeKb());
            o.setInt("minBlockKb", s.minBlockKb());
            o.setInt("lastFreeKb", s.lastFreeKb());
            o.setInt("watermarkKb", s.watermarkKb());
            o.setInt("fails", s.fails());
            o.setInt("failMax", s.failMax());
            o.setInt("overruns", s.overruns());
            o.setInt("restarts", s.restarts());
            o.setInt("samples", s.samples());
            JSONObject stacks = new JSONObject();
            for (int i = 0; s.minStackB() != null && i < s.minStackB().length; i++) {
                stacks.setInt(HeapMonitor.Summary.TASKS[i], s.minStackB()[i]);
            }
            o.setJSONObject("minStackB", stacks);
            o.setInt("seconds", (int) (r.durationMs() / 1000));
            JSONArray problems = new JSONArray();
            s.problems().forEach(problems::append);
            o.setJSONArray("problems", problems);
            JSONArray why = new JSONArray();
            r.why().forEach(why::append);
            o.setJSONArray("why", why);
            list.append(o);
        }
        root.setJSONArray("results", list);
        return root;
    }

    /** The newest results file before this run, null = none */
    static JSONObject previous(File dir) {
        File[] files = dir.listFiles((d, n) -> n.endsWith(".json"));
        if (files == null || files.length == 0) {
            return null;
        }
        java.util.Arrays.sort(files);
        return JSONObject.parse(Limits.readText(files[files.length - 1]));
    }

    static void print(List<Result> results, JSONObject previous, boolean strict, PrintStream out) {
        out.println();
        out.printf("%-16s %-9s %6s %6s %6s %5s %4s  %s%n", "scenario", "mode", "free", "block", "boot", "fails", "ovr",
                "result");
        for (Result r : results) {
            HeapMonitor.Summary s = r.summary();
            String verdict = r.passed() ? "ok" : r.scenario().margin() && !strict ? "MARGIN" : "FAIL";
            out.printf(Locale.ROOT, "%-16s %-9s %6s %6s %6s %5d %4d  %s%s%n", r.scenario().name(), r.scenario().wifiMode(),
                    s.minFreeKb() + delta(previous, r.scenario().name(), "minFreeKb", s.minFreeKb()),
                    s.minBlockKb() + delta(previous, r.scenario().name(), "minBlockKb", s.minBlockKb()),
                    s.watermarkKb(), s.fails(), s.overruns(), verdict,
                    r.passed() ? "" : " - " + String.join("; ", r.why()));
        }
        out.println("free / block: the least seen (KB, every robotState), the change against the last run in ( );"
                + " boot: the least since the scenario's restart (KB); ovr: loop overruns");
    }

    /** "(-3)" against the previous run's value, "" when equal / unknown */
    private static String delta(JSONObject previous, String name, String key, int now) {
        if (previous == null) {
            return "";
        }
        JSONArray list = previous.getJSONArray("results");
        for (int i = 0; list != null && i < list.size(); i++) {
            JSONObject o = list.getJSONObject(i);
            if (o.getString("name", "").equals(name) && o.hasKey(key)) {
                int d = now - o.getInt(key);
                return d == 0 ? "" : String.format(Locale.ROOT, "(%+d)", d);
            }
        }
        return "";
    }
}
