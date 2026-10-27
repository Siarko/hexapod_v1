package pl.siarko.sketch.io;

import org.junit.jupiter.api.Test;
import pl.siarko.robot.gait.GaitPlanner;

import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.jupiter.api.Assertions.*;

/**
 * The numbers the black box stores - modes, postures, event codes, tick flags - are defined in the firmware and copied
 * into the simulator's BlackboxFile and tools/blackbox.py (cleanup X-ENUMS): read from the firmware sources here, every
 * copy must agree, value for value.
 */
class EnumParityTest {

    private static final Path FIRMWARE = Path.of("..", "firmware");

    private static String read(String path) throws IOException {
        return Files.readString(FIRMWARE.resolve(path));
    }

    /** `enum NAME ... { A = 0, B = 1, ... }` -> name -> value (explicit values required) */
    private static Map<String, Integer> cEnum(String source, String name) {
        Matcher m = Pattern.compile("enum\\s+" + name + "\\b[^{]*\\{([^}]*)}").matcher(source);
        assertTrue(m.find(), "enum " + name);
        Map<String, Integer> values = new LinkedHashMap<>();
        Matcher e = Pattern.compile("(\\w+)\\s*=\\s*(\\d+)").matcher(m.group(1).replaceAll("//[^\\n]*", ""));
        while (e.find()) {
            values.put(e.group(1), Integer.parseInt(e.group(2)));
        }
        return values;
    }

    /** `case PREFIX::A: return "a";` -> A -> a */
    private static Map<String, String> cNames(String source, String prefix) {
        Map<String, String> names = new LinkedHashMap<>();
        Matcher m = Pattern.compile("case\\s+" + Pattern.quote(prefix) + "(\\w+):\\s*return\\s*\"(\\w+)\"").matcher(source);
        while (m.find()) {
            names.put(m.group(1), m.group(2));
        }
        return names;
    }

    /** `NAME = ["a", "b"]` in Python */
    private static List<String> pyList(String source, String name) {
        Matcher m = Pattern.compile("^" + name + "\\s*=\\s*\\[([^]]*)]", Pattern.MULTILINE).matcher(source);
        assertTrue(m.find(), name);
        List<String> items = new ArrayList<>();
        Matcher s = Pattern.compile("\"([^\"]*)\"").matcher(m.group(1));
        while (s.find()) {
            items.add(s.group(1));
        }
        return items;
    }

    /** By value: the C++ enum's names through the name function */
    private static String[] byValue(Map<String, Integer> values, Map<String, String> names) {
        String[] out = new String[values.size()];
        values.forEach((k, v) -> {
            assertTrue(v < out.length, k + " = " + v + ": the values must run 0..n-1");
            assertNotNull(names.get(k), "no name for " + k);
            out[v] = names.get(k);
        });
        return out;
    }

    @Test
    void modes() throws IOException {
        String[] firmware = byValue(cEnum(read("src/diagnostics/boardMode.h"), "Mode"),
                cNames(read("src/control/robotState.h"), "BoardMode::"));
        assertArrayEquals(firmware, BlackboxFile.MODES);
        assertEquals(List.of(firmware), pyList(read("tools/blackbox.py"), "MODES"));
        assertEquals("walk", BlackboxFile.MODES[BlackboxFile.MODE_WALK]);
        assertEquals("manual", BlackboxFile.MODES[BlackboxFile.MODE_MANUAL]);
    }

    /** EV_LINK's a (Blackbox::LinkEvent, 1..n): a name for each value, the same in Java and Python, nothing past them */
    @Test
    void linkEvents() throws IOException {
        Map<String, Integer> values = cEnum(read("src/blackbox/record.h"), "LinkEvent");
        int max = values.values().stream().mapToInt(Integer::intValue).max().orElseThrow();
        assertEquals(max + 1, BlackboxFile.LINK_EVENTS.length, "BlackboxFile.LINK_EVENTS: one per LinkEvent value");
        values.forEach((k, v) -> assertFalse(BlackboxFile.LINK_EVENTS[v].isEmpty(), "no name for " + k));
        assertEquals(List.of(BlackboxFile.LINK_EVENTS), pyList(read("tools/blackbox.py"), "LINK_EVENTS"));
    }

    /** EV_HEALTH's a / robotState problems (diagnostics/health.h CODES, by Problem): the same names, in order */
    @Test
    void healthProblems() throws IOException {
        Matcher m = Pattern.compile("CODES\\[PROBLEM_COUNT]\\s*=\\s*\\{([^}]*)}").matcher(read("src/diagnostics/health.h"));
        assertTrue(m.find(), "Health::code CODES");
        List<String> firmware = new ArrayList<>();
        Matcher s = Pattern.compile("\"([^\"]*)\"").matcher(m.group(1));
        while (s.find()) {
            firmware.add(s.group(1));
        }
        assertEquals(firmware, List.of(BlackboxFile.HEALTH_PROBLEMS));
        assertEquals(firmware, pyList(read("tools/blackbox.py"), "HEALTH_PROBLEMS"));
        for (String code : firmware) {
            assertNotEquals(code, pl.siarko.sketch.ui.stats.StatsSources.problemText(code), "readable: " + code);
        }
    }

    @Test
    void postures() throws IOException {
        Map<String, Integer> values = cEnum(read("src/gait/gaitTypes.h"), "Posture");
        String[] firmware = byValue(values, cNames(read("src/control/robotState.h"), "Gait::GaitPlanner::"));
        assertArrayEquals(firmware, BlackboxFile.POSTURES);
        assertEquals(List.of(firmware), pyList(read("tools/blackbox.py"), "POSTURES"));
        // the Java planner's enum: the same names in the same order (its ordinal is what the simulator records)
        for (GaitPlanner.Posture p : GaitPlanner.Posture.values()) {
            assertEquals(values.get(p.name()), p.ordinal(), p.name());
        }
        assertEquals(values.size(), GaitPlanner.Posture.values().length);
    }

    @Test
    void eventCodesAndFlags() throws IOException, IllegalAccessException {
        String record = read("src/blackbox/record.h");
        Map<String, Integer> events = cEnum(record, "EventCode");
        Map<String, Integer> java = new TreeMap<>();
        for (Field f : BlackboxFile.class.getFields()) {
            if (Modifier.isStatic(f.getModifiers()) && f.getName().startsWith("EV_") && f.getType() == int.class) {
                java.put(f.getName(), f.getInt(null));
            }
        }
        assertEquals(new TreeMap<>(events), java, "BlackboxFile.EV_* vs record.h EventCode");
        // tools/blackbox.py EVENTS = {1: "session", ...}: the same codes
        Matcher m = Pattern.compile("^EVENTS\\s*=\\s*\\{([^}]*)}", Pattern.MULTILINE).matcher(read("tools/blackbox.py"));
        assertTrue(m.find());
        TreeSet<Integer> python = new TreeSet<>();
        Matcher k = Pattern.compile("(\\d+)\\s*:").matcher(m.group(1));
        while (k.find()) {
            python.add(Integer.parseInt(k.group(1)));
        }
        assertEquals(new TreeSet<>(events.values()), python, "tools/blackbox.py EVENTS");

        TreeSet<Integer> flags = new TreeSet<>(cEnum(record, "TickFlag").values());
        TreeSet<Integer> javaFlags = new TreeSet<>();
        for (Field f : BlackboxFile.class.getFields()) {
            if (Modifier.isStatic(f.getModifiers()) && f.getName().startsWith("FLAG_") && f.getType() == int.class) {
                javaFlags.add(f.getInt(null));
            }
        }
        assertEquals(flags, javaFlags, "BlackboxFile.FLAG_* vs record.h TickFlag");

        TreeSet<Integer> flags2 = new TreeSet<>(cEnum(record, "TickFlag2").values());
        TreeSet<Integer> javaFlags2 = new TreeSet<>();
        for (Field f : BlackboxFile.class.getFields()) {
            if (Modifier.isStatic(f.getModifiers()) && f.getName().startsWith("FLAG2_") && f.getType() == int.class) {
                javaFlags2.add(f.getInt(null));
            }
        }
        assertEquals(flags2, javaFlags2, "BlackboxFile.FLAG2_* vs record.h TickFlag2");
        Matcher p2 = Pattern.compile("^FLAGS2\\s*=\\s*\\{([^}]*)}", Pattern.MULTILINE).matcher(read("tools/blackbox.py"));
        assertTrue(p2.find());
        TreeSet<Integer> pythonFlags2 = new TreeSet<>();
        Matcher k2 = Pattern.compile("(\\d+)\\s*:").matcher(p2.group(1));
        while (k2.find()) {
            pythonFlags2.add(Integer.parseInt(k2.group(1)));
        }
        assertEquals(flags2, pythonFlags2, "tools/blackbox.py FLAGS2");
    }

    /** The settings' keys (firmware settings/settings.h Settings::spec, in order) = RobotSettings.Field, with the secrets */
    @Test
    void settingsKeys() throws IOException {
        Matcher m = Pattern.compile("\\{\"(\\w+)\",\\s*(?:U8|U16|TEXT),[^}]*?(true|false)}").matcher(read("src/settings/settings.h"));
        List<String> firmware = new ArrayList<>();
        while (m.find()) {
            firmware.add(m.group(1) + (m.group(2).equals("true") ? " secret" : ""));
        }
        List<String> java = new ArrayList<>();
        for (RobotSettings.Field f : RobotSettings.Field.values()) {
            java.add(f.key + (f.secret ? " secret" : ""));
        }
        assertEquals(firmware, java);
    }
}
