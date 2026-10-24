package pl.siarko.sketch.io;

import pl.siarko.cli.files.Recordings;
import pl.siarko.cli.files.RobotFiles;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.IOException;
import java.nio.file.Path;
import java.time.Instant;
import java.time.ZoneId;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * The robot's black box recordings for the replay panel: the complete ones (not the one being recorded - user,
 * 2026-10-24) listed, and one downloaded into the local directory by the same rules as `robot.py blackbox pull`
 * (Recordings: a copy already here is used, a different recording of the same name goes to name-1).
 */
public final class RobotRecordings {

    /** One recording on the robot; local: its complete copy here, null if it has to be downloaded */
    public record Item(String name, String label, JSONObject listed, Path local) {
    }

    private static final DateTimeFormatter DATE = DateTimeFormatter.ofPattern("MM-dd HH:mm").withZone(ZoneId.systemDefault());

    private RobotRecordings() {
    }

    /** The complete recordings on the robot, the newest (the highest number) first */
    public static List<Item> list(RobotFiles files, Path directory) throws IOException {
        JSONArray array = files.blackboxList();
        Map<Object, Path> local = Recordings.local(directory);
        List<Item> items = new ArrayList<>();
        for (int i = 0; i < array.size(); i++) {
            JSONObject r = array.getJSONObject(i);
            if (r.getBoolean("recording", false)) {
                continue;
            }
            Path copy = Recordings.completeCopy(r, directory, local);
            items.add(new Item(r.getString("name"), label(r, directory, local, copy != null), r, copy));
        }
        items.sort(Comparator.comparing(Item::name).reversed());
        return items;
    }

    /** "00038  10-24 12:31  3:20  2.6 MB  here" */
    private static String label(JSONObject r, Path directory, Map<Object, Path> local, boolean here) throws IOException {
        long start = r.getLong("start", 0);
        if (start == 0) {   // the robot's clock was not set: the local copy may know it
            Long fromCopy = Recordings.startOf(Recordings.localCopy(r, directory, local));
            start = fromCopy == null ? 0 : fromCopy;
        }
        int seconds = (int) r.getFloat("seconds", 0);
        String name = r.getString("name").replaceFirst("\\.hbb$", "");
        return String.format(Locale.ROOT, "%s  %s  %d:%02d  %.1f MB%s", name,
                start != 0 ? DATE.format(Instant.ofEpochMilli(start)) : "-", seconds / 60, seconds % 60,
                r.getLong("size", 0) / 1e6, here ? "  here" : "");
    }

    /** The item's local copy: the one already here, or downloaded now */
    public static Path fetch(RobotFiles files, Item item, Path directory, RobotFiles.Progress progress) throws IOException {
        if (item.local() != null) {
            return item.local();
        }
        byte[] data = files.get("/blackbox/" + item.name(), progress);
        return Recordings.store(data, item.name(), directory, Recordings.local(directory)).path();
    }
}
