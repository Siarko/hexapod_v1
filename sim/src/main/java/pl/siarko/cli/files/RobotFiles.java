package pl.siarko.cli.files;

import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/**
 * The robot's SD card: the same operations over Wi-Fi (HttpFiles - the HTTP file API) and the serial port
 * (SerialFiles - the serial link's file messages), firmware web/sdFiles.h behind both. A refusal of the robot
 * ("not found", "being recorded"...) is an IOException with its text.
 */
public interface RobotFiles {

    record Entry(String name, long size, boolean dir) {

        /** [{"name":..,"size":..,"dir":..}] - /api/ls and the serial fileList alike */
        static List<Entry> parse(JSONArray array) {
            List<Entry> entries = new ArrayList<>();
            for (int i = 0; i < array.size(); i++) {
                JSONObject e = array.getJSONObject(i);
                entries.add(new Entry(e.getString("name"), e.getLong("size", 0), e.getBoolean("dir", false)));
            }
            return entries;
        }
    }

    /** Bytes done of total so far */
    interface Progress {
        void update(long done, long total);

        Progress NONE = (done, total) -> { };
    }

    List<Entry> list(String dir) throws IOException;

    byte[] get(String path, Progress progress) throws IOException;

    /** Written to <path>.part and renamed when complete (parent directories created) */
    void put(String path, byte[] data, Progress progress) throws IOException;

    /** A file or an empty directory */
    void remove(String path) throws IOException;

    /** With its parents; ok if it exists */
    void mkdir(String path) throws IOException;

    /** The black box recordings: [{name, size, start, seconds, id, recording}] (/api/blackbox, blackboxList) */
    JSONArray blackboxList() throws IOException;
}
