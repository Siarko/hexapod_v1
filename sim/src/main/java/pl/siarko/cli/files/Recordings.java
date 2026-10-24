package pl.siarko.cli.files;

import pl.siarko.sketch.io.BlackboxFile;
import processing.data.JSONObject;

import java.io.BufferedInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.stream.Stream;

/**
 * Black box recordings on this computer, for `blackbox pull` / `list` - the same rules as firmware/tools/blackbox.py:
 * a recording is known by the random id in its header (a new SD card numbers files from 00001 again), so a copy
 * already here (also below the directory, e.g. an older card's in card1/) is skipped or updated, and a different
 * recording never overwrites a file of the same name (it goes to 00001-1.hbb).
 */
public final class Recordings {

    /** What tells recordings apart: the header and the first record (read this much: the largest record size) */
    private static final int KEY_SIZE = BlackboxFile.HEADER_SIZE + BlackboxFile.RECORD_SIZE;
    /** Header.recordSize (record.h): 80 B before format 4 */
    private static final int HEADER_RECORD_SIZE = 12;
    /** Record type and event code of the remote's clock (record.h) */
    private static final int RECORD_EVENT = 2;

    private Recordings() {
    }

    /**
     * The header's random id (firmware since 2026-10-20); older files: the header without its start time (filled in
     * later) and the session event after it. null if not a black box file or too short to tell (only the header)
     */
    public static Object key(byte[] data) {
        if (data.length < BlackboxFile.HEADER_SIZE || !Arrays.equals(Arrays.copyOf(data, BlackboxFile.MAGIC.length), BlackboxFile.MAGIC)) {
            return null;
        }
        ByteBuffer buffer = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        int size = BlackboxFile.HEADER_SIZE + (buffer.getShort(HEADER_RECORD_SIZE) & 0xFFFF);
        if (data.length < size) {
            return null;
        }
        long id = buffer.getInt(BlackboxFile.HEADER_ID) & 0xFFFFFFFFL;
        if (id != 0) {
            return id;
        }
        byte[] header = Arrays.copyOf(data, size);
        Arrays.fill(header, BlackboxFile.HEADER_START_UNIX_MS, BlackboxFile.HEADER_ID, (byte) 0);
        return ByteBuffer.wrap(header);   // equals / hashCode by content
    }

    private static byte[] head(Path path) throws IOException {
        try (InputStream in = Files.newInputStream(path)) {
            return in.readNBytes(KEY_SIZE);
        }
    }

    /** {key: path} of the .hbb files in directory and below (the first found per key) */
    public static Map<Object, Path> local(Path directory) throws IOException {
        Map<Object, Path> found = new LinkedHashMap<>();
        if (!Files.isDirectory(directory)) {
            return found;
        }
        try (Stream<Path> files = Files.walk(directory)) {
            for (Path p : files.filter(f -> f.toString().endsWith(".hbb") && Files.isRegularFile(f)).sorted().toList()) {
                Object key = key(head(p));
                if (key != null) {
                    found.putIfAbsent(key, p);
                }
            }
        } catch (UncheckedIOException e) {   // an unreadable directory on the way
            throw e.getCause();
        }
        return found;
    }

    /** A local file too short to tell which recording it is (pulled while the robot had written only its header) */
    public static boolean isIncomplete(Path path) throws IOException {
        return Files.isRegularFile(path) && key(head(path)) == null;
    }

    /** The local copy of a listed recording ({name, size, id} of blackboxList): by its id; firmware without ids: the same name and size */
    public static Path localCopy(JSONObject listed, Path directory, Map<Object, Path> local) throws IOException {
        long id = listed.getLong("id", 0);
        if (id != 0) {
            return local.get(id);
        }
        Path same = directory.resolve(listed.getString("name"));
        return Files.isRegularFile(same) && Files.size(same) == listed.getLong("size", 0) ? same : null;
    }

    /** A listed recording's complete copy here (null if none: not here, still being recorded, or it grew since) */
    public static Path completeCopy(JSONObject listed, Path directory, Map<Object, Path> local) throws IOException {
        Path copy = localCopy(listed, directory, local);
        return copy != null && !listed.getBoolean("recording", false) && Files.size(copy) == listed.getLong("size", 0)
                ? copy : null;
    }

    /** Where store() put a recording; renamed: a different recording had its name (it went to name-1...) */
    public record Stored(Path path, boolean renamed) {
    }

    /**
     * A downloaded recording (its name on the card) into directory: over its older copy (the same recording, grown),
     * over a header-only file of that name, else under a free name. local (Recordings.local) gets the new file
     */
    public static Stored store(byte[] data, String name, Path directory, Map<Object, Path> local) throws IOException {
        Files.createDirectories(directory);
        Object key = key(data);
        Path path = key != null ? local.get(key) : null;   // the same recording, grown (or older: no id)
        boolean renamed = false;
        if (path == null && isIncomplete(directory.resolve(name))) {
            path = directory.resolve(name);   // an earlier pull got only its header: replaced
        }
        if (path == null) {
            path = directory.resolve(freeName(directory, name));
            renamed = !path.getFileName().toString().equals(name);
            if (key != null) {
                local.put(key, path);
            }
        }
        Files.write(path, data);
        return new Stored(path, renamed);
    }

    /** name, or name-1, name-2... if taken in directory */
    public static String freeName(Path directory, String name) {
        int dot = name.lastIndexOf('.');
        String stem = dot < 0 ? name : name.substring(0, dot), extension = dot < 0 ? "" : name.substring(dot);
        String candidate = name;
        for (int k = 1; Files.exists(directory.resolve(candidate)); k++) {
            candidate = stem + "-" + k + extension;
        }
        return candidate;
    }

    /**
     * Unix ms of a local recording's start, null if not known: the remote's first clock event (its records read only
     * up to it - no ticks decoded), else the header's start time
     */
    public static Long startOf(Path path) {
        if (path == null) {
            return null;
        }
        try (InputStream in = new BufferedInputStream(Files.newInputStream(path))) {
            ByteBuffer header = ByteBuffer.wrap(in.readNBytes(BlackboxFile.HEADER_SIZE)).order(ByteOrder.LITTLE_ENDIAN);
            if (header.limit() < BlackboxFile.HEADER_SIZE) {
                return null;
            }
            long startMs = header.getInt(BlackboxFile.HEADER_START_MS) & 0xFFFFFFFFL;
            long startUnixMs = header.getLong(BlackboxFile.HEADER_START_UNIX_MS);
            byte[] record = new byte[BlackboxFile.RECORD_SIZE];
            while (in.readNBytes(record, 0, record.length) == record.length) {
                ByteBuffer r = ByteBuffer.wrap(record).order(ByteOrder.LITTLE_ENDIAN);
                if ((r.get(0) & 0xFF) == RECORD_EVENT && (r.get(1) & 0xFF) == BlackboxFile.EV_CLOCK) {
                    long ms = r.getInt(4) & 0xFFFFFFFFL;
                    long clock = (((long) r.getInt(8)) << 32 | (r.getInt(12) & 0xFFFFFFFFL)) - ms;
                    return clock + startMs;
                }
            }
            return startUnixMs != 0 ? startUnixMs : null;
        } catch (IOException e) {
            return null;
        }
    }
}
