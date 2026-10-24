package pl.siarko.cli.files;

import pl.siarko.sketch.io.BlackboxFile;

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
