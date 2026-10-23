package pl.siarko.cli.files;

import pl.siarko.sketch.io.BlackboxFile;

import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.stream.Stream;

/**
 * Black box recordings on this computer, for `blackbox pull` - the same rules as firmware/tools/blackbox.py: a
 * recording is known by the random id in its header (a new SD card numbers files from 00001 again), so a copy
 * already here (also below the directory, e.g. an older card's in card1/) is skipped or updated, and a different
 * recording never overwrites a file of the same name (it goes to 00001-1.hbb).
 */
public final class Recordings {

    private static final byte[] MAGIC = {'H', 'E', 'X', 'B', 'B', 0, 0, 0};
    private static final int ID_OFFSET = 160;

    private Recordings() {
    }

    /**
     * What tells recordings apart: the header's random id (firmware since 2026-10-20); older files: the header
     * without its start time (filled in later) and the session event after it. null if not a black box file
     */
    public static Object key(byte[] data) {
        int size = BlackboxFile.HEADER_SIZE + BlackboxFile.RECORD_SIZE;
        if (data.length < size || !Arrays.equals(Arrays.copyOf(data, MAGIC.length), MAGIC)) {
            return null;
        }
        long id = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN).getInt(ID_OFFSET) & 0xFFFFFFFFL;
        if (id != 0) {
            return id;
        }
        byte[] header = Arrays.copyOf(data, size);
        Arrays.fill(header, 152, 160, (byte) 0);
        return ByteBuffer.wrap(header);   // equals / hashCode by content
    }

    /** {key: path} of the .hbb files in directory and below (the first found per key) */
    public static Map<Object, Path> local(Path directory) throws IOException {
        Map<Object, Path> found = new LinkedHashMap<>();
        if (!Files.isDirectory(directory)) {
            return found;
        }
        try (Stream<Path> files = Files.walk(directory)) {
            for (Path p : files.filter(f -> f.toString().endsWith(".hbb")).sorted().toList()) {
                byte[] head;
                try (InputStream in = Files.newInputStream(p)) {
                    head = in.readNBytes(BlackboxFile.HEADER_SIZE + BlackboxFile.RECORD_SIZE);
                }
                Object key = key(head);
                if (key != null) {
                    found.putIfAbsent(key, p);
                }
            }
        }
        return found;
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

    /** Unix ms of a local recording's start (its clock event / header), null if not known */
    public static Long startOf(Path path) {
        if (path == null) {
            return null;
        }
        try {
            return new BlackboxFile(path).getStartUnixMs();
        } catch (IOException | RuntimeException e) {
            return null;
        }
    }
}
