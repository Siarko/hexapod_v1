package pl.siarko.cli.files;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import pl.siarko.sketch.io.BlackboxFile;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/** blackbox pull's rules (firmware/tools/blackbox.py): recordings known by their header id, never overwritten */
class RecordingsTest {

    private static byte[] recording(long id, int session) {
        ByteBuffer b = ByteBuffer.allocate(BlackboxFile.HEADER_SIZE + BlackboxFile.RECORD_SIZE).order(ByteOrder.LITTLE_ENDIAN);
        b.put(new byte[]{'H', 'E', 'X', 'B', 'B', 0, 0, 0});
        b.putShort(12, (short) BlackboxFile.RECORD_SIZE_V3);   // files without an id: format 1-3, 80 B records
        b.putLong(152, 1234567890L);    // start time: filled in later, not part of an old file's key
        b.putInt(160, (int) id);
        b.putInt(BlackboxFile.HEADER_SIZE + 8, session);
        return b.array();
    }

    @Test
    void keyIsTheHeaderIdOrTheOldHeader() {
        assertEquals(0xDEADBEEFL, Recordings.key(recording(0xDEADBEEFL, 1)));
        assertNull(Recordings.key(new byte[10]));
        assertNull(Recordings.key(new byte[BlackboxFile.HEADER_SIZE + BlackboxFile.RECORD_SIZE]));   // no magic
        // no id (older firmware): the same header and session event = the same recording, start time aside
        byte[] a = recording(0, 7), b = recording(0, 7), c = recording(0, 8);
        ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN).putLong(152, 99L);
        assertEquals(Recordings.key(a), Recordings.key(b));
        assertNotEquals(Recordings.key(a), Recordings.key(c));
    }

    @Test
    void localRecordingsAlsoBelowAndFreeNames(@TempDir Path dir) throws IOException {
        Files.createDirectories(dir.resolve("card1"));
        Files.write(dir.resolve("card1/00001.hbb"), recording(11, 1));
        Files.write(dir.resolve("00001.hbb"), recording(22, 1));
        Files.write(dir.resolve("notes.txt"), new byte[]{1});
        var local = Recordings.local(dir);
        assertEquals(dir.resolve("card1/00001.hbb"), local.get(11L));
        assertEquals(dir.resolve("00001.hbb"), local.get(22L));
        assertEquals(2, local.size());
        assertEquals("00001-1.hbb", Recordings.freeName(dir, "00001.hbb"));
        Files.write(dir.resolve("00001-1.hbb"), new byte[0]);
        assertEquals("00001-2.hbb", Recordings.freeName(dir, "00001.hbb"));
        assertEquals("00002.hbb", Recordings.freeName(dir, "00002.hbb"));
    }

    @Test
    void remotePathsAreNormalised() {
        assertEquals("/", FileCommands.remote("/"));
        assertEquals("/", FileCommands.remote(""));
        assertEquals("/a/b", FileCommands.remote("a//b/"));
        assertEquals("/blackbox/00001.hbb", FileCommands.remote("/blackbox/00001.hbb"));
        assertEquals("/index.html", FileCommands.remote("./index.html"));
        assertEquals("/b", FileCommands.remote("/a/../b"));
        assertEquals("/", FileCommands.remote("/../.."));
    }

    @Test
    void aHeaderOnlyCopyIsIncomplete(@TempDir Path dir) throws IOException {
        byte[] full = recording(5, 1);
        Files.write(dir.resolve("00005.hbb"), java.util.Arrays.copyOf(full, BlackboxFile.HEADER_SIZE));
        Files.write(dir.resolve("00006.hbb"), full);
        assertTrue(Recordings.isIncomplete(dir.resolve("00005.hbb")));
        assertFalse(Recordings.isIncomplete(dir.resolve("00006.hbb")));
        assertFalse(Recordings.isIncomplete(dir.resolve("00007.hbb")));   // not there
    }
}
