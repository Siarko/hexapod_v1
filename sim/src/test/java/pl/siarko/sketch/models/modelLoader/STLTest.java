package pl.siarko.sketch.models.modelLoader;

import org.junit.jupiter.api.Test;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Only invalid input is tested here - valid models need a running sketch to build the PShape
 */
class STLTest {

    @Test
    void tooShortFileIsRejected() {
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> new STL(null, "tiny.stl", new byte[10]));
        assertTrue(e.getMessage().contains("tiny.stl"));
    }

    @Test
    void truncatedBinaryFileIsRejected() {
        // Header says 3 triangles (150 bytes) but only one is present
        ByteBuffer data = ByteBuffer.allocate(84 + 50).order(ByteOrder.LITTLE_ENDIAN);
        data.position(80);
        data.putInt(3);
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> new STL(null, "cut.stl", data.array()));
        assertTrue(e.getMessage().contains("truncated"));
    }
}
