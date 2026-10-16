package pl.siarko.sketch.io;

import java.io.IOException;
import java.io.InputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;

/**
 * Extracts the jinput native library from the classpath (jinput natives-all jar)
 * and points jinput at it, so no -Djava.library.path is needed.
 */
public class JInputNatives {

    private static final String LIBRARY_PATH_PROPERTY = "net.java.games.input.librarypath";
    private static final String LIBRARY = "libjinput-linux64.so";

    private static boolean prepared = false;

    public static synchronized void prepare() {
        if (prepared || System.getProperty(LIBRARY_PATH_PROPERTY) != null) {
            return;
        }
        try (InputStream in = JInputNatives.class.getResourceAsStream("/" + LIBRARY)) {
            if (in == null) {
                System.err.println("jinput native library not found on classpath: " + LIBRARY);
                return;
            }
            Path dir = Files.createTempDirectory("jinput");
            Path lib = dir.resolve(LIBRARY);
            Files.copy(in, lib, StandardCopyOption.REPLACE_EXISTING);
            lib.toFile().deleteOnExit();
            dir.toFile().deleteOnExit();
            System.setProperty(LIBRARY_PATH_PROPERTY, dir.toAbsolutePath().toString());
            prepared = true;
        } catch (IOException e) {
            System.err.println("Failed to extract jinput native library: " + e);
        }
    }
}
