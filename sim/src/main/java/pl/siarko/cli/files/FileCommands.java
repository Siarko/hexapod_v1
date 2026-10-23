package pl.siarko.cli.files;

import pl.siarko.cli.CliException;
import pl.siarko.sketch.io.BlackboxFile;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.IOException;
import java.io.PrintStream;
import java.io.UncheckedIOException;
import java.nio.file.FileSystemException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.time.ZoneId;
import java.time.format.DateTimeFormatter;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Deque;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.stream.Stream;

/** The SD card commands of the CLI (RobotCli.USAGE) over either link (RobotFiles) */
public class FileCommands {

    public static final Set<String> COMMANDS = Set.of("ls", "tree", "get", "put", "rm", "mkdir", "push", "pull", "blackbox");

    /** The progress line at most this often, ms (a serial download brings a line every 3 ms) */
    private static final long PROGRESS_MS = 100;

    /** Where `blackbox pull` puts the recordings by default: firmware/blackbox, where the simulator's replay looks */
    static Path blackboxDirectory() {
        String set = System.getProperty("hexapod.blackbox");
        return set != null ? Path.of(set) : BlackboxFile.defaultDirectory();
    }

    private final RobotFiles files;
    private final PrintStream out;
    private final PrintStream status = System.err;
    private boolean human = false;
    /** A progress line is on the screen (the next output clears it first) */
    private boolean progressShown = false;

    public FileCommands(RobotFiles files, PrintStream out) {
        this.files = files;
        this.out = out;
    }

    public void run(String command, List<String> argsIn) throws CliException {
        List<String> args = new ArrayList<>(argsIn);
        human = args.remove("-h");
        try {
            switch (command) {
                case "ls" -> {
                    String dir = remote(arg(args, 0, "/"));
                    for (RobotFiles.Entry e : sorted(files.list(dir))) {
                        out.printf("%10s  %s%n", e.dir() ? "<dir>" : size(e.size()), e.name() + (e.dir() ? "/" : ""));
                    }
                }
                case "tree" -> tree(remote(arg(args, 0, "/")));
                case "get" -> {
                    String remote = remote(arg(args, 0, null));
                    Path local = Path.of(arg(args, 1, name(remote)));
                    if (Files.isDirectory(local)) {
                        local = local.resolve(name(remote));
                    }
                    Files.write(local, files.get(remote, progress(remote)));
                    done(remote + " -> " + local);
                }
                case "put" -> {
                    Path local = Path.of(arg(args, 0, null));
                    String target = arg(args, 1, "/");
                    // into a directory when the target ends with '/' (or is the root)
                    String remote = remote(target.endsWith("/") ? target + local.getFileName() : target);
                    put(remote, Files.readAllBytes(local), local.toString());
                    done(local + " -> " + remote);
                }
                case "rm" -> files.remove(remote(arg(args, 0, null)));
                case "mkdir" -> files.mkdir(remote(arg(args, 0, null)));
                case "push" -> push(Path.of(arg(args, 0, null)), remote(arg(args, 1, "/")));
                case "pull" -> pull(remote(arg(args, 0, "/")), Path.of(arg(args, 1, "sdcard")));
                case "blackbox" -> blackbox(args);
                default -> throw new CliException(1, "unknown command: " + command);
            }
        } catch (FileSystemException e) {   // a local file: its message is only the path
            throw new CliException(1, clearLine() + describe(e));
        } catch (IOException e) {
            throw new CliException(1, clearLine() + e.getMessage());
        } catch (UncheckedIOException e) {
            throw new CliException(1, clearLine() + (e.getCause() instanceof FileSystemException f ? describe(f) : e.getCause().toString()));
        }
    }

    /** "out/x.html: no such file or directory" - the system's reason, else what the exception says */
    private static String describe(FileSystemException e) {
        String reason = e.getReason();
        if (reason == null) {
            reason = e instanceof java.nio.file.NoSuchFileException ? "no such file or directory"
                    : e instanceof java.nio.file.AccessDeniedException ? "permission denied"
                    : e instanceof java.nio.file.FileAlreadyExistsException ? "already exists"
                    : e.getClass().getSimpleName();
        }
        return e.getFile() + ": " + reason;
    }

    private static String arg(List<String> args, int i, String fallback) throws CliException {
        if (i < args.size()) {
            return args.get(i);
        }
        if (fallback == null) {
            throw new CliException(1, "missing argument (-h for the commands)");
        }
        return fallback;
    }

    /** An absolute card path: "/" + the segments, "." dropped, ".." going up (never above the root) */
    static String remote(String path) {
        Deque<String> segments = new ArrayDeque<>();
        for (String s : path.split("/")) {
            if (s.isEmpty() || s.equals(".")) {
                continue;
            }
            if (s.equals("..")) {
                segments.pollLast();
            } else {
                segments.addLast(s);
            }
        }
        return "/" + String.join("/", segments);
    }

    private static String name(String remote) {
        return remote.substring(remote.lastIndexOf('/') + 1);
    }

    private static String child(String dir, String name) {
        return (dir.equals("/") ? "" : dir) + "/" + name;
    }

    private static List<RobotFiles.Entry> sorted(List<RobotFiles.Entry> entries) {
        return entries.stream().sorted(Comparator.comparing((RobotFiles.Entry e) -> !e.dir()).thenComparing(RobotFiles.Entry::name)).toList();
    }

    private void tree(String dir) throws IOException {
        for (RobotFiles.Entry e : sorted(files.list(dir))) {
            String path = child(dir, e.name());
            out.printf("%10s  %s%n", e.dir() ? "<dir>" : size(e.size()), path + (e.dir() ? "/" : ""));
            if (e.dir()) {
                tree(path);
            }
        }
    }

    /** A directory's files below remoteRoot; a single file into remoteRoot */
    private void push(Path localRoot, String remoteRoot) throws IOException {
        if (!Files.exists(localRoot)) {
            throw new java.nio.file.NoSuchFileException(localRoot.toString(), null, "no such file or directory");
        }
        if (Files.isRegularFile(localRoot)) {
            String remote = child(remoteRoot, localRoot.getFileName().toString());
            put(remote, Files.readAllBytes(localRoot), localRoot.toString());
            done(localRoot + " -> " + remote);
            return;
        }
        List<Path> local;
        try (Stream<Path> walk = Files.walk(localRoot)) {
            local = walk.filter(Files::isRegularFile).sorted().toList();
        }
        for (Path p : local) {
            String relative = localRoot.relativize(p).toString().replace('\\', '/');
            String remote = remote(child(remoteRoot, relative));
            put(remote, Files.readAllBytes(p), p.toString());
            done(p + " -> " + remote);
        }
    }

    /** Attempts of an upload the card failed to write */
    private static final int PUT_ATTEMPTS = 3;

    /**
     * An upload, again when the card failed to write it: the SD driver gives up on a card busy for more than 500 ms,
     * which a fast upload over Wi-Fi meets now and then (2026-10-23: 1 in ~2 uploads of 5 MB; cleanup B16). Safe -
     * the robot writes to <path>.part and renames only a complete file.
     */
    private void put(String remote, byte[] data, String what) throws IOException {
        for (int attempt = 1; ; attempt++) {
            try {
                files.put(remote, data, progress(what));
                return;
            } catch (IOException e) {
                String m = String.valueOf(e.getMessage());
                if (attempt >= PUT_ATTEMPTS || !(m.contains("write failed") || m.contains("incomplete"))) {
                    throw e;
                }
                status.println(clearLine() + m + " - again (" + (attempt + 1) + " of " + PUT_ATTEMPTS + ")");
            }
        }
    }

    private void pull(String remoteDir, Path localDir) throws IOException {
        Files.createDirectories(localDir);
        for (RobotFiles.Entry e : sorted(files.list(remoteDir))) {
            String remote = child(remoteDir, e.name());
            Path local = localDir.resolve(e.name());
            if (e.dir()) {
                pull(remote, local);
            } else {
                Files.write(local, files.get(remote, progress(remote)));
                done(remote + " -> " + local);
            }
        }
    }

    private void blackbox(List<String> args) throws CliException, IOException {
        String sub = arg(args, 0, "list");
        if (sub.equals("list")) {
            blackboxList();
        } else if (sub.equals("pull")) {
            blackboxPull(args.size() > 1 ? Path.of(args.get(1)) : blackboxDirectory());
        } else {
            throw new CliException(1, "blackbox list|pull [DIR]");
        }
    }

    private static List<JSONObject> recordings(JSONArray array) {
        List<JSONObject> list = new ArrayList<>();
        for (int i = 0; i < array.size(); i++) {
            list.add(array.getJSONObject(i));
        }
        list.sort(Comparator.comparing(r -> r.getString("name")));
        return list;
    }

    /** The local copy of a listed recording: by its id; firmware without ids: the same name and size */
    private static Path localCopy(JSONObject r, Path directory, Map<Object, Path> local) throws IOException {
        long id = r.getLong("id", 0);
        if (id != 0) {
            return local.get(id);
        }
        Path same = directory.resolve(r.getString("name"));
        return Files.isRegularFile(same) && Files.size(same) == r.getLong("size", 0) ? same : null;
    }

    private void blackboxList() throws IOException {
        List<JSONObject> list = recordings(files.blackboxList());
        if (list.isEmpty()) {
            out.println("no recordings");
            return;
        }
        Path directory = blackboxDirectory();
        Map<Object, Path> local = Recordings.local(directory);
        DateTimeFormatter format = DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm:ss").withZone(ZoneId.systemDefault());
        long total = 0;
        for (JSONObject r : list) {
            long start = r.getLong("start", 0);
            if (start == 0) {
                Long fromCopy = Recordings.startOf(localCopy(r, directory, local));
                start = fromCopy == null ? 0 : fromCopy;
            }
            int seconds = (int) r.getFloat("seconds", 0);
            total += r.getLong("size", 0);
            out.printf(Locale.ROOT, "%s  %s  %3d:%02d  %10s%s%n", r.getString("name"),
                    start != 0 ? format.format(Instant.ofEpochMilli(start)) : "date unknown       ",
                    seconds / 60, seconds % 60, size(r.getLong("size", 0)),
                    r.getBoolean("recording", false) ? "  <- recording" : "");
        }
        out.printf("%d recordings, %s%n", list.size(), size(total));
    }

    private void blackboxPull(Path directory) throws IOException {
        Files.createDirectories(directory);
        Map<Object, Path> local = Recordings.local(directory);
        for (JSONObject r : recordings(files.blackboxList())) {
            String name = r.getString("name");
            Path copy = localCopy(r, directory, local);
            if (copy != null && !r.getBoolean("recording", false) && Files.size(copy) == r.getLong("size", 0)) {
                out.println(name + ": already here (" + directory.relativize(copy) + ")");
                continue;
            }
            byte[] data = files.get("/blackbox/" + name, progress(name));
            Object key = Recordings.key(data);
            Path path = key != null ? local.get(key) : null;   // the same recording, grown (or older: no id)
            String note = "";
            if (path == null && Recordings.isIncomplete(directory.resolve(name))) {
                path = directory.resolve(name);   // an earlier pull got only its header: replaced
            }
            if (path == null) {
                path = directory.resolve(Recordings.freeName(directory, name));
                if (!path.getFileName().toString().equals(name)) {
                    note = " (a different recording " + name + " is already here)";
                }
                if (key != null) {
                    local.put(key, path);
                }
            }
            Files.write(path, data);
            done(name + ": " + size(data.length) + " -> " + path + note);
        }
    }

    /** Progress lines only on a terminal (robot.py tells: -Dhexapod.tty) - not into a log */
    private static final boolean TERMINAL = Boolean.parseBoolean(System.getProperty("hexapod.tty", "false"));

    private RobotFiles.Progress progress(String what) {
        if (!TERMINAL) {
            return RobotFiles.Progress.NONE;
        }
        long started = System.currentTimeMillis();
        long[] shown = {0};
        return (done, total) -> {
            long now = System.currentTimeMillis();
            if (now - shown[0] < PROGRESS_MS && done != total) {
                return;
            }
            shown[0] = now;
            double seconds = (now - started) / 1000.0;
            String rate = seconds > 0 ? String.format(Locale.ROOT, ", %.0f KB/s", done / seconds / 1024) : "";
            status.printf(Locale.ROOT, "\r%s: %s%s%s   ", what, total > 0 ? (done * 100 / total) + " % " : "",
                    size(done), rate);
            progressShown = true;
        };
    }

    /** "\r" + erase the line if a progress line is on the screen, else "" */
    private String clearLine() {
        boolean shown = progressShown;
        progressShown = false;
        return shown ? "\r\033[K" : "";
    }

    /** A finished file: the progress line replaced by it */
    private void done(String line) {
        status.print(clearLine());
        out.println(line);
    }

    private String size(long bytes) {
        if (!human) {
            return Long.toString(bytes);
        }
        double value = bytes;
        for (String unit : new String[]{"B", "KB", "MB"}) {
            if (value < 1024) {
                return unit.equals("B") ? String.format(Locale.ROOT, "%.0f B", value) : String.format(Locale.ROOT, "%.1f %s", value, unit);
            }
            value /= 1024;
        }
        return String.format(Locale.ROOT, "%.1f GB", value);
    }
}
