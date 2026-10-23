package pl.siarko.cli.files;

import pl.siarko.cli.CliException;
import processing.data.JSONArray;
import processing.data.JSONObject;

import java.io.IOException;
import java.io.PrintStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.time.ZoneId;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.stream.Stream;

/** The SD card commands of the CLI (RobotCli.USAGE) over either link (RobotFiles) */
public class FileCommands {

    public static final Set<String> COMMANDS = Set.of("ls", "tree", "get", "put", "rm", "mkdir", "push", "pull", "blackbox");

    /** Where `blackbox pull` puts the recordings by default and the simulator's Blackbox mode looks */
    static final Path BLACKBOX_DIR = Path.of(System.getProperty("hexapod.blackbox",
            Path.of(System.getProperty("user.dir")).resolve("firmware/blackbox").toString()));

    private final RobotFiles files;
    private final PrintStream out;
    private final PrintStream status = System.err;
    private boolean human = false;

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
                    Path local = Path.of(arg(args, 1, remote.substring(remote.lastIndexOf('/') + 1)));
                    Files.write(local, files.get(remote, progress(remote)));
                    done(remote + " -> " + local);
                }
                case "put" -> {
                    Path local = Path.of(arg(args, 0, null));
                    String remote = remote(arg(args, 1, "/" + local.getFileName()));
                    files.put(remote, Files.readAllBytes(local), progress(local.toString()));
                    done(local + " -> " + remote);
                }
                case "rm" -> files.remove(remote(arg(args, 0, null)));
                case "mkdir" -> files.mkdir(remote(arg(args, 0, null)));
                case "push" -> push(Path.of(arg(args, 0, null)), remote(arg(args, 1, "/")));
                case "pull" -> pull(remote(arg(args, 0, "/")), Path.of(arg(args, 1, "sdcard")));
                case "blackbox" -> blackbox(args);
                default -> throw new CliException(1, "unknown command: " + command);
            }
        } catch (IOException e) {
            throw new CliException(1, e.getMessage());
        }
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

    /** "/" + path without a trailing slash, "/" for the root */
    static String remote(String path) {
        String p = "/" + path.replaceAll("^/+|/+$", "");
        return p.replaceAll("/+", "/");
    }

    private static List<RobotFiles.Entry> sorted(List<RobotFiles.Entry> entries) {
        return entries.stream().sorted(Comparator.comparing((RobotFiles.Entry e) -> !e.dir()).thenComparing(RobotFiles.Entry::name)).toList();
    }

    private void tree(String dir) throws IOException {
        for (RobotFiles.Entry e : sorted(files.list(dir))) {
            String path = (dir.equals("/") ? "" : dir) + "/" + e.name();
            out.printf("%10s  %s%n", e.dir() ? "<dir>" : size(e.size()), path + (e.dir() ? "/" : ""));
            if (e.dir()) {
                tree(path);
            }
        }
    }

    private void push(Path localRoot, String remoteRoot) throws IOException {
        List<Path> local;
        try (Stream<Path> walk = Files.walk(localRoot)) {
            local = walk.filter(Files::isRegularFile).sorted().toList();
        }
        for (Path p : local) {
            String relative = localRoot.relativize(p).toString().replace('\\', '/');
            String remote = remote((remoteRoot.equals("/") ? "" : remoteRoot) + "/" + relative);
            files.put(remote, Files.readAllBytes(p), progress(p.toString()));
            done(p + " -> " + remote);
        }
    }

    private void pull(String remoteDir, Path localDir) throws IOException {
        Files.createDirectories(localDir);
        for (RobotFiles.Entry e : sorted(files.list(remoteDir))) {
            String remote = (remoteDir.equals("/") ? "" : remoteDir) + "/" + e.name();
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
            blackboxPull(args.size() > 1 ? Path.of(args.get(1)) : BLACKBOX_DIR);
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

    private void blackboxList() throws IOException {
        List<JSONObject> list = recordings(files.blackboxList());
        if (list.isEmpty()) {
            out.println("no recordings");
            return;
        }
        Map<Object, Path> local = Recordings.local(BLACKBOX_DIR);
        DateTimeFormatter format = DateTimeFormatter.ofPattern("yyyy-MM-dd HH:mm:ss").withZone(ZoneId.systemDefault());
        long total = 0;
        for (JSONObject r : list) {
            long start = r.getLong("start", 0);
            if (start == 0) {
                Long fromCopy = Recordings.startOf(local.get(r.getLong("id", 0)));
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
            long id = r.getLong("id", 0);
            Path copy = id != 0 ? local.get(id) : null;
            if (copy == null && id == 0) {   // firmware without ids: the same name and size = here
                Path same = directory.resolve(name);
                copy = Files.exists(same) && Files.size(same) == r.getLong("size", 0) ? same : null;
            }
            if (copy != null && !r.getBoolean("recording", false) && Files.size(copy) == r.getLong("size", 0)) {
                out.println(name + ": already here (" + directory.relativize(copy) + ")");
                continue;
            }
            byte[] data = files.get("/blackbox/" + name, progress(name));
            Object key = Recordings.key(data);
            Path path = key != null ? local.get(key) : null;   // the same recording, grown (or older: no id)
            String note = "";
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

    private RobotFiles.Progress progress(String what) {
        long started = System.currentTimeMillis();
        return (done, total) -> {
            double seconds = (System.currentTimeMillis() - started) / 1000.0;
            String rate = seconds > 0 ? String.format(Locale.ROOT, ", %.0f KB/s", done / seconds / 1024) : "";
            status.printf(Locale.ROOT, "\r%s: %s%s%s   ", what, total > 0 ? (done * 100 / total) + " % " : "",
                    size(done), rate);
        };
    }

    /** The line after a progress line */
    private void done(String line) {
        status.print("\r\033[K");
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
