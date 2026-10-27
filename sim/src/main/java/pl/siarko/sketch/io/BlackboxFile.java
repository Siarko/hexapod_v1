package pl.siarko.sketch.io;

import pl.siarko.robot.RobotGeometry;
import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.time.ZoneId;
import java.time.format.DateTimeFormatter;
import java.util.ArrayList;
import java.util.List;

/**
 * A black box recording of the robot (firmware/src/blackbox/record.h, versions 1-4; the Python decoder:
 * firmware/tools/blackbox.py): a 512 B header, then tick / event / system records (96 B, versions 1-3: 80 B, no
 * system records), little endian.
 */
public class BlackboxFile {

    public static final int HEADER_SIZE = 512;
    /** The record size of version 4 / of versions 1-3 (the header's recordSize) */
    public static final int RECORD_SIZE = 96, RECORD_SIZE_V3 = 80;
    public static final int LEGS = RobotGeometry.LEG_COUNT;
    /** The header starts with it */
    public static final byte[] MAGIC = {'H', 'E', 'X', 'B', 'B', 0, 0, 0};
    /** Header fields (record.h Header): robot millis() at the start, Unix ms of the start (0 = unknown), random id */
    public static final int HEADER_START_MS = 20, HEADER_START_UNIX_MS = 152, HEADER_ID = 160;

    /** tick.mode: BoardMode::Mode's number -> robotState's name (firmware boardMode.h / robotState.h; EnumParityTest) */
    public static final String[] MODES = {"menu", "walkStarting", "walk", "manualStarting", "manual", "calibration", "servoTest",
            "settings"};
    public static final int MODE_WALK = 2, MODE_MANUAL = 4;
    /** tick.posture: GaitPlanner.Posture's ordinal (the firmware's value, EnumParityTest) -> robotState's name, camelCase */
    public static final String[] POSTURES = java.util.Arrays.stream(pl.siarko.robot.gait.GaitPlanner.Posture.values())
            .map(p -> camelCase(p.name())).toArray(String[]::new);
    public static final String[] RESET_REASONS = {"unknown", "power on", "external pin", "software", "panic",
            "interrupt watchdog", "task watchdog", "other watchdog", "deep sleep", "BROWNOUT", "SDIO"};

    /** Event codes (record.h EventCode) */
    public static final int EV_SESSION = 1, EV_MODE_REQUEST = 2, EV_GAIT_START = 3, EV_MANUAL_RETURN = 4,
            EV_CLOCK = 5, EV_MARK = 6, EV_INVALID_LEGS = 7, EV_TEXT = 8, EV_RESET = 9, EV_CONTROLLER_LOST = 10,
            EV_IMU_STATE = 11, EV_IMU_LEVEL = 12, EV_SERVOS_OFF = 13, EV_LINK = 14, EV_HEALTH = 15;
    /** EV_IMU_STATE's a (firmware ImuFrame::State), EV_IMU_LEVEL's b (ImuLevel::Reason) */
    public static final String[] IMU_STATES = {"upright", "tipped", "upside down"};
    /** EV_LINK's a (firmware Blackbox::LinkEvent) */
    public static final String[] LINK_EVENTS = {"", "WebSocket connected", "WebSocket disconnected", "WebSocket error",
            "Wi-Fi station joined", "Wi-Fi station left", "WebSocket closed (too many clients)"};
    /** EV_HEALTH's a and robotState problems (firmware diagnostics/health.h Problem / Health::code) */
    public static final String[] HEALTH_PROBLEMS = {"lowMemory", "wifiStarved", "wifiDown", "sdMissing", "sdErrors",
            "blackboxDropping", "imu", "batteryLow", "overruns", "controllerLost", "servosOff", "restarted"};
    public static final String[] IMU_LEVEL_REASONS = {"", "not lying", "moving", "not flat", "no IMU", "not saved"};
    /** Tick flags (record.h TickFlag) */
    public static final int FLAG_FRESH = 1, FLAG_ACTIVE = 2, FLAG_MANUAL = 4, FLAG_BATTERY_VALID = 8,
            FLAG_BATTERY_LOW = 16, FLAG_GAIT_STARTED = 32, FLAG_QUADRUPED = 64, FLAG_DANCE = 128;
    /** Tick flags2 (record.h TickFlag2, version 4) */
    public static final int FLAG2_TILT = 1, FLAG2_IMU = 2, FLAG2_IMU_UP = 4, FLAG2_IMU_DOWN = 8, FLAG2_LEVEL = 16;
    /** SystemRecord.controller (record.h System) */
    public static final String[] CONTROLLERS = {"none", "serial", "simulator", "app", "gamepad"};

    /** Walk or manual: the gait's posture means something */
    public static boolean isGaitMode(int mode) {
        return mode == MODE_WALK || mode == MODE_MANUAL;
    }

    /** STANDING_UP -> standingUp */
    static String camelCase(String upperSnake) {
        StringBuilder sb = new StringBuilder();
        boolean upper = false;
        for (char c : upperSnake.toCharArray()) {
            if (c == '_') {
                upper = true;
            } else {
                sb.append(upper ? c : Character.toLowerCase(c));
                upper = false;
            }
        }
        return sb.toString();
    }

    public static final class Tick {
        public int mode, posture, swinging, driven, flags, maxSpeed, stepHeight, workUs, dropped;
        public long ms;
        public final int[] sticks = new int[4];
        public float speedScale, margin, batteryV, batteryMinV;
        /** The speed governor's share of the command (version 2; 1 = not limited) */
        public float governor = 1;
        /** Body tilt, rad (version 3) */
        public float roll, pitch;
        /** Version 4: TickFlag2; on four legs the leg the crawl lifts next (-1 = none) */
        public int flags2, crawlNext = -1;
        /** Version 4: the planner's commanded body velocity - x, y mm/s (body frame), yaw rad/s; the height rate mm/s */
        public final float[] velocity = new float[3];
        public float heightSpeed;
        public boolean hasVelocity;
        /** The IMU's up vector in the body frame (ImuUp), its yaw rate rad/s (> 0 = to the left); hasImu: a reading */
        public final float[] imuUp = {0, 0, 1};
        public float imuYawRate;
        public boolean hasImu;
        /** Body pose in the world: x, y, z mm, yaw rad */
        public final float[] pose = new float[4];
        /** Geometric joint angles, planner legs in order, coxa / femur / tibia, rad */
        public final float[] joints = new float[LEGS * 3];

        public String modeName() {
            return name(MODES, mode);
        }

        public String postureName() {
            return name(POSTURES, posture);
        }
    }

    /** Once a second (version 4, record.h System): how the board was doing */
    public static final class SystemRecord {
        public long ms;
        public int controller, wifiClients, loopMaxUs, sdWriteMaxMs, sdFlushMaxMs, queueMax;
        public long heapFree, heapMin, heapLargest, overruns, dropped;
        /** Each core's idle share of the last second, 0..1 */
        public final float[] idle = new float[2];
        /** The least free stack since boot, bytes: control loop, web task, black box writer, AsyncTCP (-1 = not found) */
        public final int[] stackFree = new int[4];
        /** The IMU's read task (since 2026-10-25; -1: not found / not recorded) */
        public int stackFreeImu = -1;

        public String controllerName() {
            return name(CONTROLLERS, controller);
        }
    }

    public static final class Event {
        public int code, a, b;
        public long ms;
        public String text;

        /** What happened, readable */
        public String describe() {
            return switch (code) {
                case EV_SESSION -> "boot (" + name(RESET_REASONS, a) + ")";
                case EV_MODE_REQUEST -> "mode " + name(MODES, a) + (b != 0 ? "" : " REFUSED");
                case EV_GAIT_START -> a != 0 ? "gait started" : "gait: NO START POSE";
                case EV_MANUAL_RETURN -> "back from manual";
                case EV_CLOCK -> "remote clock";
                case EV_MARK -> "MARK #" + a + " " + text;
                case EV_INVALID_LEGS -> a == 0 ? "all legs driven again" : "legs not driven: " + Integer.toBinaryString(a);
                case EV_RESET -> "RESET (" + name(RESET_REASONS, a) + ")";
                case EV_CONTROLLER_LOST -> a == 1 ? "controller lost: lying down" : a == 2 ? "controller lost: the menu"
                        : "controller lost: lying down timed out, the menu";
                case EV_IMU_STATE -> "IMU " + name(IMU_STATES, a) + String.format(java.util.Locale.ROOT, " (tilt %.1f)", b / 10.0);
                case EV_IMU_LEVEL -> a != 0 ? "IMU levelled (" + text + ")" : "IMU level FAILED: " + name(IMU_LEVEL_REASONS, b);
                case EV_SERVOS_OFF -> "SERVOS OFF: " + (a == 1 ? "tipped over" : "tilt not held")
                        + String.format(java.util.Locale.ROOT, " (%.0f deg)", b / 10.0);
                case EV_LINK -> name(LINK_EVENTS, a) + " " + text
                        + String.format(java.util.Locale.ROOT, ", heap %.0f KB", b / 1024.0);
                case EV_HEALTH -> (b != 0 ? "PROBLEM: " : "cleared: ") + text;
                default -> text;
            };
        }
    }

    private final Path path;
    private final int session;
    private final String build;
    private final List<Tick> ticks = new ArrayList<>();
    private final List<Event> events = new ArrayList<>();
    private final List<SystemRecord> system = new ArrayList<>();
    /** Robot ms -> Unix ms (the remote's clock event), null if none */
    private final Long clockOffset;
    /** When the recording started (Unix ms; the remote's clock event or the header), null if not known */
    private final Long sessionStartUnixMs;

    public BlackboxFile(Path path) throws IOException {
        this.path = path;
        ByteBuffer data = ByteBuffer.wrap(Files.readAllBytes(path)).order(ByteOrder.LITTLE_ENDIAN);
        byte[] magic = new byte[8];
        if (data.limit() < HEADER_SIZE) {
            throw new IOException(path + ": too short for a black box file");
        }
        data.get(0, magic);
        if (!java.util.Arrays.equals(magic, MAGIC)) {
            throw new IOException(path + ": not a black box file");
        }
        int version = data.getShort(8) & 0xFFFF;
        int recordSize = data.getShort(12) & 0xFFFF;
        if (version < 1 || version > 4 || recordSize != (version >= 4 ? RECORD_SIZE : RECORD_SIZE_V3)) {
            throw new IOException(path + ": format version " + version + ", record " + recordSize
                    + " B - this simulator reads versions 1-4");
        }
        session = data.getInt(16);
        build = cString(data, 24, 32);
        Long clock = null;
        int end = data.limit() - (data.limit() - HEADER_SIZE) % recordSize;
        for (int offset = HEADER_SIZE; offset < end; offset += recordSize) {
            int type = data.get(offset) & 0xFF;
            if (type == 1) {
                ticks.add(tick(data, offset, version));
            } else if (type == 3 && version >= 4) {
                system.add(system(data, offset));
            } else if (type == 2) {
                Event e = event(data, offset, recordSize);
                events.add(e);
                if (e.code == EV_CLOCK && clock == null) {
                    clock = (((long) e.a << 32) | (e.b & 0xFFFFFFFFL)) - e.ms;
                }
            }
            // 0: padding where a reset cut a record
        }
        // no clock event: the header's start time (firmware since 2026-10-19; 0 = unknown)
        long startUnixMs = data.getLong(HEADER_START_UNIX_MS);
        long startMs = data.getInt(HEADER_START_MS) & 0xFFFFFFFFL;
        clockOffset = clock != null ? clock : startUnixMs != 0 ? startUnixMs - startMs : null;
        sessionStartUnixMs = clockOffset != null ? clockOffset + startMs : null;
    }

    private static Tick tick(ByteBuffer d, int o, int version) {
        Tick t = new Tick();
        t.mode = d.get(o + 1) & 0xFF;
        t.posture = d.get(o + 2) & 0xFF;
        t.swinging = d.get(o + 3) & 0xFF;
        t.ms = d.getInt(o + 4) & 0xFFFFFFFFL;
        t.driven = d.get(o + 8) & 0xFF;
        t.flags = d.get(o + 9) & 0xFF;
        for (int i = 0; i < 4; i++) {
            t.sticks[i] = d.get(o + 10 + i);
        }
        t.maxSpeed = d.get(o + 14) & 0xFF;
        t.stepHeight = d.get(o + 15) & 0xFF;
        t.speedScale = (d.getShort(o + 16) & 0xFFFF) / 1000f;
        t.margin = d.getShort(o + 18) / 10f;
        for (int i = 0; i < 4; i++) {
            t.pose[i] = d.getFloat(o + 20 + i * 4);
        }
        for (int j = 0; j < LEGS * 3; j++) {
            t.joints[j] = (float) Math.toRadians(d.getShort(o + 36 + j * 2) / 10.0);
        }
        t.batteryV = (d.getShort(o + 72) & 0xFFFF) / 1000f;
        if (version >= 3) {
            t.roll = (float) Math.toRadians(d.get(o + 74) / 2.0);
            t.pitch = (float) Math.toRadians(d.get(o + 75) / 2.0);
            t.batteryMinV = t.batteryV;
        } else {
            t.batteryMinV = (d.getShort(o + 74) & 0xFFFF) / 1000f;
        }
        t.workUs = d.getShort(o + 76) & 0xFFFF;
        if (version >= 2) {
            t.dropped = d.get(o + 78) & 0xFF;
            t.governor = (d.get(o + 79) & 0xFF) / 200f;
        } else {
            t.dropped = d.getShort(o + 78) & 0xFFFF;
        }
        if (version >= 4) {
            t.flags2 = d.get(o + 80) & 0xFF;
            t.crawlNext = d.get(o + 81);
            t.velocity[0] = d.getShort(o + 82) / 10f;
            t.velocity[1] = d.getShort(o + 84) / 10f;
            t.velocity[2] = d.getShort(o + 86) / 1000f;
            t.heightSpeed = d.getShort(o + 88) / 10f;
            t.hasVelocity = true;
            // since 2026-10-25, in the former reserved bytes: the up vector (x, y; z's sign a flag), or that morning's
            // roll / pitch (FLAG2_IMU)
            if ((t.flags2 & FLAG2_IMU_UP) != 0) {
                t.hasImu = true;
                float x = d.getShort(o + 90) / 30000f, y = d.getShort(o + 92) / 30000f;
                t.imuUp[0] = x;
                t.imuUp[1] = y;
                t.imuUp[2] = (float) Math.sqrt(Math.max(0, 1 - x * x - y * y)) * ((t.flags2 & FLAG2_IMU_DOWN) != 0 ? -1 : 1);
            } else if ((t.flags2 & FLAG2_IMU) != 0) {
                t.hasImu = true;
                ImuUp.fromRollPitch(d.getShort(o + 90) / 10000f, d.getShort(o + 92) / 10000f, t.imuUp);
            }
            if (t.hasImu) {
                t.imuYawRate = d.getShort(o + 94) / 1000f;
            }
        }
        return t;
    }

    private static SystemRecord system(ByteBuffer d, int o) {
        SystemRecord s = new SystemRecord();
        s.controller = d.get(o + 1) & 0xFF;
        s.wifiClients = d.get(o + 2) & 0xFF;
        s.ms = d.getInt(o + 4) & 0xFFFFFFFFL;
        s.heapFree = d.getInt(o + 8) & 0xFFFFFFFFL;
        s.heapMin = d.getInt(o + 12) & 0xFFFFFFFFL;
        s.heapLargest = d.getInt(o + 16) & 0xFFFFFFFFL;
        for (int i = 0; i < 2; i++) {
            s.idle[i] = (d.getShort(o + 20 + i * 2) & 0xFFFF) / 1000f;
        }
        for (int i = 0; i < 4; i++) {
            int free = d.getShort(o + 24 + i * 2) & 0xFFFF;
            s.stackFree[i] = free == 0xFFFF ? -1 : free;
        }
        s.loopMaxUs = d.getShort(o + 32) & 0xFFFF;
        s.sdWriteMaxMs = d.getShort(o + 34) & 0xFFFF;
        s.sdFlushMaxMs = d.getShort(o + 36) & 0xFFFF;
        s.queueMax = d.getShort(o + 38) & 0xFFFF;
        s.overruns = d.getInt(o + 40) & 0xFFFFFFFFL;
        s.dropped = d.getInt(o + 44) & 0xFFFFFFFFL;
        int imuFree = d.getShort(o + 48) & 0xFFFF;
        s.stackFreeImu = imuFree == 0 || imuFree == 0xFFFF ? -1 : imuFree;
        return s;
    }

    private static Event event(ByteBuffer d, int o, int recordSize) {
        Event e = new Event();
        e.code = d.get(o + 1) & 0xFF;
        e.ms = d.getInt(o + 4) & 0xFFFFFFFFL;
        e.a = d.getInt(o + 8);
        e.b = d.getInt(o + 12);
        e.text = cString(d, o + 16, recordSize - 16);
        return e;
    }

    private static String cString(ByteBuffer d, int offset, int max) {
        int n = 0;
        while (n < max && d.get(offset + n) != 0) {
            n++;
        }
        byte[] bytes = new byte[n];
        d.get(offset, bytes);
        return new String(bytes, StandardCharsets.UTF_8);
    }

    static String name(String[] names, int value) {
        return value >= 0 && value < names.length ? names[value] : String.valueOf(value);
    }

    /**
     * The newest .hbb file in a directory (the highest number; 00001-1.hbb = a later card's 00001,
     * tools/blackbox.py pull), null if none
     */
    /**
     * Where the recordings are: firmware/blackbox (tools/blackbox.py pull, the CLI's blackbox pull) seen from sim/,
     * from the repository root or from firmware/
     */
    public static Path defaultDirectory() {
        for (String candidate : new String[]{"../firmware/blackbox", "firmware/blackbox", "blackbox"}) {
            Path p = Path.of(candidate).toAbsolutePath().normalize();
            if (Files.isDirectory(p)) {
                return p;
            }
        }
        return Path.of("../firmware/blackbox").toAbsolutePath().normalize();
    }

    public static Path newestIn(Path directory) throws IOException {
        if (!Files.isDirectory(directory)) {
            return null;
        }
        java.util.regex.Pattern name = java.util.regex.Pattern.compile("(\\d{5})(?:-(\\d+))?\\.hbb");
        try (var files = Files.list(directory)) {
            return files.filter(p -> name.matcher(p.getFileName().toString()).matches())
                    .max(java.util.Comparator.comparingLong(p -> {
                        var m = name.matcher(p.getFileName().toString());
                        m.matches();
                        return Long.parseLong(m.group(1)) * 1000 + (m.group(2) == null ? 0 : Long.parseLong(m.group(2)));
                    }))
                    .orElse(null);
        }
    }

    public Path getPath() {
        return path;
    }

    public int getSession() {
        return session;
    }

    public String getBuild() {
        return build;
    }

    public List<Tick> getTicks() {
        return ticks;
    }

    /** Version 4: once a second (empty in older recordings) */
    public List<SystemRecord> getSystem() {
        return system;
    }

    public List<Event> getEvents() {
        return events;
    }

    /** Unix ms of the recording's start, null if not known (no remote clock, older header) */
    public Long getStartUnixMs() {
        return sessionStartUnixMs;
    }

    public long getStartMs() {
        return ticks.isEmpty() ? 0 : ticks.get(0).ms;
    }

    public long getEndMs() {
        return ticks.isEmpty() ? 0 : ticks.get(ticks.size() - 1).ms;
    }

    /** "20:49:01" from the remote's clock, "" without it */
    public String wallClock(long ms) {
        if (clockOffset == null) {
            return "";
        }
        return DateTimeFormatter.ofPattern("HH:mm:ss").withZone(ZoneId.systemDefault())
                .format(Instant.ofEpochMilli(ms + clockOffset));
    }

    /** Index of the last tick at or before ms (0 if none) */
    public int tickIndexAt(long ms) {
        int lo = 0, hi = ticks.size() - 1;
        while (lo < hi) {
            int mid = (lo + hi + 1) / 2;
            if (ticks.get(mid).ms <= ms) {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        return Math.max(0, lo);
    }
}
