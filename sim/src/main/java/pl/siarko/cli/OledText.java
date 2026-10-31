package pl.siarko.cli;

import processing.data.JSONArray;
import processing.data.JSONObject;

/**
 * The OLED's top screen as text: the robot's answer to {"type":"ui"} (firmware Remote::uiState, docs/firmware.md
 * Protocol) - for robot.py ui and the memory tests, which find where they are on the screens without decoding pixels.
 */
public final class OledText {
    private static final long ANSWER_MS = 2000;

    private OledText() {}

    /** @return the message's data, null = no answer (firmware before 2026-10-31?) */
    public static JSONObject read(RobotSession session) {
        session.clearReceived();
        session.send("{\"type\":\"ui\"}");
        JSONObject message = session.awaitMessage(m -> m.getString("type", "").equals("ui"), ANSWER_MS);
        return message == null ? null : message.getJSONObject("data");
    }

    /** The rows' labels, in order */
    public static java.util.List<String> labels(JSONObject ui) {
        java.util.List<String> out = new java.util.ArrayList<>();
        JSONArray rows = ui.getJSONArray("rows");
        for (int i = 0; rows != null && i < rows.size(); i++) {
            out.add(rows.getJSONObject(i).getString("label", ""));
        }
        return out;
    }

    /**
     * settings | list | Gamepad>Buttons | toast: Bound
     * > Walk            LY
     *   Stand / lie     -   (greyed)
     */
    public static String format(JSONObject ui) {
        StringBuilder sb = new StringBuilder();
        sb.append(ui.getString("mode", "?")).append(" | ").append(ui.getString("kind", "?"));
        String title = ui.getString("title", "");
        if (!title.isEmpty()) {
            sb.append(" | ").append(title);
        }
        if (ui.getBoolean("asleep", false)) {
            sb.append(" | screen saver on (a button only wakes it)");
        }
        if (ui.getBoolean("editing", false)) {
            sb.append(" | editing");
        }
        String toast = ui.getString("toast", "");
        if (!toast.isEmpty()) {
            sb.append(" | toast: ").append(toast);
        }
        JSONArray rows = ui.getJSONArray("rows");
        int selected = ui.getInt("selected", -1);
        int width = 0;
        for (int i = 0; rows != null && i < rows.size(); i++) {
            width = Math.max(width, rows.getJSONObject(i).getString("label", "").length());
        }
        for (int i = 0; rows != null && i < rows.size(); i++) {
            JSONObject r = rows.getJSONObject(i);
            String value = r.getString("value", "");
            sb.append('\n').append(i == selected ? "> " : "  ").append(r.getString("label", ""));
            if (!value.isEmpty()) {
                sb.append(" ".repeat(width - r.getString("label", "").length() + 2)).append(value);
            }
            if (r.getBoolean("greyed", false)) {
                sb.append("   (greyed)");
            }
        }
        if (ui.getBoolean("truncated", false)) {
            sb.append("\n  ... (").append(ui.getInt("total", 0)).append(" rows)");
        }
        return sb.toString();
    }
}
