package pl.siarko.robot.gait;

/**
 * Convex hull of the feet on the ground and the static stability margin of a point (centre of mass
 * projection) against it. Fixed capacity, no allocations after construction.
 */
public final class SupportPolygon {

    private final float[] px, py;
    private final int[] order;
    private final int[] hull;
    private int count = 0;
    private int hullSize = 0;

    public SupportPolygon(int capacity) {
        px = new float[capacity];
        py = new float[capacity];
        order = new int[capacity];
        hull = new int[capacity * 2 + 1];
    }

    public void clear() {
        count = 0;
        hullSize = 0;
    }

    public void add(float x, float y) {
        px[count] = x;
        py[count] = y;
        count++;
    }

    /**
     * Builds the hull (Andrew's monotone chain), counter-clockwise
     */
    public void build() {
        for (int i = 0; i < count; i++) {
            order[i] = i;
        }
        // insertion sort by x, then y - at most 6 points
        for (int i = 1; i < count; i++) {
            int v = order[i];
            int j = i - 1;
            while (j >= 0 && (px[order[j]] > px[v] || (px[order[j]] == px[v] && py[order[j]] > py[v]))) {
                order[j + 1] = order[j];
                j--;
            }
            order[j + 1] = v;
        }
        hullSize = 0;
        if (count < 3) {
            for (int i = 0; i < count; i++) {
                hull[hullSize++] = order[i];
            }
            return;
        }
        for (int i = 0; i < count; i++) {
            while (hullSize >= 2 && cross(hull[hullSize - 2], hull[hullSize - 1], order[i]) <= 0) {
                hullSize--;
            }
            hull[hullSize++] = order[i];
        }
        int lower = hullSize + 1;
        for (int i = count - 2; i >= 0; i--) {
            while (hullSize >= lower && cross(hull[hullSize - 2], hull[hullSize - 1], order[i]) <= 0) {
                hullSize--;
            }
            hull[hullSize++] = order[i];
        }
        hullSize--; // last point equals the first
    }

    private float cross(int o, int a, int b) {
        return (px[a] - px[o]) * (py[b] - py[o]) - (py[a] - py[o]) * (px[b] - px[o]);
    }

    /**
     * Distance from (x, y) to the nearest hull edge: positive inside, negative outside.
     * Negative infinity when fewer than 3 feet support the body.
     */
    public float margin(float x, float y) {
        if (hullSize < 3) {
            return Float.NEGATIVE_INFINITY;
        }
        float min = Float.POSITIVE_INFINITY;
        for (int i = 0; i < hullSize; i++) {
            int a = hull[i];
            int b = hull[(i + 1) % hullSize];
            float ex = px[b] - px[a];
            float ey = py[b] - py[a];
            float length = (float) Math.sqrt(ex * ex + ey * ey);
            if (length == 0) {
                continue;
            }
            // counter-clockwise hull: inside is on the left of every edge
            float distance = (ex * (y - py[a]) - ey * (x - px[a])) / length;
            min = Math.min(min, distance);
        }
        return min;
    }

    public int getHullSize() {
        return hullSize;
    }

    public float getHullX(int i) {
        return px[hull[i]];
    }

    public float getHullY(int i) {
        return py[hull[i]];
    }
}
