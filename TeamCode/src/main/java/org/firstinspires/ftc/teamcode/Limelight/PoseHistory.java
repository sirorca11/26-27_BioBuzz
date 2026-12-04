package org.firstinspires.ftc.teamcode.Limelight;

import com.pedropathing.math.Pose;

/**
 * Fixed-size ring buffer of recent odometry poses, used to compensate Limelight latency: a vision
 * pose describes where the robot was when the frame was captured, so the odometry motion since then
 * is replayed on top of it. Allocation-free after construction apart from the returned Pose.
 */
public class PoseHistory {
    private final long[] times;
    private final double[] xs, ys, headings;
    private int start = 0, size = 0;

    public PoseHistory(int capacity) {
        times = new long[capacity];
        xs = new double[capacity];
        ys = new double[capacity];
        headings = new double[capacity];
    }

    public void clear() {
        start = 0;
        size = 0;
    }

    /** Records the pose at {@code timeNanos}; timestamps must be non-decreasing. */
    public void add(long timeNanos, Pose pose) {
        int i;
        if (size < times.length) {
            i = (start + size) % times.length;
            size++;
        } else {
            i = start;
            start = (start + 1) % times.length;
        }
        times[i] = timeNanos;
        xs[i] = pose.x();
        ys[i] = pose.y();
        headings[i] = pose.heading();
    }

    /**
     * Shifts every stored pose by the same correction, so poses recorded before a relocalization stay
     * consistent with the corrected pose (otherwise the correction would be counted as motion).
     */
    public void shift(double dx, double dy, double dHeading) {
        for (int n = 0; n < size; n++) {
            int i = (start + n) % times.length;
            xs[i] += dx;
            ys[i] += dy;
            headings[i] = LimelightFieldCoordinates.normalizeSigned(headings[i] + dHeading);
        }
    }

    /**
     * The pose at {@code timeNanos}, linearly interpolated between recorded samples, or null if that
     * time is outside the recorded window (too old, or newer than the latest sample).
     */
    public Pose at(long timeNanos) {
        if (size == 0) return null;
        int first = start;
        int last = (start + size - 1) % times.length;
        if (timeNanos < times[first] || timeNanos > times[last]) return null;

        for (int n = size - 1; n > 0; n--) {
            int hi = (start + n) % times.length;
            int lo = (start + n - 1) % times.length;
            if (timeNanos >= times[lo]) {
                long span = times[hi] - times[lo];
                double t = span > 0 ? (double) (timeNanos - times[lo]) / span : 1.0;
                double dHeading = LimelightFieldCoordinates.normalizeSigned(headings[hi] - headings[lo]);
                return new Pose(
                        xs[lo] + (xs[hi] - xs[lo]) * t,
                        ys[lo] + (ys[hi] - ys[lo]) * t,
                        LimelightFieldCoordinates.normalizeSigned(headings[lo] + dHeading * t)
                );
            }
        }
        return new Pose(xs[first], ys[first], headings[first]);
    }
}
