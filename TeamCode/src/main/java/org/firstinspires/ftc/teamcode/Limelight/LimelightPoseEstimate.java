package org.firstinspires.ftc.teamcode.Limelight;

import com.pedropathing.math.Pose;

/** One Limelight robot-pose measurement, already converted to Pedro coordinates. */
public class LimelightPoseEstimate {
    /** Robot pose in Pedro coordinates at the moment the frame was captured. */
    public final Pose pose;
    /** Whether {@link #pose}'s heading came from vision (MegaTag1 with enough tags) or odometry. */
    public final boolean headingFromVision;
    public final boolean megaTag2;
    public final int tagCount;
    public final double avgTagDistanceIn;
    /** System.nanoTime() at which the camera captured the frame (latency-corrected). */
    public final long captureTimeNanos;
    /** Total delay from capture to now, in ms, when the estimate was built. */
    public final double latencyMs;

    public LimelightPoseEstimate(Pose pose, boolean headingFromVision, boolean megaTag2, int tagCount,
                                 double avgTagDistanceIn, long captureTimeNanos, double latencyMs) {
        this.pose = pose;
        this.headingFromVision = headingFromVision;
        this.megaTag2 = megaTag2;
        this.tagCount = tagCount;
        this.avgTagDistanceIn = avgTagDistanceIn;
        this.captureTimeNanos = captureTimeNanos;
        this.latencyMs = latencyMs;
    }

    @Override
    public String toString() {
        return String.format("x %.1f  y %.1f  h %.1f°  (%s, %d tag%s, %.0f in, %.0f ms)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                megaTag2 ? "MT2" : "MT1", tagCount, tagCount == 1 ? "" : "s",
                avgTagDistanceIn, latencyMs);
    }
}
