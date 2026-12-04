package org.firstinspires.ftc.teamcode.Limelight;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.hardware.Globals;

/**
 * Corrects Pedro's odometry pose using Limelight AprilTag botpose, automatically, every loop.
 *
 * Call {@link #update(Follower)} once per loop right after {@code follower.update()}. Each new
 * Limelight frame is checked against the gates in {@link LimelightConfig}; a frame that passes is
 * latency-compensated (odometry motion since capture is replayed onto it) and blended into the
 * follower's pose. Large disagreements are only accepted after several consecutive frames agree,
 * and then snap straight to the vision pose (recovers from a badly lost localizer without letting a
 * single bad frame throw the robot off).
 *
 * If no Limelight is configured in the robot configuration the relocalizer stays inert
 * ({@link Status#NO_DEVICE}) instead of crashing the OpMode.
 */
public class LimelightRelocalizer {
    public enum Status {
        NO_DEVICE, DISABLED, DISABLED_IN_AUTO, NO_RESULT, STALE, TOO_FEW_TAGS, TOO_FAR,
        MOVING_TOO_FAST, OFF_FIELD, JUMP_PENDING, RATE_LIMITED, ALREADY_ACCURATE, APPLIED
    }

    private static final int HISTORY_SIZE = 64; // ~0.6 s at a 10 ms loop; latency is < ~100 ms
    private static final double METERS_TO_INCHES = 39.3701;
    /** Pose change between two loops too large to be real motion. */
    private static final double TELEPORT_IN = 6.0;
    private static final double TELEPORT_RAD = Math.toRadians(30.0);

    private final Limelight3A limelight;
    private final PoseHistory history = new PoseHistory(HISTORY_SIZE);

    private Status status;
    private LimelightPoseEstimate lastEstimate;
    private long lastFrameStamp = Long.MIN_VALUE;
    private long lastApplyNanos = Long.MIN_VALUE;
    private int appliedCount = 0;
    private double lastCorrectionIn = 0.0;
    private double lastCorrectionDeg = 0.0;

    private int jumpFrames = 0;
    private Pose lastJumpPose = null;
    private Pose lastRecordedPose = null;

    /**
     * Looks up the Limelight by its robot-configuration name and starts it. Returns an inert
     * relocalizer if the device is missing.
     */
    public static LimelightRelocalizer create(HardwareMap hardwareMap, String deviceName) {
        return new LimelightRelocalizer(hardwareMap.tryGet(Limelight3A.class, deviceName));
    }

    public LimelightRelocalizer(Limelight3A limelight) {
        this.limelight = limelight;
        if (limelight == null) {
            status = Status.NO_DEVICE;
            return;
        }
        status = Status.NO_RESULT;
        limelight.setPollRateHz(LimelightConfig.POLL_RATE_HZ);
        limelight.pipelineSwitch(LimelightConfig.PIPELINE);
        limelight.start();
    }

    /** Process the latest Limelight frame and, if it is trustworthy, correct the follower's pose. */
    public void update(Follower follower) {
        long now = System.nanoTime();
        Pose current = follower.pose();
        // Something else teleported the pose (setPose at OpMode start, a relocalize button, ...):
        // older history no longer lines up with the current frame, so drop it.
        if (lastRecordedPose != null && (Math.hypot(current.x() - lastRecordedPose.x(),
                current.y() - lastRecordedPose.y()) > TELEPORT_IN
                || Math.abs(LimelightFieldCoordinates.normalizeSigned(
                        current.heading() - lastRecordedPose.heading())) > TELEPORT_RAD)) {
            resetHistory();
        }
        history.add(now, current);
        lastRecordedPose = current;

        if (limelight == null) return;

        if (LimelightConfig.USE_MEGATAG2) {
            // MegaTag2 needs the robot's field heading every loop, in the Limelight's field frame.
            limelight.updateRobotOrientation(
                    LimelightFieldCoordinates.pedroHeadingToFtcYawDegrees(current.heading()));
        }

        if (!LimelightConfig.ENABLED) {
            status = Status.DISABLED;
            return;
        }
        if (Globals.AUTO && !LimelightConfig.APPLY_IN_AUTO) {
            status = Status.DISABLED_IN_AUTO;
            return;
        }

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            status = Status.NO_RESULT;
            return;
        }
        long frameStamp = result.getControlHubTimeStampNanos();
        if (frameStamp == lastFrameStamp) return; // already handled this frame; keep last status
        lastFrameStamp = frameStamp;

        if (result.getStaleness() > LimelightConfig.MAX_STALENESS_MS) {
            status = Status.STALE;
            return;
        }
        int tags = result.getBotposeTagCount();
        if (tags < LimelightConfig.MIN_TAGS) {
            status = Status.TOO_FEW_TAGS;
            return;
        }
        double avgDistIn = result.getBotposeAvgDist() * METERS_TO_INCHES;
        if (avgDistIn > LimelightConfig.MAX_TAG_DISTANCE_IN) {
            status = Status.TOO_FAR;
            return;
        }
        Velocity v = follower.velocity();
        if (v.linSpeed() > LimelightConfig.MAX_LINEAR_SPEED_IN_PER_S
                || Math.abs(Math.toDegrees(v.omega)) > LimelightConfig.MAX_ANGULAR_SPEED_DEG_PER_S) {
            status = Status.MOVING_TOO_FAST;
            return;
        }

        // When the camera captured this frame, and where odometry thought the robot was then.
        double latencyMs = result.getStaleness() + result.getCaptureLatency()
                + result.getTargetingLatency() + result.getParseLatency();
        long captureNanos = now - (long) (latencyMs * 1e6);
        Pose odomAtCapture = history.at(captureNanos);
        if (odomAtCapture == null) odomAtCapture = current; // no history yet: skip compensation

        LimelightPoseEstimate estimate = buildEstimate(result, tags, avgDistIn, odomAtCapture,
                captureNanos, latencyMs);
        if (estimate == null) {
            status = Status.NO_RESULT;
            return;
        }
        lastEstimate = estimate;

        if (!LimelightFieldCoordinates.isOnField(estimate.pose, LimelightConfig.FIELD_MARGIN_IN)) {
            status = Status.OFF_FIELD;
            return;
        }

        // Latency compensation: vision pose at capture + odometry motion since capture.
        Pose visionNow = new Pose(
                estimate.pose.x() + (current.x() - odomAtCapture.x()),
                estimate.pose.y() + (current.y() - odomAtCapture.y()),
                LimelightFieldCoordinates.normalizeSigned(estimate.pose.heading()
                        + (current.heading() - odomAtCapture.heading()))
        );

        double errX = visionNow.x() - current.x();
        double errY = visionNow.y() - current.y();
        double errH = LimelightFieldCoordinates.normalizeSigned(visionNow.heading() - current.heading());
        double errDist = Math.hypot(errX, errY);

        double positionGain = LimelightConfig.POSITION_GAIN;
        double headingGain = estimate.headingFromVision ? LimelightConfig.HEADING_GAIN : 0.0;

        if (errDist > LimelightConfig.MAX_JUMP_IN) {
            boolean agrees = lastJumpPose != null && Math.hypot(visionNow.x() - lastJumpPose.x(),
                    visionNow.y() - lastJumpPose.y()) <= LimelightConfig.JUMP_AGREEMENT_IN;
            jumpFrames = agrees ? jumpFrames + 1 : 1;
            lastJumpPose = visionNow;
            if (jumpFrames < LimelightConfig.JUMP_CONFIRM_FRAMES) {
                status = Status.JUMP_PENDING;
                return;
            }
            // Confirmed: the localizer is lost. Snap instead of blending.
            positionGain = 1.0;
            if (estimate.headingFromVision) headingGain = 1.0;
        } else {
            jumpFrames = 0;
            lastJumpPose = null;
        }

        if (now - lastApplyNanos < (long) (LimelightConfig.MIN_APPLY_INTERVAL_MS * 1e6)) {
            status = Status.RATE_LIMITED;
            return;
        }

        double dx = errX * positionGain;
        double dy = errY * positionGain;
        double dh = errH * headingGain;
        if (Math.hypot(dx, dy) < LimelightConfig.MIN_POSITION_CORRECTION_IN
                && Math.abs(Math.toDegrees(dh)) < LimelightConfig.MIN_HEADING_CORRECTION_DEG) {
            status = Status.ALREADY_ACCURATE;
            return;
        }

        follower.setPose(new Pose(current.x() + dx, current.y() + dy,
                LimelightFieldCoordinates.normalizeSigned(current.heading() + dh)));
        history.shift(dx, dy, dh);

        lastApplyNanos = now;
        appliedCount++;
        lastCorrectionIn = Math.hypot(dx, dy);
        lastCorrectionDeg = Math.toDegrees(dh);
        jumpFrames = 0;
        lastJumpPose = null;
        status = Status.APPLIED;
    }

    private LimelightPoseEstimate buildEstimate(LLResult result, int tags, double avgDistIn,
                                                Pose odomAtCapture, long captureNanos, double latencyMs) {
        Pose3D mt1 = result.getBotpose();
        Pose3D mt2 = LimelightConfig.USE_MEGATAG2 ? result.getBotpose_MT2() : null;
        boolean useMt2 = isPresent(mt2);
        Pose3D positionSource = useMt2 ? mt2 : mt1;
        if (!isPresent(positionSource)) return null;

        Pose position = LimelightFieldCoordinates.toPedro(positionSource);

        // Heading: MegaTag1 only with enough tags (single-tag MT1 heading is noisy); otherwise keep
        // odometry's heading at capture time, which makes the heading correction exactly zero.
        boolean headingFromVision = tags >= LimelightConfig.MIN_TAGS_FOR_HEADING && isPresent(mt1);
        double heading = headingFromVision
                ? LimelightFieldCoordinates.toPedro(mt1).heading()
                : odomAtCapture.heading();

        return new LimelightPoseEstimate(new Pose(position.x(), position.y(), heading),
                headingFromVision, useMt2, tags, avgDistIn, captureNanos, latencyMs);
    }

    /** The SDK reports an all-zero pose when no solution exists. */
    private static boolean isPresent(Pose3D pose) {
        if (pose == null) return false;
        Position p = pose.getPosition();
        return p != null && (p.x != 0.0 || p.y != 0.0 || p.z != 0.0);
    }

    /** Forget pose history, e.g. after the pose was set manually (start of an OpMode). */
    public void resetHistory() {
        history.clear();
        jumpFrames = 0;
        lastJumpPose = null;
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }

    public boolean hasDevice() { return limelight != null; }
    public Status getStatus() { return status; }
    /** Latest estimate that passed the basic gates (may still have been rejected later). */
    public LimelightPoseEstimate getLastEstimate() { return lastEstimate; }
    public int getAppliedCount() { return appliedCount; }
    public double getLastCorrectionInches() { return lastCorrectionIn; }
    public double getLastCorrectionDegrees() { return lastCorrectionDeg; }
}
