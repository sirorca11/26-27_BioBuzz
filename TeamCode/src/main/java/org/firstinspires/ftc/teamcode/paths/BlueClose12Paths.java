package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class BlueClose12Paths {
    public Path ScorePreloads;
    public Path IntakeSpike2;
    public Path OpenGate;
    public Path PrepScoreSpike2;
    public Path ScoreSpike2;
    public Path IntakeSpike1;
    public Path PrepScoreSpike1;
    public Path ScoreSpike1;
    public Path IntakeSpike3;
    public Path PrepScoreSpike3;
    public Path ScoreSpike3;

    public BlueClose12Paths() {
        ScorePreloads = line(
                new Pose(26.000, 130.000),
                new Pose(52.000, 90.000)
        ).linear(Math.toRadians(143), Math.toRadians(137));

        IntakeSpike2 = curve(
                new Pose(52.000, 90.000),
                new Pose(66.788, 56.831),
                new Pose(41.169, 59.519),
                new Pose(10.071, 59.409)
        ).tangent();

        OpenGate = curve(
                new Pose(10.071, 59.409),
                new Pose(35.666, 59.443),
                new Pose(16.198, 64.941)
        ).constant(Math.toRadians(180));

        PrepScoreSpike2 = line(
                new Pose(16.198, 64.941),
                new Pose(52.743, 76.864)
        ).heading(Interpolator.constant(Math.toRadians(180)).reverse());

        ScoreSpike2 = line(
                new Pose(52.743, 76.864),
                new Pose(52.149, 90.149)
        ).linear(Math.toRadians(180), Math.toRadians(137));

        IntakeSpike1 = curve(
                new Pose(52.149, 90.149),
                new Pose(45.379, 83.528),
                new Pose(16.628, 83.650)
        ).tangent();

        PrepScoreSpike1 = line(
                new Pose(16.628, 83.650),
                new Pose(46.449, 88.644)
        ).constant(Math.toRadians(180));

        ScoreSpike1 = line(
                new Pose(46.449, 88.644),
                new Pose(52.000, 90.000)
        ).linear(Math.toRadians(180), Math.toRadians(137));

        IntakeSpike3 = curve(
                new Pose(52.000, 90.000),
                new Pose(63.704, 36.663),
                new Pose(50.574, 35.879),
                new Pose(10.752, 36.204)
        ).tangent();

        PrepScoreSpike3 = curve(
                new Pose(10.752, 36.204),
                new Pose(44.299, 49.474),
                new Pose(50.663, 84.303)
        ).reverseTangent();

        ScoreSpike3 = line(
                new Pose(50.663, 84.303),
                new Pose(60.149, 102.474)
        ).linear(Math.toRadians(180), Math.toRadians(142));
    }
}
