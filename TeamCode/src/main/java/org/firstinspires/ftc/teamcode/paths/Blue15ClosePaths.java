package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class Blue15ClosePaths {
    public Path ScorePreloads;
    public Path IntakeSpike2;
    public Path ScoreSpike2;
    public Path OpenGate1;
    public Path IntakeGate1;
    public Path ScoreGate1;

    public Blue15ClosePaths() {
        ScorePreloads = line(
                new Pose(26.000, 130.000),
                new Pose(52.000, 90.000)
        ).heading(Interpolator.linear(Math.toRadians(143), Math.toRadians(137)).reverse());

        IntakeSpike2 = curve(
                new Pose(52.000, 90.000),
                new Pose(53.000, 69.000),
                new Pose(60.000, 56.000),
                new Pose(10.000, 60.000)
        ).linear(Math.toRadians(137), Math.toRadians(180));

        ScoreSpike2 = curve(
                new Pose(10.000, 60.000),
                new Pose(22.000, 54.000),
                new Pose(35.000, 55.000),
                new Pose(52.000, 90.000)
        ).linear(Math.toRadians(180), Math.toRadians(137));

        OpenGate1 = curve(
                new Pose(52.000, 90.000),
                new Pose(34.000, 69.000),
                new Pose(15.000, 69.000)
        ).linear(Math.toRadians(137), Math.toRadians(90));

        IntakeGate1 = curve(
                new Pose(15.000, 69.000),
                new Pose(19.000, 53.000),
                new Pose(9.000, 47.000),
                new Pose(8.000, 54.000)
        ).linear(Math.toRadians(90), Math.toRadians(100));

        ScoreGate1 = curve(
                new Pose(8.000, 54.000),
                new Pose(39.000, 63.000),
                new Pose(52.000, 90.000)
        ).linear(Math.toRadians(100), Math.toRadians(137));
    }
}
