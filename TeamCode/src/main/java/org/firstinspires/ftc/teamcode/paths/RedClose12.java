package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class RedClose12 {
    public Path ScorePreloads;
    public Path IntakeSpike1;
    public Path ScoreSpike1;
    public Path AlignSpike2;
    public Path IntakeSpike2;
    public Path ScoreSpike2;
    public Path PrepAlignSpike3;
    public Path IntakeSpike3;
    public Path ScoreSpike3Part1;
    public Path ScoreSpike3Part2;
    public Path Leave;

    double shotAngle = 51 - 13;

    public RedClose12() {
        ScorePreloads = curve(
                new Pose(112.000, 136.500),
                new Pose(112.000, 107.000),
                new Pose(104.378, 101.771),
                new Pose(89.000, 88.000)
        ).reverseTangent()
        .with(Constants.foresightConfig.headingConstraint.at(0.05));

        IntakeSpike1 = curve(
                new Pose(89.000, 88.000),
                new Pose(89.000, 84.000),
                new Pose(130.0, 85.000)
        ).constant(Math.toRadians(0));

        ScoreSpike1 = curve(
                new Pose(130.0, 85.000),
                new Pose(89.000, 84.000),
                new Pose(89.000, 88.000)
        ).linear(Math.toRadians(0), Math.toRadians(shotAngle + 5))
        .with(Constants.foresightConfig.headingConstraint.at(0.05));

        AlignSpike2 = line(
                new Pose(89.000, 88.000),
                new Pose(89.000, 61.00)
        ).linear(Math.toRadians(shotAngle), Math.toRadians(0));

        IntakeSpike2 = line(
                new Pose(89.000, 61.00),
                new Pose(136.50, 61.00)
        ).tangent();

        ScoreSpike2 = curve(
                new Pose(136.50, 61.00),
                new Pose(113.000, 52.000),
                new Pose(89.000, 88.000)
        ).linear(Math.toRadians(0), Math.toRadians(shotAngle))
        .with(Constants.foresightConfig.headingConstraint.at(0.05));

        PrepAlignSpike3 = line(
                new Pose(89.000, 88.000),
                new Pose(89.000, 82.000)
        ).linear(Math.toRadians(shotAngle - 2), Math.toRadians(-90));

        IntakeSpike3 = curve(
                new Pose(89.000, 82.000),
                new Pose(77.000, 29.000),
                new Pose(100.000, 35.000),
                new Pose(137.000, 38.000)
        ).tangent();

        ScoreSpike3Part1 = line(
                new Pose(137.000, 38.000),
                new Pose(94.000, 81.000)
        ).constant(Math.toRadians(-55));

        ScoreSpike3Part2 = line(
                new Pose(94.000, 81.000),
                new Pose(89.000, 88.000)
        ).linear(Math.toRadians(-55), Math.toRadians(shotAngle - 2))
        .with(Constants.foresightConfig.headingConstraint.at(0.008));

        Leave = line(
                new Pose(89.000, 88.000),
                new Pose(89.000, 68.000)
        ).linear(Math.toRadians(shotAngle - 5), Math.toRadians(0));
    }
}

