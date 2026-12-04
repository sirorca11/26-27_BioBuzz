package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class BlueClose12PathsOld {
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

    double blueShootingAngle = 129.0 + 8.0;

    public BlueClose12PathsOld() {
        ScorePreloads = curve(
                new Pose(32.000, 136.500),
                new Pose(32.000, 107.000),
                new Pose(42.000, 104.000),
                new Pose(55.000, 88.000)
        ).reverseTangent();

        IntakeSpike1 = curve(
                new Pose(55.000, 88.000),
                new Pose(55.000, 84.000),
                new Pose(18.000, 84.000)
        ).constant(Math.toRadians(180));

        ScoreSpike1 = curve(
                new Pose(18.000, 84.000),
                new Pose(55.000, 84.000),
                new Pose(55.000, 88.000)
        ).linear(Math.toRadians(180), Math.toRadians(blueShootingAngle));

        AlignSpike2 = line(
                new Pose(55.000, 88.000),
                new Pose(55.000, 62.000)
        ).linear(Math.toRadians(blueShootingAngle), Math.toRadians(180));

        IntakeSpike2 = line(
                new Pose(55.000, 62.000),
                new Pose(11.000, 61.000)
        ).tangent();

        ScoreSpike2 = curve(
                new Pose(11.000, 61.000),
                new Pose(31.000, 52.000),
                new Pose(55.000, 88.000)
        ).linear(Math.toRadians(180), Math.toRadians(blueShootingAngle));

        PrepAlignSpike3 = line(
                new Pose(55.000, 88.000),
                new Pose(55.000, 82.000)
        ).linear(Math.toRadians(blueShootingAngle), Math.toRadians(270));

        IntakeSpike3 = curve(
                new Pose(55.000, 82.000),
                new Pose(67.000, 35.000),
                new Pose(44.000, 35.000),
                new Pose(11.000, 36.000)
        ).tangent();

        ScoreSpike3Part1 = line(
                new Pose(11.000, 36.000),
                new Pose(50.000, 81.000)
        ).constant(Math.toRadians(235));

        ScoreSpike3Part2 = line(
                new Pose(50.000, 81.000),
                new Pose(55.000, 88.000)
        ).linear(Math.toRadians(235), Math.toRadians(blueShootingAngle));

        Leave = line(
                new Pose(55.0, 88.0),
                new Pose(32.619, 65.053)
        ).constant(Math.toRadians(180));
    }
}