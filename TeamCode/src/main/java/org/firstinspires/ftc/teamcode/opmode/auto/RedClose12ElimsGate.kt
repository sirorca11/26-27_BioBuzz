package org.firstinspires.ftc.teamcode.opmode.auto

import com.arcrobotics.ftclib.command.InstantCommand
import com.arcrobotics.ftclib.command.ParallelCommandGroup
import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.arcrobotics.ftclib.command.WaitCommand
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.command.auto.PedroCommand
import org.firstinspires.ftc.teamcode.command.intake.IntakeWithGateClosed
import org.firstinspires.ftc.teamcode.command.launcher.FeedLauncherArtifacts
import org.firstinspires.ftc.teamcode.command.launcher.ManualHood
import org.firstinspires.ftc.teamcode.command.launcher.ManuallyLaunch
import org.firstinspires.ftc.teamcode.hardware.Robot
import org.firstinspires.ftc.teamcode.opmode.template.AutoTemplate
import org.firstinspires.ftc.teamcode.paths.RedCloseElims12GatePath
import kotlin.math.PI

@Autonomous(name = "Red Close 12 Elims Gate")
class RedClose12ElimsGate : AutoTemplate(Pose(112.0, 136.5, PI / 2)) {
    val command by lazy {
        SequentialCommandGroup(
            // score preloads
            ParallelCommandGroup(IntakeWithGateClosed(), ManuallyLaunch { 0.64 }, ManualHood { 0.2 }),

            PedroCommand(
                RedCloseElims12GatePath().ScorePreloads, follower
            ),
            WaitCommand(200),
            FeedLauncherArtifacts(),
            WaitCommand(1500),
            IntakeWithGateClosed(),

            // score first spike
            PedroCommand(
                RedCloseElims12GatePath().IntakeSpike1, follower
            ),

            // score first spike
            PedroCommand(
                RedCloseElims12GatePath().Path12, follower
            ),
            WaitCommand(500),

            PedroCommand(
                RedCloseElims12GatePath().ScoreSpike1, follower
            ),
            WaitCommand(200),
            FeedLauncherArtifacts(),
            WaitCommand(1500),
            IntakeWithGateClosed(),

            // score second spike
            PedroCommand(
                RedCloseElims12GatePath().AlignSpike2, follower
            ),
            PedroCommand(
                RedCloseElims12GatePath().IntakeSpike2, follower
            ),
            WaitCommand(500),
            PedroCommand(
                RedCloseElims12GatePath().ScoreSpike2, follower
            ),
            WaitCommand(200),
            FeedLauncherArtifacts(),
            WaitCommand(1500),
            IntakeWithGateClosed(),

            // score third spike
            PedroCommand(
                RedCloseElims12GatePath().PrepAlignSpike3, follower
            ),
            PedroCommand(
                RedCloseElims12GatePath().IntakeSpike3, follower
            ),
            WaitCommand(250),
            PedroCommand(
                RedCloseElims12GatePath().ScoreSpike3Part1, follower
            ),
            PedroCommand(
                RedCloseElims12GatePath().ScoreSpike3Part2, follower
            ),
            WaitCommand(200),
            FeedLauncherArtifacts(),

            WaitCommand(1500),
            IntakeWithGateClosed(),
            PedroCommand(
                RedCloseElims12GatePath().Leave, follower
            ),

            InstantCommand({ stop() })
        )
    }

    override fun initialize() {
        command
        follower.setPose(start)
    }


    override fun start() {
        super.start()

        Robot.scheduler.schedule(
            command
        )
    }

}