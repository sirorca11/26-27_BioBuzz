package org.firstinspires.ftc.teamcode.opmode.auto

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import com.pedropathing.math.Pose
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import org.firstinspires.ftc.teamcode.hardware.Robot
import org.firstinspires.ftc.teamcode.opmode.template.AutoTemplate

@Autonomous(name = "Blank Auto")
class BlankAuto : AutoTemplate(Pose.zero()) {
    val command by lazy { }

    override fun initialize() {
        command
        follower.setPose(start)
    }

    override fun start() {
        super.start()

        Robot.scheduler.schedule(
            SequentialCommandGroup(

            ),
        )
    }
}