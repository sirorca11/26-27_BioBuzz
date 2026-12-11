package org.firstinspires.ftc.teamcode.BioBuzz;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue Driver Controlled", group = "BioBuzz")
public class BlueDriverControlled extends TurretDriverControlled {
    @Override
    protected double aimX() {
        return 84.0;
    }
}
