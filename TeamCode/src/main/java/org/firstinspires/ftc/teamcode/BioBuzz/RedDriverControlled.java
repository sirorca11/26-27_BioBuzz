package org.firstinspires.ftc.teamcode.BioBuzz;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red Driver Controlled", group = "BioBuzz")
public class RedDriverControlled extends TurretDriverControlled {
    @Override
    protected double aimX() {
        return 57.5;
    }
}
