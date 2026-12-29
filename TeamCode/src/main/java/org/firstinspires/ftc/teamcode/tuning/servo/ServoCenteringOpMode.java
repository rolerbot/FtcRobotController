package org.firstinspires.ftc.teamcode.tuning.servo;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Center Servos", group = "Tuning")
public class ServoCenteringOpMode extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry.addLine("Press Start to set turret, hood, and trapa servos to 0.5");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        ServoCentering.initialize(hardwareMap);
        telemetry.addLine("Five servos commanded to 0.5");
        telemetry.update();
        while (opModeIsActive()) idle();
    }
}
