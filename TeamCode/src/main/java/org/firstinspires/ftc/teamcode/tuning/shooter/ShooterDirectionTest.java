package org.firstinspires.ftc.teamcode.tuning.shooter;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

/**
 * Test simplu: shooter1 si shooter2 se invart in directii diferite, cu aceeasi putere.
 * A = porneste, B = opreste, DPAD sus / jos = putere +/- 0.1
 */
@TeleOp(name = "Shooter Direction Test", group = "Tuning")
public class ShooterDirectionTest extends LinearOpMode {
    private static final double POWER_STEP = 0.1;

    @Override
    public void runOpMode() {
        DcMotorEx shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        DcMotorEx shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");

        // directii opuse; daca arunca invers, schimbati-le intre ele
        shooter1.setDirection(DcMotor.Direction.REVERSE);
        shooter2.setDirection(DcMotor.Direction.FORWARD);

        for (DcMotorEx motor : new DcMotorEx[] { shooter1, shooter2 }) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0);
        }

        double power = 0.3;
        boolean running = false;

        telemetry.addLine("A = pornit, B = oprit, DPAD sus/jos = putere");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) running = true;
            if (gamepad1.bWasPressed()) running = false;
            if (gamepad1.dpadUpWasPressed()) power += POWER_STEP;
            if (gamepad1.dpadDownWasPressed()) power -= POWER_STEP;
            power = Range.clip(power, 0, 1);

            shooter1.setPower(running ? power : 0);
            shooter2.setPower(running ? power : 0);

            telemetry.addData("Pornit", running);
            telemetry.addData("Putere", "%.1f", power);
            telemetry.addData("shooter1 (ticks/s)", "%.0f", shooter1.getVelocity());
            telemetry.addData("shooter2 (ticks/s)", "%.0f", shooter2.getVelocity());
            telemetry.update();
        }

        shooter1.setPower(0);
        shooter2.setPower(0);
    }
}
