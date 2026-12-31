package org.firstinspires.ftc.teamcode.tuning.servo;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Finds servo positions; values are displayed but not saved. */
@TeleOp(name = "Servo Position Tune", group = "Tuning")
public class ServoPositionTuneOpMode extends LinearOpMode {
    private static final String[] NAMES = {"Turret", "Hood", "Trapa", "Sweep"};
    private static final double[] INITIAL = {0.0, 0.5, 0.5, 0.5};
    private static final double[] STEPS = {0.01, 0.001, 0.05};
    private static final double DEADBAND = 0.15;
    private static final double STICK_SPEED = 0.05;
    private static final double REPEAT_SECONDS = 0.10;

    @Override
    public void runOpMode() {
        Servo[][] groups = {
                {hardwareMap.get(Servo.class, "servoRight"),
                        hardwareMap.get(Servo.class, "servoLeft")},
                {hardwareMap.get(Servo.class, "hoodLeft"),
                        hardwareMap.get(Servo.class, "hoodRight")},
                {hardwareMap.get(Servo.class, "trapa")},
                {hardwareMap.get(Servo.class, "servoSweep"),
                        hardwareMap.get(Servo.class, "servoSweep2")}
        };
        double[] positions = INITIAL.clone();
        int mode = 0, stepIndex = 0, lastDirection = 0;
        boolean lastX = false, lastB = false;
        ElapsedTime repeat = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        telemetry.addLine("X: next group | B: change step");
        telemetry.addLine("D-pad left/right: step | right stick left/right: fine movement");
        telemetry.addLine("All servos start at their initial tuning positions.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        for (int i = 0; i < groups.length; i++) {
            for (Servo servo : groups[i]) servo.setPosition(positions[i]);
        }
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();
            if (gamepad1.x && !lastX) {
                mode = (mode + 1) % groups.length;
                lastDirection = 0;
                repeat.reset();
            }
            if (gamepad1.b && !lastB) stepIndex = (stepIndex + 1) % STEPS.length;
            int direction = gamepad1.dpad_right == gamepad1.dpad_left ? 0
                    : gamepad1.dpad_right ? 1 : -1;
            if (direction != 0 && (direction != lastDirection || repeat.seconds() >= REPEAT_SECONDS)) {
                positions[mode] += direction * STEPS[stepIndex];
                repeat.reset();
            }
            double stick = gamepad1.right_stick_x;
            if (direction == 0 && Math.abs(stick) > DEADBAND) {
                double amount = (Math.abs(stick) - DEADBAND) / (1.0 - DEADBAND);
                positions[mode] += Math.signum(stick) * amount * STICK_SPEED * dt;
            }
            positions[mode] = Range.clip(positions[mode], 0, 1);
            for (Servo servo : groups[mode]) servo.setPosition(positions[mode]);

            telemetry.addData("Selected (X)", NAMES[mode]);
            for (int i = 0; i < groups.length; i++) {
                telemetry.addData(NAMES[i], "%.4f%s", positions[i], i == mode ? "  <" : "");
            }
            telemetry.addData("D-pad step (B)", "%.3f", STEPS[stepIndex]);
            telemetry.addLine("D-pad left/right: step | right stick: fine movement");
            telemetry.update();
            lastX = gamepad1.x;
            lastB = gamepad1.b;
            lastDirection = direction;
            idle();
        }
    }
}
