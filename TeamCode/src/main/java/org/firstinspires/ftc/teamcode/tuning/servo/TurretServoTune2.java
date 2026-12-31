package org.firstinspires.ftc.teamcode.tuning.servo;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Ca TurretServoTune, dar cu semnal complet 500-2500 us (SDK-ul da implicit 600-2400). */
@TeleOp(name = "Turet Servo Tune 2", group = "Tuning")
public class TurretServoTune2 extends LinearOpMode {
    private static final double MECHANICAL_CENTER = 0.671; // acelasi unghi ca 0.69 la 600-2400 us
    private static final double PULSE_MIN_US = 500;
    private static final double PULSE_MAX_US = 2500;
    private static final double REPEAT_SECONDS = 0.10;
    private static final double STICK_DEADBAND = 0.15;
    private static final double MAX_JOYSTICK_SPEED = 0.05; // servo position per second

    @Override
    public void runOpMode() {
        ServoImplEx rightServo = hardwareMap.get(ServoImplEx.class, "servoRight");
        ServoImplEx leftServo = hardwareMap.get(ServoImplEx.class, "servoLeft");
        rightServo.setPwmRange(new PwmControl.PwmRange(PULSE_MIN_US, PULSE_MAX_US));
        leftServo.setPwmRange(new PwmControl.PwmRange(PULSE_MIN_US, PULSE_MAX_US));
        double position = MECHANICAL_CENTER;
        double step = 0.01;
        int lastDpadDirection = 0;
        boolean lastB = false;
        ElapsedTime dpadRepeat = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        telemetry.addLine("D-pad left/right: both servos, adjustable step");
        telemetry.addLine("Right joystick left/right: proportional fine movement");
        telemetry.addLine("B: cycle D-pad step 0.01 / 0.001 / 0.05");
        telemetry.addLine("Record limits from telemetry.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        rightServo.setPosition(MECHANICAL_CENTER);
        leftServo.setPosition(MECHANICAL_CENTER);
        loopTimer.reset();

        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();
            double stickX = gamepad1.right_stick_x;
            int stickDirection = stickX > STICK_DEADBAND ? 1 : stickX < -STICK_DEADBAND ? -1 : 0;
            int dpadDirection = gamepad1.dpad_right == gamepad1.dpad_left ? 0
                    : gamepad1.dpad_right ? 1 : -1;
            boolean b = gamepad1.b;

            if (b && !lastB) step = step == 0.01 ? 0.001 : step == 0.001 ? 0.05 : 0.01;
            if (dpadDirection != 0 && (dpadDirection != lastDpadDirection
                    || dpadRepeat.seconds() >= REPEAT_SECONDS)) {
                position += dpadDirection * step;
                dpadRepeat.reset();
            }
            if (dpadDirection == 0 && stickDirection != 0) {
                double stickAmount = (Math.abs(stickX) - STICK_DEADBAND) / (1.0 - STICK_DEADBAND);
                position += stickDirection * stickAmount * MAX_JOYSTICK_SPEED * dt;
            }

            position = Range.clip(position, 0, 1);
            rightServo.setPosition(position);
            leftServo.setPosition(position);

            telemetry.addData("Both servos", "%.4f", position);
            telemetry.addData("Pulse (us)", "%.0f", PULSE_MIN_US + position * (PULSE_MAX_US - PULSE_MIN_US));
            telemetry.addData("Step", "%.3f", step);
            telemetry.addData("Joystick max speed", "%.2f position/s", MAX_JOYSTICK_SPEED);
            telemetry.update();

            lastDpadDirection = dpadDirection;
            lastB = b;
            idle();
        }
    }
}
