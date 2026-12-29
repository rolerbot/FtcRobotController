package org.firstinspires.ftc.teamcode.tuning.shooter;

import com.arcrobotics.ftclib.gamepad.ButtonReader;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robotSubsystems.Subsystem;

/** Shooter, hood and two-motor feeder tuner on one gamepad. */
public class ShooterPidTune implements Subsystem {
    private static final int SHOOTER = 0, HOOD = 1, FEEDER = 2;
    private static final double HOOD_STEP = 0.01;
    private static final double[] STEPS = {10.0, 1.0, 0.1, 0.01, 0.001};

    private final GamepadEx gamepad;
    private final Telemetry telemetry;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private Servo hoodLeft, hoodRight;
    private int mode = SHOOTER, stepIndex = 1;
    private final double[] targetVelocity = {1100, 2050}; // shooter, feeder
    private final double[] p = {10, 14};
    private final double[] f = {13, 11};
    private double hoodPosition = 0.5;
    private final boolean[] active = new boolean[2]; // shooter, feeder
    private boolean lastX;

    private ButtonReader stepButton, fUp, fDown, pUp, pDown;
    private ButtonReader start, stop, velocityUp, velocityDown;

    public ShooterPidTune(GamepadEx gamepad, Telemetry telemetry) {
        this.gamepad = gamepad;
        this.telemetry = telemetry;
    }

    public void LinkComponents(HardwareMap hardwareMap) {
        motors[0] = hardwareMap.get(DcMotorEx.class, "shooter1");
        motors[1] = hardwareMap.get(DcMotorEx.class, "shooter2");
        motors[2] = hardwareMap.get(DcMotorEx.class, "feeder");
        motors[3] = hardwareMap.get(DcMotorEx.class, "feeder2");
        hoodLeft = hardwareMap.get(Servo.class, "hoodLeft");
        hoodRight = hardwareMap.get(Servo.class, "hoodRight");
    }

    public void Initialize(HardwareMap hardwareMap) {
        LinkComponents(hardwareMap);

        stepButton = new ButtonReader(gamepad, GamepadKeys.Button.B);
        fUp = new ButtonReader(gamepad, GamepadKeys.Button.DPAD_LEFT);
        fDown = new ButtonReader(gamepad, GamepadKeys.Button.DPAD_RIGHT);
        pUp = new ButtonReader(gamepad, GamepadKeys.Button.DPAD_UP);
        pDown = new ButtonReader(gamepad, GamepadKeys.Button.DPAD_DOWN);
        start = new ButtonReader(gamepad, GamepadKeys.Button.A);
        stop = new ButtonReader(gamepad, GamepadKeys.Button.Y);
        velocityUp = new ButtonReader(gamepad, GamepadKeys.Button.RIGHT_BUMPER);
        velocityDown = new ButtonReader(gamepad, GamepadKeys.Button.LEFT_BUMPER);

        for (int i = 0; i < motors.length; i++) {
            DcMotorEx motor = motors[i];
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            // Both pairs are mounted facing opposite directions.
            motor.setDirection(i % 2 == 0 ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            motor.setVelocity(0);
        }
        hoodLeft.setPosition(hoodPosition);
        hoodRight.setPosition(hoodPosition);
    }

    public void Run() {
        boolean x = gamepad.gamepad.x;
        boolean changedMode = x && !lastX;
        lastX = x;
        if (changedMode) {
            mode = (mode + 1) % 3;
        }

        stepButton.readValue();
        fUp.readValue();
        fDown.readValue();
        pUp.readValue();
        pDown.readValue();
        start.readValue();
        stop.readValue();
        velocityUp.readValue();
        velocityDown.readValue();

        if (mode == HOOD) {
            if (pUp.wasJustPressed()) hoodPosition += HOOD_STEP;
            if (pDown.wasJustPressed()) hoodPosition -= HOOD_STEP;
            hoodPosition = Range.clip(hoodPosition, 0, 1);
            hoodLeft.setPosition(hoodPosition);
            hoodRight.setPosition(hoodPosition);
        } else {
            int tuningIndex = mode == SHOOTER ? 0 : 1;
            int motorIndex = mode == SHOOTER ? 0 : 2;
            if (stepButton.wasJustPressed()) stepIndex = (stepIndex + 1) % STEPS.length;
            if (fUp.wasJustPressed()) f[tuningIndex] += STEPS[stepIndex];
            if (fDown.wasJustPressed()) f[tuningIndex] -= STEPS[stepIndex];
            if (pUp.wasJustPressed()) p[tuningIndex] += STEPS[stepIndex];
            if (pDown.wasJustPressed()) p[tuningIndex] -= STEPS[stepIndex];
            p[tuningIndex] = Range.clip(p[tuningIndex], 0, 25);
            f[tuningIndex] = Range.clip(f[tuningIndex], 0, 25);

            if (velocityUp.wasJustPressed()) targetVelocity[tuningIndex] += 50;
            if (velocityDown.wasJustPressed()) targetVelocity[tuningIndex] -= 50;
            targetVelocity[tuningIndex] = Range.clip(targetVelocity[tuningIndex], 0, 5000);

            if (start.wasJustPressed()) active[tuningIndex] = true;
            if (stop.wasJustPressed()) active[tuningIndex] = false;

            PIDFCoefficients pidf = new PIDFCoefficients(p[tuningIndex], 0, 0, f[tuningIndex]);
            motors[motorIndex].setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            motors[motorIndex + 1].setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            telemetry.addData("P / F", "%.3f / %.3f", p[tuningIndex], f[tuningIndex]);
            telemetry.addData("PIDF step", "%.3f", STEPS[stepIndex]);
            telemetry.addData("Target velocity", "%.0f ticks/s", targetVelocity[tuningIndex]);
            telemetry.addData("Motor velocities", "%.0f / %.0f ticks/s",
                    motors[motorIndex].getVelocity(), motors[motorIndex + 1].getVelocity());
        }

        // Keep both pairs running at their own targets, even in HOOD mode.
        for (int pair = 0; pair < 2; pair++) {
            double command = active[pair] ? targetVelocity[pair] : 0;
            motors[pair * 2].setVelocity(command);
            motors[pair * 2 + 1].setVelocity(command);
        }

        telemetry.addData("Mode (X)", mode == SHOOTER ? "SHOOTER" : mode == HOOD ? "HOOD" : "FEEDER");
        telemetry.addData("Shooter / feeder active", "%s / %s", active[0], active[1]);
        telemetry.addData("Hood left/right", "%.4f / %.4f", hoodPosition, hoodPosition);
        telemetry.addLine("A/Y: selected pair on/off | B: PIDF step | bumpers: velocity");
        telemetry.addLine("D-pad: P/F in motor modes, up/down: hood in HOOD mode");
        telemetry.update();
    }

    public void Stop() {
        active[0] = false;
        active[1] = false;
        for (DcMotorEx motor : motors) {
            if (motor != null) motor.setVelocity(0);
        }
    }
}
