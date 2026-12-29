package org.firstinspires.ftc.teamcode.tuning.feeder;

import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import com.arcrobotics.ftclib.gamepad.ButtonReader;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import org.firstinspires.ftc.teamcode.robotSubsystems.Subsystem;


public class FeederTune implements Subsystem {
    private DcMotorEx feeder;
    private boolean active = false;
    private GamepadEx ct1;
    private Telemetry telemetry;
    private double currenttargetVelocity = 2050;
    double F = 11;
    double P = 14;
    double[] stepsizes = { 10.0, 1.0, 0.1, 0.01, 0.001 };
    int stepIndex = 1;

    ButtonReader stepIncrease;
    ButtonReader Fincrease;
    ButtonReader Fdecrease;
    ButtonReader Pincrease;
    ButtonReader Pdecrease;
    ButtonReader start;
    ButtonReader stop;
    ButtonReader Vel_Up;
    ButtonReader Vel_Dn;

    public FeederTune(GamepadEx ct, Telemetry telemetry)
    {
        this.ct1 = ct;
        this.telemetry = telemetry;
    }

    public void LinkComponents(HardwareMap hwMap)
    {
        feeder = hwMap.get(DcMotorEx.class, "feeder");
    }

    public void Initialize(HardwareMap hwMap) {
        LinkComponents(hwMap);

        stepIncrease = new ButtonReader(ct1, GamepadKeys.Button.B);
        Fincrease = new ButtonReader(ct1, GamepadKeys.Button.DPAD_LEFT);
        Fdecrease = new ButtonReader(ct1, GamepadKeys.Button.DPAD_RIGHT);
        Pincrease = new ButtonReader(ct1, GamepadKeys.Button.DPAD_UP);
        Pdecrease = new ButtonReader(ct1, GamepadKeys.Button.DPAD_DOWN);
        start       = new ButtonReader(ct1, GamepadKeys.Button.A);
        stop        = new ButtonReader(ct1, GamepadKeys.Button.Y);
        Vel_Up = new ButtonReader(ct1, GamepadKeys.Button.RIGHT_BUMPER);
        Vel_Dn = new ButtonReader(ct1, GamepadKeys.Button.LEFT_BUMPER);


        feeder.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        feeder.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        feeder.setDirection(DcMotor.Direction.REVERSE);
        feeder.setPower(0);
    }

    public void Apas() {

        stepIncrease.readValue();
        Fincrease.readValue();
        Fdecrease.readValue();
        Pincrease.readValue();
        Pdecrease.readValue();
        start.readValue();
        stop.readValue();
        Vel_Up.readValue();
        Vel_Dn.readValue();

        if (start.wasJustPressed())
        {
            active = true;
            feeder.setVelocity(currenttargetVelocity);
        }

        if(active == true)
        {
            if (stepIncrease.wasJustPressed())
                stepIndex = (stepIndex + 1) % stepsizes.length;

            if (Fincrease.wasJustPressed())
                F += stepsizes[stepIndex];

            if (Fdecrease.wasJustPressed())
                F -= stepsizes[stepIndex];

            if (Pincrease.wasJustPressed())
                P += stepsizes[stepIndex];

            if (Pdecrease.wasJustPressed())
                P -= stepsizes[stepIndex];

            if (Vel_Up.wasJustPressed()) {
                currenttargetVelocity += 50;
                currenttargetVelocity = Math.min(5000, currenttargetVelocity);
                feeder.setVelocity(currenttargetVelocity);
            }

            if (Vel_Dn.wasJustPressed()) {
                currenttargetVelocity -= 50;
                currenttargetVelocity = Math.max(0, currenttargetVelocity);
                feeder.setVelocity(currenttargetVelocity);
            }


            F = Math.max(0, Math.min(25, F));
            P = Math.max(0, Math.min(25, P));
            PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
            feeder.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

            if (stop.wasJustPressed()) {
                Stop();
            }

        }

        telemetry.addData("Active", active);
        telemetry.addData("Step size", "%.3f", stepsizes[stepIndex]);
        telemetry.addData("P", "%.3f", P);
        telemetry.addData("F", "%.3f", F);
        telemetry.addData("Target velocity (ticks/s)", "%.0f", currenttargetVelocity);
        telemetry.addData("Feeder velocity (ticks/s)", "%.0f", feeder.getVelocity());
        telemetry.update();


    }

    public void Run()
    {
        Apas();
    }

    public void Stop()
    {
        feeder.setVelocity(0);
        active = false;
    }
}
