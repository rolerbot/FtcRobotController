package org.firstinspires.ftc.teamcode.Functiibot;

import com.arcrobotics.ftclib.gamepad.ButtonReader;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Subsystem;

public class Intake implements Subsystem {
    private DcMotorEx MotorIntake;
    private DcMotorEx MotorIntake2;
     ButtonReader Forward;
     ButtonReader Backward;
    private final GamepadEx ct1;
    private boolean isStarted = false;
    public Intake(GamepadEx ct)
    {
        this.ct1 = ct;
    }
    public void LinkComponents(HardwareMap hwMap) {

        MotorIntake = hwMap.get(DcMotorEx.class, "MotorIntake");
        MotorIntake2 = hwMap.get(DcMotorEx.class, "MotorIntake2");
    }

    public void Initialize(HardwareMap hwMap)
    {
        LinkComponents(hwMap);

        Forward = new ButtonReader(ct1, GamepadKeys.Button.DPAD_UP);
        Backward = new ButtonReader(ct1, GamepadKeys.Button.DPAD_DOWN);


        MotorIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        MotorIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        MotorIntake.setDirection(DcMotor.Direction.REVERSE);
        MotorIntake.setPower(0);

        MotorIntake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        MotorIntake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        MotorIntake2.setDirection(DcMotor.Direction.FORWARD);
        MotorIntake2.setPower(0);
    }

    public void Apas() {
        Forward.readValue();
        Backward.readValue();

        if (Forward.wasJustPressed()) {
            if (isStarted) {
                MotorIntake.setPower(0);
                MotorIntake2.setPower(0);
                isStarted = false;
            } else {
                MotorIntake.setPower(0.3);
                MotorIntake2.setPower(0.3);
                isStarted = true;
            }
        }

        if (Backward.wasJustPressed()) {
            if (isStarted) {
                MotorIntake.setPower(0);
                MotorIntake2.setPower(0);
                isStarted = false;
            } else {
                MotorIntake.setPower(-0.3);
                MotorIntake2.setPower(-0.3);
                isStarted = true;
            }
        }
    }
    public void Run()
    {
        Apas();
    }
}
