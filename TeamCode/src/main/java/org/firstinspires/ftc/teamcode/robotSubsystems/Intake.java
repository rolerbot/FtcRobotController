package org.firstinspires.ftc.teamcode.robotSubsystems;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake implements Subsystem {
    private DcMotorEx MotorIntake;
    private DcMotorEx MotorIntake2;
    private final GamepadEx ct1;
    private Shooter shooter;
    private boolean shooting;
    private boolean feeding = false;
    private static final double INTAKE_POWER = 0.3;
    private static final double FEED_POWER = 0.3;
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

        MotorIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        MotorIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        MotorIntake.setDirection(DcMotor.Direction.REVERSE);
        MotorIntake.setPower(0);

        MotorIntake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        MotorIntake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        MotorIntake2.setDirection(DcMotor.Direction.FORWARD);
        MotorIntake2.setPower(0);

        shooter = new Shooter(ct1, this);
        shooter.init(hwMap);
    }

    public void setShooting(boolean shooting, boolean feeding) {
        this.shooting = shooting;
        this.feeding = feeding;
    }

    public void Stop() {
        shooter.stop();
        shooting = false;
        feeding = false;
        MotorIntake.setPower(0);
        MotorIntake2.setPower(0);
    }
    public void Run()
    {
        shooter.run();
        double power = shooting ? (feeding ? FEED_POWER : 0)
                : ct1.gamepad.left_trigger > 0.1 ? INTAKE_POWER : 0;
        MotorIntake.setPower(power);
        MotorIntake2.setPower(power);
    }
}
