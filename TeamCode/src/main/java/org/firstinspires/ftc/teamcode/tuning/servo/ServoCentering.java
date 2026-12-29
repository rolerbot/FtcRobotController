package org.firstinspires.ftc.teamcode.tuning.servo;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/** Sets all five servos to 0.5; this is the measured mechanical center of the turret. */
public final class ServoCentering {
    private ServoCentering() { }

    public static void initialize(HardwareMap hardwareMap) {
        // Resolve every servo before moving any of them, so a missing name
        // cannot leave only part of the mechanism centered.
        Servo turretRight = hardwareMap.get(Servo.class, "servoRight");
        Servo turretLeft = hardwareMap.get(Servo.class, "servoLeft");
        Servo hoodLeft = hardwareMap.get(Servo.class, "hoodLeft");
        Servo hoodRight = hardwareMap.get(Servo.class, "hoodRight");
        Servo transferGate = hardwareMap.get(Servo.class, "trapa");

        turretRight.setPosition(0.5);
        turretLeft.setPosition(0.5);
        hoodLeft.setPosition(0.5);
        hoodRight.setPosition(0.5);
        transferGate.setPosition(0.5);
    }
}
