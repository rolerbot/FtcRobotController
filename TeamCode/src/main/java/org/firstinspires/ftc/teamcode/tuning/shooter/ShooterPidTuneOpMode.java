package org.firstinspires.ftc.teamcode.tuning.shooter;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "PID_Tune", group = "Linear Opmode")
public class ShooterPidTuneOpMode extends LinearOpMode {

    private GamepadEx ct1;
    private ShooterPidTune tunarepid;

    private void Initialize() {
        ct1 = new GamepadEx(gamepad1);
        tunarepid = new ShooterPidTune(ct1, telemetry);
        tunarepid.Initialize(hardwareMap);
    }

    @Override
    public void runOpMode() {
        Initialize();
        waitForStart();

        try {
            while (opModeIsActive()) {
                tunarepid.Run();
                idle();
            }
        } finally {
            tunarepid.Stop();
        }
    }
}
