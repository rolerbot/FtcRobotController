package org.firstinspires.ftc.teamcode.tuning.shooter;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@TeleOp(name = "Shooter_Pretune", group = "Linear Opmode")
public class ShooterPretuneOpMode extends LinearOpMode {

    private GamepadEx ct1;
    private ShooterPretune preTunare;

    private void Initialize() {
        ct1 = new GamepadEx(gamepad1);
        preTunare = new ShooterPretune(ct1, telemetry);
        preTunare.Initialize(hardwareMap);
    }

    @Override
    public void runOpMode() {
        Initialize();
        waitForStart();

        while (opModeIsActive()) {
            preTunare.Run();
        }
    }
}
