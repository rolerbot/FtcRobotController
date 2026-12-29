package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.localization.RobotPinpoint;
import org.firstinspires.ftc.teamcode.robotSubsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.robotSubsystems.Intake;
import org.firstinspires.ftc.teamcode.util.Color;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "RobotAlbastru", group = "Linear Opmode")
public class TeleOpAlbastru extends LinearOpMode {
    Drivetrain drivetrain;
    Intake intake;
    RobotPinpoint pinpoint;
    private GamepadEx ct1, ct2;

    private void MapControlerButtons() {
        ct1 = new GamepadEx(gamepad1);
        ct2 = new GamepadEx(gamepad2);
    }

    private void Initialize() {
        MapControlerButtons();
    }

    private void InitAfter() {

        drivetrain = new Drivetrain(ct1);
        drivetrain.Initialize(hardwareMap);
        drivetrain.setStartingSpeed(1.0);

        intake = new Intake(ct1);
        intake.Initialize(hardwareMap);

        pinpoint = new RobotPinpoint(hardwareMap, ct1, Color.BLUE);
    }

    public void runOpMode() {
        Initialize();
        waitForStart();
        InitAfter();

        while (opModeIsActive()) {
            pinpoint.Run();
            drivetrain.Run();
            intake.Run();
            telemetry.addData("Pozitie", "X %.1f  Y %.1f  H %.1f",
                    pinpoint.getX(), pinpoint.getY(), pinpoint.getHeading());
            telemetry.update();
        }
        telemetry.update();
    }
}
