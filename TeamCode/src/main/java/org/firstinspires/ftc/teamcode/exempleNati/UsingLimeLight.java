package org.firstinspires.ftc.teamcode.exempleNati;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;


@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "UsingLimeLight", group = "Linear Opmode")
public class UsingLimeLight extends LinearOpMode {
    private Limelight3A limelight;
    private LLResult result;
    private int IdTag = 0;

    private void Initialize() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    private void SwitchPipleine(LLResult result)
    {
        this.result = limelight.getLatestResult();
        if (result != null) {
            double[] pythonOut = result.getPythonOutput();
            if (pythonOut != null && pythonOut.length >= 2 && pythonOut[0] > 0.5 && IdTag == 0) {
                this.IdTag = (int) pythonOut[1];
                limelight.pipelineSwitch(1);
            }
        }
    }

    public void runOpMode() {
        Initialize();
        waitForStart();

        while (opModeIsActive()) {
            result = limelight.getLatestResult();
            SwitchPipleine(result);
            telemetry.addData("LL", result);
            telemetry.update();
        }
        telemetry.update();
    }
}
