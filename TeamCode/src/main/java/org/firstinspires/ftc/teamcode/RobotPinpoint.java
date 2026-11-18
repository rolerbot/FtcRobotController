package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class RobotPinpoint
{
    private boolean isBlue;
    private GoBildaPinpointDriver pinpoint;

    public RobotPinpoint(boolean isBlue) {
        this.isBlue = isBlue;
    }

    public void SetInitialPosition(double x, double y, double heading) {
        Pose2d pose = new Pose2d(x, y, AngleUnit(heading));
        pinpoint.setPosition(pose);
    }
}
