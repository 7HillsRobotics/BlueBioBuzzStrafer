package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance minimum auto with its own editable path. */
@Config
@Autonomous(name = "BIOBUZZ Minimum Blue", group = "BIOBUZZ")
public class AutoMinimumBlue extends AutoMain {
    // Start pose in Road Runner field coordinates (inches, heading in degrees).
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 0.0;
    // Robot-relative diagonal from the back wall into the Loading Zone.
    public static double loadingZoneXInches = 12.0;
    public static double loadingZoneYInches = -12.0;

    @Override
    protected String getAlliance() {
        return "BLUE";
    }

    @Override
    protected Routine getRoutine() {
        return Routine.MINIMUM;
    }

    @Override
    protected AutoPath getPath() {
        return new AutoPath(
                new Pose2d(startXInches, startYInches, Math.toRadians(startHeadingDegrees)),
                loadingZoneXInches,
                loadingZoneYInches,
                0.0,
                0.0,
                0.0
        );
    }
}

