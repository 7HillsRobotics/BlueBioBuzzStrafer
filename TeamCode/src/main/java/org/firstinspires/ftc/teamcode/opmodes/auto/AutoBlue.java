package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance two-tip auto with its own editable path. */
@Config
@Autonomous(name = "BIOBUZZ Two Tip Auto Blue", group = "BIOBUZZ")
public class AutoBlue extends AutoMain {
    // Start pose in Road Runner field coordinates (inches, heading in degrees).
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 0.0;
    // Robot-relative collection route from the configured start pose.
    public static double secondVolleyXInches = 0.0;
    public static double secondVolleyYInches = 0.0;
    public static double secondVolleyCollectionSeconds = 1.5;

    @Override
    protected String getAlliance() {
        return "BLUE";
    }

    @Override
    protected Routine getRoutine() {
        return Routine.TWO_TIP;
    }

    @Override
    protected AutoPath getPath() {
        return new AutoPath(
                new Pose2d(startXInches, startYInches, Math.toRadians(startHeadingDegrees)),
                0.0,
                0.0,
                secondVolleyXInches,
                secondVolleyYInches,
                secondVolleyCollectionSeconds
        );
    }
}

