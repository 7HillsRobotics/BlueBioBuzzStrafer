package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance shooting-only auto with its own editable path. */
@Config
@Autonomous(name = "BIOBUZZ Shoot Only Red", group = "BIOBUZZ")
public class AutoShootingOnlyRed extends AutoMain {
    // Start pose in Road Runner field coordinates (inches, heading in degrees).
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 0.0;

    @Override
    protected String getAlliance() {
        return "RED";
    }

    @Override
    protected Routine getRoutine() {
        return Routine.SHOOT_ONLY;
    }

    @Override
    protected AutoPath getPath() {
        return new AutoPath(
                new Pose2d(startXInches, startYInches, Math.toRadians(startHeadingDegrees)),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0
        );
    }
}

