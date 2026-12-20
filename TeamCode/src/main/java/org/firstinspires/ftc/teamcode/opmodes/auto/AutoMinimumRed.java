package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RED alliance minimum autonomous mode. */
@Config
@Autonomous(name = "BIOBUZZ Minimum Red", group = "BIOBUZZ")
public class AutoMinimumRed extends AutoMain {
    // Measure these from field center to robot center; see BioBuzzField's start-pose steps.
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 0.0;

    @Override
    protected String getAlliance() {
        return "RED";
    }

    @Override
    protected Routine getRoutine() {
        return Routine.MINIMUM;
    }

    @Override
    protected AutoPath getPath() {
        return new AutoPath(
                new Pose2d(startXInches, startYInches, Math.toRadians(startHeadingDegrees)),
                BioBuzzField.location(BioBuzzField.Location.LOADING_ZONE, BioBuzzField.Alliance.RED),
                BioBuzzField.location(BioBuzzField.Location.FIELD_CENTER, BioBuzzField.Alliance.RED),
                0.0
        );
    }
}

