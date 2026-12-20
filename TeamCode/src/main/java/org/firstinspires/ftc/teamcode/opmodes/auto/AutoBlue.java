package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** BLUE alliance two-tip autonomous mode. */
@Config
@Autonomous(name = "BIOBUZZ Two Tip Auto Blue", group = "BIOBUZZ")
public class AutoBlue extends AutoMain {
    // Measure these from field center to robot center; see BioBuzzField's start-pose steps.
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 0.0;
    public static BioBuzzField.Location secondVolleyLocation = BioBuzzField.Location.START_POSE;
    // Time the intake needs to gather a volley: start at 1.5 s, inspect the robot, then tune in 0.25 s steps.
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
                BioBuzzField.location(BioBuzzField.Location.LOADING_ZONE, BioBuzzField.Alliance.BLUE),
                BioBuzzField.location(secondVolleyLocation, BioBuzzField.Alliance.BLUE,
                        new BioBuzzField.Point(startXInches, startYInches)),
                secondVolleyCollectionSeconds
        );
    }
}

