package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Blue alliance variant; all driver logic is inherited from TeleMain. */
@TeleOp(name = "BIOBUZZ TeleOp Blue", group = "BIOBUZZ")
@Config
public class TeleBlue extends TeleMain {
    // Measure from field center to the robot center; follow BioBuzzField's start-pose steps.
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 180.0;

    @Override
    protected String getAlliance() {
        return "BLUE";
    }

    @Override
    protected Pose2d getStartingPose() {
        return new Pose2d(startXInches, startYInches, Math.toRadians(startHeadingDegrees));
    }
}
