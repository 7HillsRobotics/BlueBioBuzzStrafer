package org.firstinspires.ftc.teamcode.testFiles;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.roadrunner.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.roadrunner.RoadRunnerDrive;

/** Stationary alignment and Pinpoint/field-pose diagnostic. */
@Config
@TeleOp(name = "TEST - Pinpoint Pose Setup", group = "BIOBUZZ Tests")
public class FieldPoseTuning extends LinearOpMode {
    /** Tape-measured robot-center pose; Dashboard values are inches and degrees. */
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 0.0;
    /** Optional low-speed joystick motion for checking axis/sign; keep at or below 0.15 at first. */
    public static double drivePowerLimit = 0.12;

    @Override public void runOpMode() {
        RoadRunnerDrive drive = new RoadRunnerDrive(hardwareMap, new Pose2d(0, 0, 0));
        drive.setPose(new Pose2d(startXInches, startYInches, Math.toRadians(startHeadingDegrees)));
        telemetry.addLine("1) Place robot on a measured tile mark; measure robot center from field center.");
        telemetry.addLine("2) Enter signed X/Y and heading in Dashboard, then restart this OpMode.");
        telemetry.addLine("3) Check pose axes with tiny stick inputs; stop if any axis/sign is wrong.");
        telemetry.update();
        waitForStart();
        try {
            while (opModeIsActive()) {
                PoseVelocity2d velocity = drive.updatePoseEstimate();
                double limit = Math.max(0, Math.min(0.15, drivePowerLimit));
                drive.setDrivePowers(-gamepad1.left_stick_y * limit,
                        -gamepad1.left_stick_x * limit, -gamepad1.right_stick_x * limit);
                Pose2d pose = drive.getPose();
                telemetry.addData("Pose", "X %.2f, Y %.2f in, H %.2f deg",
                        pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
                telemetry.addData("Robot velocity", "forward %.2f, left %.2f in/s, turn %.2f deg/s",
                        velocity.linearVel.x, velocity.linearVel.y,
                        Math.toDegrees(velocity.angVel));
                telemetry.addData("Pinpoint offsets", "X %.1f, Y %.1f mm",
                        PinpointLocalizer.PARAMS.xOffsetMm, PinpointLocalizer.PARAMS.yOffsetMm);
                telemetry.addData("Pinpoint status", drive.localizer instanceof org.firstinspires.ftc.teamcode.roadrunner.PinpointLocalizer
                        ? ((org.firstinspires.ftc.teamcode.roadrunner.PinpointLocalizer) drive.localizer)
                        .driver.getDeviceStatus() : "unknown");
                telemetry.addLine("Sticks are limited to 0.15. B stops drive output.");
                if (gamepad1.b) drive.stop();
                telemetry.update();
                idle();
            }
        } finally { drive.stop(); }
    }
}
