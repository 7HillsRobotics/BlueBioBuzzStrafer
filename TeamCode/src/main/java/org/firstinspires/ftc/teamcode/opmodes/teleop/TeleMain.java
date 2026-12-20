package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.vision.HiveShotCalculator;
import org.firstinspires.ftc.teamcode.vision.VisionTargeting;

/** Main BIOBUZZ teleop implementation; alliance-specific modes extend this class. */
@TeleOp(name = "BIOBUZZ TeleOp", group = "BIOBUZZ")
@Config
public class TeleMain extends LinearOpMode {
    // Measure from field center to the robot center; follow BioBuzzField's start-pose steps.
    public static double startXInches = 0.0;
    public static double startYInches = 0.0;
    public static double startHeadingDegrees = 0.0;

    private Robot robot;

    /** Alliance used by AprilTag target selection. Alliance variants override this. */
    protected String getAlliance() {
        return "RED";
    }

    protected Pose2d getStartingPose() {
        return new Pose2d(startXInches, startYInches, Math.toRadians(startHeadingDegrees));
    }

    @Override
    public void runOpMode() {
        AprilTagVision.PARAMS.alliance = getAlliance();
        robot = new Robot(hardwareMap);
        robot.getDrive().setPose(getStartingPose());

        telemetry.addLine("BIOBUZZ teleop initialized");
        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("Drive", "Gamepad 1 left stick; rotate with right stick");
        telemetry.addLine("Gamepad 1 Y toggles robot-centric / field-centric drive.");
        telemetry.addData("Intake", "Gamepad 2 A collect, B reverse, X stow");
        telemetry.addData("Aim / shoot", "Turret tracks target; hold Gamepad 2 RT to spin up");
        telemetry.addLine("Vision starts with the camera. Confirm the preview before driving.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            robot.stop();
            return;
        }

        robot.updateLocalization();
        double fieldHeadingReference = robot.getDrive().getPose().heading.toDouble();
        boolean fieldCentric = false;
        boolean previousDriveModeButton = false;

        boolean previousStow = false;
        boolean previousRaise = false;
        boolean previousLower = false;
        boolean previousCollect = false;

        try {
            while (opModeIsActive()) {
                robot.updateLocalization();
                if (gamepad1.y && !previousDriveModeButton) {
                    fieldCentric = !fieldCentric;
                }
                previousDriveModeButton = gamepad1.y;

                driveRobot(fieldCentric, fieldHeadingReference);
                updateIntake(previousRaise, previousLower, previousStow, previousCollect);

                previousStow = gamepad2.x;
                previousRaise = gamepad2.dpad_up;
                previousLower = gamepad2.dpad_down;
                previousCollect = gamepad2.a;

                VisionTargeting targeting = robot.getVisionTargeting();
                targeting.setShooterEnabled(gamepad2.right_trigger > 0.15);
                AprilTagVision.TargetObservation target = robot.updateVisionTargeting();

                publishTelemetry(target, fieldCentric);
                idle();
            }
        } finally {
            robot.stop();
        }
    }

    private void driveRobot(boolean fieldCentric, double fieldHeadingReference) {
        double speedScale = gamepad1.left_bumper ? 0.35 : 1.0;
        double forward = -gamepad1.left_stick_y * speedScale;
        double strafeLeft = -gamepad1.left_stick_x * speedScale;
        double counterClockwise = -gamepad1.right_stick_x * speedScale;

        if (fieldCentric) {
            double heading = robot.getDrive().getPose().heading.toDouble() - fieldHeadingReference;
            double cosHeading = Math.cos(heading);
            double sinHeading = Math.sin(heading);
            double robotForward = forward * cosHeading + strafeLeft * sinHeading;
            double robotStrafeLeft = -forward * sinHeading + strafeLeft * cosHeading;
            forward = robotForward;
            strafeLeft = robotStrafeLeft;
        }
        robot.getDrive().setDrivePowers(forward, strafeLeft, counterClockwise);
    }

    private void updateIntake(boolean previousRaise, boolean previousLower,
                              boolean previousStow, boolean previousCollect) {
        if (gamepad2.x) {
            if (!previousStow) {
                robot.getIntake().stow();
            }
            return;
        }
        if (gamepad2.dpad_up && !previousRaise) {
            robot.getIntake().raiseBridge();
        }
        if (gamepad2.dpad_down && !previousLower) {
            robot.getIntake().lowerBridge();
        }

        if (gamepad2.b) {
            robot.getIntake().reverseIntake();
        } else if (gamepad2.a) {
            if (!previousCollect) {
                robot.getIntake().collect();
            } else {
                robot.getIntake().startIntake();
            }
        } else {
            robot.getIntake().stopIntakeRoller();
        }
    }

    private void publishTelemetry(AprilTagVision.TargetObservation target, boolean fieldCentric) {
        Pose2d pose = robot.getDrive().getPose();
        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("Drive mode", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
        telemetry.addData("Pose (in)", "x %.1f, y %.1f, heading %.1f deg",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));

        if (target == null) {
            telemetry.addLine("Target: searching for an upright alliance Hive cell");
        } else {
            telemetry.addData("Target cell", target.clusterName);
            telemetry.addData("Target range", "%.1f in", target.rangeInches);
            telemetry.addData("Target bearing", "%.1f deg", target.bearingDegrees);
            telemetry.addData("Target elevation / roll", "%.1f / %.1f deg",
                    target.elevationDegrees, target.rollDegrees);
            telemetry.addData("Visible cluster", "%d%%", target.percentClusterFound);
            HiveShotCalculator.ShotSolution solution =
                    robot.getVisionTargeting().getLatestShotSolution();
            if (solution != null && Double.isFinite(solution.targetXInches)) {
                telemetry.addData("Hive aim point", "X %.1f, Y %.1f, Z %.1f in",
                        solution.targetXInches, solution.targetYInches,
                        solution.targetHeightInches);
                telemetry.addData("Field range / launch speed", "%.1f in / %.1f in/s",
                        solution.horizontalRangeInches,
                        solution.launchSpeedInchesPerSecond);
                telemetry.addData("Ballistic model", solution.status);
            }
        }

        double targetRpm = robot.getVisionTargeting().getRequestedShooterWheelRpm();
        telemetry.addData("Measured wheel RPM", "%.0f",
                robot.getShooter().getMeasuredWheelRpm());
        telemetry.addData("Turret encoder ticks", robot.getTurret().getCurrentEncoderTicks());
        telemetry.addData("Shooter", gamepad2.right_trigger > 0.15
                ? (Double.isFinite(targetRpm) ? String.format("armed, target %.0f wheel RPM", targetRpm)
                : "armed, no distance calibration")
                : "off (hold gamepad 2 RT)");
        telemetry.addData("Turret bearing request", "%.1f deg",
                robot.getVisionTargeting().getRequestedTurretCorrectionDegrees());
        telemetry.addData("Shooter-entry sensor", "%s (%s)",
                robot.getVisionTargeting().isBallColorSensorAvailable() ? "available" : "disabled",
                robot.getVisionTargeting().getDetectedElementType());
        if (robot.getVisionTargeting().getLatestShotSolution() != null) {
            HiveShotCalculator.ShotSolution solution =
                    robot.getVisionTargeting().getLatestShotSolution();
            telemetry.addData("Ball profile / diameter", "%s / %.1f in",
                    solution.elementType, solution.elementDiameterInches);
            telemetry.addData("Safe Hive opening for ball", "%.1f to %.1f in (%.1f in tall)",
                    solution.safeOpeningBottomInches, solution.safeOpeningTopInches,
                    solution.safeOpeningHeightInches);
        }
        telemetry.addData("Intake bridge target", "%.1f deg",
                robot.getIntake().getTargetBridgeAngleDegrees());
        telemetry.addData("Bridge at target", robot.getIntake().isBridgeAtTarget());
        telemetry.update();
    }
}
