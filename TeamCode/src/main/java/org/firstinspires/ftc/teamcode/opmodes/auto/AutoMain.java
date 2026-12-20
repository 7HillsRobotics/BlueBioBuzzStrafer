package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.vision.HiveShotCalculator;

/**
 * Shared autonomous implementation. Concrete OpModes provide their own start pose
 * and route, while this class runs the selected routine.
 */
@Config
public abstract class AutoMain extends LinearOpMode {
    /** FTC field dimensions: 12 ft by 12 ft, represented in inches. */
    public static final double FIELD_SIZE_INCHES = BioBuzzField.FIELD_SIZE_INCHES;
    /** Field origin is the center; legal field coordinates run from -72 to +72 inches. */
    public static final double FIELD_HALF_SIZE_INCHES = BioBuzzField.FIELD_HALF_SIZE_INCHES;

    public enum Routine {
        TWO_TIP,
        SHOOT_ONLY,
        MINIMUM
    }

    /** Per-OpMode start pose and field-coordinate waypoints, expressed in inches. */
    public static class AutoPath {
        public final Pose2d startPose;
        public final double loadingZoneXInches;
        public final double loadingZoneYInches;
        public final double secondVolleyXInches;
        public final double secondVolleyYInches;
        public final double secondVolleyCollectionSeconds;

        public AutoPath(Pose2d startPose,
                        double loadingZoneXInches,
                        double loadingZoneYInches,
                        double secondVolleyXInches,
                        double secondVolleyYInches,
                        double secondVolleyCollectionSeconds) {
            this.startPose = startPose;
            this.loadingZoneXInches = loadingZoneXInches;
            this.loadingZoneYInches = loadingZoneYInches;
            this.secondVolleyXInches = secondVolleyXInches;
            this.secondVolleyYInches = secondVolleyYInches;
            this.secondVolleyCollectionSeconds = secondVolleyCollectionSeconds;
        }

        public AutoPath(Pose2d startPose,
                        BioBuzzField.Point loadingZone,
                        BioBuzzField.Point secondVolley,
                        double secondVolleyCollectionSeconds) {
            this(startPose,
                    loadingZone.xInches,
                    loadingZone.yInches,
                    secondVolley.xInches,
                    secondVolley.yInches,
                    secondVolleyCollectionSeconds);
        }
    }

    public static class Params {
        public double maximumDrivePower = 0.30;
        public double minimumDrivePower = 0.12;
        public double drivePositionGain = 0.08;
        public double headingHoldGain = 0.8;
        public double drivePositionToleranceInches = 0.75;
        public double driveTimeoutSeconds = 5.0;

        public double firstTipTimeoutSeconds = 8.0;
        public double secondTipTimeoutSeconds = 8.0;
        public double shootOnlyTimeoutSeconds = 10.0;
        public double shooterWarmupSeconds = 1.0;
        public double autoBudgetSeconds = 29.0;
    }

    public static Params PARAMS = new Params();

    private Robot robot;
    private final ElapsedTime matchTimer = new ElapsedTime();

    protected abstract String getAlliance();

    protected abstract Routine getRoutine();

    protected abstract AutoPath getPath();

    @Override
    public void runOpMode() {
        AprilTagVision.PARAMS.alliance = getAlliance();
        AutoPath path = getPath();
        robot = new Robot(hardwareMap);
        robot.getDrive().setPose(path.startPose);

        telemetry.addData("Auto", getRoutine());
        telemetry.addData("Alliance", getAlliance());
        telemetry.addData("Start pose", "x %.1f, y %.1f, heading %.1f deg",
                path.startPose.position.x, path.startPose.position.y,
                Math.toDegrees(path.startPose.heading.toDouble()));
        telemetry.addData("Field", "%.0f x %.0f in; origin at center",
                FIELD_SIZE_INCHES, FIELD_SIZE_INCHES);
        telemetry.addLine("Valid X/Y range: -72 to +72 in.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            robot.stop();
            return;
        }
        if (!isPathInsideField(path, getRoutine())) {
            telemetry.addLine("AUTO BLOCKED: configured start or waypoint is outside the 12 ft field.");
            telemetry.addLine("Set the mode's start and target X/Y values between -72 and +72 inches.");
            telemetry.update();
            robot.stop();
            return;
        }

        matchTimer.reset();
        try {
            if (getRoutine() == Routine.MINIMUM) {
                driveToFieldPosition(path.loadingZoneXInches, path.loadingZoneYInches);
            } else if (getRoutine() == Routine.SHOOT_ONLY) {
                shootUntilTip(PARAMS.shootOnlyTimeoutSeconds);
            } else {
                runTwoTipRoutine(path);
            }
        } finally {
            robot.stop();
        }
    }

    private boolean isPathInsideField(AutoPath path, Routine routine) {
        if (!isInsideField(path.startPose.position.x, path.startPose.position.y)) {
            return false;
        }
        if (routine == Routine.MINIMUM) {
            return isInsideField(path.loadingZoneXInches, path.loadingZoneYInches);
        }
        if (routine == Routine.TWO_TIP) {
            return isInsideField(path.secondVolleyXInches, path.secondVolleyYInches);
        }
        return true;
    }

    private boolean isInsideField(double x, double y) {
        return Double.isFinite(x) && Double.isFinite(y)
                && Math.abs(x) <= FIELD_HALF_SIZE_INCHES
                && Math.abs(y) <= FIELD_HALF_SIZE_INCHES;
    }

    private void runTwoTipRoutine(AutoPath path) {
        boolean firstTip = shootUntilTip(PARAMS.firstTipTimeoutSeconds);
        if (!firstTip || !hasTimeForSecondCycle()) {
            return;
        }

        collectSecondVolley(path);
        if (!opModeIsActive() || !hasTimeForSecondCycle()) {
            return;
        }
        shootUntilTip(PARAMS.secondTipTimeoutSeconds);
    }

    /**
     * Keeps the shooter aimed at the current upright alliance cell. A stable change
     * in scorable cell name indicates that the Hive has tipped to its other cell.
     */
    private boolean shootUntilTip(double timeoutSeconds) {
        long startMs = System.currentTimeMillis();
        String startingCell = null;
        String candidateCell = null;
        int stableChangedFrames = 0;
        boolean feeding = false;

        robot.getVisionTargeting().setShooterEnabled(true);
        while (opModeIsActive()
                && secondsSince(startMs) < timeoutSeconds
                && matchTimer.seconds() < PARAMS.autoBudgetSeconds) {
            robot.updateLocalization();
            AprilTagVision.TargetObservation target = robot.updateVisionTargeting();

            if (target != null) {
                if (startingCell == null) {
                    startingCell = target.clusterName;
                } else if (!target.clusterName.equals(startingCell)) {
                    if (target.clusterName.equals(candidateCell)) {
                        stableChangedFrames++;
                    } else {
                        candidateCell = target.clusterName;
                        stableChangedFrames = 1;
                    }
                    if (stableChangedFrames >= 4) {
                        stopFeeding();
                        telemetry.addData("Hive tip", "detected: %s -> %s",
                                startingCell, candidateCell);
                        telemetry.update();
                        return true;
                    }
                }

                double targetRpm = robot.getVisionTargeting().getRequestedShooterWheelRpm();
                if (!feeding && Double.isFinite(targetRpm) && targetRpm > 0
                        && Shooter.PARAMS.enableMotorControl
                        && robot.getShooter().isAtTargetWheelRpm(targetRpm, 0.10)
                        && secondsSince(startMs) >= PARAMS.shooterWarmupSeconds) {
                    robot.getIntake().collect();
                    feeding = true;
                }
                telemetry.addData("Target cell", target.clusterName);
                telemetry.addData("Range / bearing", "%.1f in / %.1f deg",
                        target.rangeInches, target.bearingDegrees);
                HiveShotCalculator.ShotSolution solution =
                        robot.getVisionTargeting().getLatestShotSolution();
                if (solution != null && Double.isFinite(solution.targetXInches)) {
                    telemetry.addData("Hive aim point", "X %.1f, Y %.1f, Z %.1f in",
                            solution.targetXInches, solution.targetYInches,
                            solution.targetHeightInches);
                    telemetry.addData("Field range / launch speed",
                            "%.1f in / %.1f in/s",
                            solution.horizontalRangeInches,
                            solution.launchSpeedInchesPerSecond);
                }
                telemetry.addData("Shot RPM", Double.isFinite(targetRpm)
                        ? String.format("%.0f", targetRpm) : "calibration needed");
                telemetry.addData("Measured wheel RPM", "%.0f",
                        robot.getShooter().getMeasuredWheelRpm());
                telemetry.addData("Shooter-entry ball", "%s (%s)",
                        robot.getVisionTargeting().getDetectedElementType(),
                        robot.getVisionTargeting().isBallColorSensorAvailable()
                                ? "sensor enabled" : "sensor disabled; fallback profile used");
                if (solution != null) {
                    telemetry.addData("Ball diameter / safe opening", "%.1f / %.1f in",
                            solution.elementDiameterInches, solution.safeOpeningHeightInches);
                }
            } else {
                telemetry.addLine("Waiting for an upright alliance Hive cell...");
            }

            if (!Shooter.PARAMS.enableMotorControl) {
                telemetry.addLine("Shooter motor control disabled; no elements will be fed.");
            } else if (!feeding && target != null
                    && !Double.isFinite(robot.getVisionTargeting().getRequestedShooterWheelRpm())) {
                telemetry.addLine("Shooter distance calibration missing; no elements will be fed.");
            }
            telemetry.addData("Auto time", "%.1f / %.1f s",
                    matchTimer.seconds(), PARAMS.autoBudgetSeconds);
            telemetry.update();
            idle();
        }

        stopFeeding();
        return false;
    }

    private void stopFeeding() {
        robot.getVisionTargeting().setShooterEnabled(false);
        robot.getIntake().stow();
    }

    private void collectSecondVolley(AutoPath path) {
        Pose2d startPose = path.startPose;
        if (Math.hypot(path.secondVolleyXInches - startPose.position.x,
                path.secondVolleyYInches - startPose.position.y)
                > PARAMS.drivePositionToleranceInches) {
            driveToFieldPosition(path.secondVolleyXInches, path.secondVolleyYInches);
        }
        if (!opModeIsActive() || !hasTimeForSecondCycle()) {
            robot.getIntake().stow();
            return;
        }

        robot.getIntake().collect();
        ElapsedTime collectionTimer = new ElapsedTime();
        while (opModeIsActive()
                && collectionTimer.seconds() < path.secondVolleyCollectionSeconds
                && matchTimer.seconds() < PARAMS.autoBudgetSeconds) {
            robot.updateLocalization();
            robot.updateVisionTargeting();
            idle();
        }
        robot.getIntake().stow();

        if (Math.hypot(path.secondVolleyXInches - startPose.position.x,
                path.secondVolleyYInches - startPose.position.y)
                > PARAMS.drivePositionToleranceInches
                && opModeIsActive() && hasTimeForSecondCycle()) {
            driveToFieldPosition(startPose.position.x, startPose.position.y);
        }
    }

    /** Closed-loop drive to a field X/Y waypoint, holding the heading at motion start. */
    private boolean driveToFieldPosition(double targetX, double targetY) {
        Pose2d motionStart = robot.getDrive().getPose();
        double holdHeading = motionStart.heading.toDouble();
        ElapsedTime movementTimer = new ElapsedTime();
        boolean reached = false;

        while (opModeIsActive()
                && movementTimer.seconds() < PARAMS.driveTimeoutSeconds
                && matchTimer.seconds() < PARAMS.autoBudgetSeconds) {
            robot.updateLocalization();
            Pose2d pose = robot.getDrive().getPose();
            double fieldErrorX = targetX - pose.position.x;
            double fieldErrorY = targetY - pose.position.y;
            if (Math.hypot(fieldErrorX, fieldErrorY) <= PARAMS.drivePositionToleranceInches) {
                reached = true;
                break;
            }

            double heading = pose.heading.toDouble();
            double forwardError = fieldErrorX * Math.cos(heading) + fieldErrorY * Math.sin(heading);
            double rightError = fieldErrorX * Math.sin(heading) - fieldErrorY * Math.cos(heading);
            double headingError = normalizeRadians(holdHeading - heading);
            double turn = clip(headingError * PARAMS.headingHoldGain, -0.25, 0.25);
            robot.getDrive().setDrivePowers(
                    proportionalPower(forwardError),
                    -proportionalPower(rightError),
                    turn
            );

            telemetry.addData("Auto waypoint", "X %.1f, Y %.1f in", targetX, targetY);
            telemetry.addData("Current position", "X %.1f, Y %.1f in",
                    pose.position.x, pose.position.y);
            telemetry.addData("Distance remaining", "%.1f in",
                    Math.hypot(fieldErrorX, fieldErrorY));
            telemetry.update();
            idle();
        }

        robot.getDrive().stop();
        return reached;
    }

    /** Closed-loop straight motion measured by Pinpoint odometry. Positive is forward. */
    private boolean driveStraight(double requestedDistanceInches) {
        if (Math.abs(requestedDistanceInches) <= PARAMS.drivePositionToleranceInches) {
            return true;
        }

        Pose2d start = robot.getDrive().getPose();
        double startHeading = start.heading.toDouble();
        ElapsedTime movementTimer = new ElapsedTime();
        boolean reached = false;

        while (opModeIsActive()
                && movementTimer.seconds() < PARAMS.driveTimeoutSeconds
                && matchTimer.seconds() < PARAMS.autoBudgetSeconds) {
            robot.updateLocalization();
            Pose2d pose = robot.getDrive().getPose();
            double dx = pose.position.x - start.position.x;
            double dy = pose.position.y - start.position.y;
            double travelled = dx * Math.cos(startHeading) + dy * Math.sin(startHeading);
            double error = requestedDistanceInches - travelled;

            if (Math.abs(error) <= PARAMS.drivePositionToleranceInches) {
                reached = true;
                break;
            }

            double forward = Math.copySign(
                    Math.min(PARAMS.maximumDrivePower,
                            Math.max(PARAMS.minimumDrivePower,
                                    Math.abs(error) * PARAMS.drivePositionGain)),
                    error
            );
            double headingError = normalizeRadians(startHeading - pose.heading.toDouble());
            double turn = clip(headingError * PARAMS.headingHoldGain, -0.25, 0.25);
            robot.getDrive().setDrivePowers(forward, 0, turn);

            telemetry.addData("Drive distance", "%.1f / %.1f in",
                    travelled, requestedDistanceInches);
            telemetry.addData("Drive error", "%.1f in", error);
            telemetry.update();
            idle();
        }

        robot.getDrive().stop();
        return reached;
    }

    /** Closed-loop translation relative to the starting heading; right is positive. */
    private boolean driveRobotRelativeVector(double forwardInches, double rightInches) {
        if (Math.abs(forwardInches) <= PARAMS.drivePositionToleranceInches
                && Math.abs(rightInches) <= PARAMS.drivePositionToleranceInches) {
            return true;
        }

        Pose2d start = robot.getDrive().getPose();
        double startHeading = start.heading.toDouble();
        ElapsedTime movementTimer = new ElapsedTime();
        boolean reached = false;

        while (opModeIsActive()
                && movementTimer.seconds() < PARAMS.driveTimeoutSeconds
                && matchTimer.seconds() < PARAMS.autoBudgetSeconds) {
            robot.updateLocalization();
            Pose2d pose = robot.getDrive().getPose();
            double dx = pose.position.x - start.position.x;
            double dy = pose.position.y - start.position.y;

            double travelledForward = dx * Math.cos(startHeading) + dy * Math.sin(startHeading);
            double travelledRight = dx * Math.sin(startHeading) - dy * Math.cos(startHeading);
            double forwardError = forwardInches - travelledForward;
            double rightError = rightInches - travelledRight;

            if (Math.abs(forwardError) <= PARAMS.drivePositionToleranceInches
                    && Math.abs(rightError) <= PARAMS.drivePositionToleranceInches) {
                reached = true;
                break;
            }

            double forwardPower = proportionalPower(forwardError);
            double rightPower = proportionalPower(rightError);
            double headingError = normalizeRadians(startHeading - pose.heading.toDouble());
            double turn = clip(headingError * PARAMS.headingHoldGain, -0.25, 0.25);

            // RoadRunnerDrive uses positive strafe for robot-left.
            robot.getDrive().setDrivePowers(forwardPower, -rightPower, turn);

            telemetry.addData("Loading Zone forward", "%.1f / %.1f in",
                    travelledForward, forwardInches);
            telemetry.addData("Loading Zone right", "%.1f / %.1f in",
                    travelledRight, rightInches);
            telemetry.update();
            idle();
        }

        robot.getDrive().stop();
        return reached;
    }

    private double proportionalPower(double error) {
        if (Math.abs(error) <= PARAMS.drivePositionToleranceInches) {
            return 0.0;
        }
        return Math.copySign(
                Math.min(PARAMS.maximumDrivePower,
                        Math.max(PARAMS.minimumDrivePower,
                                Math.abs(error) * PARAMS.drivePositionGain)),
                error
        );
    }

    private boolean hasTimeForSecondCycle() {
        return matchTimer.seconds() < PARAMS.autoBudgetSeconds - 1.0;
    }

    private double secondsSince(long startMs) {
        return (System.currentTimeMillis() - startMs) / 1000.0;
    }

    private double normalizeRadians(double angle) {
        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }
        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }
        return angle;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
