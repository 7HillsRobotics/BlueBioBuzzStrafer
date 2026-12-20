package org.firstinspires.ftc.teamcode.vision;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.teamcode.opmodes.auto.BioBuzzField;

import java.util.Locale;

/**
 * Calculates a projectile solution from the localized robot position to the
 * currently visible, upright BIOBUZZ Hive cell.
 *
 * Dashboard tuning guide (use inches and degrees):
 *
 * 1. Set the robot's field pose first. With the robot centered on a tile, measure
 *    from the field center to the robot center. Enter signed X/Y and heading in the
 *    selected TeleRed/TeleBlue or Auto mode. +X points toward the blue wall, +Y
 *    points away from the audience, and heading 0 degrees points along +X.
 *    The robot pose origin is the robot center after Pinpoint localization.
 *
 * 2. Measure shooterExitHeightInches. Put a scoring element at the exact point
 *    where it leaves the shooter wheels. Measure from the top of the tile to the
 *    center of that scoring element. Do not measure to the wheel axle or the
 *    bottom of the ball.
 *
 * 3. Measure shooterExitForwardOffsetInches and shooterExitLeftOffsetInches.
 *    Measure horizontally from the robot center to that same ball-center exit
 *    point. Resolve the measurement into robot axes: forward is positive and
 *    robot-left is positive. These offsets rotate with the robot heading.
 *
 * 4. Measure launchAngleDegrees with the shooter mounted in match configuration.
 *    Put a digital angle finder against the straight launch guide, or use a
 *    side-on slow-motion video of a test launch and measure the ball's initial
 *    path above a level tile. Enter the angle above horizontal, not the angle
 *    from vertical. Repeat several launches and use their average.
 *
 * 5. Measure wheelRadiusInches at the surface that actually touches the scoring
 *    element. Measure the effective contact diameter with calipers, divide by 2,
 *    and enter the radius. Do not use the motor shaft or gearbox radius.
 *
 * 6. Measure nectarSpeedToWheelSpeedRatio and pollenSpeedToWheelSpeedRatio
 *    separately after exit height and angle are set. At a safe, repeatable wheel setting, measure actual flywheel RPM with
 *    a tachometer. Film a scoring element leaving the shooter side-on with a
 *    ruler in frame; use the first few frames after release to calculate its
 *    initial speed in inches/second. Compute:
 *       ratio = element exit speed / (2 * PI * wheel radius * measured wheel RPM / 60)
 *    Use at least 5 launches of each element and enter each average in the
 *    matching field. The different sizes can have different wheel-to-ball
 *    transfer. Do not enter motor RPM in these fields.
 *
 * 7. Leave targetHeightOffsetInches at 0 for the center of the Hive opening.
 *    After several grouped shots, raise it by 0.5 in if the group consistently
 *    passes below the desired point, or lower it by 0.5 in if the group passes
 *    above. Change one value at a time and repeat the same-range test.
 *
 * Keep Shooter.PARAMS.enableMotorControl false until the field pose and all
 * physical measurements have been checked. First verify the displayed aim point,
 * range, launch speed, and RPM with the robot stationary and the shooter disabled.
 */
@Config
public final class HiveShotCalculator {
    private HiveShotCalculator() { }

    public static class Params {
        /**
         * Tile surface to the center of the scoring element at the instant it
         * leaves the shooter; measure vertically with a ruler (step 2 above).
         * Must be greater than 0 or the ballistic model is disabled.
         */
        public double shooterExitHeightInches = 0.0;
        /** Robot center to ball-center exit point, projected onto robot forward (step 3). */
        public double shooterExitForwardOffsetInches = 0.0;
        /** Robot center to ball-center exit point, projected onto robot left (step 3). */
        public double shooterExitLeftOffsetInches = 0.0;
        /**
         * Average initial ball path angle above a level tile, measured side-on (step 4).
         * Must be greater than 0 and less than 89 degrees.
         */
        public double launchAngleDegrees = 0.0;
        /**
         * Half the effective flywheel contact diameter, measured with calipers (step 5).
         * A positive value is required for a ballistic wheel RPM.
         */
        public double wheelRadiusInches = 0.0;
        /** Nectar 3.6-inch ball exit speed / wheel surface speed, averaged over 5+ shots (step 6). */
        public double nectarSpeedToWheelSpeedRatio = 0.0;
        /** Pollen 2.8-inch ball exit speed / wheel surface speed, averaged over 5+ shots (step 6). */
        public double pollenSpeedToWheelSpeedRatio = 0.0;
        /** Start at 0; tune in 0.5 in steps from a consistent high/low impact group (step 7). */
        public double targetHeightOffsetInches = 0.0;
    }

    public static Params PARAMS = new Params();
    private static final double GRAVITY_INCHES_PER_SECOND_SQUARED = 386.09;

    /**
     * Returns a geometric and ballistic solution. A finite wheel RPM is available
     * only after the robot's launch angle, exit height, wheel radius, and transfer
     * ratio have been measured and entered.
     */
    public static ShotSolution calculate(Pose2d robotPose, String uprightCellName) {
        return calculate(robotPose, uprightCellName, ScoringElementType.NECTAR);
    }

    /** Calculates a trajectory and element-size-specific opening clearance. */
    public static ShotSolution calculate(Pose2d robotPose, String uprightCellName,
                                         ScoringElementType elementType) {
        if (robotPose == null || uprightCellName == null) {
            return ShotSolution.invalid("No localized pose or upright Hive cell");
        }
        if (elementType == null || elementType == ScoringElementType.UNKNOWN) {
            return ShotSolution.invalid("No scoring element detected; using configured fallback");
        }

        String cellName = uprightCellName.toUpperCase(Locale.ROOT);
        BioBuzzField.Alliance alliance;
        if (cellName.startsWith("RED")) {
            alliance = BioBuzzField.Alliance.RED;
        } else if (cellName.startsWith("BLUE")) {
            alliance = BioBuzzField.Alliance.BLUE;
        } else {
            return ShotSolution.invalid("Hive cell alliance is unknown");
        }

        BioBuzzField.HiveCellSide side;
        if (cellName.contains("AUDIENCE")) {
            side = BioBuzzField.HiveCellSide.AUDIENCE;
        } else if (cellName.contains("SCORING")) {
            side = BioBuzzField.HiveCellSide.SCORING;
        } else {
            return ShotSolution.invalid("Hive cell side is unknown");
        }

        BioBuzzField.Point target = BioBuzzField.hiveCellTarget(alliance, side);
        double heading = robotPose.heading.toDouble();
        double exitX = robotPose.position.x
                + PARAMS.shooterExitForwardOffsetInches * Math.cos(heading)
                - PARAMS.shooterExitLeftOffsetInches * Math.sin(heading);
        double exitY = robotPose.position.y
                + PARAMS.shooterExitForwardOffsetInches * Math.sin(heading)
                + PARAMS.shooterExitLeftOffsetInches * Math.cos(heading);
        double dx = target.xInches - exitX;
        double dy = target.yInches - exitY;
        double range = Math.hypot(dx, dy);
        double targetHeight = BioBuzzField.HIVE_OPENING_CENTER_INCHES
                + PARAMS.targetHeightOffsetInches;
        double elementRadius = elementType.diameterInches / 2.0;
        double safeOpeningBottom = BioBuzzField.HIVE_OPENING_BOTTOM_INCHES + elementRadius;
        double safeOpeningTop = BioBuzzField.HIVE_OPENING_TOP_INCHES - elementRadius;
        double safeOpeningHeight = safeOpeningTop - safeOpeningBottom;
        double heightDelta = targetHeight - PARAMS.shooterExitHeightInches;

        double angleRadians = Math.toRadians(PARAMS.launchAngleDegrees);
        if (!Double.isFinite(range) || range <= 0
                || !Double.isFinite(PARAMS.shooterExitHeightInches)
                || PARAMS.shooterExitHeightInches <= 0
                || !Double.isFinite(PARAMS.launchAngleDegrees)
                || PARAMS.launchAngleDegrees <= 0 || PARAMS.launchAngleDegrees >= 89
                || !Double.isFinite(heightDelta)) {
            return new ShotSolution(elementType, target.xInches, target.yInches, targetHeight,
                    safeOpeningBottom, safeOpeningTop, safeOpeningHeight,
                    range, Double.NaN, Double.NaN, false,
                    "Enter measured shooter exit height and launch angle");
        }
        if (safeOpeningHeight <= 0) {
            return new ShotSolution(elementType, target.xInches, target.yInches, targetHeight,
                    safeOpeningBottom, safeOpeningTop, safeOpeningHeight,
                    range, Double.NaN, Double.NaN, false,
                    "Element diameter is larger than the configured Hive opening");
        }

        double cos = Math.cos(angleRadians);
        double denominator = 2.0 * cos * cos
                * (range * Math.tan(angleRadians) - heightDelta);
        if (denominator <= 0 || !Double.isFinite(denominator)) {
            return new ShotSolution(elementType, target.xInches, target.yInches, targetHeight,
                    safeOpeningBottom, safeOpeningTop, safeOpeningHeight,
                    range, Double.NaN, Double.NaN, false,
                    "Target is outside the configured launch-angle trajectory");
        }

        double launchSpeed = Math.sqrt(
                GRAVITY_INCHES_PER_SECOND_SQUARED * range * range / denominator
        );
        double wheelRpm = Double.NaN;
        double transferRatio = elementType == ScoringElementType.NECTAR
                ? PARAMS.nectarSpeedToWheelSpeedRatio
                : PARAMS.pollenSpeedToWheelSpeedRatio;
        if (PARAMS.wheelRadiusInches > 0
                && transferRatio > 0
                && Double.isFinite(PARAMS.wheelRadiusInches)
                && Double.isFinite(transferRatio)) {
            double wheelSurfaceSpeed = launchSpeed / transferRatio;
            wheelRpm = wheelSurfaceSpeed * 60.0
                    / (2.0 * Math.PI * PARAMS.wheelRadiusInches);
        }

        return new ShotSolution(elementType, target.xInches, target.yInches, targetHeight,
                safeOpeningBottom, safeOpeningTop, safeOpeningHeight,
                range, launchSpeed, wheelRpm, true,
                Double.isFinite(wheelRpm) ? "Ballistic wheel-speed solution" : "Launch speed calculated; wheel calibration needed");
    }

    public static final class ShotSolution {
        public final ScoringElementType elementType;
        public final double elementDiameterInches;
        public final double targetXInches;
        public final double targetYInches;
        public final double targetHeightInches;
        /** Allowed vertical interval for the ball center after subtracting its radius from the opening. */
        public final double safeOpeningBottomInches;
        public final double safeOpeningTopInches;
        public final double safeOpeningHeightInches;
        public final double horizontalRangeInches;
        public final double launchSpeedInchesPerSecond;
        public final double wheelRpm;
        public final boolean trajectoryValid;
        public final String status;

        private ShotSolution(ScoringElementType elementType, double targetXInches, double targetYInches,
                             double targetHeightInches, double safeOpeningBottomInches,
                             double safeOpeningTopInches, double safeOpeningHeightInches,
                             double horizontalRangeInches,
                             double launchSpeedInchesPerSecond, double wheelRpm,
                             boolean trajectoryValid, String status) {
            this.elementType = elementType;
            this.elementDiameterInches = elementType.diameterInches;
            this.targetXInches = targetXInches;
            this.targetYInches = targetYInches;
            this.targetHeightInches = targetHeightInches;
            this.safeOpeningBottomInches = safeOpeningBottomInches;
            this.safeOpeningTopInches = safeOpeningTopInches;
            this.safeOpeningHeightInches = safeOpeningHeightInches;
            this.horizontalRangeInches = horizontalRangeInches;
            this.launchSpeedInchesPerSecond = launchSpeedInchesPerSecond;
            this.wheelRpm = wheelRpm;
            this.trajectoryValid = trajectoryValid;
            this.status = status;
        }

        private static ShotSolution invalid(String status) {
            return new ShotSolution(ScoringElementType.UNKNOWN, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, false, status);
        }
    }
}
