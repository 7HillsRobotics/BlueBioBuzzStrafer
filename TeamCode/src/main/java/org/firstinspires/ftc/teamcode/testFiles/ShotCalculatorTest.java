package org.firstinspires.ftc.teamcode.testFiles;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.HiveShotCalculator;
import org.firstinspires.ftc.teamcode.vision.ScoringElementType;

/** Calculates and compares Nectar and Pollen trajectories at a tape-measured pose. */
@Config
@TeleOp(name = "TEST - Shot Geometry and RPM", group = "BIOBUZZ Tests")
public class ShotCalculatorTest extends LinearOpMode {
    /** Set from tape measurements using BioBuzzField coordinates. */
    public static double robotXInches = 0.0, robotYInches = 0.0, headingDegrees = 0.0;
    /** Use RED_AUDIENCE, RED_SCORING, BLUE_AUDIENCE, or BLUE_SCORING. */
    public static String targetCell = "RED_AUDIENCE";
    @Override public void runOpMode() {
        telemetry.addLine("Stationary calculator check. Enter measured pose, exit height, angle, wheel radius and ratios.");
        telemetry.addLine("This mode does not move or command the shooter. Compare both ball-size clearances.");
        telemetry.update(); waitForStart();
        while (opModeIsActive()) {
            Pose2d pose = new Pose2d(robotXInches, robotYInches, Math.toRadians(headingDegrees));
            showSolution("NECTAR", HiveShotCalculator.calculate(pose, targetCell, ScoringElementType.NECTAR));
            showSolution("POLLEN", HiveShotCalculator.calculate(pose, targetCell, ScoringElementType.POLLEN));
            telemetry.addData("Hive opening", "%.1f to %.1f in; center %.1f",
                    org.firstinspires.ftc.teamcode.opmodes.auto.BioBuzzField.HIVE_OPENING_BOTTOM_INCHES,
                    org.firstinspires.ftc.teamcode.opmodes.auto.BioBuzzField.HIVE_OPENING_TOP_INCHES,
                    org.firstinspires.ftc.teamcode.opmodes.auto.BioBuzzField.HIVE_OPENING_CENTER_INCHES);
            telemetry.update(); idle();
        }
    }
    private void showSolution(String name, HiveShotCalculator.ShotSolution solution) {
        telemetry.addData(name, "dia %.1f in; range %.1f; launch %.1f in/s; wheel %.0f RPM",
                solution.elementDiameterInches, solution.horizontalRangeInches,
                solution.launchSpeedInchesPerSecond, solution.wheelRpm);
        telemetry.addData(name + " clearance", "%.1f to %.1f in; safe height %.1f in; %s",
                solution.safeOpeningBottomInches, solution.safeOpeningTopInches,
                solution.safeOpeningHeightInches, solution.status);
    }
}
