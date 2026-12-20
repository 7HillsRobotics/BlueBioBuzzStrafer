package org.firstinspires.ftc.teamcode.testFiles;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.AprilTagVision;

/** Camera-only demo for Hive AprilTag clusters and optional color blobs. */
@TeleOp(name = "DEMO - Hive Vision", group = "BIOBUZZ Tests")
public class VisionDemo extends LinearOpMode {
    @Override public void runOpMode() {
        AprilTagVision vision = new AprilTagVision(hardwareMap);
        telemetry.addLine("Aim camera at Hive. Y toggles blob processor; AprilTag cluster remains active.");
        telemetry.addLine("Set alliance/preferred cell and camera name in AprilTagVision.PARAMS.");
        telemetry.update(); waitForStart();
        boolean blobs = AprilTagVision.PARAMS.enableBlobDetectionAtStart;
        boolean lastY = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.y && !lastY) { blobs = !blobs; vision.setBlobDetectionEnabled(blobs); }
                lastY = gamepad1.y;
                AprilTagVision.TargetObservation target = vision.getScorableTarget();
                telemetry.addData("Camera", AprilTagVision.PARAMS.cameraName);
                telemetry.addData("Alliance / cell", "%s / %s",
                        AprilTagVision.PARAMS.alliance, AprilTagVision.PARAMS.preferredCell);
                if (target == null) telemetry.addLine("No upright scorable Hive cluster");
                else {
                    telemetry.addData("Cluster", target.clusterName);
                    telemetry.addData("Range / bearing", "%.1f in / %.1f deg", target.rangeInches, target.bearingDegrees);
                    telemetry.addData("Elevation / roll", "%.1f / %.1f deg", target.elevationDegrees, target.rollDegrees);
                    telemetry.addData("Cluster confidence", "%d%%", target.percentClusterFound);
                }
                telemetry.addData("Blob processor", blobs ? "ON" : "OFF (press Y)");
                telemetry.addData("Blobs", vision.getBlobObservations().size());
                telemetry.update(); idle();
            }
        } finally { vision.close(); }
    }
}
