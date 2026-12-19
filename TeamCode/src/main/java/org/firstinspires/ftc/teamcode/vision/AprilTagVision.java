package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.RotatedRect;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/** AprilTag-cluster detector and scorable BIOBUZZ HIVE target selector. */
@Config
public final class AprilTagVision {
    public static class Params {
        public String cameraName = "Webcam 1";
        public String alliance = "RED"; // RED or BLUE
        // AUTO accepts either cell on this alliance if its pose roll marks it upright.
        public String preferredCell = "AUTO"; // AUTO, AUDIENCE, or SCORING
        public double maxScorableAbsoluteRollDegrees = 90.0;
        public boolean showCameraPreview = true;

        // Optional game-piece/obstacle-color blob processor; left off by default.
        public boolean enableBlobDetectionAtStart = false;
        public String blobColor = "YELLOW"; // YELLOW, RED, BLUE, GREEN, ARTIFACT_GREEN, ARTIFACT_PURPLE
        public double minimumBlobAreaPixels = 80.0;
        public double maximumBlobAreaPixels = 100000.0;
    }

    public static Params PARAMS = new Params();

    private final AprilTagProcessor processor;
    private final ColorBlobLocatorProcessor blobProcessor;
    private final VisionPortal portal;
    private boolean blobDetectionEnabled;

    public AprilTagVision(HardwareMap hardwareMap) {
        processor = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();

        blobProcessor = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(getBlobColorRange(PARAMS.blobColor))
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.entireFrame())
                .setDrawContours(false)
                .setBlurSize(3)
                .build();

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, PARAMS.cameraName))
                .setCameraResolution(new Size(640, 480))
                .enableLiveView(PARAMS.showCameraPreview)
                .addProcessor(processor)
                .addProcessor(blobProcessor)
                .build();

        blobDetectionEnabled = PARAMS.enableBlobDetectionAtStart;
        portal.setProcessorEnabled(blobProcessor, blobDetectionEnabled);
    }

    /** Returns the best upright cluster on our alliance, or null when none is visible. */
    public TargetObservation getScorableTarget() {
        List<AprilTagDetection> detections = processor.getDetections();
        TargetObservation best = null;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection) || detection.ftcPose == null) {
                continue;
            }

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            String name = cluster.metadata.name.toUpperCase(Locale.ROOT);
            if (!isDesiredAllianceAndCell(name)) {
                continue;
            }

            double roll = detection.ftcPose.roll;
            double range = detection.ftcPose.range;
            double bearing = detection.ftcPose.bearing;
            if (!Double.isFinite(roll) || !Double.isFinite(range) || !Double.isFinite(bearing)
                    || range <= 0 || Math.abs(roll) >= PARAMS.maxScorableAbsoluteRollDegrees) {
                continue;
            }

            TargetObservation candidate = new TargetObservation(
                    name,
                    range,
                    bearing,
                    detection.ftcPose.elevation,
                    roll,
                    cluster.percentClusterFound
            );
            if (isBetter(candidate, best)) {
                best = candidate;
            }
        }
        return best;
    }

    /**
     * Enables or disables color-blob processing without changing AprilTag detection.
     * Blob processing is optional and is disabled by default to save CPU.
     */
    public void setBlobDetectionEnabled(boolean enabled) {
        blobDetectionEnabled = enabled;
        portal.setProcessorEnabled(blobProcessor, enabled);
    }

    /** Returns filtered image-space blobs for the configured color. */
    public List<BlobObservation> getBlobObservations() {
        if (!blobDetectionEnabled) {
            return Collections.emptyList();
        }

        List<ColorBlobLocatorProcessor.Blob> blobs =
                new ArrayList<>(blobProcessor.getBlobs());
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                PARAMS.minimumBlobAreaPixels,
                PARAMS.maximumBlobAreaPixels,
                blobs
        );

        List<BlobObservation> observations = new ArrayList<>(blobs.size());
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            RotatedRect box = blob.getBoxFit();
            observations.add(new BlobObservation(
                    box.center.x,
                    box.center.y,
                    box.size.width,
                    box.size.height,
                    blob.getContourArea(),
                    blob.getDensity(),
                    blob.getAspectRatio()
            ));
        }
        return observations;
    }

    private ColorRange getBlobColorRange(String configuredColor) {
        String color = configuredColor == null ? "YELLOW" : configuredColor.trim().toUpperCase(Locale.ROOT);
        switch (color) {
            case "RED":
                return ColorRange.RED;
            case "BLUE":
                return ColorRange.BLUE;
            case "GREEN":
                return ColorRange.GREEN;
            case "ARTIFACT_GREEN":
                return ColorRange.ARTIFACT_GREEN;
            case "ARTIFACT_PURPLE":
                return ColorRange.ARTIFACT_PURPLE;
            case "YELLOW":
            default:
                return ColorRange.YELLOW;
        }
    }

    private boolean isDesiredAllianceAndCell(String clusterName) {
        String alliance = PARAMS.alliance.trim().toUpperCase(Locale.ROOT);
        String cell = PARAMS.preferredCell.trim().toUpperCase(Locale.ROOT);
        if (!clusterName.startsWith(alliance)) {
            return false;
        }
        return "AUTO".equals(cell) || clusterName.contains(cell);
    }

    private boolean isBetter(TargetObservation candidate, TargetObservation current) {
        if (current == null) {
            return true;
        }
        if (candidate.percentClusterFound != current.percentClusterFound) {
            return candidate.percentClusterFound > current.percentClusterFound;
        }
        return candidate.rangeInches < current.rangeInches;
    }

    public void close() {
        portal.close();
    }

    public static final class TargetObservation {
        public final String clusterName;
        public final double rangeInches;
        public final double bearingDegrees;
        public final double elevationDegrees;
        public final double rollDegrees;
        public final int percentClusterFound;

        private TargetObservation(String clusterName, double rangeInches, double bearingDegrees,
                                  double elevationDegrees, double rollDegrees,
                                  int percentClusterFound) {
            this.clusterName = clusterName;
            this.rangeInches = rangeInches;
            this.bearingDegrees = bearingDegrees;
            this.elevationDegrees = elevationDegrees;
            this.rollDegrees = rollDegrees;
            this.percentClusterFound = percentClusterFound;
        }
    }

    /** Color blob location in camera pixels; it is not a distance measurement. */
    public static final class BlobObservation {
        public final double centerXPixel;
        public final double centerYPixel;
        public final double widthPixels;
        public final double heightPixels;
        public final double contourAreaPixels;
        public final double density;
        public final double aspectRatio;

        private BlobObservation(double centerXPixel, double centerYPixel,
                                double widthPixels, double heightPixels,
                                double contourAreaPixels, double density,
                                double aspectRatio) {
            this.centerXPixel = centerXPixel;
            this.centerYPixel = centerYPixel;
            this.widthPixels = widthPixels;
            this.heightPixels = heightPixels;
            this.contourAreaPixels = contourAreaPixels;
            this.density = density;
            this.aspectRatio = aspectRatio;
        }
    }
}
