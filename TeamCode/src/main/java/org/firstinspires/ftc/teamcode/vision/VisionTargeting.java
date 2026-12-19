package org.firstinspires.ftc.teamcode.vision;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/** Converts the current BIOBUZZ target pose into turret and shooter setpoints. */
@Config
public final class VisionTargeting {
    public static class Params {
        // Compensates for the camera not being perfectly aligned to the turret axis.
        public double cameraYawOffsetDegrees = 0.0;
        // Hold the last shot setpoint briefly through single-frame detection dropouts.
        public long lostTargetHoldMilliseconds = 350;
    }

    public static Params PARAMS = new Params();

    private final AprilTagVision vision;
    private final Turret turret;
    private final Shooter shooter;
    private boolean shooterEnabled;
    private long lastTargetTimeMs;
    private AprilTagVision.TargetObservation latestObservation;
    private double requestedTurretCorrectionDegrees;
    private double requestedShooterWheelRpm = Double.NaN;

    public VisionTargeting(HardwareMap hardwareMap, Turret turret, Shooter shooter) {
        this.vision = new AprilTagVision(hardwareMap);
        this.turret = turret;
        this.shooter = shooter;
    }

    /** Call once in the OpMode loop. A returned observation is a valid scorable-cell target. */
    public AprilTagVision.TargetObservation update() {
        AprilTagVision.TargetObservation observation = vision.getScorableTarget();
        long now = System.currentTimeMillis();
        if (observation != null) {
            latestObservation = observation;
            lastTargetTimeMs = now;

            requestedTurretCorrectionDegrees = observation.bearingDegrees
                    + PARAMS.cameraYawOffsetDegrees;
            requestedShooterWheelRpm = Shooter.calculateWheelRpm(observation.rangeInches);
            turret.aimByBearing(requestedTurretCorrectionDegrees);
            shooter.setTargetWheelRpm(shooterEnabled ? requestedShooterWheelRpm : 0.0);
        } else if (now - lastTargetTimeMs > PARAMS.lostTargetHoldMilliseconds) {
            latestObservation = null;
            requestedShooterWheelRpm = Double.NaN;
            shooter.setTargetWheelRpm(Double.NaN);
            turret.searchForTarget();
        }
        return observation;
    }

    public AprilTagVision.TargetObservation getLatestObservation() {
        return latestObservation;
    }

    public double getRequestedTurretCorrectionDegrees() {
        return requestedTurretCorrectionDegrees;
    }

    public double getRequestedShooterWheelRpm() {
        return requestedShooterWheelRpm;
    }

    /** Optional image-space blob detections; not connected to robot behavior yet. */
    public List<AprilTagVision.BlobObservation> getBlobObservations() {
        return vision.getBlobObservations();
    }

    public void setBlobDetectionEnabled(boolean enabled) {
        vision.setBlobDetectionEnabled(enabled);
    }

    /** Allows the driver to arm or stop the flywheel while vision keeps tracking. */
    public void setShooterEnabled(boolean enabled) {
        shooterEnabled = enabled;
        if (!enabled) {
            shooter.setTargetWheelRpm(0.0);
        }
    }

    public boolean isShooterEnabled() {
        return shooterEnabled;
    }

    public void close() {
        vision.close();
    }
}
