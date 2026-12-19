package org.firstinspires.ftc.teamcode.roadrunner;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Road Runner localizer backed by the goBILDA Pinpoint and Strafer odometry pods. */
@Config
public final class PinpointLocalizer implements Localizer {
    public static class Params {
        public String deviceName = "pinpoint";
        public GoBildaPinpointDriver.GoBildaOdometryPods podType =
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
        // Measure pod offsets from the robot center. Pinpoint expects millimeters.
        public double xOffsetMm = 0.0;
        public double yOffsetMm = 0.0;
        public GoBildaPinpointDriver.EncoderDirection parallelDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;
        public GoBildaPinpointDriver.EncoderDirection perpendicularDirection =
                GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }

    public static Params PARAMS = new Params();

    public final GoBildaPinpointDriver driver;
    private Pose2d fieldPose;
    private Pose2d pinpointPose = new Pose2d(0, 0, 0);

    public PinpointLocalizer(HardwareMap hardwareMap, Pose2d initialPose) {
        driver = hardwareMap.get(GoBildaPinpointDriver.class, PARAMS.deviceName);
        driver.setEncoderResolution(PARAMS.podType);
        driver.setOffsets(PARAMS.xOffsetMm, PARAMS.yOffsetMm, DistanceUnit.MM);
        driver.setEncoderDirections(PARAMS.parallelDirection, PARAMS.perpendicularDirection);
        driver.resetPosAndIMU();
        fieldPose = initialPose;
    }

    @Override
    public void setPose(Pose2d pose) {
        fieldPose = pose.times(pinpointPose.inverse());
    }

    @Override
    public Pose2d getPose() {
        return fieldPose.times(pinpointPose);
    }

    @Override
    public PoseVelocity2d update() {
        driver.update();
        if (driver.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            return new PoseVelocity2d(new Vector2d(0, 0), 0);
        }

        pinpointPose = new Pose2d(
                driver.getPosX(DistanceUnit.INCH),
                driver.getPosY(DistanceUnit.INCH),
                driver.getHeading(UnnormalizedAngleUnit.RADIANS)
        );

        Vector2d worldVelocity = new Vector2d(
                driver.getVelX(DistanceUnit.INCH),
                driver.getVelY(DistanceUnit.INCH)
        );
        Vector2d robotVelocity = Rotation2d.fromDouble(-pinpointPose.heading.log()).times(worldVelocity);
        return new PoseVelocity2d(
                robotVelocity,
                driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)
        );
    }
}
