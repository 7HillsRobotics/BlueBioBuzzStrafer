package org.firstinspires.ftc.teamcode.roadrunner;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Road Runner pose and mecanum-drive foundation for the BIOBUZZ Strafer. */
@Config
public final class RoadRunnerDrive {
    public static class Params {
        public String frontLeftName = "frontLeft";
        public String frontRightName = "frontRight";
        public String backLeftName = "backLeft";
        public String backRightName = "backRight";
    }

    public static Params PARAMS = new Params();

    public final DcMotorEx frontLeft;
    public final DcMotorEx frontRight;
    public final DcMotorEx backLeft;
    public final DcMotorEx backRight;
    public final Localizer localizer;

    public RoadRunnerDrive(HardwareMap hardwareMap, Pose2d initialPose) {
        frontLeft = hardwareMap.get(DcMotorEx.class, PARAMS.frontLeftName);
        frontRight = hardwareMap.get(DcMotorEx.class, PARAMS.frontRightName);
        backLeft = hardwareMap.get(DcMotorEx.class, PARAMS.backLeftName);
        backRight = hardwareMap.get(DcMotorEx.class, PARAMS.backRightName);

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        localizer = new PinpointLocalizer(hardwareMap, initialPose);
    }

    /** Refresh pose and velocity once per OpMode loop or Road Runner action loop. */
    public PoseVelocity2d updatePoseEstimate() {
        return localizer.update();
    }

    public Pose2d getPose() {
        return localizer.getPose();
    }

    public void setPose(Pose2d pose) {
        localizer.setPose(pose);
    }

    /** Direct robot-centric mecanum power; inputs are normalized together. */
    public void setDrivePowers(double forward, double strafe, double turn) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;
        double scale = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / scale);
        frontRight.setPower(fr / scale);
        backLeft.setPower(bl / scale);
        backRight.setPower(br / scale);
    }

    public void stop() {
        setDrivePowers(0, 0, 0);
    }
}
