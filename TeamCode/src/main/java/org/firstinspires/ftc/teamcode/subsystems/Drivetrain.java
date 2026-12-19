package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Robot-centric mecanum drivetrain for the goBILDA Strafer-style four-wheel base.
 *
 * <p>The default hardware names are "frontLeft", "frontRight", "backLeft", and
 * "backRight". They must match the configured names in the Robot Controller
 * configuration. If your configuration uses different names, use the constructor
 * that accepts four names.</p>
 */
public class Drivetrain {
    public static final String FRONT_LEFT_NAME = "frontLeft";
    public static final String FRONT_RIGHT_NAME = "frontRight";
    public static final String BACK_LEFT_NAME = "backLeft";
    public static final String BACK_RIGHT_NAME = "backRight";

    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;

    /** Maps the four drive motors using the default hardware names. */
    public Drivetrain(HardwareMap hardwareMap) {
        this(
                hardwareMap,
                FRONT_LEFT_NAME,
                FRONT_RIGHT_NAME,
                BACK_LEFT_NAME,
                BACK_RIGHT_NAME
        );
    }

    /**
     * Maps the four drive motors using names from the Robot Controller configuration.
     */
    public Drivetrain(
            HardwareMap hardwareMap,
            String frontLeftName,
            String frontRightName,
            String backLeftName,
            String backRightName
    ) {
        frontLeft = hardwareMap.get(DcMotor.class, frontLeftName);
        frontRight = hardwareMap.get(DcMotor.class, frontRightName);
        backLeft = hardwareMap.get(DcMotor.class, backLeftName);
        backRight = hardwareMap.get(DcMotor.class, backRightName);

        // Standard mecanum setup: reverse both left motors so positive power
        // moves all wheels forward. Swap these if the actual motor wiring differs.
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // Brake when joystick power returns to zero, which helps the robot stop crisply.
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Sets robot-centric drive power.
     *
     * @param forward positive drives toward the robot's front
     * @param strafe positive drives toward the robot's left
     * @param turn positive turns counterclockwise
     *
     * Inputs are typically in the range [-1, 1]. Wheel powers are normalized
     * together when their combined magnitude exceeds 1.
     */
    public void driveRobotCentric(double forward, double strafe, double turn) {
        double frontLeftPower = forward + strafe + turn;
        double frontRightPower = forward - strafe - turn;
        double backLeftPower = forward - strafe + turn;
        double backRightPower = forward + strafe - turn;

        double maxMagnitude = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                        Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
                )
        );

        frontLeft.setPower(frontLeftPower / maxMagnitude);
        frontRight.setPower(frontRightPower / maxMagnitude);
        backLeft.setPower(backLeftPower / maxMagnitude);
        backRight.setPower(backRightPower / maxMagnitude);
    }

    /** Stops all four drive motors. */
    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
}
