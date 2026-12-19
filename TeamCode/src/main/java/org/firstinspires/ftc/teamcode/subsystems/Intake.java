package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Bridge-and-tubing intake for collecting BIOBUZZ Pollen and Nectar. */
@Config
public final class Intake {
    public static class Params {
        public String bridgeMotorName = "intakeBridge";
        public String tubingServoName = "intakeServo";

        // Bridge pivot angles. The bridge encoder is zeroed at the up position.
        public double bridgeUpAngleDegrees = 90.0;
        public double bridgeDownAngleDegrees = 250.0;
        // Motor output-shaft rotations for one complete bridge rotation.
        public double motorOutputRotationsPerBridgeRotation = 1.0;
        public double bridgeEncoderDirectionSign = 1.0;
        public double bridgeMovePower = 0.35;
        public double bridgePositionToleranceDegrees = 3.0;
        // Set false if the bridge is not physically up when this subsystem is created.
        public boolean zeroEncoderAtUpOnInitialization = true;

        // The goBILDA Super Speed servo must be programmed to continuous-rotation mode.
        public double intakePower = 0.75;
        public double reversePower = -0.5;
    }

    public static Params PARAMS = new Params();

    private final DcMotorEx bridgeMotor;
    private final CRServo tubingServo;
    private final double motorTicksPerBridgeDegree;
    private double targetBridgeAngleDegrees;

    public Intake(HardwareMap hardwareMap) {
        bridgeMotor = hardwareMap.get(DcMotorEx.class, PARAMS.bridgeMotorName);
        tubingServo = hardwareMap.get(CRServo.class, PARAMS.tubingServoName);

        bridgeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (PARAMS.zeroEncoderAtUpOnInitialization) {
            // Initialization assumes the bridge is physically resting at its up stop.
            bridgeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        bridgeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorTicksPerBridgeDegree = bridgeMotor.getMotorType().getTicksPerRev()
                * PARAMS.motorOutputRotationsPerBridgeRotation / 360.0;
        targetBridgeAngleDegrees = PARAMS.bridgeUpAngleDegrees;
    }

    /** Lowers the bridge to its calibrated collection angle. */
    public void lowerBridge() {
        moveBridgeToAngle(PARAMS.bridgeDownAngleDegrees);
    }

    /** Raises the bridge to its up stop. */
    public void raiseBridge() {
        moveBridgeToAngle(PARAMS.bridgeUpAngleDegrees);
    }

    /** Moves the bridge to a pivot angle, clamped to the configured safe travel. */
    public void moveBridgeToAngle(double angleDegrees) {
        double minAngle = Math.min(PARAMS.bridgeUpAngleDegrees, PARAMS.bridgeDownAngleDegrees);
        double maxAngle = Math.max(PARAMS.bridgeUpAngleDegrees, PARAMS.bridgeDownAngleDegrees);
        targetBridgeAngleDegrees = Math.max(minAngle, Math.min(maxAngle, angleDegrees));

        double relativeBridgeAngle = targetBridgeAngleDegrees - PARAMS.bridgeUpAngleDegrees;
        int targetTicks = (int) Math.round(relativeBridgeAngle
                * motorTicksPerBridgeDegree * PARAMS.bridgeEncoderDirectionSign);
        bridgeMotor.setTargetPosition(targetTicks);
        bridgeMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bridgeMotor.setPower(Math.max(0.0, Math.min(1.0, PARAMS.bridgeMovePower)));
    }

    /** Runs the tubing intake in continuous rotation mode. */
    public void startIntake() {
        tubingServo.setPower(clampServoPower(PARAMS.intakePower));
    }

    /** Reverses the tubing to clear or eject a game element. */
    public void reverseIntake() {
        tubingServo.setPower(clampServoPower(PARAMS.reversePower));
    }

    /** Stops the tubing but leaves the bridge where it is. */
    public void stopIntakeRoller() {
        tubingServo.setPower(0.0);
    }

    /** Lowers the bridge and starts pulling game elements through the tubing. */
    public void collect() {
        lowerBridge();
        startIntake();
    }

    /** Stops the tubing and raises the bridge. */
    public void stow() {
        stopIntakeRoller();
        raiseBridge();
    }

    public boolean isBridgeAtTarget() {
        if (motorTicksPerBridgeDegree <= 0) {
            return false;
        }
        double currentBridgeAngle = PARAMS.bridgeUpAngleDegrees
                + bridgeMotor.getCurrentPosition() * PARAMS.bridgeEncoderDirectionSign
                / motorTicksPerBridgeDegree;
        return Math.abs(currentBridgeAngle - targetBridgeAngleDegrees)
                <= PARAMS.bridgePositionToleranceDegrees;
    }

    public double getTargetBridgeAngleDegrees() {
        return targetBridgeAngleDegrees;
    }

    public void stop() {
        stopIntakeRoller();
        bridgeMotor.setPower(0.0);
    }

    private double clampServoPower(double power) {
        return Math.max(-1.0, Math.min(1.0, power));
    }
}
