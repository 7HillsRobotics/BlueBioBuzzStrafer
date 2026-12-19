package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Encoder-driven turret interface for camera-bearing corrections. */
@Config
public final class Turret {
    public static class Params {
        public String motorName = "turret";
        // Keep disabled until the encoder ratio, direction, and hard travel limits are measured.
        public boolean enableMotorControl = false;
        public boolean searchWhenTargetLost = false;
        public double encoderTicksPerDegree = 0.0;
        public double bearingToEncoderSign = 1.0;
        public double maxPower = 0.35;
        public double searchPower = 0.15;
        public int minimumEncoderTicks = 0;
        public int maximumEncoderTicks = 0;
    }

    public static Params PARAMS = new Params();

    private final DcMotorEx motor;
    private double requestedBearingDegrees;
    private int requestedEncoderTarget;
    private boolean searchingTowardMaximum = true;

    public Turret(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, PARAMS.motorName);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    /**
     * Requests a camera-relative correction. Positive bearing is the FTC
     * counterclockwise direction; sign can be adjusted for the turret gearing.
     */
    public void aimByBearing(double bearingDegrees) {
        requestedBearingDegrees = bearingDegrees;
        if (!isMotorControlConfigured() || !Double.isFinite(bearingDegrees)) {
            return;
        }

        int currentTicks = motor.getCurrentPosition();
        int deltaTicks = (int) Math.round(
                bearingDegrees * PARAMS.bearingToEncoderSign * PARAMS.encoderTicksPerDegree
        );
        int targetTicks = currentTicks + deltaTicks;
        requestedEncoderTarget = Math.max(PARAMS.minimumEncoderTicks,
                Math.min(PARAMS.maximumEncoderTicks, targetTicks));

        motor.setTargetPosition(requestedEncoderTarget);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        motor.setPower(Math.max(0.0, Math.min(1.0, PARAMS.maxPower)));
    }

    private boolean isMotorControlConfigured() {
        return PARAMS.enableMotorControl
                && PARAMS.encoderTicksPerDegree > 0
                && PARAMS.maximumEncoderTicks > PARAMS.minimumEncoderTicks;
    }

    public double getRequestedBearingDegrees() {
        return requestedBearingDegrees;
    }

    public int getRequestedEncoderTarget() {
        return requestedEncoderTarget;
    }

    /** Sweeps between configured encoder limits to reacquire a lost cluster. */
    public void searchForTarget() {
        if (!PARAMS.enableMotorControl || !PARAMS.searchWhenTargetLost
                || PARAMS.maximumEncoderTicks <= PARAMS.minimumEncoderTicks) {
            return;
        }
        if (motor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        if (!motor.isBusy()) {
            searchingTowardMaximum = !searchingTowardMaximum;
            requestedEncoderTarget = searchingTowardMaximum
                    ? PARAMS.maximumEncoderTicks : PARAMS.minimumEncoderTicks;
            motor.setTargetPosition(requestedEncoderTarget);
        }
        motor.setPower(Math.max(0.0, Math.min(1.0, PARAMS.searchPower)));
    }

    public void stop() {
        motor.setPower(0);
    }
}
