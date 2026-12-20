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
        /**
         * Leave false until ticks/degree, sign, and safe limits have been measured.
         * First test tracking with the robot restrained and power limited.
         */
        public boolean enableMotorControl = false;
        /** Enable only after the full-range tracking motion has passed the safe test below. */
        public boolean searchWhenTargetLost = false;
        /**
         * With motor power off, mark the turret at zero, rotate it by a measured
         * 90 degrees, and read encoder ticks before/after. Enter absolute tick
         * difference / 90. Repeat both directions and average the results.
         */
        public double encoderTicksPerDegree = 0.0;
        /**
         * Test a target known to be left of the camera. Set +1 if the commanded
         * turret motion turns left toward it; otherwise set -1. Verify with a
         * small bearing before enabling normal tracking.
         */
        public double bearingToEncoderSign = 1.0;
        /** Begin at 0.10 in the restrained test; raise by 0.05 only if motion stalls. */
        public double maxPower = 0.10;
        /** Search speed: begin at 0.10 and raise by 0.02 only if reacquisition is too slow. */
        public double searchPower = 0.10;
        /**
         * Slowly move to the safe left mechanical limit without pressing the hard
         * stop; record the encoder count. Re-zero and repeat at the safe right
         * limit. Use these two recorded counts; left is usually the minimum.
         */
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

    /** Current encoder count, used while recording safe turret limits. */
    public int getCurrentEncoderTicks() {
        return motor.getCurrentPosition();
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
