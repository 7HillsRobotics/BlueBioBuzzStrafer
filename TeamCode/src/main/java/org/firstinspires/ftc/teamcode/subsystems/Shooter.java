package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Shooter velocity controller with a distance-to-wheel-RPM calibration table. */
@Config
public final class Shooter {
    public static class Params {
        public String motorName = "shooter";
        /**
         * Motor RPM / shooter-wheel RPM. With power off, mark the motor output
         * shaft and flywheel, turn the flywheel exactly 10 revolutions, and count
         * motor-shaft revolutions. Divide the motor count by 10. For fixed gears,
         * the same value is the product of driven teeth / driver teeth through
         * each stage. Do not use the sprocket ratio alone if more stages exist.
         */
        public double motorRpmPerWheelRpm = 1.0;
        /** Leave false until wheel direction, RPM measurement, and a safe shot are verified. */
        public boolean enableMotorControl = false;
        /**
         * Fallback table: at each measured field range, use a temporary safe
         * shooter test OpMode to try wheel RPM values until a group of 5 shots
         * reliably enters near the Hive opening center. Record the range from
         * HiveShotCalculator.ShotSolution.horizontalRangeInches and the successful
         * wheel RPM. Put ranges in strictly increasing order. Both arrays must
         * have the same length, with each RPM at the matching range index. In the
         * test OpMode, call setTargetWheelRpm(candidateRpm), read getMeasuredWheelRpm(),
         * then adjust candidateRpm until the shot group succeeds. Enter measured
         * wheel RPM, not the motor's raw RPM, in calibrationWheelRpm.
         */
        public double[] calibrationRangesInches = new double[0];
        /** Successful wheel RPM for each matching calibrationRangesInches entry. */
        public double[] calibrationWheelRpm = new double[0];
    }

    public static Params PARAMS = new Params();

    private final DcMotorEx motor;
    private double requestedWheelRpm = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, PARAMS.motorName);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
    }

    /** Returns an interpolated wheel RPM, or NaN until a calibration table is supplied. */
    public static double calculateWheelRpm(double rangeInches) {
        double[] ranges = PARAMS.calibrationRangesInches;
        double[] rpms = PARAMS.calibrationWheelRpm;
        if (!Double.isFinite(rangeInches) || ranges == null || rpms == null
                || ranges.length == 0 || ranges.length != rpms.length) {
            return Double.NaN;
        }

        if (rangeInches <= ranges[0]) {
            return rpms[0];
        }
        int last = ranges.length - 1;
        if (rangeInches >= ranges[last]) {
            return rpms[last];
        }

        for (int i = 0; i < last; i++) {
            if (rangeInches <= ranges[i + 1]) {
                double span = ranges[i + 1] - ranges[i];
                if (span <= 0) {
                    return Double.NaN;
                }
                double fraction = (rangeInches - ranges[i]) / span;
                return rpms[i] + fraction * (rpms[i + 1] - rpms[i]);
            }
        }
        return Double.NaN;
    }

    /** Sets the requested flywheel speed and applies it only when enabled and calibrated. */
    public void setTargetWheelRpm(double wheelRpm) {
        requestedWheelRpm = wheelRpm;
        if (!PARAMS.enableMotorControl || !Double.isFinite(wheelRpm)
                || wheelRpm <= 0 || PARAMS.motorRpmPerWheelRpm <= 0) {
            motor.setVelocity(0);
            return;
        }

        double ticksPerRevolution = motor.getMotorType().getTicksPerRev();
        if (ticksPerRevolution <= 0) {
            motor.setVelocity(0);
            return;
        }
        double motorRpm = wheelRpm * PARAMS.motorRpmPerWheelRpm;
        double ticksPerSecond = motorRpm * ticksPerRevolution / 60.0;
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(ticksPerSecond);
    }

    public double getRequestedWheelRpm() {
        return requestedWheelRpm;
    }

    /** Returns measured flywheel RPM converted from the motor encoder velocity. */
    public double getMeasuredWheelRpm() {
        double ticksPerRevolution = motor.getMotorType().getTicksPerRev();
        if (ticksPerRevolution <= 0 || PARAMS.motorRpmPerWheelRpm <= 0) {
            return Double.NaN;
        }
        return Math.abs(motor.getVelocity()) * 60.0
                / (ticksPerRevolution * PARAMS.motorRpmPerWheelRpm);
    }

    /** Checks measured flywheel speed against a fractional tolerance, e.g. 0.10 for 10%. */
    public boolean isAtTargetWheelRpm(double targetWheelRpm, double fractionalTolerance) {
        if (!PARAMS.enableMotorControl || !Double.isFinite(targetWheelRpm)
                || targetWheelRpm <= 0 || fractionalTolerance < 0) {
            return false;
        }
        double measured = getMeasuredWheelRpm();
        return Double.isFinite(measured)
                && Math.abs(measured - targetWheelRpm) <= targetWheelRpm * fractionalTolerance;
    }

    public void stop() {
        requestedWheelRpm = 0;
        motor.setVelocity(0);
        motor.setPower(0);
    }
}
