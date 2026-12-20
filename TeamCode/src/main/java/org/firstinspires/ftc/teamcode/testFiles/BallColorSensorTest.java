package org.firstinspires.ftc.teamcode.testFiles;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.BallColorSensor;

/** Displays raw shooter-entry sensor readings for Pollen/Nectar color calibration. */
@TeleOp(name = "TEST - Ball Color Sensor", group = "BIOBUZZ Tests")
public class BallColorSensorTest extends LinearOpMode {
    @Override public void runOpMode() {
        BallColorSensor sensor = new BallColorSensor(hardwareMap);
        telemetry.addLine("Enable BallColorSensor.PARAMS and set the configured sensor name before testing.");
        telemetry.addLine("Hold yellow Pollen and red/blue Nectar at the final mounted distance; tune thresholds.");
        telemetry.update(); waitForStart();
        while (opModeIsActive()) {
            sensor.update();
            telemetry.addData("Sensor available", sensor.isAvailable());
            telemetry.addData("Raw classification", sensor.getRawType());
            telemetry.addData("Latched element", sensor.getDetectedType());
            telemetry.addData("Alpha / saturation", "%.3f / %.3f", sensor.getAlpha(), sensor.getSaturation());
            telemetry.addData("Hue", "%.1f deg", sensor.getHueDegrees());
            telemetry.addData("Thresholds", "alpha %.3f, saturation %.2f",
                    BallColorSensor.PARAMS.presenceAlphaThreshold, BallColorSensor.PARAMS.minimumSaturation);
            telemetry.update(); idle();
        }
    }
}
