package org.firstinspires.ftc.teamcode.testFiles;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

/** Reports turret encoder range and sends only edge-triggered, limited bearing requests. */
@Config
@TeleOp(name = "TEST - Turret Limits and Bearing", group = "BIOBUZZ Tests")
public class TurretTuningTest extends LinearOpMode {
    /** Change in Dashboard, then tap A to request that bearing once. */
    public static double testBearingDegrees = 5.0;
    @Override public void runOpMode() {
        Turret turret = new Turret(hardwareMap);
        telemetry.addLine("Keep turret clear. Record encoder at center and safe limits without touching hard stops.");
        telemetry.addLine("A sends one Dashboard bearing request; B stops. Motor must be enabled in Turret.PARAMS.");
        telemetry.update(); waitForStart();
        boolean lastA = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.a && !lastA) turret.aimByBearing(testBearingDegrees);
                if (gamepad1.b) turret.stop();
                lastA = gamepad1.a;
                telemetry.addData("Motor control", Turret.PARAMS.enableMotorControl);
                telemetry.addData("Current ticks", turret.getCurrentEncoderTicks());
                telemetry.addData("Requested bearing", "%.1f deg", turret.getRequestedBearingDegrees());
                telemetry.addData("Requested target ticks", turret.getRequestedEncoderTarget());
                telemetry.addData("Ticks/degree and sign", "%.3f, %.0f",
                        Turret.PARAMS.encoderTicksPerDegree, Turret.PARAMS.bearingToEncoderSign);
                telemetry.addData("Safe encoder limits", "%d to %d",
                        Turret.PARAMS.minimumEncoderTicks, Turret.PARAMS.maximumEncoderTicks);
                telemetry.addLine("A request once; B stop. Keep power low and never drive against a hard stop.");
                telemetry.update(); idle();
            }
        } finally { turret.stop(); }
    }
}
