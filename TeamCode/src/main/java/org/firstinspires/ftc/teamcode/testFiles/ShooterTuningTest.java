package org.firstinspires.ftc.teamcode.testFiles;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/** Direct wheel-RPM tuning and encoder measurement tool. */
@Config
@TeleOp(name = "TEST - Shooter RPM Tuning", group = "BIOBUZZ Tests")
public class ShooterTuningTest extends LinearOpMode {
    /** Candidate flywheel RPM; adjust in Dashboard while this OpMode runs. */
    public static double candidateWheelRpm = 0.0;
    @Override public void runOpMode() {
        Shooter shooter = new Shooter(hardwareMap);
        boolean oldEnable = Shooter.PARAMS.enableMotorControl;
        telemetry.addLine("Remove balls and keep the wheel clear. Spin only after checking motor ratio/direction.");
        telemetry.addLine("A toggles run. Dashboard candidateWheelRpm sets wheel RPM; B stops immediately.");
        telemetry.update(); waitForStart();
        boolean running = false, lastA = false;
        try {
            while (opModeIsActive()) {
                if (gamepad1.a && !lastA) running = !running;
                lastA = gamepad1.a;
                if (gamepad1.b) running = false;
                shooter.setTargetWheelRpm(running ? candidateWheelRpm : 0);
                telemetry.addData("Control enabled", Shooter.PARAMS.enableMotorControl);
                telemetry.addData("Running", running);
                telemetry.addData("Requested wheel RPM", "%.0f", shooter.getRequestedWheelRpm());
                telemetry.addData("Measured wheel RPM", "%.0f", shooter.getMeasuredWheelRpm());
                telemetry.addData("Motor/wheel ratio", "%.3f", Shooter.PARAMS.motorRpmPerWheelRpm);
                telemetry.addLine("A toggle; B stop. Feed balls only after guarded, clear-wheel tests succeed.");
                telemetry.update(); idle();
            }
        } finally { shooter.stop(); Shooter.PARAMS.enableMotorControl = oldEnable; }
    }
}
