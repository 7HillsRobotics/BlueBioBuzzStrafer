package org.firstinspires.ftc.teamcode.testFiles;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

/** Low-power direction and mecanum-wheel test for the four drive motors. */
@TeleOp(name = "TEST - Drivetrain", group = "BIOBUZZ Tests")
public class DrivetrainTest extends LinearOpMode {
    @Override public void runOpMode() {
        Drivetrain drive = new Drivetrain(hardwareMap);
        telemetry.addLine("Wheels off the floor for first check. Left stick = forward/strafe; right X = turn.");
        telemetry.addLine("Use slow trigger for reduced power; B stops. Confirm each wheel direction before floor test.");
        telemetry.update();
        waitForStart();
        try {
            while (opModeIsActive()) {
                double scale = 0.15 + 0.35 * gamepad1.left_trigger;
                drive.driveRobotCentric(-gamepad1.left_stick_y * scale,
                        -gamepad1.left_stick_x * scale, -gamepad1.right_stick_x * scale);
                if (gamepad1.b) drive.stop();
                telemetry.addData("Power cap", "%.2f", scale);
                telemetry.addLine("B = stop; release sticks = brake");
                telemetry.update();
                idle();
            }
        } finally { drive.stop(); }
    }
}
