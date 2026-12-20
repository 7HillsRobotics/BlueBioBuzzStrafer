package org.firstinspires.ftc.teamcode.testFiles;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

/** Interactive test for intake bridge travel and continuous-rotation tubing servo. */
@TeleOp(name = "TEST - Intake Bridge and Roller", group = "BIOBUZZ Tests")
public class IntakeTest extends LinearOpMode {
    @Override public void runOpMode() {
        Intake intake = new Intake(hardwareMap);
        telemetry.addLine("Clear the bridge sweep. D-pad up raises; down lowers; A runs roller; B reverses; X stows.");
        telemetry.addLine("Use Dashboard to tune up/down angle and gear ratio. Keep hands clear during motion.");
        telemetry.update();
        waitForStart();
        boolean lastUp = false, lastDown = false, lastStow = false;
        try {
            while (opModeIsActive()) {
                if (gamepad2.x && !lastStow) intake.stow();
                else if (gamepad2.dpad_up && !lastUp) intake.raiseBridge();
                else if (gamepad2.dpad_down && !lastDown) intake.lowerBridge();
                if (gamepad2.b) intake.reverseIntake();
                else if (gamepad2.a) intake.startIntake();
                else intake.stopIntakeRoller();
                lastUp = gamepad2.dpad_up; lastDown = gamepad2.dpad_down; lastStow = gamepad2.x;
                telemetry.addData("Bridge target", "%.1f deg", intake.getTargetBridgeAngleDegrees());
                telemetry.addData("At target", intake.isBridgeAtTarget());
                telemetry.addData("Configured up/down", "%.1f / %.1f deg",
                        Intake.PARAMS.bridgeUpAngleDegrees, Intake.PARAMS.bridgeDownAngleDegrees);
                telemetry.addData("Gear ratio", "%.3f motor rotations / bridge rotation",
                        Intake.PARAMS.motorOutputRotationsPerBridgeRotation);
                telemetry.addLine("A roller in; B roller reverse; X stow; D-pad bridge.");
                telemetry.update(); idle();
            }
        } finally { intake.stop(); }
    }
}
