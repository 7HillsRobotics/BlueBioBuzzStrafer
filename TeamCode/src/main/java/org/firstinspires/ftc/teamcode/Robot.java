package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.roadrunner.PinpointLocalizer;
import org.firstinspires.ftc.teamcode.roadrunner.RoadRunnerDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.vision.AprilTagVision;
import org.firstinspires.ftc.teamcode.vision.BallColorSensor;
import org.firstinspires.ftc.teamcode.vision.VisionTargeting;

/** Main hardware container for the BIOBUZZ Road Runner drivetrain. */
public class Robot {
    private final RoadRunnerDrive drive;
    private final Turret turret;
    private final Shooter shooter;
    private final Intake intake;
    private final VisionTargeting visionTargeting;
    private final BallColorSensor ballColorSensor;

    public Robot(HardwareMap hardwareMap) {
        // Road Runner uses inches and radians. Autonomous routines should set
        // their actual starting pose before building a trajectory.
        drive = new RoadRunnerDrive(hardwareMap, new Pose2d(0, 0, 0));
        turret = new Turret(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        ballColorSensor = new BallColorSensor(hardwareMap);
        visionTargeting = new VisionTargeting(hardwareMap, turret, shooter, ballColorSensor);
    }

    public RoadRunnerDrive getDrive() {
        return drive;
    }

    public GoBildaPinpointDriver getPinpoint() {
        return ((PinpointLocalizer) drive.localizer).driver;
    }

    public Turret getTurret() {
        return turret;
    }

    public Shooter getShooter() {
        return shooter;
    }

    public Intake getIntake() {
        return intake;
    }

    public VisionTargeting getVisionTargeting() {
        return visionTargeting;
    }

    /** Call every active OpMode loop to update AprilTag aim and shot setpoints. */
    public AprilTagVision.TargetObservation updateVisionTargeting() {
        return visionTargeting.update(drive.getPose());
    }

    /** Call once per OpMode loop when a Road Runner action is not doing so. */
    public void updateLocalization() {
        drive.updatePoseEstimate();
    }

    public void stop() {
        drive.stop();
        turret.stop();
        shooter.stop();
        intake.stop();
        visionTargeting.close();
    }
}
