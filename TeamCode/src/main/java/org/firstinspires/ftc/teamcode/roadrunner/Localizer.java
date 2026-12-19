package org.firstinspires.ftc.teamcode.roadrunner;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;

/** Pose and velocity source used by the Road Runner drive. */
public interface Localizer {
    void setPose(Pose2d pose);

    Pose2d getPose();

    PoseVelocity2d update();
}
