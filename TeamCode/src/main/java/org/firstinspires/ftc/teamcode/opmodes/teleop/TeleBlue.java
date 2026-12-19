package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Blue alliance variant; all driver logic is inherited from TeleMain. */
@TeleOp(name = "BIOBUZZ TeleOp Blue", group = "BIOBUZZ")
public class TeleBlue extends TeleMain {
    @Override
    protected String getAlliance() {
        return "BLUE";
    }
}
