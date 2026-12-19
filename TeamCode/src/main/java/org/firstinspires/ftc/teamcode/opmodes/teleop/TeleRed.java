package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Red alliance variant; all driver logic is inherited from TeleMain. */
@TeleOp(name = "BIOBUZZ TeleOp Red", group = "BIOBUZZ")
public class TeleRed extends TeleMain {
    @Override
    protected String getAlliance() {
        return "RED";
    }
}
