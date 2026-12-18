package org.firstinspires.ftc.teamcode.opmodes.utils;

import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import org.firstinspires.ftc.teamcode.config.shooter.pollen.PollenHoodConfig;

@Utility
@Deprecated
public class ResetHood extends CommandOpMode {
    private ServoEx hood;
    private GamepadEx gamepadEx;

    @Override
    public void initialize() {
        this.hood = new ServoEx(hardwareMap, "pollenHood");
        this.gamepadEx = new GamepadEx(gamepad1);
        gamepadEx.getGamepadButton(GamepadKeys.Button.A).whenActive(() -> hood.set(PollenHoodConfig.HOOD_POSSIBLE_MIN));
        gamepadEx.getGamepadButton(GamepadKeys.Button.B).whenActive(() -> hood.set(PollenHoodConfig.HOOD_POSSIBLE_MAX));
    }

    @Override
    public void run() {
        super.run();
        telemetry.addLine("Press A or X to reset the hood");
        telemetry.addLine("Press B or O to move the hood to it's max position");
        telemetry.addLine("Make sure to press it ONCE and not hold the button!");
        telemetry.addData("Hood Position", hood.get());
        telemetry.update();
    }
}
