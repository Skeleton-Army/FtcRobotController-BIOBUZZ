package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.skeletonarmy.marrow.LynxUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

@TeleOp(name = "TeleOp")
public class TeleOpApp extends CommandOpMode {
    private Follower follower;
    private GamepadEx gamepad;
    private Intake intake;

    @Override
    public void initialize() {
        LynxUtil.setBulkCachingMode(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        follower = Constants.createPrimary(hardwareMap, PinpointLocalizer.ResetMode.NONE);
        gamepad = new GamepadEx(gamepad1);
        intake = new Intake(hardwareMap);
        gamepad.getGamepadButton(GamepadKeys.Button.TRIANGLE).whenPressed(intake::startIntake);
        gamepad.getGamepadButton(GamepadKeys.Button.TRIANGLE).whenReleased(intake::stop);
    }

    @Override
    public void run() {
        super.run();
        LynxUtil.clearBulkCache(hardwareMap);

        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

        follower.update();
    }
}
