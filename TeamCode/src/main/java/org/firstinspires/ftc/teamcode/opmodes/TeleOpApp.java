package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.skeletonarmy.marrow.LynxUtil;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.calculators.BasicShooterCalculator;
import org.firstinspires.ftc.teamcode.calculators.ShooterCalculator;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.shooter.pollen.PollenShooterConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@TeleOp(name = "TeleOp")
public class TeleOpApp extends CommandOpMode {
    private Follower follower;
    private Shooter shooter;
    private ShooterConfig pollenShooterConfig;
    private ShooterCalculator basicShooterCalculator;
    private Intake intake;
    private GamepadEx gamepad;

    @Override
    public void initialize() {
        LynxUtil.setBulkCachingMode(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        follower = Constants.createPrimary(hardwareMap, PinpointLocalizer.ResetMode.NONE);
        follower.setPose(new Pose(15.94 / 2, 16.22 / 2));
        intake = new Intake(hardwareMap);
        pollenShooterConfig = new PollenShooterConfig();
        basicShooterCalculator = new BasicShooterCalculator(pollenShooterConfig, 0.0, 0.0);
        shooter = new Shooter(
                hardwareMap,
                () -> follower.pose(),
                () -> follower.velocity(),
                pollenShooterConfig,
                basicShooterCalculator);

        gamepad = new GamepadEx(gamepad1);

        gamepad.getGamepadButton(GamepadKeys.Button.A)
                .whenActive(intake.intake())
                .whenInactive(intake.stop());

        gamepad.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenActive(intake.feed())
                .whenInactive(intake.stop());
    }

    @Override
    public void run() {
        super.run();
        LynxUtil.clearBulkCache(hardwareMap);
        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.update();
        telemetry.addData("hood angle", shooter.getHood().getHoodAngle());
        telemetry.addData("rpm", shooter.getFlywheel().getRPM());
        telemetry.addData("solution", shooter.getCurrentSolution());
        telemetry.addData("turret angle", shooter.getTurret().getAngle(AngleUnit.DEGREES));
        telemetry.addData("target rpm", shooter.getFlywheel().getTargetRPM());
        telemetry.update();
    }

    @Override
    public void end() {
        shooter.stop();
    }
}
