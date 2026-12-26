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
import java.text.SimpleDateFormat;
import java.util.Calendar;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.calculators.BasicShooterCalculator;
import org.firstinspires.ftc.teamcode.calculators.ShooterCalculator;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.shooter.pollen.PollenShooterConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.rlog.RLOGServer;
import org.psilynx.psikit.core.rlog.RLOGWriter;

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
        startLogger();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        follower = Constants.createPrimary(hardwareMap, PinpointLocalizer.ResetMode.NONE);
        follower.setPose(new Pose(15.94 / 2, 16.22 / 2));
        intake = new Intake(hardwareMap);
        pollenShooterConfig = new PollenShooterConfig();
        basicShooterCalculator = new BasicShooterCalculator(pollenShooterConfig);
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

        gamepad.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(new ShootCommand(shooter, intake));
    }

    @Override
    public void run() {
        LynxUtil.clearBulkCache(hardwareMap);
        super.run();
        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        telemetry.addData("Hood/Angle", shooter.getHood().getHoodAngle());
        telemetry.addData("solution", shooter.getCurrentSolution());
        telemetry.addData("flywheel/TargetRPM", shooter.getFlywheel().getTargetRPM());
        telemetry.addData("flywheel/RawRPM", shooter.getFlywheel().getUnfilteredRPM());
        telemetry.addData("flywheel/RPM", shooter.getFlywheel().getRPM());
        telemetry.addData("pedroPose/x", follower.pose().x());
        telemetry.addData("pedroPose/y", follower.pose().y());
        telemetry.addData("Distance from Hive", shooter.getTurret().distanceFromGoal());
        telemetry.addData("pedroPose/heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("turretIdeal", shooter.getCurrentSolution().getTurretAngleDegrees());
        telemetry.addData("turret/Angle", shooter.getTurret().getAngle(AngleUnit.RADIANS));
        telemetry.addData("turret/WrappedTargetAngle", shooter.getTurret().getWrappedTargetAngle());
        telemetry.addData("pedroPose/heading", follower.pose().heading());
        telemetry.addData("turret/Velocity", shooter.getTurret().getVelocity());
        telemetry.addData("turret/TargetVelocity", shooter.getTurret().getTargetVelocity());
        telemetry.addData("turret/PidError", shooter.getTurret().getPidError(AngleUnit.RADIANS));
        telemetry.addData("---", "-------------");
        telemetry.addData("turret/ReachedAngle", shooter.getTurret().reachedAngle());
        telemetry.addData("flywheel/ready", shooter.getFlywheel().isReadyToShoot());
        telemetry.addData("soultion/possible", shooter.getCurrentSolution().isShotPossible());
        telemetry.addData("shooter/range", shooter.isInRange());
        follower.update();
        telemetry.update();
    }

    @Override
    public void end() {
        shooter.stop();
    }

    public void startLogger() {
        Calendar calendar = Calendar.getInstance();
        SimpleDateFormat dateFormat = new SimpleDateFormat("dd-MM-yyyy", Locale.US);
        SimpleDateFormat timeFormat = new SimpleDateFormat("HH-mm-ss", Locale.US);
        String date = dateFormat.format(calendar.getTime());
        String time = timeFormat.format(calendar.getTime());

        String className = getClass().getSimpleName();

        // You must create the "logs" folder using ADB if it doesn't already exist
        String folderName = "/sdcard/FIRST/logs/";
        String logFileName = className + "_" + date + "_" + time;

        Logger.addDataReceiver(new RLOGWriter(folderName, logFileName));

        RLOGServer server = new RLOGServer();
        server.start(); // This ensures the ServerThread and broadcastQueue are created
        Logger.addDataReceiver(server);

        Logger.start();
    }
}
