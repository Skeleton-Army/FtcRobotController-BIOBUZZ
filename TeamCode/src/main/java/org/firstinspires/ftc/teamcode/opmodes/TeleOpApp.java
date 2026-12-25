package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.skeletonarmy.marrow.LynxUtil;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Calendar;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.calculators.BasicShooterCalculator;
import org.firstinspires.ftc.teamcode.calculators.ShooterCalculator;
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
    private List<TurretRecord> turretRecords;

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

        shooter.getTurret().disable();
        gamepad = new GamepadEx(gamepad1);
        gamepad.getGamepadButton(GamepadKeys.Button.A)
                .whenActive(intake.intake())
                .whenInactive(intake.stop());

        gamepad.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenActive(intake.feed())
                .whenInactive(intake.stop());

        gamepad.getGamepadButton(GamepadKeys.Button.TRIANGLE).whenActive(this::exportTurretRecordsToCSV);

        turretRecords = new ArrayList<>(7500);
    }

    @Override
    public void run() {
        super.run();
        LynxUtil.clearBulkCache(hardwareMap);
        //ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        telemetry.addData("Hood/Angle", shooter.getHood().getHoodAngle());
        telemetry.addData("solution", shooter.getCurrentSolution());
        telemetry.addData("flywheel/TargetRPM", shooter.getFlywheel().getTargetRPM());
        telemetry.addData("flywheel/RawRPM", shooter.getFlywheel().getUnfilteredRPM());
        telemetry.addData("flywheel/RPM", shooter.getFlywheel().getRPM());
        telemetry.addData("turret/Angle", shooter.getTurret().getAngle(AngleUnit.DEGREES));
        telemetry.addData("turret/TargetAngle", shooter.getTurret().getTargetAngle(AngleUnit.DEGREES));
        telemetry.addData(
                "turret/WrappedTargetAngle", Math.toDegrees(shooter.getTurret().getWrappedTargetAngle()));
        telemetry.addData("pedroPose/x", follower.pose().x());
        telemetry.addData("pedroPose/y", follower.pose().y());
        telemetry.addData("Distance from Hive", shooter.getTurret().distanceFromGoal());
        telemetry.addData("pedroPose/heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("turretIdeal", shooter.getCurrentSolution().getTurretAngleDegrees());
        telemetry.addData("turret/Angle", shooter.getTurret().getAngle(AngleUnit.DEGREES));

        turretRecords.add(new TurretRecord(
                follower.pose().x(),
                follower.pose().y(),
                Angle.normalize(follower.pose().heading()),
                shooter.getTurret().getAngle(AngleUnit.RADIANS),
                shooter.getTurret().getTargetAngle(AngleUnit.RADIANS),
                shooter.getTurret().distanceFromGoal(),
                getRuntime()));

        follower.update();
        telemetry.update();
    }

    @Override
    public void end() {
        shooter.stop();
    }

    public void exportTurretRecordsToCSV() {
        if (turretRecords == null || turretRecords.isEmpty()) {
            RobotLog.w("TeleOpApp", "No turret records to export.");
            return;
        }

        Calendar calendar = Calendar.getInstance();
        SimpleDateFormat dateFormat = new SimpleDateFormat("dd-MM-yyyy", Locale.US);
        SimpleDateFormat timeFormat = new SimpleDateFormat("HH-mm-ss", Locale.US);
        String date = dateFormat.format(calendar.getTime());
        String time = timeFormat.format(calendar.getTime());

        String folderName = "/sdcard/FIRST/";
        File folder = new File(folderName);
        if (!folder.exists() && !folder.mkdirs()) {
            RobotLog.e("TeleOpApp", "Failed to create directory: " + folderName);
        }

        String fileName = "turret_records_" + date + "_" + time + ".csv";
        File file = new File(folder, fileName);

        List<TurretRecord> recordsCopy = new ArrayList<>(turretRecords);
        try (PrintWriter writer = new PrintWriter(new FileWriter(file))) {
            writer.println(
                    "timestampSec,robotXInches,robotYInches,robotHeadRad,turretAngleRad,turretTargetAngleRad,distanceFromGoalInches");
            for (TurretRecord record : recordsCopy) {
                writer.println(record.timestamp + "," + record.robotX + "," + record.robotY + ","
                        + record.robotHead + "," + record.turretAngleRad + ","
                        + record.turretTargetAngleRad + "," + record.distanceFromGoal);
            }
            RobotLog.i(
                    "TeleOpApp",
                    "Successfully exported " + recordsCopy.size() + " turret records to " + file.getAbsolutePath());
        } catch (IOException e) {
            RobotLog.ee("TeleOpApp", e, "Failed to export turret records to CSV");
        }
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

    private static class TurretRecord {
        public final double timestamp;
        public final double robotX;
        public final double robotY;
        public final double robotHead;
        public final double turretAngleRad;
        public final double turretTargetAngleRad;
        public final double distanceFromGoal;

        public TurretRecord(
                double robotX,
                double robotY,
                double robotHead,
                double turretAngleRad,
                double turretTargetAngleRad,
                double distanceFromGoal,
                double timestamp) {
            this.robotX = robotX;
            this.robotY = robotY;
            this.robotHead = robotHead;
            this.turretAngleRad = turretAngleRad;
            this.turretTargetAngleRad = turretTargetAngleRad;
            this.distanceFromGoal = distanceFromGoal;
            this.timestamp = timestamp;
        }
    }
}
