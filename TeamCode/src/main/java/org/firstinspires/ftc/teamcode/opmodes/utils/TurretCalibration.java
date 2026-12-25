package org.firstinspires.ftc.teamcode.opmodes.utils;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.skeletonarmy.marrow.LynxUtil;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.shooter.pollen.PollenTurretConfig;
import org.firstinspires.ftc.teamcode.consts.HivePositions;
import org.firstinspires.ftc.teamcode.opmodes.utils.TurretTestPlan.Phase;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Utility(name = "Turret Calibration")
public class TurretCalibration extends CommandOpMode {
    private final TurretTestPlan plan = new TurretTestPlan();
    private Follower follower;
    private Turret turret;
    private BufferedWriter csv;
    private File file;
    private int index, samples, lastTicks;
    private double phaseStart, lastMovement, lastFlush, previousHeading, heading;
    private boolean finished, manual, prevToggle;

    @Override
    public void initialize() {
        LynxUtil.setBulkCachingMode(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        follower = Constants.createPrimary(hardwareMap, PinpointLocalizer.ResetMode.RECALIBRATE_IMU);
        turret = new Turret(hardwareMap, new PollenTurretConfig(), () -> follower.localizer.pose());
        turret.setTargetPose(HivePositions.AUDIENCE_HIVE);
        updateInitTelemetry();
    }

    @Override
    public void initialize_loop() {
        boolean pressed = gamepad1.a;
        if (pressed && !prevToggle) {
            manual = !manual;
            updateInitTelemetry();
        }
        prevToggle = pressed;
    }

    private void updateInitTelemetry() {
        telemetry.addLine("Center at (24, 24) in, robot and turret facing +X.");
        telemetry.addLine("Clear the 48 x 48 in corner. START zeros turret.");
        telemetry.addData("Mode (press A to toggle)", manual ? "MANUAL" : "AUTO");
        telemetry.update();
    }

    @Override
    public void preRun() {
        LynxUtil.clearBulkCache(hardwareMap);
        follower.localizer.setPose(new Pose(TurretTestPlan.CENTER, TurretTestPlan.CENTER, 0));
        turret.resetTurret();
        try {
            String date = new SimpleDateFormat("dd-MM-yyyy_HH-mm-ss", Locale.US).format(new Date());
            File folder = new File("/sdcard/FIRST");
            if (!folder.isDirectory() && !folder.mkdirs()) throw new IOException("Cannot create " + folder);
            file = new File(folder, "turret_records_" + date + ".csv");
            if (!file.createNewFile()) throw new IOException("File already exists: " + file);
            csv = new BufferedWriter(new FileWriter(file));
            csv.write("timestampSec,robotXInches,robotYInches,robotHeadRad,turretAngleRad,turretTargetAngleRad,"
                    + "distanceFromGoalInches,turretVelocityRadPerSec,servoCommandedPower,pidErrorRad,"
                    + "wrappedTargetAngleRad,encoderTicks,turretEnabled,phase,phaseTimeSec,plannedXInches,"
                    + "plannedYInches,plannedHeadingRad\n");
            csv.flush();
            resetRuntime();
        } catch (IOException e) {
            finish("CSV open failed: " + e.getMessage());
        }
    }

    @Override
    public void run() {
        if (finished) {
            sleep(50);
            return;
        }
        LynxUtil.clearBulkCache(hardwareMap);
        follower.localizer.update();
        Pose pose = follower.localizer.pose();
        heading += Angle.normalizeSigned(pose.heading() - previousHeading);
        previousHeading = pose.heading();
        double now = getRuntime();
        boolean pressed = gamepad1.a;
        if (pressed && !prevToggle && !manual) {
            manual = true;
            phaseStart = now;
        }
        prevToggle = pressed;

        String phaseName;
        double x, y, targetHeading, dx = 0, dy = 0, dh = 0;
        if (manual) {
            phaseName = "manual";
            x = y = targetHeading = Double.NaN;
        } else {
            Phase phase = plan.phases.get(index);
            if (now - phaseStart >= phase.seconds) {
                if (++index == plan.phases.size()) {
                    finish("Complete");
                    return;
                }
                phaseStart = now;
                phase = plan.phases.get(index);
            }

            Phase start = plan.phases.get(Math.max(0, index - 1));
            double progress = (now - phaseStart) / phase.seconds;
            x = start.x + progress * (phase.x - start.x);
            y = start.y + progress * (phase.y - start.y);
            targetHeading = start.heading + progress * (phase.heading - start.heading);
            dx = x - pose.x();
            dy = y - pose.y();
            dh = targetHeading - heading;
            if (!(Math.hypot(dx, dy) < 4 && Math.abs(dh) < Math.toRadians(40))) {
                finish("Drive tracking error or invalid pose");
                return;
            }
            phaseName = phase.name;
        }

        // The scheduler runs Turret.periodic() against this same pose and bulk cache.
        super.run();
        int ticks = turret.getEncoderTicks();
        if (Math.abs(ticks - lastTicks) >= 10 || Math.abs(turret.getCommandedPower()) < 0.3) {
            lastMovement = now;
            lastTicks = ticks;
        }
        try {
            csv.write(now + "," + pose.x() + "," + pose.y() + "," + Angle.normalize(pose.heading()) + ","
                    + turret.getAngle(AngleUnit.RADIANS) + "," + turret.getTargetAngle(AngleUnit.RADIANS) + ","
                    + turret.distanceFromGoal() + "," + turret.getVelocity() + "," + turret.getCommandedPower() + ","
                    + turret.getPidErrorRad() + "," + turret.getWrappedTargetAngle() + "," + ticks + ","
                    + turret.isEnabled() + "," + phaseName + "," + (now - phaseStart) + "," + x + "," + y + ","
                    + targetHeading + "\n");
            samples++;
            if (now - lastFlush >= 1) {
                csv.flush();
                lastFlush = now;
            }
        } catch (IOException e) {
            finish("CSV write failed: " + e.getMessage());
            return;
        }
        if (now - lastMovement > 0.8) {
            finish("Turret stalled");
            return;
        }

        if (manual) {
            follower.drivetrain.drive(
                    ManualDrive.fieldCentric(
                            -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, heading),
                    true);
            telemetry.addData("Mode", "MANUAL");
        } else {
            // Convert field position error to robot-relative forward and left commands.
            double c = Math.cos(heading), s = Math.sin(heading);
            follower.drivetrain.drive(
                    new DrivePowers(
                            Range.clip(0.08 * (c * dx + s * dy), -0.22, 0.22),
                            Range.clip(0.08 * (c * dy - s * dx), -0.22, 0.22),
                            Range.clip(1.4 * dh, -0.55, 0.55)),
                    true);
            telemetry.addData("Phase", "%d/%d %s", index + 1, plan.phases.size(), phaseName);
            telemetry.addLine("Press A for manual drive");
        }
        telemetry.addData("Time (s)", "%.1f", now);
        telemetry.addData("Turret error (deg)", "%.2f", Math.toDegrees(turret.getPidErrorRad()));
        telemetry.addData("Samples", samples);
        telemetry.update();
    }

    private void finish(String reason) {
        if (finished) return;
        finished = true;
        follower.drivetrain.stop();
        turret.disable();
        turret.periodic();
        if (csv != null) {
            try {
                csv.close();
            } catch (IOException e) {
                reason += " / CSV close failed: " + e.getMessage();
            }
        }
        RobotLog.i("TurretCalibration: " + reason + ", samples=" + samples + ", file=" + file);
        telemetry.addLine(reason);
        telemetry.addData("Samples", samples);
        if (file != null) telemetry.addData("CSV", file.getAbsolutePath());
        telemetry.update();
    }

    @Override
    public void end() {
        finish("Stopped");
    }
}
