package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.skeletonarmy.marrow.LynxUtil;
import java.text.SimpleDateFormat;
import java.util.Calendar;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.shooter.pollen.PollenTurretConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.rlog.RLOGServer;
import org.psilynx.psikit.core.rlog.RLOGWriter;

@Config
@Utility(name = "TurretFeedForwardTuner")
public class TurretFeedForwardTuner extends CommandOpMode {
    public enum Profile {
        CONSTANT_VELOCITY, // Steady velocity, for tuning kV
        SAWTOOTH_VELOCITY, // Velocity ramps up and down at a fixed acceleration, for tuning kA
        SINE_VELOCITY // Velocity follows a smooth sine wave, for tuning the PID
    }

    public static Profile PROFILE = Profile.SINE_VELOCITY;
    public static double START_ANGLE_DEG = 0.0;
    public static double RAMP_RATE_DEG_PER_SEC = 30.0;
    public static double MAX_ANGLE_DEG = Double.POSITIVE_INFINITY;
    public static boolean LOOP_RAMP = true;
    public static boolean ENABLE_RAMP = true;

    // SAWTOOTH_VELOCITY settings, all adjustable while running.
    // The turret only returns to where it started if min = -max, otherwise it keeps rotating further each cycle.
    public static double SAWTOOTH_MIN_VEL_DEG_PER_SEC = 30;
    public static double SAWTOOTH_MAX_VEL_DEG_PER_SEC = 120.0;
    public static double SAWTOOTH_ACCEL_DEG_PER_SEC2 = 90.0;

    // SINE_VELOCITY settings, all adjustable while running. As above, only min = -max returns to where it started.
    public static double SINE_MIN_VEL_DEG_PER_SEC = -60.0;
    public static double SINE_MAX_VEL_DEG_PER_SEC = 60.0;
    public static double SINE_FREQUENCY_HZ = 0.5;
    // How quickly the wave grows from rest, and moves to a new min and max
    public static double SINE_BLEND_DEG_PER_SEC2 = 60.0;

    private Follower follower;
    private Turret turret;
    private ElapsedTime rampTimer;
    private Profile activeProfile;
    private double sawtoothAngle;
    private double sawtoothVel;
    private int sawtoothDirection = 1;
    private double sineAngle;
    private double sineVel;
    private double sinePhase;
    private double sineCenterVel;
    private double sineAmplitude;

    @Override
    public void initialize() {
        LynxUtil.setBulkCachingMode(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        startLogger();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        follower = Constants.createPrimary(hardwareMap, PinpointLocalizer.ResetMode.NONE);
        follower.setPose(new Pose(15.94 / 2, 16.22 / 2));
        turret = new Turret(hardwareMap, new PollenTurretConfig(), () -> follower.pose());

        rampTimer = new ElapsedTime();
        rampTimer.reset();
    }

    @Override
    public void run() {
        LynxUtil.clearBulkCache(hardwareMap);
        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

        if (ENABLE_RAMP) {
            // Start each profile from its beginning, including on the first loop after pressing play
            if (activeProfile != PROFILE) {
                activeProfile = PROFILE;
                rampTimer.reset();
                sawtoothAngle = Math.toRadians(START_ANGLE_DEG);
                sawtoothVel = 0;
                sawtoothDirection = 1;
                sineAngle = Math.toRadians(START_ANGLE_DEG);
                stopSine();
            }

            if (activeProfile == Profile.SAWTOOTH_VELOCITY) {
                updateSawtoothTarget();
            } else if (activeProfile == Profile.SINE_VELOCITY) {
                updateSineTarget();
            } else {
                updateConstantVelocityTarget();
            }
        } else if (activeProfile == Profile.SAWTOOTH_VELOCITY) {
            // Hold the current angle, then ramp up from rest when enabled again
            rampTimer.reset();
            sawtoothVel = 0;
        } else if (activeProfile == Profile.SINE_VELOCITY) {
            rampTimer.reset();
            stopSine();
        }

        super.run();

        follower.update();

        telemetry.addData("Target Angle (rad)", turret.getTargetAngle(AngleUnit.RADIANS));
        telemetry.addData("Turret Set Point(rad)", turret.getSetPoint());
        telemetry.addData("Current Angle (rad)", turret.getAngle(AngleUnit.RADIANS));
        telemetry.addData("Wrapped Target Angle (rad)", turret.getWrappedTargetAngle());
        telemetry.addData("Position Error (rad)", turret.getPidError(AngleUnit.RADIANS));
        telemetry.addData("Target Velocity (rad/s)", turret.getTargetVelocity());
        telemetry.addData("Current Velocity (rad/s)", turret.getVelocity());
        telemetry.addData("Target Acceleration (rad/s^2)", turret.getTargetAcceleration());
        telemetry.update();
    }

    private void updateConstantVelocityTarget() {
        double elapsedSec = rampTimer.seconds();
        double targetAngleDeg = START_ANGLE_DEG + RAMP_RATE_DEG_PER_SEC * elapsedSec;
        double targetVelDegPerSec = RAMP_RATE_DEG_PER_SEC;

        if (targetAngleDeg >= MAX_ANGLE_DEG) {
            if (LOOP_RAMP) {
                rampTimer.reset();
                targetAngleDeg = START_ANGLE_DEG;
            } else {
                targetAngleDeg = MAX_ANGLE_DEG;
                targetVelDegPerSec = 0;
            }
        }

        double targetAngleRad = Math.toRadians(targetAngleDeg);
        turret.setTargetAngle(targetAngleRad, Math.toRadians(targetVelDegPerSec), 0);
    }

    /**
     * Ramps the velocity back and forth between the min and max at a fixed acceleration. The target is advanced from
     * its previous state each loop, so changing the settings while running never makes the angle or velocity jump.
     */
    private void updateSawtoothTarget() {
        double dt = rampTimer.seconds();
        rampTimer.reset();

        double velA = limitVelRad(SAWTOOTH_MIN_VEL_DEG_PER_SEC);
        double velB = limitVelRad(SAWTOOTH_MAX_VEL_DEG_PER_SEC);
        double minVel = Math.min(velA, velB);
        double maxVel = Math.max(velA, velB);
        double accel =
                Math.min(Math.toRadians(Math.abs(SAWTOOTH_ACCEL_DEG_PER_SEC2)), PollenTurretConfig.MAX_TARGET_ACCEL);

        // Head back towards the range if the limits were moved past the current velocity
        if (sawtoothVel >= maxVel) sawtoothDirection = -1;
        else if (sawtoothVel <= minVel) sawtoothDirection = 1;

        if (accel > 0) {
            double limit = sawtoothDirection > 0 ? maxVel : minVel;
            double timeToLimit = Math.abs(limit - sawtoothVel) / accel;

            if (dt < timeToLimit) {
                advanceSawtooth(dt, accel);
                dt = 0;
            } else {
                // Turn around partway through the loop, so no time is lost at the corners
                advanceSawtooth(timeToLimit, accel);
                sawtoothVel = limit;
                sawtoothDirection = -sawtoothDirection;
                double timeAfterTurn = Math.min(dt - timeToLimit, (maxVel - minVel) / accel);
                advanceSawtooth(timeAfterTurn, accel);
                dt -= timeToLimit + timeAfterTurn;
            }
        }
        sawtoothAngle += sawtoothVel * dt; // Any time left over is spent at constant velocity

        boolean holdingVelocity = minVel == maxVel && sawtoothVel == minVel;
        turret.setTargetAngle(sawtoothAngle, sawtoothVel, holdingVelocity ? 0 : sawtoothDirection * accel);
    }

    private void advanceSawtooth(double seconds, double accel) {
        double signedAccel = sawtoothDirection * accel;
        sawtoothAngle += sawtoothVel * seconds + 0.5 * signedAccel * seconds * seconds;
        sawtoothVel += signedAccel * seconds;
    }

    /**
     * Swings the velocity between the min and max along a sine wave. The center and amplitude move gradually to the
     * configured values, so starting the wave or changing the settings never makes the angle or velocity jump.
     */
    private void updateSineTarget() {
        double dt = rampTimer.seconds();
        rampTimer.reset();

        double angularFreq = 2 * Math.PI * Math.abs(SINE_FREQUENCY_HZ);
        double velA = limitVelRad(SINE_MIN_VEL_DEG_PER_SEC);
        double velB = limitVelRad(SINE_MAX_VEL_DEG_PER_SEC);
        double targetCenter = (velA + velB) / 2;
        double targetAmplitude = Math.abs(velB - velA) / 2;
        if (angularFreq > 0) {
            // A sine's peak acceleration is amplitude * angular frequency, which Turret also clamps
            targetAmplitude = Math.min(targetAmplitude, PollenTurretConfig.MAX_TARGET_ACCEL / angularFreq);
        }

        double maxStep = Math.toRadians(Math.abs(SINE_BLEND_DEG_PER_SEC2)) * dt;
        double centerStep = limitMagnitude(targetCenter - sineCenterVel, maxStep);
        double amplitudeStep = limitMagnitude(targetAmplitude - sineAmplitude, maxStep);
        sineCenterVel += centerStep;
        sineAmplitude += amplitudeStep;
        sinePhase = (sinePhase + angularFreq * dt) % (2 * Math.PI);

        double lastVel = sineVel;
        sineVel = sineCenterVel + sineAmplitude * Math.sin(sinePhase);
        sineAngle += (lastVel + sineVel) / 2 * dt;

        double acceleration = sineAmplitude * angularFreq * Math.cos(sinePhase);
        if (dt > 0) {
            acceleration += (centerStep + amplitudeStep * Math.sin(sinePhase)) / dt;
        }

        turret.setTargetAngle(sineAngle, sineVel, acceleration);
    }

    /** Return the sine wave to rest, keeping its current angle. */
    private void stopSine() {
        sineVel = 0;
        sinePhase = 0;
        sineCenterVel = 0;
        sineAmplitude = 0;
    }

    private double limitMagnitude(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }

    /** Stay within the limit Turret clamps to, otherwise the feedforward would not match the angle. */
    private double limitVelRad(double velDegPerSec) {
        return limitMagnitude(Math.toRadians(velDegPerSec), PollenTurretConfig.MAX_TARGET_VEL);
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
