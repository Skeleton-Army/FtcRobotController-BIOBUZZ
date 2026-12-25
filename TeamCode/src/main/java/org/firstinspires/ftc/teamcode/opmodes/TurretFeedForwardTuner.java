package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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
@TeleOp(name = "TurretFeedForwardTuner ")
public class TurretFeedForwardTuner extends CommandOpMode {
    public static double START_ANGLE_DEG = 0.0;
    public static double RAMP_RATE_DEG_PER_SEC = 30.0;
    public static double MAX_ANGLE_DEG = Double.POSITIVE_INFINITY;
    public static boolean LOOP_RAMP = true;
    public static boolean ENABLE_RAMP = true;

    private Follower follower;
    private Turret turret;
    private ElapsedTime rampTimer;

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
            double elapsedSec = rampTimer.seconds();
            double targetAngleDeg = START_ANGLE_DEG + RAMP_RATE_DEG_PER_SEC * elapsedSec;

            if (targetAngleDeg >= MAX_ANGLE_DEG) {
                if (LOOP_RAMP) {
                    rampTimer.reset();
                    targetAngleDeg = START_ANGLE_DEG;
                } else {
                    targetAngleDeg = MAX_ANGLE_DEG;
                }
            }

            double targetAngleRad = Math.toRadians(targetAngleDeg);
            turret.setTargetAngle(targetAngleRad);
        }


        super.run();

        follower.update();

        telemetry.addData("Target Angle (deg)", Math.toDegrees(turret.getTargetAngle(AngleUnit.RADIANS)));
        telemetry.addData("Current Angle (deg)", turret.getAngle(AngleUnit.DEGREES));
        telemetry.addData("Wrapped Target Angle (deg)", Math.toDegrees(turret.getWrappedTargetAngle()));
        telemetry.addData("Target Velocity (rad/m)", turret.getTargetVelocity()*60);
        telemetry.addData("Current Velocity (rad/m)", turret.getVelocity());
        telemetry.update();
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
