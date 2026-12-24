package org.firstinspires.ftc.teamcode.opmodes.utils;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import java.text.SimpleDateFormat;
import java.util.Calendar;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.FlywheelConfig;
import org.firstinspires.ftc.teamcode.config.shooter.nectar.NectarFlywheelConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.rlog.RLOGServer;
import org.psilynx.psikit.core.rlog.RLOGWriter;

@Utility
public class FlywheelRpmJumsp extends CommandOpMode {
    private Follower follower;
    private MotorEx flywheel;
    private CRServo turretServo;

    @Override
    public void run() {
        super.run();
        flywheel.set(.7);
        turretServo.set(.7);
        telemetry.addData("Nectar Flywheel RPM", flywheel.getCorrectedVelocity());
        Logger.recordOutput("rpm", flywheel.getCorrectedVelocity());
        telemetry.update();
    }

    @Override
    public void initialize() {
        startLogger();
        turretServo = new CRServo(hardwareMap, "nectarTurret");
        follower = Constants.create(hardwareMap);
        FlywheelConfig config = new NectarFlywheelConfig();
        flywheel = new MotorEx(hardwareMap, config.getFlywheelName(), config.getFlywheelMotor());
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    public void startLogger() {
        Calendar calendar = Calendar.getInstance();
        SimpleDateFormat dateFormat = new SimpleDateFormat("dd-MM-yyyy");
        SimpleDateFormat timeFormat = new SimpleDateFormat("HH-mm-ss");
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
