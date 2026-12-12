package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.IntakeConfig.INTAKE_STALL_CURRENT_THRESHOLD;
import static org.firstinspires.ftc.teamcode.config.IntakeConfig.INTAKE_STALL_TIME_THRESHOLD;
import static org.firstinspires.ftc.teamcode.config.TransferConfig.*;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.skeletonarmy.marrow.TimerEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.concurrent.TimeUnit;

public class Transfer extends SubsystemBase {
    private final MotorEx transfer;
    private final TimerEx stallTimer;

    public Transfer (HardwareMap hardwareMap) {
        transfer = new MotorEx(hardwareMap, TRANSFER_NAME, TRANSFER_MOTOR);
        stallTimer = new TimerEx(TimeUnit.SECONDS);
    }

    public double getRPM() {
        double motorTPS = transfer.getCorrectedVelocity();
        return (motorTPS * 60.0) / transfer.getCPR();
    }

    public void startTransfer() {
        transfer.set(TRANSFER_POWER);
    }

    public void stopTransfer() {
        transfer.set(0);
    }

    public void reverseTransfer() {
        transfer.set(-TRANSFER_POWER);
    }

    public boolean getStall() {
        double current = transfer.getCurrent(CurrentUnit.AMPS);
        double currentThreshold = TRANSFER_STALL_CURRENT_THRESHOLD;

        if (current>currentThreshold) {
            stallTimer.start();
            return stallTimer.getElapsed() > TRANSFER_STALL_TIME_THRESHOLD;
        }

        stallTimer.restart();
        stallTimer.pause();

        return false;
    }
}
