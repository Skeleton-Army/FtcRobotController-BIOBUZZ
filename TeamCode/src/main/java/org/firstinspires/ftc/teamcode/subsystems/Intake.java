package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.IntakeConfig.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.skeletonarmy.marrow.TimerEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.concurrent.TimeUnit;

public class Intake extends SubsystemBase {
    private final MotorEx intake;
    private final TimerEx stallTimer;

    public Intake(final HardwareMap hardwareMap) {
        intake = new MotorEx(hardwareMap, INTAKE_NAME, INTAKE_MOTOR);
        intake.setInverted(true);
        stallTimer = new TimerEx(TimeUnit.SECONDS);
    }

    public double getRPM() {
        double motorTPS = intake.getCorrectedVelocity();
        return (motorTPS * 60.0) / intake.getCPR();
    }

    public void startIntake() {
        intake.set(INTAKE_POWER);
    }

    public void reverseIntake() {
        intake.set(-INTAKE_POWER);
    }

    public void stopIntake() {
        intake.set(0);
    }

    public boolean isStalling() {
        double current = intake.getCurrent(CurrentUnit.AMPS);
        double currentThreshold = INTAKE_STALL_CURRENT_THRESHOLD;

        if (current>currentThreshold) {
            stallTimer.start();
            return stallTimer.getElapsed() > INTAKE_STALL_TIME_THRESHOLD;
        }

        stallTimer.restart();
        stallTimer.pause();

        return false;
    }
}
