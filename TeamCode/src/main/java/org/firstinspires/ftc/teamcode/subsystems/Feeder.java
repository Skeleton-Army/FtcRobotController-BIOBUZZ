package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;

public class Feeder extends SubsystemBase {
    private final MotorEx intake;
    private final IntakeConfig config;

    public Feeder(final HardwareMap hardwareMap, IntakeConfig intakeConfig) {
        config = intakeConfig;
        intake = new MotorEx(hardwareMap, config.getIntakeName(), config.getIntakeMotor());
        intake.setInverted(config.isIntakeInverted());
    }

    public double getRPM() {
        double motorTPS = intake.getCorrectedVelocity();
        return (motorTPS * 60.0) / intake.getCPR();
    }

    public void start() {
        intake.set(config.getIntakePower());
    }

    public void reverse() {
        intake.set(-config.getIntakePower());
    }

    public void stop() {
        intake.set(0);
    }
}
