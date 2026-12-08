package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.IntakeConfig.*;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

public class Feeder extends SubsystemBase {
    private final MotorEx intake;

    public Feeder(final HardwareMap hardwareMap) {
        intake = new MotorEx(hardwareMap, INTAKE_NAME, INTAKE_MOTOR);
        intake.setInverted(INTAKE_INVERTED);
    }

    public double getRPM() {
        double motorTPS = intake.getCorrectedVelocity();
        return (motorTPS * 60.0) / intake.getCPR();
    }

    public void start() {
        intake.set(INTAKE_POWER);
    }

    public void reverse() {
        intake.set(-INTAKE_POWER);
    }

    public void stop() {
        intake.set(0);
    }
}
