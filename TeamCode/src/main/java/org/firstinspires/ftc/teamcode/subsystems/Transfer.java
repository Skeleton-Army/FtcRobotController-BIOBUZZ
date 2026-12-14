package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;

public class Transfer extends SubsystemBase {
    private final MotorEx transfer;
    private final IntakeConfig config;

    public Transfer(HardwareMap hardwareMap, IntakeConfig intakeConfig) {
        config = intakeConfig;
        transfer = new MotorEx(hardwareMap, config.getTransferName(), config.getTransferMotor());
        transfer.setInverted(config.isTransferInverted());
    }

    public double getRPM() {
        double motorTPS = transfer.getCorrectedVelocity();
        return (motorTPS * 60.0) / transfer.getCPR();
    }

    public void start() {
        transfer.set(config.getTransferPower());
    }

    public void stop() {
        transfer.set(0);
    }

    public void reverse() {
        transfer.set(-config.getTransferPower());
    }
}
