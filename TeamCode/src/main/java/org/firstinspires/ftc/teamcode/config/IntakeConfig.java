package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

@Config
public class IntakeConfig {
    public static String INTAKE_NAME = "intake";
    public static Motor.GoBILDA INTAKE_MOTOR = Motor.GoBILDA.RPM_1150;
    public static double INTAKE_POWER = .5;
    public static double INTAKE_RELEASE_POWER = 1;
    public static boolean INTAKE_INVERTED = false;

    public static String TRANSFER_NAME = "transfer";
    public static Motor.GoBILDA TRANSFER_MOTOR = Motor.GoBILDA.RPM_1150;
    public static double TRANSFER_POWER = .5;
    public static boolean TRANSFER_INVERTED = true;

    public String getIntakeName() {
        return INTAKE_NAME;
    }

    public Motor.GoBILDA getIntakeMotor() {
        return INTAKE_MOTOR;
    }

    public double getIntakePower() {
        return INTAKE_POWER;
    }

    public double getIntakeReleasePower() {
        return INTAKE_RELEASE_POWER;
    }

    public boolean isIntakeInverted() {
        return INTAKE_INVERTED;
    }

    public String getTransferName() {
        return TRANSFER_NAME;
    }

    public Motor.GoBILDA getTransferMotor() {
        return TRANSFER_MOTOR;
    }

    public double getTransferPower() {
        return TRANSFER_POWER;
    }

    public boolean isTransferInverted() {
        return TRANSFER_INVERTED;
    }
}
