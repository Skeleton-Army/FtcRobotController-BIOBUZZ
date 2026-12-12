package org.firstinspires.ftc.teamcode.config.shooter.interfaces;

import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.utils.Polynomial;

public interface FlywheelConfig {
    String getFlywheelName();

    MotorEx.GoBILDA getFlywheelMotor();

    boolean isFlywheelInverted();

    double getFlywheelGearRatio();

    double getFlywheelKp();

    double getFlywheelKi();

    double getFlywheelKd();

    double getFlywheelKs();

    double getFlywheelKv();

    double getFlywheelKa();

    double getStallTimeout();

    double getRpmReachedThreshold();

    double getWrongDirectionRpmThreshold();

    double getStallTargetRpmThreshold();

    double getStallActualRpmThreshold();

    double getInitialRampDuration();

    double getFlywheelAccelFilterAlpha();

    double getMinDtSeconds();

    Polynomial getModel();
}
