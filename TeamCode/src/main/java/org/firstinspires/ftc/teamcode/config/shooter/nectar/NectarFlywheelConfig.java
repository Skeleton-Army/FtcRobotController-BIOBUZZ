package org.firstinspires.ftc.teamcode.config.shooter.nectar;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.FlywheelConfig;
import org.firstinspires.ftc.teamcode.utils.Polynomial;

@Config
public class NectarFlywheelConfig implements FlywheelConfig {
    public static String NAME = "nectarFlywheel";
    public static Motor.GoBILDA MOTOR_TYPE = Motor.GoBILDA.BARE;

    public static Polynomial FLYWHEEL_MODEL;

    @Override
    public String getFlywheelName() {
        return NAME;
    }

    @Override
    public MotorEx.GoBILDA getFlywheelMotor() {
        return MOTOR_TYPE;
    }

    @Override
    public boolean isFlywheelInverted() {
        return false;
    }

    @Override
    public double getFlywheelGearRatio() {
        return 0;
    }

    @Override
    public double getFlywheelKp() {
        return 0;
    }

    @Override
    public double getFlywheelKi() {
        return 0;
    }

    @Override
    public double getFlywheelKd() {
        return 0;
    }

    @Override
    public double getFlywheelKs() {
        return 0;
    }

    @Override
    public double getFlywheelKv() {
        return 0;
    }

    @Override
    public double getFlywheelKa() {
        return 0;
    }

    @Override
    public double getStallTimeout() {
        return 0;
    }

    @Override
    public double getRpmReachedThreshold() {
        return 0;
    }

    @Override
    public double getWrongDirectionRpmThreshold() {
        return 0;
    }

    @Override
    public double getStallTargetRpmThreshold() {
        return 0;
    }

    @Override
    public double getStallActualRpmThreshold() {
        return 0;
    }

    @Override
    public double getInitialRampDuration() {
        return 0;
    }

    @Override
    public double getFlywheelAccelFilterAlpha() {
        return 0;
    }

    @Override
    public double getMinDtSeconds() {
        return 0;
    }

    @Override
    public Polynomial getModel() {
        return FLYWHEEL_MODEL;
    }
}
