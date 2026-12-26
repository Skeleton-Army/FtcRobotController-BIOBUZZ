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

    public static boolean FLYWHEEL_INVERTED = false;
    public static double FLYWHEEL_GEAR_RATIO = 0;
    public static double FLYWHEEL_KP = 0;
    public static double FLYWHEEL_KP_DOWN = 0;
    public static double FLYWHEEL_KI = 0;
    public static double FLYWHEEL_KD = 0;
    public static double FLYWHEEL_KS = 0;
    public static double FLYWHEEL_KV = 0;
    public static double FLYWHEEL_KA = 0;
    public static double STALL_TIMEOUT = 0;
    public static double RPM_REACHED_THRESHOLD = 0;
    public static double WRONG_DIRECTION_RPM_THRESHOLD = 0;
    public static double STALL_TARGET_RPM_THRESHOLD = 0;
    public static double STALL_ACTUAL_RPM_THRESHOLD = 0;
    public static double INITIAL_RAMP_DURATION = 0;
    public static double FLYWHEEL_ACCEL_FILTER_ALPHA = 0;
    public static double MIN_DT_SECONDS = 0;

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
        return FLYWHEEL_INVERTED;
    }

    @Override
    public double getFlywheelGearRatio() {
        return FLYWHEEL_GEAR_RATIO;
    }

    @Override
    public double getFlywheelKp() {
        return FLYWHEEL_KP;
    }

    @Override
    public double getFlywheelKpDown() {
        return FLYWHEEL_KP_DOWN;
    }

    @Override
    public double getFlywheelKi() {
        return FLYWHEEL_KI;
    }

    @Override
    public double getFlywheelKd() {
        return FLYWHEEL_KD;
    }

    @Override
    public double getFlywheelKs() {
        return FLYWHEEL_KS;
    }

    @Override
    public double getFlywheelKv() {
        return FLYWHEEL_KV;
    }

    @Override
    public double getFlywheelKa() {
        return FLYWHEEL_KA;
    }

    @Override
    public double getStallTimeout() {
        return STALL_TIMEOUT;
    }

    @Override
    public double getRpmReachedThreshold() {
        return RPM_REACHED_THRESHOLD;
    }

    @Override
    public double getWrongDirectionRpmThreshold() {
        return WRONG_DIRECTION_RPM_THRESHOLD;
    }

    @Override
    public double getStallTargetRpmThreshold() {
        return STALL_TARGET_RPM_THRESHOLD;
    }

    @Override
    public double getStallActualRpmThreshold() {
        return STALL_ACTUAL_RPM_THRESHOLD;
    }

    @Override
    public double getInitialRampDuration() {
        return INITIAL_RAMP_DURATION;
    }

    @Override
    public double getFlywheelAccelFilterAlpha() {
        return FLYWHEEL_ACCEL_FILTER_ALPHA;
    }

    @Override
    public double getMinDtSeconds() {
        return MIN_DT_SECONDS;
    }

    @Override
    public Polynomial getModel() {
        return FLYWHEEL_MODEL;
    }
}
