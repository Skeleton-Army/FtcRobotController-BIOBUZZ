package org.firstinspires.ftc.teamcode.config.shooter.pollen;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.FlywheelConfig;
import org.firstinspires.ftc.teamcode.utils.Polynomial;

@Config
public class PollenFlywheelConfig implements FlywheelConfig {
    public static String FLYWHEEL_NAME = "pollenFlywheel";
    public static MotorEx.GoBILDA FLYWHEEL_MOTOR = MotorEx.GoBILDA.BARE;
    public static boolean FLYWHEEL_INVERTED = false;
    public static double FLYWHEEL_GEAR_RATIO = 1.0;
    public static double FLYWHEEL_KP = 0.018;
    public static double FLYWHEEL_KI = 0;
    public static double FLYWHEEL_KD = 0.002;
    public static double FLYWHEEL_KS = 1;
    public static double FLYWHEEL_KV = 0.0044867;
    public static double FLYWHEEL_KA = 0.008;

    public static double STALL_TIMEOUT = 3;
    public static double RPM_REACHED_THRESHOLD = 50;
    public static double WRONG_DIRECTION_RPM_THRESHOLD = 500;
    public static double STALL_TARGET_RPM_THRESHOLD = 1000;
    public static double STALL_ACTUAL_RPM_THRESHOLD = 200;
    public static double INITIAL_RAMP_DURATION = 0.5;

    public static double FLYWHEEL_ACCEL_FILTER_ALPHA = 0.3;
    public static double MIN_DT_SECONDS = 0.001;

    public static Polynomial FLYWHEEL_MODEL = new Polynomial(5.88648648649, 0.324324324324);

    @Override
    public String getFlywheelName() {
        return FLYWHEEL_NAME;
    }

    @Override
    public MotorEx.GoBILDA getFlywheelMotor() {
        return FLYWHEEL_MOTOR;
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
