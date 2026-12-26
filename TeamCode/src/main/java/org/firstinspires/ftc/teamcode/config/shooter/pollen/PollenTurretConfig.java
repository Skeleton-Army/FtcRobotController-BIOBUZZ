package org.firstinspires.ftc.teamcode.config.shooter.pollen;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.TurretConfig;

@Config
public class PollenTurretConfig implements TurretConfig {
    public static String TURRET_NAME = "pollenTurret";
    public static String ENCODER_NAME = "intake";
    public static double GEAR_RATIO = (double) 170 / 38;
    public static double ENCODER_CPR = 8192;
    public static double TURRET_KP = 0.8;
    public static double TURRET_KI = 0;
    public static double TURRET_KD = 0;
    public static double TURRET_KV = 0.085;
    public static double TURRET_KA = 0.0; // 0.008
    public static double TURRET_KS = 0.1;
    public static double TURRET_DERIVATIVE_GAIN = 0.8;
    public static double TURRET_SECOND_DERIVATIVE_GAIN = 0.8;
    public static double TURRET_IZONE = Math.toRadians(30);
    public static double TURRET_MIN_VOLTAGE = 0.2;
    public static final double MIN_UPDATE_DT = 0.005;
    public static final double STARTUP_SETTLE_TIME = 0.5;
    public static final double MAX_TARGET_VEL = 4;
    public static final double MAX_TARGET_ACCEL = 4;

    public static double TURRET_MIN = Math.toRadians(-90);
    public static double TURRET_MAX = Math.toRadians(90);
    public static boolean IS_INVERTED = true;
    public static boolean IS_TURRET_INFINITE = true;

    public static double TURRET_POSITION_TOLERANCE = Math.toRadians(4.0);
    public static double TURRET_VELOCITY_TOLERANCE = Math.toRadians(10.0);

    // Inches from the robot center. X is forward, Y is left.
    public static double TURRET_OFFSET_X = -4;
    public static double TURRET_OFFSET_Y = 0;

    public static double STALL_MIN_VELOCITY = 0.05;
    public static double STALL_MIN_POWER = 0.3;
    public static double TRAVEL_TIME_THRESHOLD = 0.5;
    public static int WINDOW_SIZE = 5;

    @Override
    public String getTurretName() {
        return TURRET_NAME;
    }

    @Override
    public String getEncoderName() {
        return ENCODER_NAME;
    }

    @Override
    public double getGearRatio() {
        return GEAR_RATIO;
    }

    @Override
    public double getEncoderCPR() {
        return ENCODER_CPR;
    }

    @Override
    public double getTurretKp() {
        return TURRET_KP;
    }

    @Override
    public double getTurretKi() {
        return TURRET_KI;
    }

    @Override
    public double getTurretKd() {
        return TURRET_KD;
    }

    @Override
    public double getTurretKv() {
        return TURRET_KV;
    }

    @Override
    public double getTurretKa() {
        return TURRET_KA;
    }

    @Override
    public double getTurretKs() {
        return TURRET_KS;
    }

    @Override
    public double getTurretDerivativeGain() {
        return TURRET_DERIVATIVE_GAIN;
    }

    @Override
    public double getTurretSecondDerivativeGain() {
        return TURRET_SECOND_DERIVATIVE_GAIN;
    }

    @Override
    public double getTurretIzone() {
        return TURRET_IZONE;
    }

    @Override
    public double getTurretMinVoltage() {
        return TURRET_MIN_VOLTAGE;
    }

    @Override
    public double getMinUpdateDt() {
        return MIN_UPDATE_DT;
    }

    @Override
    public double getStartupSettleTime() {
        return STARTUP_SETTLE_TIME;
    }

    @Override
    public double getMaxTargetVel() {
        return MAX_TARGET_VEL;
    }

    @Override
    public double getMaxTargetAccel() {
        return MAX_TARGET_ACCEL;
    }

    @Override
    public double getTurretMin() {
        return TURRET_MIN;
    }

    @Override
    public double getTurretMax() {
        return TURRET_MAX;
    }

    @Override
    public double getTurretPositionTolerance() {
        return TURRET_POSITION_TOLERANCE;
    }

    @Override
    public double getTurretVelocityTolerance() {
        return TURRET_VELOCITY_TOLERANCE;
    }

    @Override
    public double getTurretOffsetX() {
        return TURRET_OFFSET_X;
    }

    @Override
    public double getTurretOffsetY() {
        return TURRET_OFFSET_Y;
    }

    @Override
    public double getStallMinVelocity() {
        return STALL_MIN_VELOCITY;
    }

    @Override
    public double getStallMinPower() {
        return STALL_MIN_POWER;
    }

    @Override
    public double getTravelTimeThreshold() {
        return TRAVEL_TIME_THRESHOLD;
    }

    @Override
    public boolean isTurretInfinite() {
        return IS_TURRET_INFINITE;
    }

    @Override
    public boolean isInverted() {
        return IS_INVERTED;
    }

    @Override
    public int getMovingAverageWindowSize() {
        return WINDOW_SIZE;
    }
}
