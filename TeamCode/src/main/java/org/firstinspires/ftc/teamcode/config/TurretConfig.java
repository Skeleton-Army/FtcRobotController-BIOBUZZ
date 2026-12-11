package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

@Config
public class TurretConfig {
    public static String TURRET_NAME = "turret";
    public static String ENCODER_NAME = ""; // TODO: change to actual encoder name
    public static double GEAR_RATIO = (double) 111 / 11; // TODO: change to actual gear ratio
    public static double ENCODER_CPR = 8192;

    // --- PID ---
    public static double TURRET_KP = 12;
    public static double TURRET_KI = 2;
    public static double TURRET_KD = 0.3;
    public static double TURRET_KV = 1;
    public static double TURRET_KA = 0;
    public static double TURRET_KS = 0.5;
    public static double TURRET_DERIVATIVE_GAIN = 0.8;
    public static double TURRET_SECOND_DERIVATIVE_GAIN = 0.8;
    public static double TURRET_IZONE = Math.toRadians(30);
    public static double TURRET_MIN_VOLTAGE = 0.2;
    public static final double MIN_UPDATE_DT = 0.005;
    public static final double STARTUP_SETTLE_TIME = 0.5;
    public static final double MAX_TARGET_VEL = 4;
    public static final double MAX_TARGET_ACCEL = 4;

    // --- Range / wrapping ---
    public static double TURRET_MIN = Math.toRadians(-90);
    public static double TURRET_MAX = Math.toRadians(90);
    public static boolean IS_TURRET_INFINITE = true;

    // --- Tolerance ---
    public static double TURRET_POSITION_TOLERANCE = 0.02;
    public static double TURRET_VELOCITY_TOLERANCE = 0.1;

    // -- Geometry --
    public static double TURRET_OFFSET_X = 0;
    public static double TURRET_OFFSET_Y = 0;

    // -- Safety --
    public static double STALL_MIN_VELOCITY = 0.05; // ticks/s
    public static double STALL_MIN_POWER = 0.3;
    public static double TRAVEL_TIME_THRESHOLD = 0.5;
}
