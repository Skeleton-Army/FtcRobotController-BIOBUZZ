package org.firstinspires.ftc.teamcode.config.test;

import com.acmerobotics.dashboard.config.Config;

@Config
public class TurretFeedforwardTunerConfig {
    public enum BotProfile {
        NECTAR,
        POLLEN
    }

    public enum TestMode {
        IDLE,
        MANUAL_VOLTAGE,   // Hold a constant voltage (good for sanity-checking direction / kS)
        KS_RAMP,          // Slowly ramps voltage from 0 -> MAX_RAMP_VOLTS until motion starts
        KV_STEPS,         // Steps through voltage levels to measure steady-state rad/s
        KA_PULSE,         // Short voltage pulses to measure acceleration response
        FF_VALIDATION     // Plays back kS/kV/kA profile & logs predicted vs. measured motion
    }

    // Select which turret config's gear ratio / CPR / inversion to use
    public static BotProfile BOT_PROFILE = BotProfile.POLLEN;

    // Live-adjustable reference bus voltage in FTC Dashboard (V)
    public static double TEST_VOLTAGE = 12.0;

    // Active characterization mode
    public static TestMode MODE = TestMode.IDLE;

    // Candidate feedforward gains
    public static double KS_VOLTS = 0.0;
    public static double KV_VOLT_SEC_PER_RAD = 0.0;
    public static double KA_VOLT_SEC2_PER_RAD = 0.0;

    // MANUAL_VOLTAGE settings
    public static double MANUAL_VOLTS = 0.0;

    // KS_RAMP settings
    public static double RAMP_VOLTS_PER_SEC = 0.5;
    public static double MAX_RAMP_VOLTS = 6.0;
    public static double MOVE_VELOCITY_THRESHOLD_RAD_S = 0.08;

    // KV_STEPS settings
    public static double STEP_MIN_VOLTS = 1.5;
    public static double STEP_MAX_VOLTS = 5.0;
    public static int STEP_COUNT = 5;
    public static double STEP_DURATION_SEC = 1.2;

    // KA_PULSE settings
    public static double PULSE_VOLTS = 5.0;
    public static double PULSE_DURATION_SEC = 0.25;
    public static double PULSE_PAUSE_SEC = 1.0;

    // FF_VALIDATION settings
    public static double VALIDATION_TARGET_VEL_RAD_S = 1.5;
    public static double VALIDATION_TARGET_ACCEL_RAD_S2 = 3.0;

    // Safety clamp on commanded CRServo power [-1, 1]
    public static double MAX_SERVO_POWER = 0.65;
}