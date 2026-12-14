package org.firstinspires.ftc.teamcode.calculators;

import androidx.annotation.NonNull;
import java.util.Locale;

/**
 * Data container class holding calculated target parameters for the shooter subsystem.
 * Encapsulates flywheel velocity/RPM, turret orientation angle, hood elevation angle,
 * required exit speed, and shot validity.
 */
public class ShooterSolution {
    private final double flywheelRPM;
    private final double turretAngleDegrees;
    private final double hoodAngleDegrees;

    private final boolean isShotPossible;

    /**
     * Constructs a target solution container.
     *
     * @param flywheelRPM Target speed/RPM for the flywheel
     * @param turretAngleDegrees Target yaw angle for the turret in degrees
     * @param hoodAngleDegrees Target pitch angle for the hood in degrees
     * @param isShotPossible True if the hood can reach the angle and speed is valid
     */
    public ShooterSolution(
            double flywheelRPM, double turretAngleDegrees, double hoodAngleDegrees, boolean isShotPossible) {
        this.flywheelRPM = flywheelRPM;
        this.turretAngleDegrees = turretAngleDegrees;
        this.hoodAngleDegrees = hoodAngleDegrees;
        this.isShotPossible = isShotPossible;
    }

    /**
     * Overloaded constructor for stationary or simple shots where exit speed
     * and shot possibility checks default.
     */
    public ShooterSolution(double flywheelRPM, double turretAngleDegrees, double hoodAngleDegrees) {
        this(flywheelRPM, turretAngleDegrees, hoodAngleDegrees, true);
    }

    /**
     * Overloaded constructor that doesn't take in turretAngleDegrees
     * as the turret calculates his position on his own
     */

    public ShooterSolution(
            double flywheelRPM, double hoodAngleDegrees, boolean isShotPossible) {
        this(flywheelRPM, 0.0, hoodAngleDegrees, isShotPossible);
    }

    public double getFlywheelRPM() {
        return flywheelRPM;
    }

    public double getTurretAngleDegrees() {
        return turretAngleDegrees;
    }

    public double getHoodAngleDegrees() {
        return hoodAngleDegrees;
    }

    public boolean isShotPossible() {
        return isShotPossible;
    }

    @NonNull
    @Override
    public String toString() {
        return String.format(
                Locale.ROOT,
                "ShooterSolution{RPM=%.1f, Turret=%.2f deg, Hood=%.2f deg, Possible=%b}",
                flywheelRPM,
                turretAngleDegrees,
                hoodAngleDegrees,
                isShotPossible);
    }
}
