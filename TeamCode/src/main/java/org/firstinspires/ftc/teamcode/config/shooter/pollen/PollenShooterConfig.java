package org.firstinspires.ftc.teamcode.config.shooter.pollen;

import org.firstinspires.ftc.teamcode.config.shooter.interfaces.FlywheelConfig;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.HoodConfig;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.TurretConfig;

public class PollenShooterConfig implements ShooterConfig {
    private final HoodConfig hoodConfig;
    private final TurretConfig turretConfig;
    private final FlywheelConfig flywheelConfig;

    public static double MIN_DISTANCE = 13.78; // inches (0.35m)
    public static double MAX_DISTANCE = 86.61; // inches (2.2m)

    public PollenShooterConfig() {
        this.hoodConfig = new PollenHoodConfig();
        this.flywheelConfig = new PollenFlywheelConfig();
        this.turretConfig = new PollenTurretConfig();
    }

    @Override
    public FlywheelConfig getFlywheelConfig() {
        return flywheelConfig;
    }

    @Override
    public HoodConfig getHoodConfig() {
        return hoodConfig;
    }

    @Override
    public TurretConfig getTurretConfig() {
        return turretConfig;
    }

    @Override
    public double getMinDistance() {
        return MIN_DISTANCE;
    }

    @Override
    public double getMaxDistance() {
        return MAX_DISTANCE;
    }
}
