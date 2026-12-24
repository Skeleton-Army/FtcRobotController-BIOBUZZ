package org.firstinspires.ftc.teamcode.config.shooter.nectar;

import org.firstinspires.ftc.teamcode.config.shooter.interfaces.FlywheelConfig;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.HoodConfig;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.TurretConfig;

public class NectarShooterConfig implements ShooterConfig {
    private final FlywheelConfig flywheelConfig;
    private final HoodConfig hoodConfig;
    private final TurretConfig turretConfig;

    public static double MIN_DISTANCE = 2.2; // meters
    public static double MAX_DISTANCE = 0.35;

    public NectarShooterConfig() {
        this.flywheelConfig = new NectarFlywheelConfig();
        this.hoodConfig = new NectarHoodConfig();
        this.turretConfig = new NectarTurretConfig();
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
