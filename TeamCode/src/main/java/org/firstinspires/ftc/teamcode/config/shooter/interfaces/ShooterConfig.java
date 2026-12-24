package org.firstinspires.ftc.teamcode.config.shooter.interfaces;

public interface ShooterConfig {
    FlywheelConfig getFlywheelConfig();

    HoodConfig getHoodConfig();

    TurretConfig getTurretConfig();

    double getMinDistance();

    double getMaxDistance();
}
