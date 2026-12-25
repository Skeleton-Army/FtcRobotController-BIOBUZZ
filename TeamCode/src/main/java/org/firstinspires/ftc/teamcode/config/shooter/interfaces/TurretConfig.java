package org.firstinspires.ftc.teamcode.config.shooter.interfaces;

public interface TurretConfig {
    String getTurretName();

    String getEncoderName();

    double getGearRatio();

    double getEncoderCPR();

    double getTurretKp();

    double getTurretKi();

    double getTurretKd();

    double getTurretKv();

    double getTurretKa();

    double getTurretKs();

    double getTurretDerivativeGain();

    double getTurretSecondDerivativeGain();

    double getTurretIzone();

    double getTurretMinVoltage();

    double getMinUpdateDt();

    double getStartupSettleTime();

    double getMaxTargetVel();

    double getMaxTargetAccel();

    double getTurretMin();

    double getTurretMax();

    double getTurretPositionTolerance();

    double getTurretVelocityTolerance();

    double getTurretOffsetX();

    double getTurretOffsetY();

    double getStallMinVelocity();

    double getStallMinPower();

    double getTravelTimeThreshold();

    boolean isTurretInfinite();

    boolean isInverted();

    int getMovingAverageWindowSize();
}
