package org.firstinspires.ftc.teamcode.config.shooter.nectar;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.HoodConfig;
import org.firstinspires.ftc.teamcode.utils.Polynomial;

@Config
public class NectarHoodConfig implements HoodConfig {
    public static String NAME = "nectarHood";

    public static Polynomial HOOD_MODEL;

    @Override
    public String getHoodName() {
        return NAME;
    }

    @Override
    public boolean isHoodInverted() {
        return false;
    }

    @Override
    public double getHoodPossibleMin() {
        return 0;
    }

    @Override
    public double getHoodPossibleMax() {
        return 0;
    }

    @Override
    public double getHoodMin() {
        return 0;
    }

    @Override
    public double getHoodMax() {
        return 0;
    }

    @Override
    public double getHoodUsableMin() {
        return 0;
    }

    @Override
    public double getHoodUsableMax() {
        return 0;
    }

    @Override
    public Polynomial getModel() {
        return HOOD_MODEL;
    }
}
