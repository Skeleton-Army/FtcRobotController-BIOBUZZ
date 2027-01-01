package org.firstinspires.ftc.teamcode.config.shooter.nectar;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.HoodConfig;
import org.firstinspires.ftc.teamcode.utils.Polynomial;

@Config
public class NectarHoodConfig implements HoodConfig {
    public static String NAME = "nectarHood";

    public static boolean HOOD_INVERTED = false;
    public static double HOOD_POSSIBLE_MIN = 0;
    public static double HOOD_POSSIBLE_MAX = 0;
    public static double HOOD_MIN = 0;
    public static double HOOD_MAX = 0;
    public static double HOOD_USABLE_MIN = 0;
    public static double HOOD_USABLE_MAX = 0;

    public static Polynomial HOOD_MODEL;

    @Override
    public String getHoodName() {
        return NAME;
    }

    @Override
    public boolean isHoodInverted() {
        return HOOD_INVERTED;
    }

    @Override
    public double getHoodPossibleMin() {
        return HOOD_POSSIBLE_MIN;
    }

    @Override
    public double getHoodPossibleMax() {
        return HOOD_POSSIBLE_MAX;
    }

    @Override
    public double getHoodMin() {
        return HOOD_MIN;
    }

    @Override
    public double getHoodMax() {
        return HOOD_MAX;
    }

    @Override
    public double getHoodUsableMin() {
        return HOOD_USABLE_MIN;
    }

    @Override
    public double getHoodUsableMax() {
        return HOOD_USABLE_MAX;
    }

    @Override
    public Polynomial getModel() {
        return HOOD_MODEL;
    }
}
