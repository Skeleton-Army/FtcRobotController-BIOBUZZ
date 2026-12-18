package org.firstinspires.ftc.teamcode.config.shooter.pollen;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.HoodConfig;

@Config
public class PollenHoodConfig implements HoodConfig {
    public static String HOOD_NAME = "pollenHood";
    public static boolean HOOD_INVERTED = true;

    public static double HOOD_POSSIBLE_MIN = 0.2;
    public static double HOOD_POSSIBLE_MAX = 1.0;

    public static double HOOD_MIN = 0.0;
    public static double HOOD_MAX = Math.toRadians(45);

    public static double HOOD_USABLE_MIN = 0.0;
    public static double HOOD_USABLE_MAX = Math.toRadians(45);

    @Override
    public String getHoodName() {
        return HOOD_NAME;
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
}
