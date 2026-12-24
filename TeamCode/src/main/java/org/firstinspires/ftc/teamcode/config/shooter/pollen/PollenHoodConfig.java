package org.firstinspires.ftc.teamcode.config.shooter.pollen;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.HoodConfig;
import org.firstinspires.ftc.teamcode.utils.Polynomial;

@Config
public class PollenHoodConfig implements HoodConfig {
    public static String HOOD_NAME = "pollenHood";
    public static boolean HOOD_INVERTED = false;

    public static double HOOD_POSSIBLE_MIN = 0;
    public static double HOOD_POSSIBLE_MAX = 1.0;

    public static double HOOD_MIN = Math.toRadians(60);
    public static double HOOD_MAX = Math.toRadians(83);

    public static Polynomial HOOD_MODEL = new Polynomial(99.08044793, -47.96393472, 17.42791622, -1.63310163);

    public static double HOOD_USABLE_MIN = Math.toRadians(60);
    public static double HOOD_USABLE_MAX = Math.toRadians(83);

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

    @Override
    public Polynomial getModel() {
        return HOOD_MODEL;
    }
}
