package org.firstinspires.ftc.teamcode.config.stopper.pollen;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.config.stopper.StopperConfig;

@Config
public class PollenStopperConfig implements StopperConfig {
    public static String STOPPER_NAME = "pollenStopper";
    public static double BLOCK_POS = 0;
    public static double RELEASE_POS = .4;

    @Override
    public String getStopperName() {
        return STOPPER_NAME;
    }

    @Override
    public double getBlockPos() {
        return BLOCK_POS;
    }

    @Override
    public double getReleasePos() {
        return RELEASE_POS;
    }
}
