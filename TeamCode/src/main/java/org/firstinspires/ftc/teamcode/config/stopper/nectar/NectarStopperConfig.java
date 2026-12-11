package org.firstinspires.ftc.teamcode.config.stopper.nectar;

import org.firstinspires.ftc.teamcode.config.stopper.StopperConfig;

public class NectarStopperConfig implements StopperConfig {
    public static String NAME = "nectarStopper";
    public static double BLOCK_POS = .2;
    public static double RELEASE_POS = .4;

    @Override
    public String getStopperName() {
        return NAME;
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
