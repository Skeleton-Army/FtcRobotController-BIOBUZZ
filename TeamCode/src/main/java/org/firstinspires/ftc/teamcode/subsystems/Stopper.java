package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import org.firstinspires.ftc.teamcode.config.stopper.StopperConfig;

public class Stopper extends SubsystemBase {
    private final ServoEx stopper;
    private final StopperConfig config;
    private boolean isBlocking;

    public Stopper(HardwareMap hardwareMap, StopperConfig stopperConfig) {
        config = stopperConfig;
        stopper = new ServoEx(hardwareMap, config.getStopperName());
        block();
    }

    public void block() {
        stopper.set(config.getBlockPos());
        isBlocking = true;
    }

    public void release() {
        stopper.set(config.getReleasePos());
        isBlocking = false;
    }

    public boolean isBlocking() {
        return isBlocking;
    }
}
