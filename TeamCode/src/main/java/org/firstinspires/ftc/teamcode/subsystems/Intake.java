package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.stopper.nectar.NectarStopperConfig;
import org.firstinspires.ftc.teamcode.config.stopper.pollen.PollenStopperConfig;

public class Intake extends SubsystemBase {

    private final Feeder feeder;
    private final Transfer transfer;
    private final Stopper pollenStopper;
    private final Stopper nectarStopper;

    public Intake(HardwareMap hardwareMap) {
        this(hardwareMap, new IntakeConfig());
    }

    public Intake(HardwareMap hardwareMap, IntakeConfig intakeConfig) {
        feeder = new Feeder(hardwareMap, intakeConfig);
        transfer = new Transfer(hardwareMap, intakeConfig);
        pollenStopper = new Stopper(hardwareMap, new PollenStopperConfig());
        nectarStopper = new Stopper(hardwareMap, new NectarStopperConfig());
    }

    /**
     * start the intake.
     */
    public void startIntake() {
        feeder.start();
        transfer.start();
        pollenStopper.block();
        nectarStopper.block();
    }

    /**
     * shoot pollen.
     */
    public void shootPollen() {
        transfer.start();
        pollenStopper.release();
    }

    /**
     * shoot nectar.
     */
    public void shootNectar() {
        transfer.start();
        nectarStopper.release();
    }

    /**
     * Ejects game elements out of the entire intake.
     */
    public void ejectAll() {
        feeder.reverse();
        transfer.reverse();
        pollenStopper.release();
        nectarStopper.release();
    }

    /**
     * Ejects game elements only from the feeder .
     */
    public void ejectFeeder() {
        feeder.reverse();
    }

    /**
     * Stops the feeder and transfer.
     */
    public void stop() {
        feeder.stop();
        transfer.stop();
    }

    /**
     * Blocks the pollen stopper.
     */
    public void blockPollenStopper() {
        pollenStopper.block();
    }

    /** Blocks the nectar stopper. */
    public void blockNectarStopper() {
        nectarStopper.block();
    }

    public void startTransfer() {
        transfer.start();
    }
}
