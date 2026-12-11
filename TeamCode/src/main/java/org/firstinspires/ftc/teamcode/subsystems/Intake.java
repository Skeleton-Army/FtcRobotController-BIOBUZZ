package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.stopper.StopperConfig;
import org.firstinspires.ftc.teamcode.config.stopper.pollen.PollenStopperConfig;

public class Intake extends SubsystemBase {

    private final Feeder feeder;
    private final Transfer transfer;
    private final Stopper stopper;

    public Intake(HardwareMap hardwareMap) {
        this(hardwareMap, new IntakeConfig(), new PollenStopperConfig());
    }

    public Intake(HardwareMap hardwareMap, StopperConfig stopperConfig) {
        this(hardwareMap, new IntakeConfig(), stopperConfig);
    }

    public Intake(HardwareMap hardwareMap, IntakeConfig intakeConfig, StopperConfig stopperConfig) {
        feeder = new Feeder(hardwareMap, intakeConfig);
        transfer = new Transfer(hardwareMap, intakeConfig);
        stopper = new Stopper(hardwareMap, stopperConfig);
    }

    /**
     * Collects game elements: runs the feeder and transfer forward and blocks the
     * stopper so elements are held inside the robot.
     */
    public void startIntake() {
        feeder.start();
        transfer.start();
        stopper.block();
    }

    /**
     * Pushes held game elements out toward the shooter: runs the transfer forward
     * and releases the stopper.
     */
    public void feedToShooter() {
        transfer.start();
        stopper.release();
    }

    /**
     * Ejects game elements out of the entire intake by reversing the feeder and
     * transfer.
     */
    public void ejectAll() {
        feeder.reverse();
        transfer.reverse();
        stopper.release();
    }

    /**
     * Ejects game elements from the feeder side only by reversing the feeder.
     * The transfer is left as it is, and the stopper is blocked.
     */
    public void ejectFeeder() {
        feeder.reverse();
    }

    /**
     * Stops the feeder and transfer and blocks the stopper.
     */
    public void stopAll() {
        feeder.stop();
        transfer.stop();
        stopper.block();
    }

    /** Releases the stopper. */
    public void releaseStopper() {
        stopper.release();
    }

    /** Blocks the stopper. */
    public void blockStopper() {
        stopper.block();
    }
}