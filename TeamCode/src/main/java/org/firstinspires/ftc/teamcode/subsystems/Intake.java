package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.config.stopper.StopperConfig;
import org.firstinspires.ftc.teamcode.config.stopper.pollen.PollenStopperConfig;

public class Intake extends SubsystemBase {

    private final Feeder feeder;
    private final Transfer transfer;
    private final Stopper stopper;
    private boolean isCollecting = false;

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

    public Command intake() {
        return new ParallelCommandGroup(
                new InstantCommand(this::startIntake, feeder, transfer, stopper),
                new InstantCommand(transfer::start, transfer),
                new InstantCommand(stopper::block, stopper));
    }

    public Command feed() {
        return new ParallelCommandGroup(
                new InstantCommand(transfer::start, transfer), new InstantCommand(stopper::release, stopper));
    }

    public Command eject() {
        return new ParallelCommandGroup(
                new InstantCommand(this::releaseIntake, feeder, transfer, stopper),
                new InstantCommand(transfer::reverse, transfer),
                new InstantCommand(stopper::block, stopper));
    }

    public Command ejectIntake() {
        return new ParallelCommandGroup(
                new InstantCommand(this::releaseIntake, feeder, stopper), new InstantCommand(stopper::block, stopper));
    }

    public Command stop() {
        return new ParallelCommandGroup(
                new InstantCommand(this::stopIntake, feeder, transfer, stopper),
                new InstantCommand(transfer::stop, transfer),
                new InstantCommand(stopper::block, stopper));
    }

    public Command release() {
        return new InstantCommand(stopper::release, stopper);
    }

    public Command block() {
        return new InstantCommand(stopper::block, stopper);
    }

    public void startIntake() {
        feeder.start();
        isCollecting = true;
    }

    public void stopIntake() {
        feeder.stop();
        isCollecting = false;
    }

    public void releaseIntake() {
        feeder.reverse();
        isCollecting = false;
    }

    public void startTransfer() {
        transfer.start();
    }

    public void stopTransfer() {
        transfer.stop();
    }

    public boolean isCollecting() {
        return isCollecting;
    }

    public double getRPM() {
        return feeder.getRPM();
    }

    public Feeder getFeeder() {
        return feeder;
    }

    public Transfer getTransfer() {
        return transfer;
    }

    public Stopper getStopper() {
        return stopper;
    }
}
