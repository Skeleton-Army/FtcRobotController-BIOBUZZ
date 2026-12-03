package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SubsystemBase;

public class Collector extends SubsystemBase {

    private final Intake intake;
    private final Transfer transfer;
    private final Stopper stopper;

    public Collector(HardwareMap hardwareMap) {
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        stopper = new Stopper(hardwareMap);
    }

    public Command intake() {
        return new ParallelCommandGroup(
                new InstantCommand(intake::start, intake),
                new InstantCommand(transfer::start, transfer),
                new InstantCommand(stopper::block, stopper));
    }

    public Command feed() {
        return new ParallelCommandGroup(
                new InstantCommand(transfer::start, transfer), new InstantCommand(stopper::release, stopper));
    }

    public Command eject() {
        return new ParallelCommandGroup(
                new InstantCommand(intake::reverse, intake),
                new InstantCommand(transfer::reverse, transfer),
                new InstantCommand(stopper::block, stopper));
    }

    public Command ejectIntake() {
        return new ParallelCommandGroup(
                new InstantCommand(intake::reverse, intake), new InstantCommand(stopper::block, stopper));
    }

    public Command stop() {
        return new ParallelCommandGroup(
                new InstantCommand(intake::stop, intake),
                new InstantCommand(transfer::stop, transfer),
                new InstantCommand(stopper::block, stopper));
    }

    public Command release() {
        return new InstantCommand(stopper::release, stopper);
    }

    public Command block() {
        return new InstantCommand(stopper::block, stopper);
    }
}
