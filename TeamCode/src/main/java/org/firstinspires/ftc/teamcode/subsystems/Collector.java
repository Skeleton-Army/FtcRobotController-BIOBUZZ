package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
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
        return new SequentialCommandGroup(
                new InstantCommand(intake::startIntake),
                new InstantCommand(transfer::startTransfer),
                new InstantCommand(stopper::block)
        );
    }

    public Command feed() {
        return new SequentialCommandGroup(
                new InstantCommand(transfer::startTransfer),
                new InstantCommand(stopper::release)
        );
    }

    public Command eject() {
        return new SequentialCommandGroup(
                new InstantCommand(intake::reverseIntake),
                new InstantCommand(transfer::reverseTransfer),
                new InstantCommand(stopper::block)
        );
    }

    public Command ejectIntake() {
        return new SequentialCommandGroup(
                new InstantCommand(intake::reverseIntake),
                new InstantCommand(stopper::block)
        );
    }

    public Command stop() {
        return new SequentialCommandGroup(
                new InstantCommand(intake::stopIntake),
                new InstantCommand(transfer::stopTransfer),
                new InstantCommand(stopper::block)
        );
    }

    public Command release() {
        return new InstantCommand(stopper::release);
    }

    public Command block() {
        return new InstantCommand(stopper::block);
    }
}
