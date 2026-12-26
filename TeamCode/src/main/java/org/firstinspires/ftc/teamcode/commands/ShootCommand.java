package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.config.Config;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Waits until the shooter is ready or the timeout passes, feeds everything to the shooter,
 * then closes the stopper and stops feeding.
 */
@Config
public class ShootCommand extends SequentialCommandGroup {
    /** Longest time to wait for the shooter before feeding anyway (ms). */
    public static long READY_TIMEOUT_MS = 2000;

    /** How long to keep feeding before closing the stopper (ms). */
    public static long FEED_TIME_MS = 1000;

    private final Intake intake;

    public ShootCommand(Shooter shooter, Intake intake) {
        super(
                new WaitUntilCommand(shooter::isReadyToShoot).withTimeout(READY_TIMEOUT_MS),
                intake.feed(),
                intake.intake(),
                new WaitCommand(FEED_TIME_MS),
                intake.stop());
        this.intake = intake;
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted);
        if (interrupted) {
            // The group skips its remaining commands when interrupted, so stop the feeding here.
            // Run directly, because scheduling from inside end() would conflict with the interrupting command.
            intake.stop().initialize();
        }
    }
}
