package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.skeletonarmy.marrow.LynxUtil;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import org.firstinspires.ftc.teamcode.enums.Alliance;
import org.firstinspires.ftc.teamcode.enums.Parking;
import org.firstinspires.ftc.teamcode.enums.StartPosition;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

@Autonomous(name = "Autonomous", preselectTeleOp = "TeleOp")
public class AutonomousApp extends CommandOpMode {
    private final Prompter PROMPTER = new Prompter(this);
    private Intake intake;
    private Alliance alliance;
    private Parking parking;
    private StartPosition startPosition;
    private Follower follower;
    private Path scorePathClose;
    private Path collectPath;
    private Path scorePathFar;
    private Path parkPathClose;
    private Path parkPathFar;

    private final Pose SHOOT_CLOSE_START_POSE = new Pose(63.3, 8.8925, Math.toRadians(180));
    private final Pose SHOOT_FAR_START_POSE = new Pose(63.1075, 135.1075, Math.toRadians(180));
    private final Pose GARDEN_START_POSE = new Pose(8.8925, 32.6615, Math.toRadians(-90));

    private final Pose SCORE_POSE_CLOSE = new Pose(63.3, 15, Math.toRadians(180));
    private final Pose COLLECT_POSE = new Pose(13.5, 11.5, Math.toRadians(-95));
    private final Pose COLLECT_CONTROL_POINT = new Pose(30, 52, 0);
    private final Pose SCORE_POSE_FAR = new Pose(49, 120, Math.toRadians(-125));
    private final Pose SCORE_CLOSE_CONTROL_POINT = new Pose(20, 67); // new Pose(35, 53);
    private final Pose SCORE_FAR_CONTROL_POINT = new Pose(10.4, 64); // new Pose(22, 120);
    private final Pose PARK_POSE_CORNER_SIDE = new Pose(17, 121, 0);
    private final Pose PARK_POSE_FLOWER_SIDE = new Pose(16, 95, Math.toRadians(270));

    private final Pose HIVE_UP_SCORE_POSE = new Pose(63.1075, 125, Math.toRadians(180));

    private final Pose GARDEN_COLLECT_POSE = new Pose(8.8925, 11.1615, Math.toRadians(-90));

    public void afterPromptsInitialize() {
        parking = PROMPTER.getOrDefault("parking", Parking.CORNER_SIDE);
        alliance = PROMPTER.getOrDefault("alliance", Alliance.RED);
        startPosition = PROMPTER.getOrDefault("startPose", StartPosition.SHOOT_CLOSE);

        scorePathClose = getScorePathClose(alliance);
        collectPath = getCollectPath(alliance);
        scorePathFar = getScorePathFar(alliance);
        parkPathClose = getParkPathShootClose(alliance, parking);
        parkPathFar = getParkPathShootFar(alliance, parking);

        if (startPosition == StartPosition.SHOOT_CLOSE) {
            follower.setPose(changeAlliance(SHOOT_CLOSE_START_POSE, alliance));
            shootCloseRoutine();
        } else if (startPosition == StartPosition.SHOOT_FAR) {
            follower.setPose(changeAlliance(SHOOT_FAR_START_POSE, alliance));
            shootFarRoutine();
        } else if (startPosition == StartPosition.GARDEN) {
            follower.setPose(changeAlliance(GARDEN_START_POSE, alliance));
            gardenRoutine();
        }
    }

    public void shootCloseRoutine() {
        schedule(new SequentialCommandGroup(
                new FollowPathCommand(follower, scorePathClose),
                new InstantCommand(), // Shoot
                new WaitCommand(2000),
                new FollowPathCommand(follower, collectPath),
                // new InstantCommand(intake::startTransfer),
                // pulseIntake(4),
                // new InstantCommand(intake::stopTransfer),

                new FollowPathCommand(follower, scorePathFar),
                new InstantCommand(), // shoot
                new WaitCommand(1500),
                new FollowPathCommand(follower, parkPathClose),
                new WaitCommand(1000)));
    }

    public void shootFarRoutine() {
        schedule(new SequentialCommandGroup(
                new FollowPathCommand(follower, getScoreFarToShootFarPath(alliance)),
                new InstantCommand(), // shoot
                new WaitCommand(1500),
                new FollowPathCommand(follower, parkPathFar),
                new WaitCommand(1000)));
    }

    public void gardenRoutine() {
        schedule(new SequentialCommandGroup(
                new FollowPathCommand(follower, getGardenCollectPath(alliance)),
                new InstantCommand(intake::startTransfer),
                pulseIntake(4),
                new InstantCommand(intake::stopTransfer),
                new FollowPathCommand(follower, getGardenToScoreFarPath(alliance)),
                new InstantCommand(), // shoot
                new WaitCommand(1500),
                new FollowPathCommand(follower, parkPathClose),
                new WaitCommand(1000)));
    }

    public static Pose changeAlliance(Pose pose, Alliance alliance) {
        if (alliance == Alliance.BLUE) {
            return mirrorPose(pose);
        }
        return pose;
    }

    public static Pose mirrorPose(Pose pose) {
        double newX = 144 - pose.x();
        double newY = 144 - pose.y();
        double newHeading = pose.heading() - Math.toRadians(180);

        return new Pose(newX, newY, newHeading);
    }

    private Path getScorePathClose(Alliance alliance) {
        return line(changeAlliance(SHOOT_CLOSE_START_POSE, alliance), changeAlliance(SCORE_POSE_CLOSE, alliance))
                .constant(changeAlliance(SHOOT_CLOSE_START_POSE, alliance));
    }

    private Path getScoreFarToShootFarPath(Alliance alliance) {
        return line(changeAlliance(SHOOT_FAR_START_POSE, alliance), changeAlliance(HIVE_UP_SCORE_POSE, alliance))
                .constant(changeAlliance(SHOOT_FAR_START_POSE, alliance));
    }

    private Path getShootFarToParkPath(Alliance alliance, Parking parking) {
        if (parking == Parking.CORNER_SIDE) {
            return line(changeAlliance(HIVE_UP_SCORE_POSE, alliance), changeAlliance(PARK_POSE_CORNER_SIDE, alliance))
                    .linear(
                            changeAlliance(HIVE_UP_SCORE_POSE, alliance),
                            changeAlliance(PARK_POSE_CORNER_SIDE, alliance));
        } else if (parking == Parking.FLOWER_SIDE) {
            return line(changeAlliance(HIVE_UP_SCORE_POSE, alliance), changeAlliance(PARK_POSE_FLOWER_SIDE, alliance))
                    .linear(
                            changeAlliance(HIVE_UP_SCORE_POSE, alliance),
                            changeAlliance(PARK_POSE_FLOWER_SIDE, alliance));
        }
        return null;
    }

    private Path getGardenToScoreFarPath(Alliance alliance) {
        return curve(
                        changeAlliance(GARDEN_COLLECT_POSE, alliance),
                        changeAlliance(SCORE_CLOSE_CONTROL_POINT, alliance),
                        changeAlliance(SCORE_FAR_CONTROL_POINT, alliance),
                        changeAlliance(SCORE_POSE_FAR, alliance))
                .constant(changeAlliance(GARDEN_COLLECT_POSE, alliance));
    }

    private Path getGardenCollectPath(Alliance alliance) {
        return line(changeAlliance(GARDEN_START_POSE, alliance), changeAlliance(GARDEN_COLLECT_POSE, alliance))
                .constant(changeAlliance(GARDEN_START_POSE, alliance));
    }

    private Path getCollectPath(Alliance alliance) {
        return curve(
                        changeAlliance(SCORE_POSE_CLOSE, alliance),
                        changeAlliance(COLLECT_CONTROL_POINT, alliance),
                        changeAlliance(COLLECT_POSE, alliance))
                .heading(Interpolator.piecewise()
                        .until(
                                0.7,
                                Interpolator.linear(
                                        changeAlliance(SCORE_POSE_CLOSE, alliance),
                                        changeAlliance(COLLECT_POSE, alliance)))
                        .until(1, Interpolator.constant(changeAlliance(COLLECT_POSE, alliance))));
    }

    private Path getScorePathFar(Alliance alliance) {
        return curve(
                        changeAlliance(COLLECT_POSE, alliance),
                        changeAlliance(SCORE_CLOSE_CONTROL_POINT, alliance),
                        changeAlliance(SCORE_FAR_CONTROL_POINT, alliance),
                        changeAlliance(SCORE_POSE_FAR, alliance))
                .heading(Interpolator.piecewise()
                        .until(0.35, Interpolator.constant(changeAlliance(COLLECT_POSE, alliance)))
                        .until(
                                1.0000,
                                Interpolator.linear(
                                        changeAlliance(COLLECT_POSE, alliance),
                                        changeAlliance(SCORE_POSE_FAR, alliance))));
    }

    private Path getParkPathShootClose(Alliance alliance, Parking parking) {
        if (parking == Parking.CORNER_SIDE) {
            return line(changeAlliance(SCORE_POSE_FAR, alliance), changeAlliance(PARK_POSE_CORNER_SIDE, alliance))
                    .constant(changeAlliance(PARK_POSE_CORNER_SIDE, alliance));
        } else if (parking == Parking.FLOWER_SIDE) {
            return line(changeAlliance(SCORE_POSE_FAR, alliance), changeAlliance(PARK_POSE_FLOWER_SIDE, alliance))
                    .linear(changeAlliance(COLLECT_POSE, alliance), changeAlliance(PARK_POSE_FLOWER_SIDE, alliance));
        }
        return null;
    }

    private Path getParkPathShootFar(Alliance alliance, Parking parking) {
        if (parking == Parking.CORNER_SIDE) {
            return line(changeAlliance(HIVE_UP_SCORE_POSE, alliance), changeAlliance(PARK_POSE_CORNER_SIDE, alliance))
                    .linear(
                            changeAlliance(SHOOT_FAR_START_POSE, alliance),
                            changeAlliance(PARK_POSE_CORNER_SIDE, alliance));
        } else if (parking == Parking.FLOWER_SIDE) {
            return line(changeAlliance(HIVE_UP_SCORE_POSE, alliance), changeAlliance(PARK_POSE_FLOWER_SIDE, alliance))
                    .linear(
                            changeAlliance(SHOOT_FAR_START_POSE, alliance),
                            changeAlliance(PARK_POSE_FLOWER_SIDE, alliance));
        }
        return null;
    }

    private SequentialCommandGroup pulseIntake(int pulses) {
        SequentialCommandGroup group = new SequentialCommandGroup();
        for (int i = 0; i < pulses; i++) {
            group.addCommands(
                    new InstantCommand(intake::startIntake),
                    new WaitCommand(500),
                    new InstantCommand(intake::stopIntake),
                    new WaitCommand(500));
        }
        return group;
    }

    @Override
    public void initialize() {
        PROMPTER.prompt("alliance", new OptionPrompt<>("SELECT ALLIANCE", Alliance.class))
                .prompt("startPose", new OptionPrompt<>("SELECT START POSE", StartPosition.class))
                .prompt("parking", new OptionPrompt<>("SELECT PARKING LOCATION", Parking.class))
                .onComplete(this::afterPromptsInitialize)
                .showSummary();

        LynxUtil.setBulkCachingMode(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        intake = new Intake(hardwareMap);
    }

    @Override
    public void initialize_loop() {
        PROMPTER.run();
    }

    @Override
    public void run() {
        super.run();
        LynxUtil.clearBulkCache(hardwareMap);

        follower.update();

        Pose currentPose = follower.pose();
        telemetry.addData("X", currentPose.x());
        telemetry.addData("Y", currentPose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(currentPose.heading()));
        telemetry.update();
    }
}
