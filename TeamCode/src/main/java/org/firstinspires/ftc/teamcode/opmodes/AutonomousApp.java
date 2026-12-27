package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.paths.interpolator.Interpolator.constant;
import static org.firstinspires.ftc.teamcode.consts.RobotConstants.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SelectCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.skeletonarmy.marrow.BulkCaching;
import com.skeletonarmy.marrow.LynxUtil;
import com.skeletonarmy.marrow.prompts.BooleanPrompt;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;

import org.firstinspires.ftc.teamcode.calculators.BasicShooterCalculator;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.config.shooter.pollen.PollenShooterConfig;
import org.firstinspires.ftc.teamcode.enums.Alliance;
import org.firstinspires.ftc.teamcode.enums.Parking;
import org.firstinspires.ftc.teamcode.enums.StartPosition;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@BulkCaching(mode = LynxModule.BulkCachingMode.MANUAL)
@Autonomous(name = "Autonomous", preselectTeleOp = "TeleOp")
public class AutonomousApp extends CommandOpMode {
    private final Prompter prompter = new Prompter(this);
    private Shooter shooter;
    private Intake intake;
    private Alliance alliance;
    private Follower follower;
    private Path scorePathClose;
    private Path collectPath;
    private Path scorePathFar;
    private Path parkPathClose;
    private Path parkPathFar;

    // Only used for telemetry
    private GoBildaPinpointDriver pinpoint;
    private Path lastPath;
    private Pose lastPathEnd;
    private int pathNumber = 0;

    private final Pose CLOSE_START_POSE = new Pose(48 - HALF_ROBOT_LENGTH, HALF_ROBOT_WIDTH, Math.toRadians(180));
    private final Pose FAR_START_POSE = new Pose(24 - HALF_ROBOT_LENGTH, 144 - HALF_ROBOT_WIDTH, Math.toRadians(270));
    private final Pose GARDEN_START_POSE = new Pose(HALF_ROBOT_WIDTH, 24 - HALF_ROBOT_LENGTH, Math.toRadians(-90));
    private final Pose COLLECT_POSE = new Pose(HALF_ROBOT_LENGTH, HALF_ROBOT_WIDTH, Math.toRadians(180));
    private final Pose SCORE_POSE_FAR = new Pose(49, 125, Math.toRadians(-125));
    private final Pose SCORE_CLOSE_CONTROL_POINT = new Pose(36, 36);
    private final Pose SCORE_FAR_CONTROL_POINT = new Pose(16, 115);
    private final Pose PARK_POSE_CORNER_SIDE = new Pose(10, 115, 0);
    private final Pose PARK_POSE_CORNER_SIDE_CONTROL = new Pose(25, 110, 0);

    private final Pose FAR_CORNER = new Pose(130, 115, 0);
    private final Pose PARK_POSE_FLOWER_SIDE = new Pose(10, 95, Math.toRadians(0));

    private final Pose HIVE_UP_SCORE_POSE = new Pose(63.1075, 125, Math.toRadians(180));

    private final Pose GARDEN_COLLECT_POSE = new Pose(HALF_ROBOT_WIDTH, HALF_ROBOT_LENGTH, Math.toRadians(-90));

    public void afterPromptsInitialize() {
        Parking parking = prompter.getOrDefault("parking", Parking.CORNER_SIDE);
        alliance = prompter.getOrDefault("alliance", Alliance.RED);
        StartPosition startPosition = prompter.getOrDefault("startPose", StartPosition.CLOSE);
        boolean shootAtParking = prompter.getOrDefault("endShoot", true);

        collectPath = getCollectPath();
        parkPathClose = getParkPathShootClose(parking);
        parkPathFar = getParkPathShootFar(parking);

        switch (startPosition) {
            case CLOSE:
                follower.setPose(CLOSE_START_POSE);
                shootCloseRoutine(parking, shootAtParking);
                break;
            case FAR:
                follower.setPose(FAR_START_POSE);
                shootFarRoutine(parking);
                break;
            case GARDEN:
                follower.setPose(GARDEN_START_POSE);
                gardenRoutine(parking);
                break;
            case PARKING:
                follower.setPose(new Pose(140-HALF_ROBOT_LENGTH, 144-HALF_ROBOT_WIDTH, -90));
                parkingRoutine(parking);
                break;
            case STEPS_PARKING:
                follower.setPose(new Pose(140-HALF_ROBOT_LENGTH, 144-HALF_ROBOT_WIDTH, -90));
                parkingStepsRoutine();
                break;
        }
    }

    public void parkingStepsRoutine() {
        schedule(new SequentialCommandGroup(
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose()))),
                new SelectCommand(() -> new FollowPathCommand(follower, getFwStep(follower.pose())))
        ));
    }

    public void parkingRoutine(Parking parking) {
        schedule(new SequentialCommandGroup(
                new SelectCommand(() -> new FollowPathCommand(follower, getFwPath(follower.pose(), parking)))
        ));
    }

    public void shootCloseRoutine(Parking parking, boolean shootAtParking) {
        schedule(new SequentialCommandGroup(
                new WaitCommand(2000),
                new ShootCommand(shooter, intake), // Shoot
                new ShootCommand(shooter, intake), // Shoot
                intake.intake(),
                new ParallelRaceGroup(
                    new FollowPathCommand(follower, collectPath),
                    new WaitCommand(3500)
                ),
                new SelectCommand(() -> GardenToParkingSteps(follower.pose(), parking)),
                shootIfParking(parking, shooter, intake, shootAtParking),
                shootIfParking(parking, shooter, intake, shootAtParking),
                new WaitCommand(1500),
                intake.stop(),
                new WaitCommand(1000)));
    }

    public void shootFarRoutine(Parking parking) {
        schedule(new SequentialCommandGroup(
                        new InstantCommand(),
                        new WaitCommand(10000),
                        new ShootCommand(shooter, intake),
                        new ShootCommand(shooter, intake),
                        new SelectCommand(() -> new FollowPathCommand(follower, getFarParkPath(follower.pose(), parking)) {
                        })
                )
        );
    }
    private Path getFarParkPath(Pose current, Parking parking) {
        Pose target = parking == Parking.CORNER_SIDE
                ? PARK_POSE_CORNER_SIDE
                : PARK_POSE_FLOWER_SIDE;

        return line(current, target).linear(current, target);
    }
    public void gardenRoutine(Parking parking) {
        schedule(new SequentialCommandGroup(
                new WaitCommand(3000),
                new ShootCommand(shooter, intake), // shoot
                intake.intake(),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, getGardenCollectPath()),
                        new WaitCommand(2000)
                ),
                new SelectCommand(() -> new FollowPathCommand(follower, getGardenToScoreFarPath(follower.pose(), parking))),
                new WaitCommand(750),
                new ShootCommand(shooter, intake), // shoot
                new ShootCommand(shooter, intake), // shoot
                new WaitCommand(1500),
                intake.stop(),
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

    private Command shootIfParking(Parking parking, Shooter s, Intake i, boolean shoot){
        if (parking == Parking.CORNER_SIDE && shoot) {
            return new ShootCommand(s, i);
        } else {
            return new InstantCommand();
        }
    }

    private Path getFwStep(Pose p){
        return line(p, new Pose(p.x() - 1.2, p.y() - 3, 0)).constant(p);
    }

    private Path getFwPath(Pose p, Parking parking) {
        if (parking == Parking.CORNER_SIDE) {
            return line(p, new Pose(p.x() - 11, p.y() - 15, 0)).constant(p);
        }
        else {
            return line(p, new Pose(p.x() - 22.5, p.y() - 32, 0)).constant(p);
        }
    }

    private SequentialCommandGroup GardenToParkingSteps(Pose p, Parking parking){
        Pose step1 = new Pose(24, 24, 0);
        Pose step2 = new Pose(24, 48, 0);
        Pose step3 = new Pose(24, 72, 0);
        Pose step4 = new Pose(24, 96, 0);
        Pose step5;
        if (parking == Parking.CORNER_SIDE) {
            step5 = new Pose(10, 120, Math.toRadians(-90));
        } else {
            step5 = new Pose(10, 96, 0);
        }

        return new SequentialCommandGroup(
                new FollowPathCommand(follower, line(p, step1).constant(p)),
                new FollowPathCommand(follower, line(step1, step2).constant(step5)),
                new FollowPathCommand(follower, line(step2, step3).constant(step5)),
                new FollowPathCommand(follower, line(step3, step4).constant(step5)),
                new FollowPathCommand(follower, line(step4, step5).constant(step5))
        );
    }

    private Path getScoreFarToShootFarPath() {
        return line(FAR_START_POSE, HIVE_UP_SCORE_POSE).constant(FAR_START_POSE);
    }

    private Path getGardenToScoreFarPath(Pose current, Parking parking) {
        return curve(current, new Pose(36, 24, 0),
                new Pose(36, 96, 0), FAR_CORNER)
                .linear(current, PARK_POSE_CORNER_SIDE);
    }


    private Path getGardenCollectPath() {
        return line(GARDEN_START_POSE, GARDEN_COLLECT_POSE).constant(GARDEN_COLLECT_POSE);
    }

    private Path getCollectPath() {
        return line(CLOSE_START_POSE, COLLECT_POSE).constant(COLLECT_POSE);
    }

    private Path getScorePathFar(Pose current, Parking parking) {
            return curve(current, new Pose(24, 24, 0),
                    new Pose(24, 96, 0), FAR_CORNER)
                    .linear(current, PARK_POSE_CORNER_SIDE);
    }

    private Path getParkPathShootClose(Parking parking) {
        switch (parking) {
            case CORNER_SIDE:
                return line(FAR_CORNER, PARK_POSE_CORNER_SIDE).constant(PARK_POSE_CORNER_SIDE);
            case FLOWER_SIDE:
                return line(FAR_CORNER, PARK_POSE_FLOWER_SIDE).constant(PARK_POSE_CORNER_SIDE);
        }
        return null;
    }
    private Path getParkPathGarden(Parking parking) {
        switch (parking) {
            case CORNER_SIDE:
                return curve(GARDEN_COLLECT_POSE, new Pose(36, 24, 0), new Pose(36, 96, 0), PARK_POSE_CORNER_SIDE).linear(GARDEN_COLLECT_POSE, PARK_POSE_CORNER_SIDE);
            case FLOWER_SIDE:
                return line(SCORE_POSE_FAR, PARK_POSE_FLOWER_SIDE).constant(PARK_POSE_FLOWER_SIDE);
        }
        return null;
    }

    private Path getParkPathShootFar(Parking parking) {
        switch (parking) {
            case CORNER_SIDE:
                return line(HIVE_UP_SCORE_POSE, PARK_POSE_CORNER_SIDE).linear(FAR_START_POSE, PARK_POSE_CORNER_SIDE);
            case FLOWER_SIDE:
                return line(HIVE_UP_SCORE_POSE, PARK_POSE_FLOWER_SIDE).linear(FAR_START_POSE, PARK_POSE_FLOWER_SIDE);
        }
        return null;
    }

    private SequentialCommandGroup pulseIntake(int pulses) {
        SequentialCommandGroup group = new SequentialCommandGroup();
        for (int i = 0; i < pulses; i++) {
            group.addCommands(
                    new InstantCommand(intake::intake),
                    new WaitCommand(500),
                    new InstantCommand(intake::stop),
                    new WaitCommand(500));
        }
        return group;
    }

    @Override
    public void initialize() {
        prompter.prompt("alliance", new OptionPrompt<>("SELECT ALLIANCE", Alliance.class))
                .prompt("startPose", new OptionPrompt<>("SELECT START POSE", StartPosition.class))
                .prompt("parking", new OptionPrompt<>("SELECT PARKING LOCATION", Parking.class))
                .prompt("endShoot", new BooleanPrompt("Shoot in parking?", true))
                .onComplete(this::afterPromptsInitialize)
                .showSummary();

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, Constants.getPinpointConfig().name.get());
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap, () -> follower.pose(), () -> follower.velocity(), new PollenShooterConfig(), new BasicShooterCalculator(new PollenShooterConfig()));
    }

    @Override
    public void initialize_loop() {
        prompter.run();
    }

    @Override
    public void run() {
        super.run();
        LynxUtil.clearBulkCache(hardwareMap);

        follower.update();

        Pose currentPose = changeAlliance(follower.pose(), alliance);
        telemetry.addData("X", currentPose.x());
        telemetry.addData("Y", currentPose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(currentPose.heading()));
        addRobotPoseTelemetry(currentPose);
        addPathTelemetry();
        telemetry.update();
    }

    /**
     * AdvantageScope reads these through FTC Dashboard and shows them as the robot on the field.
     * Same names, units (inches, radians) and field-centered coordinates as last year's TeleOp.
     */
    private void addRobotPoseTelemetry(Pose fieldPose) {
        telemetry.addData("Robot x", 72 - fieldPose.y());
        telemetry.addData("Robot y", fieldPose.x() - 72);
        telemetry.addData("Robot heading", Math.IEEEremainder(fieldPose.heading() + Math.PI / 2, 2 * Math.PI));
    }

    /** Helps find out why the robot ends the final path in the wrong place. */
    private void addPathTelemetry() {
        Pose pose = follower.pose();

        if (follower.following() && follower.currentPath() != lastPath) {
            lastPath = follower.currentPath();
            lastPathEnd = lastPath.endPose();
            pathNumber++;
        }

        telemetry.addData("Path number", pathNumber);
        if (lastPathEnd != null) {
            telemetry.addData("Distance to path end", pose.distance(lastPathEnd));
            telemetry.addData(
                    "Heading error to path end (deg)",
                    Math.toDegrees(Math.IEEEremainder(lastPathEnd.heading() - pose.heading(), 2 * Math.PI)));
        }
        telemetry.addData("Pinpoint encoder X", pinpoint.getEncoderX());
        telemetry.addData("Pinpoint encoder Y", pinpoint.getEncoderY());
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
    }
}
