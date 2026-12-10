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
    import com.skeletonarmy.marrow.BulkCaching;
    import com.skeletonarmy.marrow.LynxUtil;
    import com.skeletonarmy.marrow.prompts.OptionPrompt;
    import com.skeletonarmy.marrow.prompts.Prompter;
    import org.firstinspires.ftc.teamcode.enums.Alliance;
    import org.firstinspires.ftc.teamcode.enums.Parking;
    import org.firstinspires.ftc.teamcode.enums.StartPosition;
    import org.firstinspires.ftc.teamcode.pedro.Constants;
    import org.firstinspires.ftc.teamcode.subsystems.Intake;
    
    @BulkCaching(mode = LynxModule.BulkCachingMode.MANUAL)
    @Autonomous(name = "Autonomous", preselectTeleOp = "TeleOp")
    public class AutonomousApp extends CommandOpMode {
        private final Prompter prompter = new Prompter(this);
        private Intake intake;
        private Alliance alliance;
        private Follower follower;
        private Path scorePathClose;
        private Path collectPath;
        private Path scorePathFar;
        private Path parkPathClose;
        private Path parkPathFar;
    
        private final double HALF_ROBOT_INTAKE_LENGTH = 16.3 / 2; //inches
        private final double HALF_ROBOT_SIDE_LENGTH = 17.3 / 2; //inches
        private final Pose CLOSE_START_POSE = new Pose(72-HALF_ROBOT_SIDE_LENGTH, HALF_ROBOT_INTAKE_LENGTH, Math.toRadians(180));
        private final Pose FAR_START_POSE = new Pose(72-HALF_ROBOT_SIDE_LENGTH, 144-HALF_ROBOT_INTAKE_LENGTH, Math.toRadians(180));
        private final Pose GARDEN_START_POSE = new Pose(HALF_ROBOT_INTAKE_LENGTH, 24+HALF_ROBOT_SIDE_LENGTH, Math.toRadians(-90));
    
        private final Pose COLLECT_POSE = new Pose(HALF_ROBOT_SIDE_LENGTH, HALF_ROBOT_INTAKE_LENGTH, Math.toRadians(180));
        private final Pose SCORE_POSE_FAR = new Pose(49, 120, Math.toRadians(-125));
        private final Pose SCORE_CLOSE_CONTROL_POINT = new Pose(48, 24); // new Pose(35, 53);
        private final Pose SCORE_FAR_CONTROL_POINT = new Pose(24, 100); // new Pose(22, 120);
        private final Pose PARK_POSE_CORNER_SIDE = new Pose(17, 121, 0);
        private final Pose PARK_POSE_FLOWER_SIDE = new Pose(16, 95, Math.toRadians(270));
    
        private final Pose HIVE_UP_SCORE_POSE = new Pose(63.1075, 125, Math.toRadians(180));
    
        private final Pose GARDEN_COLLECT_POSE = new Pose(HALF_ROBOT_INTAKE_LENGTH, HALF_ROBOT_SIDE_LENGTH, Math.toRadians(-90));
        private final Pose GARDEN_SCORE_POSE = new Pose(24+HALF_ROBOT_INTAKE_LENGTH, 24+HALF_ROBOT_SIDE_LENGTH, Math.toRadians(-90));
    
        public void afterPromptsInitialize() {
            Parking parking = prompter.getOrDefault("parking", Parking.CORNER_SIDE);
            alliance = prompter.getOrDefault("alliance", Alliance.RED);
            StartPosition startPosition = prompter.getOrDefault("startPose", StartPosition.CLOSE);
    
            collectPath = getCollectPath();
            scorePathFar = getScorePathFar();
            parkPathClose = getParkPathShootClose(parking);
            parkPathFar = getParkPathShootFar(parking);
    
            switch (startPosition) {
                case CLOSE:
                    follower.setPose(CLOSE_START_POSE);
                    shootCloseRoutine();
                    break;
                case FAR:
                    follower.setPose(FAR_START_POSE);
                    shootFarRoutine();
                    break;
                case GARDEN:
                    follower.setPose(GARDEN_START_POSE);
                    gardenRoutine();
                    break;
            }
        }
    
        public void shootCloseRoutine() {
            schedule(new SequentialCommandGroup(
                    new InstantCommand(), // Shoot
                    new WaitCommand(2000),
                    new FollowPathCommand(follower, collectPath),
                    new InstantCommand(intake::intake),
                    new WaitCommand(500),
                    new InstantCommand(intake::stop),
                    new FollowPathCommand(follower, scorePathFar),
                    new InstantCommand(), // shoot
                    new WaitCommand(1500),
                    new FollowPathCommand(follower, parkPathClose),
                    new WaitCommand(1000)));
        }
    
        public void shootFarRoutine() {
            schedule(new SequentialCommandGroup(
                    new FollowPathCommand(follower, getScoreFarToShootFarPath()),
                    new InstantCommand(), // shoot
                    new WaitCommand(1500),
                    new FollowPathCommand(follower, parkPathFar),
                    new WaitCommand(1000)));
        }
    
        public void gardenRoutine() {
            schedule(new SequentialCommandGroup(
                    new FollowPathCommand(follower, getGardenCloseScorePath()),
                    new InstantCommand(), // shoot
                    new FollowPathCommand(follower, getGardenCollectPath()),
                    new InstantCommand(intake::intake),
                    new WaitCommand(500),
                    new InstantCommand(intake::stop),
                    new FollowPathCommand(follower, getGardenToScoreFarPath()),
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
    
        private Path getScoreFarToShootFarPath() {
            return line(FAR_START_POSE, HIVE_UP_SCORE_POSE).constant(FAR_START_POSE);
        }
    
        private Path getShootFarToParkPath(Parking parking) {
            switch (parking) {
                case CORNER_SIDE:
                    return line(HIVE_UP_SCORE_POSE, PARK_POSE_CORNER_SIDE)
                            .linear(HIVE_UP_SCORE_POSE, PARK_POSE_CORNER_SIDE);
                case FLOWER_SIDE:
                    return line(HIVE_UP_SCORE_POSE, PARK_POSE_FLOWER_SIDE)
                            .linear(HIVE_UP_SCORE_POSE, PARK_POSE_FLOWER_SIDE);
            }
            return null;
        }
    
        private Path getGardenToScoreFarPath() {
            return curve(GARDEN_COLLECT_POSE, SCORE_CLOSE_CONTROL_POINT, SCORE_FAR_CONTROL_POINT, SCORE_POSE_FAR)
                    .constant(GARDEN_COLLECT_POSE);
        }
    
        private Path getGardenCollectPath() {
            return line(GARDEN_START_POSE, GARDEN_COLLECT_POSE).constant(GARDEN_START_POSE);
        }
    
        private Path getGardenCloseScorePath() {
            return line(GARDEN_COLLECT_POSE, GARDEN_SCORE_POSE).constant(GARDEN_SCORE_POSE);
        }
    
        private Path getGardenScoreToCollectPath() {
            return curve(GARDEN_SCORE_POSE, GARDEN_START_POSE, GARDEN_COLLECT_POSE).constant(GARDEN_COLLECT_POSE);
        }
    
        private Path getCollectPath() {
            return line(CLOSE_START_POSE, COLLECT_POSE)
                    .constant(COLLECT_POSE);
        }
    
        private Path getScorePathFar() {
            return curve(COLLECT_POSE, SCORE_CLOSE_CONTROL_POINT, SCORE_FAR_CONTROL_POINT, SCORE_POSE_FAR)
                    .heading(Interpolator.piecewise()
                            .until(0.35, Interpolator.constant(COLLECT_POSE))
                            .until(1.0000, Interpolator.linear(COLLECT_POSE, SCORE_POSE_FAR)));
        }
    
        private Path getParkPathShootClose(Parking parking) {
            switch (parking) {
                case CORNER_SIDE:
                    return line(SCORE_POSE_FAR, PARK_POSE_CORNER_SIDE).constant(PARK_POSE_CORNER_SIDE);
                case FLOWER_SIDE:
                    return line(SCORE_POSE_FAR, PARK_POSE_FLOWER_SIDE).linear(COLLECT_POSE, PARK_POSE_FLOWER_SIDE);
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
                    .onComplete(this::afterPromptsInitialize)
                    .showSummary();
    
            telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    
            follower = Constants.create(hardwareMap);
            intake = new Intake(hardwareMap);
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
            telemetry.update();
        }
    }
