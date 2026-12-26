package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.gamepad.TriggerReader;
import com.skeletonarmy.marrow.LynxUtil;
import java.text.SimpleDateFormat;
import java.util.Calendar;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.calculators.BasicShooterCalculator;
import org.firstinspires.ftc.teamcode.calculators.ShooterCalculator;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.shooter.pollen.PollenShooterConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.rlog.RLOGServer;
import org.psilynx.psikit.core.rlog.RLOGWriter;

@TeleOp(name = "TeleOp")
public class TeleOpApp extends CommandOpMode {
    private Follower follower;
    private Shooter shooter;
    private ShooterConfig pollenShooterConfig;
    private ShooterCalculator basicShooterCalculator;
    private ShootCommand shootCommand;
    private Intake intake;
    private GamepadEx gamepad;
    private TriggerReader leftTrigger;
    private TriggerReader rightTrigger;
    private double halfRobotWidth = 17.323 / 2; //intake side - new robot is 405mm and 412mm (yet to be checked which one is which)
    private double halfRobotLength = 17.785 / 2; //other side
    private final Pose startPose = new Pose(halfRobotWidth, halfRobotLength, Math.toRadians(0));
    private boolean previousLeftTrigger = false;
    private long lastPressLeftTrigger = 0;
    private boolean isHoldingIntake = false;
    private boolean isToggledOn = false;

    private final int minThreshold = 150;
    private boolean currentLeftTrigger;

    private final Pose flowerRedGarden = new Pose(15, 46, Math.toRadians(180));
    private final Pose flowerRedParking = new Pose(43, 124, Math.toRadians(90));
    private final Pose flowerBlueGarden = new Pose(123, 94, Math.toRadians(0));
    private final Pose flowerBlueParking = new Pose(93, 14, Math.toRadians(-90));

    private Pose calculateClosestFlower() {
        double robotX = follower.pose().x();
        double robotY = follower.pose().y();
        double distanceRedGarden = Math.hypot(flowerRedGarden.x() - robotX, flowerRedGarden.y() - robotY);
        double distanceRedParking = Math.hypot(flowerRedParking.x() - robotX, flowerRedParking.y() - robotY);
        double distanceBlueGarden = Math.hypot(flowerBlueGarden.x() - robotX, flowerBlueGarden.y() - robotY);
        double distanceBlueParking = Math.hypot(flowerBlueParking.x() - robotX, flowerBlueParking.y() - robotY);

        if (48 <= robotX && robotX <= 96 && 40 <= robotY && 104 >= robotY) {
            if (distanceBlueParking < distanceRedParking) {
                return flowerBlueParking;
            }
            return flowerRedParking;
        }
        //checks redGarden
        if (distanceRedGarden < distanceRedParking &&
                distanceRedGarden < distanceBlueGarden &&
                distanceRedGarden < distanceBlueParking) {
            return flowerRedGarden;
        }
        //checks redParking
        else if (distanceRedParking < distanceBlueGarden &&
                distanceRedParking < distanceBlueParking) {
            return flowerRedParking;
        }
        //checks blueGarden
        else if (distanceBlueGarden < distanceBlueParking) {
            return flowerBlueGarden;
        }
        //checks blueParking
        return flowerBlueParking;
    }

    private void goToPose(Pose target) {
        Pose currPose = follower.pose();

        Path path = Paths.line(currPose, target).constant(target);

        follower.follow(path);
    }

    private void resetPosition() {
        double currentX = follower.pose().x();
        double currentY = follower.pose().y();
        double currentHeading = Math.toDegrees(follower.pose().heading());
        double roundedHeading = Math.round(currentHeading / 90) * 90;


        if (roundedHeading == 0 || roundedHeading == 180) {
            halfRobotWidth = halfRobotWidth;
            halfRobotLength = halfRobotLength;
        }
        else {
            double temp = halfRobotWidth;
            halfRobotWidth = halfRobotLength;
            halfRobotLength = temp;
        }

        boolean wallLeft = false;
        boolean wallClose = false;
        boolean wallFar = false;
        boolean wallRight = false;

        // WALLS:
        if (currentX < 5 + halfRobotWidth) {
            wallLeft = true;
        }
        if (currentY < 5 + halfRobotLength) {
            //follower.setPose(new Pose(currentX,0 + halfRobotLength,Math.toRadians(roundedHeading)));
            wallClose = true;

        }
        if (currentX > 139 - halfRobotWidth) {
            wallRight = true;

        }
        if (currentY > 139 - halfRobotLength) {
            //follower.setPose(new Pose(currentX, 144 - halfRobotLength, Math.toRadians(roundedHeading)));
            wallFar = true;

        }

        if (wallLeft) {
            if (wallClose) {
                follower.setPose(new Pose(0 + halfRobotWidth, 0 + halfRobotLength, Math.toRadians(roundedHeading)));
                return;
            }

            if (wallFar) {
                follower.setPose(new Pose(0 + halfRobotWidth, 144 - halfRobotLength, Math.toRadians(roundedHeading)));
            }
            else {
                follower.setPose(new Pose(0 + halfRobotWidth, currentY, Math.toRadians(roundedHeading)));
            }

            return;
        }

        if (wallRight) {
            if (wallClose) {
                follower.setPose(new Pose(144 - halfRobotWidth, 0 + halfRobotLength, Math.toRadians(roundedHeading)));
                return;
            }

            if (wallFar) {
                follower.setPose(new Pose(144 - halfRobotWidth, 144 - halfRobotLength, Math.toRadians(roundedHeading)));
            }
            else {
                follower.setPose(new Pose(144 - halfRobotWidth, currentY, Math.toRadians(roundedHeading)));
            }

            return;
        }
        if (wallFar) {
            follower.setPose(new Pose(currentX, 144 - halfRobotLength, Math.toRadians(roundedHeading)));
            return;
        }
        if (wallClose) {
            follower.setPose(new Pose(currentX, 0 + halfRobotLength, Math.toRadians(roundedHeading)));
            return;
        }

    }

    private void goToReset() {
        double currentX = follower.pose().x();
        double currentY = follower.pose().y();
        int currentHeading = (int) Math.toDegrees(follower.pose().heading());
        double roundedHeading = Math.round(currentHeading / 90.0) * 90;


        if (roundedHeading == 0 || roundedHeading == 180) {
            halfRobotWidth = halfRobotWidth;
            halfRobotLength = halfRobotLength;
        }
        else {
            halfRobotWidth = 17.323 / 2;
            halfRobotLength = 17.785 / 2;
        }

        Pose targetPose;

        if (currentX <= 72 && currentY <= 72) {
            targetPose = new Pose(0 + halfRobotWidth, 0 + halfRobotLength, Math.toRadians(roundedHeading));
        }
        else if (currentX > 72 && currentY < 72) {
            targetPose = new Pose(144 - halfRobotWidth, 0 + halfRobotLength, Math.toRadians(roundedHeading));
        }
        else if (currentX < 72 && currentY > 72) {
            targetPose = new Pose(0 + halfRobotWidth, 144 - halfRobotLength, Math.toRadians(roundedHeading));
        }
        else {
            targetPose = new Pose(144 - halfRobotWidth, 144 - halfRobotLength, Math.toRadians(roundedHeading));
        }

        goToPose(targetPose);
    }

    private void driveManual() {
        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

    }

    @Override
    public void initialize() {
        LynxUtil.setBulkCachingMode(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        startLogger();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.createPrimary(hardwareMap, PinpointLocalizer.ResetMode.NONE);
        follower.setPose(startPose);

        intake = new Intake(hardwareMap);
        pollenShooterConfig = new PollenShooterConfig();
        basicShooterCalculator = new BasicShooterCalculator(pollenShooterConfig);
        shooter = new Shooter(
                hardwareMap,
                () -> follower.pose(),
                () -> follower.velocity(),
                pollenShooterConfig,
                basicShooterCalculator);
        shootCommand = new ShootCommand(shooter, intake);

        gamepad = new GamepadEx(gamepad1);

        leftTrigger = new TriggerReader(gamepad, GamepadKeys.Trigger.LEFT_TRIGGER);
        rightTrigger = new TriggerReader(gamepad, GamepadKeys.Trigger.RIGHT_TRIGGER);

        gamepad.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenHeld(intake.ejectIntake());
        gamepad.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenReleased(intake.stop());

        //gamepad.getGamepadButton(GamepadKeys.Button.CROSS).whenPressed(new InstantCommand(() -> goToPose(calculateClosestFlower())));

        gamepad.getGamepadButton(GamepadKeys.Button.TRIANGLE).whenPressed(new InstantCommand(this::resetPosition));
        //gamepad.getGamepadButton(GamepadKeys.Button.SQUARE).whenPressed(new InstantCommand(this::goToReset));

        gamepad.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON).whenPressed(new InstantCommand(this::driveManual));
        gamepad.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(new InstantCommand()); //flower intake
    }

    @Override
    public void run() {
        super.run();
        LynxUtil.clearBulkCache(hardwareMap);

        if (!follower.following()) {
            driveManual();
        }

        follower.update();

        leftTrigger.readValue();
        currentLeftTrigger = leftTrigger.isDown();

        // 1. RISING EDGE: Button was just pressed down this loop cycle
        if (currentLeftTrigger && !previousLeftTrigger) {
            lastPressLeftTrigger = System.currentTimeMillis();
            isHoldingIntake = false;
        }

        // 2. WHILE HELD: Button is currently being held down
        if (currentLeftTrigger) {
            long passedTime = System.currentTimeMillis() - lastPressLeftTrigger;

            // If held past your minThreshold, activate hold mode and start intake
            if (passedTime > minThreshold && !isHoldingIntake) {
                isHoldingIntake = true;
                schedule(intake.intake());
                //schedule(new InstantCommand(intake::startTransfer));

            }
        }
        // 3. FALLING EDGE: Button was just released this loop cycle
        else if (previousLeftTrigger) {
            long passedTime = System.currentTimeMillis() - lastPressLeftTrigger;

            // Short tap (under minThreshold): flip the toggle state
            if (passedTime <= minThreshold) {
                isToggledOn = !isToggledOn;
                if (isToggledOn) {
                    schedule(intake.intake());
                    //schedule(new InstantCommand(intake::startTransfer));
                } else {
                    schedule(intake.stop());
                    //schedule(new InstantCommand(intake::stopTransfer));
                }
            }
            // Long press release: stop intake (unless the toggle is keeping it running)
            else if (isHoldingIntake) {
                isHoldingIntake = false;
                if (!isToggledOn) {
                    schedule(intake.stop());
                    //schedule(new InstantCommand(intake::stopTransfer));
                }
            }
        }

        // Update the previous button state for the next loop iteration
        previousLeftTrigger = currentLeftTrigger;

        rightTrigger.readValue();
        if (rightTrigger.wasJustPressed()) {
            schedule(shootCommand);
        }

        telemetry.addData("Hood/Angle", shooter.getHood().getHoodAngle());
        telemetry.addData("solution", shooter.getCurrentSolution());
        telemetry.addData("flywheel/TargetRPM", shooter.getFlywheel().getTargetRPM());
        telemetry.addData("flywheel/RawRPM", shooter.getFlywheel().getUnfilteredRPM());
        telemetry.addData("flywheel/RPM", shooter.getFlywheel().getRPM());
        telemetry.addData("pedroPose/x", follower.pose().x());
        telemetry.addData("pedroPose/y", follower.pose().y());
        telemetry.addData("Distance from Hive", shooter.getTurret().distanceFromGoal());
        telemetry.addData("pedroPose/heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("turretIdeal", shooter.getCurrentSolution().getTurretAngleDegrees());
        telemetry.addData("turret/Angle", shooter.getTurret().getAngle(AngleUnit.RADIANS));
        telemetry.addData("turret/WrappedTargetAngle", shooter.getTurret().getWrappedTargetAngle());
        telemetry.addData("pedroPose/heading", follower.pose().heading());
        telemetry.addData("turret/Velocity", shooter.getTurret().getVelocity());
        telemetry.addData("turret/TargetVelocity", shooter.getTurret().getTargetVelocity());
        telemetry.addData("turret/PidError", shooter.getTurret().getPidError(AngleUnit.RADIANS));
        telemetry.addData("---", "-------------");
        telemetry.addData("turret/ReachedAngle", shooter.getTurret().reachedAngle());
        telemetry.addData("flywheel/ready", shooter.getFlywheel().isReadyToShoot());
        telemetry.addData("soultion/possible", shooter.getCurrentSolution().isShotPossible());
        telemetry.addData("shooter/range", shooter.isInRange());
        telemetry.update();
    }

    @Override
    public void end() {
        shooter.stop();
    }

    public void startLogger() {
        Calendar calendar = Calendar.getInstance();
        SimpleDateFormat dateFormat = new SimpleDateFormat("dd-MM-yyyy", Locale.US);
        SimpleDateFormat timeFormat = new SimpleDateFormat("HH-mm-ss", Locale.US);
        String date = dateFormat.format(calendar.getTime());
        String time = timeFormat.format(calendar.getTime());

        String className = getClass().getSimpleName();

        // You must create the "logs" folder using ADB if it doesn't already exist
        String folderName = "/sdcard/FIRST/logs/";
        String logFileName = className + "_" + date + "_" + time;

        Logger.addDataReceiver(new RLOGWriter(folderName, logFileName));

        RLOGServer server = new RLOGServer();
        server.start(); // This ensures the ServerThread and broadcastQueue are created
        Logger.addDataReceiver(server);

        Logger.start();
    }
}
