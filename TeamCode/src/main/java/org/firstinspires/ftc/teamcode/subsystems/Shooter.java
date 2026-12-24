package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import java.util.Objects;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.calculators.ShooterCalculator;
import org.firstinspires.ftc.teamcode.calculators.ShooterSolution;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.ShooterConfig;
import org.firstinspires.ftc.teamcode.consts.HivePositions;

public class Shooter extends SubsystemBase {
    private final Turret turret;
    private final Flywheel flywheel;
    private final Hood hood;
    private final Supplier<Pose> poseSupplier;
    private final Supplier<Velocity> velocitySupplier;
    private final ShooterConfig config;
    private ShooterSolution solution;
    private final ShooterCalculator calculator;
    private Pose targetPose;
    private boolean stopped = false;

    public Shooter(
            final HardwareMap hardwareMap,
            final Supplier<Pose> poseSupplier,
            Supplier<Velocity> velocitySupplier,
            ShooterConfig shooterConfig,
            ShooterCalculator shooterCalculator) {
        super();

        this.config = shooterConfig;
        this.calculator = shooterCalculator;
        this.poseSupplier = poseSupplier;
        this.velocitySupplier = velocitySupplier;

        turret = new Turret(hardwareMap, shooterConfig.getTurretConfig(), poseSupplier);
        flywheel = new Flywheel(hardwareMap, shooterConfig.getFlywheelConfig());
        hood = new Hood(hardwareMap, shooterConfig.getHoodConfig());
        Objects.requireNonNull(hood);
        Objects.requireNonNull(flywheel);
        Objects.requireNonNull(turret);
    }

    @Override
    public void periodic() {
        updateVoltage(VoltageGetter.getInstance().getVoltage());

        if (stopped) {
            return; // stay parked; voltage housekeeping above still runs
        }

        targetPose = HivePositions.getHivePose(poseSupplier.get().y());
        updateTarget(targetPose);
    }

    /**
     * Set the turret and hood to a given point
     *
     * @param turretTargetPose target Pose
     * @param hoodAngleRad   target hood angle in radians
     * @param rpm            target flywheel RPM
     */
    public void setTarget(Pose turretTargetPose, double hoodAngleRad, double rpm) {
        turret.setTargetPose(turretTargetPose);
        hood.setVerticalAngle(hoodAngleRad);
        flywheel.setRPM(rpm);
    }

    public void setTarget(double hoodAngleRad, double rpm) {
        turret.setTargetPose(HivePositions.getHivePose(poseSupplier.get().y()));
        hood.setVerticalAngle(hoodAngleRad);
        flywheel.setRPM(rpm);
    }

    public boolean flywheelAtTarget() {
        return Math.abs(flywheel.getTargetRPM() - flywheel.getRPM())
                <= config.getFlywheelConfig().getRpmReachedThreshold();
    }

    public boolean isInRange() {
        double min = config.getMinDistance();
        double max = config.getMaxDistance();
        double distance = poseSupplier
                .get()
                .distance(HivePositions.getHivePose(poseSupplier.get().y()));
        return !(distance < min) && !(distance > max);
    }

    public boolean isReadyToShoot() {
        if (solution == null) {
            return false;
        }
        return turret.reachedAngle() && flywheel.isReadyToShoot() && solution.isShotPossible() && isInRange();
    }

    public void enable() {
        stopped = false;
        turret.enable();
        flywheel.enable();
    }

    public void stop() {
        stopped = true;
        turret.disable();
        hood.home();
        flywheel.disable();
    }

    public void disable() {
        turret.disable();
        flywheel.disable();
    }

    public Turret getTurret() {
        return turret;
    }

    public ShooterConfig getConfig() {
        return config;
    }

    public Flywheel getFlywheel() {
        return flywheel;
    }

    public Hood getHood() {
        return hood;
    }

    public void updateVoltage(double voltage) {
        this.flywheel.updateVoltage(voltage);
        this.turret.updateVoltage(voltage);
    }

    public void applySolution(ShooterSolution solution) {
        if (solution == null) {
            return;
        }
        this.solution = solution;
        /*
        if (!isReadyToShoot()) {
            return;
        }
         */
        flywheel.setRPM(solution.getFlywheelRPM());
        hood.setVerticalAngle(Math.toRadians(solution.getHoodAngleDegrees()));
        // turret.setTargetAngle(Math.toRadians(solution.getTurretAngleDegrees()));
    }

    public void updateTarget(Pose targetPose) {
        if (targetPose != null && calculator != null) {
            Pose currentPose = poseSupplier.get();

            ShooterSolution solution = calculator.calculate(currentPose, targetPose);
            turret.setTargetPose(targetPose);
            applySolution(solution);
        }
    }

    public Pose getTargetPose() {
        return targetPose;
    }

    /**
     * Gets current solution.
     * if the solution variable is null, it returns null
     * @return the shooter's current solution variable
     */
    public ShooterSolution getCurrentSolution() {
        return solution;
    }
}
