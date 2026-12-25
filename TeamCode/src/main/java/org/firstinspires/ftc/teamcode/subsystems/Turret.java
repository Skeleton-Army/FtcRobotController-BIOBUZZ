package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.MathUtils;
import com.skeletonarmy.marrow.TimerEx;
import java.util.concurrent.TimeUnit;
import java.util.function.Supplier;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.shooter.interfaces.TurretConfig;
import org.firstinspires.ftc.teamcode.utils.MathUtilities;
import org.firstinspires.ftc.teamcode.utils.MovingAverage;

@Config
public class Turret extends SubsystemBase {
    private boolean disabled = false;
    private double lastWrappedTarget = 0;
    private boolean hasWrappedTarget = false;
    private double filteredTargetVel = 0;
    private double filteredTargetAccel = 0;
    private double targetVel = 0;
    private double knownTargetVel = Double.NaN;
    private double knownTargetAccel = 0;
    private double lastTargetAngle = 0;
    private double lastVelocity = 0;
    private double stallVelocity = 0;
    private long lastTargetUpdateTime = 0;
    private boolean emergencyStop = false;
    private double commandedPower;
    private double voltage;
    private double lastEncoderPos = 0;
    private long lastEncoderTime = 0;
    public static double velocityFilterGain = 0.01;
    private boolean hasLastEncoderSample = false;
    private final TimerEx startupTimer;
    private final TimerEx stallTimer;
    private boolean useTargetPose = false;
    private Pose targetPose;
    private final CRServo turret;
    private final PIDController turretPID;
    private final Supplier<Pose> poseSupplier;
    private final Motor.Encoder encoder;
    private final MovingAverage velocityFilter;
    private final MovingAverage targetVelocityFilter;
    private final TurretConfig config;

    public Turret(final HardwareMap hardwareMap, TurretConfig turretConfig, final Supplier<Pose> poseSupplier) {
        super();
        config = turretConfig;
        encoder = new MotorEx(hardwareMap, config.getEncoderName()).encoder;
        encoder.setDistancePerPulse((Math.PI * 2) / (config.getEncoderCPR() * config.getGearRatio()));
        turret = new CRServo(hardwareMap, config.getTurretName());
        turret.setInverted(config.isInverted());
        turretPID = new PIDController(config.getTurretKp(), config.getTurretKi(), config.getTurretKd());
        turretPID.setTolerance(config.getTurretPositionTolerance(), config.getTurretVelocityTolerance());

        // Turret velocity is negative when turning right
        velocityFilter = new MovingAverage(config.getMovingAverageWindowSize(), true);
        targetVelocityFilter = new MovingAverage(config.getMovingAverageWindowSize(), true);

        this.poseSupplier = poseSupplier;
        targetPose = Pose.zero();

        setTargetAngle(0);

        voltage = VoltageGetter.getInstance().getVoltage();

        startupTimer = new TimerEx(TimeUnit.SECONDS);
        stallTimer = new TimerEx(TimeUnit.SECONDS);
    }

    @Override
    public void periodic() {
        startupTimer.start();

        if (emergencyStop || disabled) {
            commandedPower = 0;
            turret.stopMotor();
            return;
        }

        if (useTargetPose) {
            updateTargetAngle(getTargetAngle());
        }

        updateTurretPID();
    }

    public boolean reachedAngle() {
        return turretPID.atSetPoint();
    }

    public double getAngle(AngleUnit angleUnit) {
        return angleUnit == AngleUnit.DEGREES ? Math.toDegrees(getAngle()) : getAngle();
    }

    public double getTargetAngle(AngleUnit angleUnit) {
        return angleUnit == AngleUnit.DEGREES ? Math.toDegrees(getTargetAngle()) : getTargetAngle();
    }

    public double getWrappedTargetAngle() {
        return turretPID.getSetPoint();
    }

    /** Signed command before servo inversion, including feedforward and clipping. */
    public double getCommandedPower() {
        return commandedPower;
    }

    public double getPidErrorRad() {
        return isEnabled() ? turretPID.getPositionError() : Double.NaN;
    }

    public double getPidError(AngleUnit angleUnit) {
        return angleUnit == AngleUnit.RADIANS ? getPidErrorRad() : Math.toDegrees(getPidErrorRad());
    }

    public int getEncoderTicks() {
        return encoder.getPosition();
    }

    public boolean isEnabled() {
        return !shouldDisableTurret();
    }

    public void resetTurret() {
        encoder.reset();
        hasWrappedTarget = false;
        lastWrappedTarget = 0;
        hasLastEncoderSample = false;
        stallVelocity = 0;
    }

    public void disable() {
        disabled = true;
        hasWrappedTarget = false;
        lastWrappedTarget = 0;
    }

    public void enable() {
        disabled = false;
        hasWrappedTarget = false;
        lastWrappedTarget = 0;
    }

    private double[] calculateNetTargetKinematics() {
        long currentTime = System.nanoTime();
        double currentTargetAngle = turretPID.getSetPoint();

        // Only valid for the update it was supplied for, so a held target goes back to zero velocity.
        double suppliedTargetVel = knownTargetVel;
        knownTargetVel = Double.NaN;

        if (!Double.isNaN(suppliedTargetVel) && startupTimer.getElapsed() >= config.getStartupSettleTime()) {
            targetVel = MathUtils.clamp(suppliedTargetVel, -config.getMaxTargetVel(), config.getMaxTargetVel());
            filteredTargetVel = targetVel;
            filteredTargetAccel =
                    MathUtils.clamp(knownTargetAccel, -config.getMaxTargetAccel(), config.getMaxTargetAccel());
            recordTargetSample(currentTargetAngle, currentTime);
            return computeNetMotion();
        }

        if (lastTargetUpdateTime == 0) {
            recordTargetSample(currentTargetAngle, currentTime);
            return zeroKinematics();
        }

        double dt = (currentTime - lastTargetUpdateTime) / 1e9;

        if (shouldSkipUpdate(dt)) {
            recordTargetSample(currentTargetAngle, currentTime);
            targetVel = 0;
            return zeroKinematics();
        }

        double rawTargetVel = computeRawTargetVel(currentTargetAngle, dt);
        double rawTargetAccel = computeRawTargetAccel(rawTargetVel, dt);

        updateFilteredKinematics(rawTargetVel, rawTargetAccel);

        targetVel = rawTargetVel;
        recordTargetSample(currentTargetAngle, currentTime);

        return computeNetMotion();
    }

    public void updateVoltage(double voltage) {
        this.voltage = voltage;
    }

    private boolean shouldSkipUpdate(double dt) {
        return dt <= config.getMinUpdateDt() || startupTimer.getElapsed() < config.getStartupSettleTime();
    }

    private double computeRawTargetVel(double currentTargetAngle, double dt) {
        double deltaAngle = Angle.normalizeSigned(currentTargetAngle - lastTargetAngle);
        double rawVel = deltaAngle / dt;
        return MathUtils.clamp(rawVel, -config.getMaxTargetVel(), config.getMaxTargetVel());
    }

    private double computeRawTargetAccel(double rawTargetVel, double dt) {
        double rawAccel = (rawTargetVel - targetVel) / dt;
        return MathUtils.clamp(rawAccel, -config.getMaxTargetAccel(), config.getMaxTargetAccel());
    }

    private void updateFilteredKinematics(double rawTargetVel, double rawTargetAccel) {
        targetVelocityFilter.update(rawTargetVel);
        filteredTargetVel = targetVelocityFilter.get();

        filteredTargetAccel = MathUtilities.lowPassFilter(
                rawTargetAccel, filteredTargetAccel, config.getTurretSecondDerivativeGain());
    }

    private double[] computeNetMotion() {
        double netVel = filteredTargetVel;
        double netAccel = filteredTargetAccel;
        return new double[] {netVel, netAccel};
    }

    private double[] zeroKinematics() {
        return new double[] {0, 0};
    }

    private void recordTargetSample(double angle, long time) {
        lastTargetAngle = angle;
        lastTargetUpdateTime = time;
    }

    private double wrapToTarget(double current, double target, double min, double max, double lastCommanded) {
        double closest = current + MathUtils.normalizeAngle(target - current, false, AngleUnit.RADIANS);

        boolean closestInRange = closest >= min && closest <= max;

        double wrapped = (closest < min) ? closest + 2 * Math.PI : closest - 2 * Math.PI;
        boolean wrappedInRange = wrapped >= min && wrapped <= max;

        // Only one side is valid -> unambiguous
        if (closestInRange && !wrappedInRange) return closest;
        if (!closestInRange && wrappedInRange) return wrapped;

        // From here on, only two cases remain: both valid (overlap band) or neither valid (deadzone).
        if (closestInRange) {
            // Overlap band: both sides are technically legal. Stick with
            // whichever is closer to what we last commanded, to avoid flip-flop.
            double distToClosest = Math.abs(closest - lastCommanded);
            double distToWrapped = Math.abs(wrapped - lastCommanded);
            return (distToClosest <= distToWrapped) ? closest : wrapped;
        }

        // Neither side reachable -> true deadzone, clamp to nearest limit
        return (closest < min) ? min : max;
    }

    /** Current turret position in radians. */
    private double getAngle() {
        double rawAngle = encoder.getDistance();
        return Angle.normalizeSigned(rawAngle);
    }

    private void updateTurretPID() {
        if (shouldDisableTurret()) {
            commandedPower = 0;
            turret.set(0);
            return;
        }

        double pid = computePID();

        double[] netKinematics = calculateNetTargetKinematics();
        double ffBase = computeFeedforward(netKinematics[0], netKinematics[1]);

        double totalRequest = pid + ffBase;
        double staticComp = computeStaticComp(totalRequest);

        // CR servo takes power in [-1, 1]; battery voltage must not scale it.
        commandedPower = MathUtils.clamp(totalRequest + staticComp, -1.0, 1.0);
        turret.set(commandedPower);
    }

    private boolean shouldDisableTurret() {
        return disabled || emergencyStop;
    }

    private double computePID() {
        // TODO: Remove once the turret PID is tuned. Applies dashboard changes to the gains while running.
        turretPID.setPID(config.getTurretKp(), config.getTurretKi(), config.getTurretKd());

        double measuredPos = getAngle();
        double pid = turretPID.calculate(measuredPos);
        double error = turretPID.getPositionError();

        if (Math.abs(error) > config.getTurretIzone()) {
            turretPID.clearTotalError();
        }

        return pid;
    }

    private double computeFeedforward(double netVel, double netAccel) {
        return (netVel * config.getTurretKv()) + (netAccel * config.getTurretKa());
    }

    private double computeStaticComp(double totalRequest) {
        // No push when nothing is requested, otherwise the turret creeps to the right on its own.
        return Math.signum(totalRequest) * config.getTurretKs();
        // if (Math.abs(totalRequest) >= config.getTurretMinVoltage()) {
        // }
        // return 0;
    }

    private Pose getTurretPose(Pose robotPose) {
        double heading = Angle.normalizeSigned(robotPose.heading());
        double turretX = robotPose.x()
                + config.getTurretOffsetX() * Math.cos(heading)
                - config.getTurretOffsetY() * Math.sin(heading);
        double turretY = robotPose.y()
                + config.getTurretOffsetX() * Math.sin(heading)
                + config.getTurretOffsetY() * Math.cos(heading);

        return new Pose(turretX, turretY, heading);
    }

    private double calculateTargetAngle(Pose targetPose, Pose robotPose) {
        Pose turretPose = getTurretPose(robotPose);
        double fieldAngle = Math.atan2(targetPose.y() - turretPose.y(), targetPose.x() - turretPose.x());
        return Angle.normalizeSigned(fieldAngle - turretPose.heading());
    }

    public void setTargetAngle(double targetAngleRad) {
        useTargetPose = false;
        knownTargetVel = Double.NaN;
        updateTargetAngle(targetAngleRad);
    }

    /**
     * Sets a moving target whose velocity and acceleration are already known, instead of estimating them from the
     * change in angle.
     * Call this every loop while the target is moving.
     */
    public void setTargetAngle(double targetAngleRad, double targetVelRadPerSec, double targetAccelRadPerSec2) {
        setTargetAngle(targetAngleRad);
        knownTargetVel = targetVelRadPerSec;
        knownTargetAccel = targetAccelRadPerSec2;
    }

    private void updateTargetAngle(double targetAngleRad) {
        double setPoint;
        targetAngleRad = Angle.normalizeSigned(targetAngleRad);
        if (config.isTurretInfinite()) {
            double measuredPos = getAngle();
            double error = Angle.normalizeSigned(targetAngleRad - measuredPos);
            setPoint = measuredPos + error;
        } else {
            double lastCmd = hasWrappedTarget ? lastWrappedTarget : getAngle();
            setPoint = wrapToTarget(lastCmd, targetAngleRad, config.getTurretMin(), config.getTurretMax(), lastCmd);
        }

        lastWrappedTarget = setPoint;
        hasWrappedTarget = true;

        turretPID.setSetPoint(setPoint);
    }

    private boolean isTurretDamaged() {
        long now = System.nanoTime();
        double pos = encoder.getDistance();

        if (!hasLastEncoderSample) {
            lastEncoderPos = pos;
            lastEncoderTime = now;
            hasLastEncoderSample = true;
            stallVelocity = 0;
        }

        double dt = (now - lastEncoderTime) / 1e9;
        if (dt > config.getMinUpdateDt()) {
            stallVelocity = Angle.normalizeSigned(pos - lastEncoderPos) / dt;
            lastEncoderPos = pos;
            lastEncoderTime = now;
        }

        boolean motorTryingToMove = Math.abs(turret.getRawPower()) > config.getStallMinPower();
        boolean turretMoving = Math.abs(stallVelocity) > config.getStallMinVelocity();

        boolean isStalling = motorTryingToMove && !turretMoving;

        if (isStalling) {
            stallTimer.start();

            if (stallTimer.getElapsed() > config.getTravelTimeThreshold()) {
                RobotLog.addGlobalWarningMessage("TURRET STALL DETECTED.");
                return true;
            }
        } else {
            stallTimer.restart();
            stallTimer.pause();
        }

        return false;
    }

    private double getTargetAngle() {
        return calculateTargetAngle(targetPose, poseSupplier.get());
    }

    public void setTargetPose(Pose target) {
        targetPose = target;
        useTargetPose = true;
        knownTargetVel = Double.NaN;
    }

    /** Current turret angular velocity in radians per second. */
    public double getVelocity() {
        velocityFilter.update(encoder.getRate());
        return velocityFilter.get();
    }

    /** Target turret angular velocity in radians per second. */
    public double getTargetVelocity() {
        return filteredTargetVel;
    }

    /** Target turret angular acceleration in radians per second squared. */
    public double getTargetAcceleration() {
        return filteredTargetAccel;
    }

    public double distanceFromGoal() {
        return getTurretPose(poseSupplier.get()).distance(targetPose);
    }

    public double getSetPoint() {
        return turretPID.getSetPoint();
    }
}
