package org.firstinspires.ftc.teamcode.BioBuzz.Subsystems;

import android.content.Context;
import android.content.SharedPreferences;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl.PwmRange;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;
import java.util.function.Supplier;

@Config
public class Turret extends Subsystem<Turret.TurretStates> {
    public enum TurretStates { IDLE, ODOM_TRACKING, MANUAL }

    public static final int GEAR_SCALE_REVISION = 7;
    private static final float EFFECTIVE_TRAVEL_DEGREES = 182.74f;
    private static final float ENDPOINT_FRACTION = 0.45f;
    private static final double[] PREVIOUS_TRAVEL_DEGREES = {360, 75, 100, 90, 97.5, 102.5};

    public static final String LEFT_SERVO_NAME = "leftTurretServo";
    public static double LEFT_MAX_CLOCKWISE_DEGREES = 91.37;
    public static double LEFT_MAX_COUNTERCLOCKWISE_DEGREES = 91.37;
    public static double SERVO_TRAVEL_DEGREES = 182.74;
    public static double SERVO_FORWARD_POSITION = 0.5;
    public static boolean LEFT_SERVO_REVERSED = false;
    public static boolean LEFT_AIM_REVERSED = false;
    public static double LEFT_AIM_TRIM_DEGREES = 0;
    public static double LEFT_OFFSET_X = 5.5, LEFT_OFFSET_Y = -5.3;
    public static double READY_ANGLE_TOLERANCE_DEGREES = 2;
    public static double SERVO_SETTLE_TIME_SECONDS = 0.35;
    public static double MANUAL_MAX_POWER = 0.25;
    public static double MANUAL_SPEED_DEGREES_PER_SECOND = 60;
    public static double MAX_COMMAND_SPEED_DEGREES_PER_SECOND = 240;
    public static double WRAP_HYSTERESIS_DEGREES = 10;
    public static boolean SHOOT_ON_MOVE = true;
    public static double FLIGHT_TIME_SECONDS = 0.25;
    public static double FLIGHT_TIME_PER_INCH = 0;
    public static double LATENCY_SECONDS = 0.2;
    public static double MIN_LEAD_SPEED = 2;
    public static double MIDLINE_HYSTERESIS_INCHES = 4;
    public static double SERVO_END_MARGIN = 0.05;
    public static final String LIGHT_NAME = "rgbLight";
    public static double LIGHT_RED = 0.277, LIGHT_GREEN = 0.5;
    public static final String CALIBRATION_PREFS = "left_axon_mini_mk2_turret_v2";
    public static void configureAxonPwm(Servo servo) {
        if (!(servo instanceof ServoImplEx))
            throw new IllegalStateException("Configure leftTurretServo as a REV hub servo");
        ((ServoImplEx) servo).setPwmRange(new PwmRange(500, 2500));
    }
    public static boolean hasSavedCalibration(Context context) {
        return context.getSharedPreferences(CALIBRATION_PREFS, Context.MODE_PRIVATE)
                .getBoolean("saved", false);
    }
    public static void loadCalibration(Context context) {
        SharedPreferences p = context.getSharedPreferences(CALIBRATION_PREFS, Context.MODE_PRIVATE);
        if (!p.getBoolean("saved", false)) return;
        double savedTravel = p.getFloat("travel", 0);
        double savedCw = p.getFloat("clockwise", 0);
        double savedCcw = p.getFloat("counterclockwise", 0);
        if (p.getInt("gear_scale_revision", 0) < GEAR_SCALE_REVISION
                && isPreviousScale(savedTravel, savedCw, savedCcw)) {
            float limit = EFFECTIVE_TRAVEL_DEGREES / 2;
            p.edit().putFloat("travel", EFFECTIVE_TRAVEL_DEGREES)
                    .putFloat("clockwise", limit)
                    .putFloat("counterclockwise", limit)
                    .putBoolean("gear_scale_calibrated", true)
                    .putInt("gear_scale_revision", GEAR_SCALE_REVISION).apply();
        }
        SERVO_TRAVEL_DEGREES = p.getFloat("travel", (float) SERVO_TRAVEL_DEGREES);
        SERVO_FORWARD_POSITION = p.getFloat("center", (float) SERVO_FORWARD_POSITION);
        LEFT_SERVO_REVERSED = p.getBoolean("reversed", LEFT_SERVO_REVERSED);
        LEFT_MAX_CLOCKWISE_DEGREES = p.getFloat("clockwise", (float) LEFT_MAX_CLOCKWISE_DEGREES);
        LEFT_MAX_COUNTERCLOCKWISE_DEGREES = p.getFloat("counterclockwise", (float) LEFT_MAX_COUNTERCLOCKWISE_DEGREES);
        LEFT_AIM_REVERSED = p.getBoolean("aim_reversed", LEFT_AIM_REVERSED);
        LEFT_AIM_TRIM_DEGREES = p.getFloat("aim_trim", (float) LEFT_AIM_TRIM_DEGREES);
    }

    private static boolean isPreviousScale(double travel, double clockwise, double counterclockwise) {
        for (double oldTravel : PREVIOUS_TRAVEL_DEGREES) {
            double oldLimit = oldTravel * ENDPOINT_FRACTION;
            if (Math.abs(travel - oldTravel) < 0.01
                    && Math.abs(clockwise - oldLimit) < 0.01
                    && Math.abs(counterclockwise - oldLimit) < 0.01) {
                return true;
            }
        }
        return false;
    }

    @Deprecated public static final String LEFT_ENCODER_NAME = "leftTurretEncoder";
    @Deprecated public static boolean LEFT_ENCODER_REVERSED = false;
    @Deprecated public static double GEAR_RATIO = 4.782, KP = 0.01, KD = 0.0035;
    @Deprecated public static double BRAKE_ZONE_DEG = 20, MIN_POWER = 0.1, MAX_POWER = 0.5;
    @Deprecated public static double RESTART_DEG = 3, VEL_FILTER = 0.3;
    @Deprecated public static double BOOST_STEP = 0.003, BOOST_MAX = 0.03, STALL_SPEED_DEG_S = 3;
    @Deprecated public static long GUARD_GRACE_MS = 700;
    @Deprecated public static double GUARD_GROWTH_DEG = 15;
    @Deprecated public static double CONTINUOUS_KD = 0.0025, CONTINUOUS_KI = 0;
    @Deprecated public static double CONTINUOUS_MAX_I_POWER = 0.2, CONTINUOUS_MAX_LAG_DEG = 45;
    @Deprecated public static double CONTINUOUS_KV = 0.002;
    @Deprecated public static double CONTINUOUS_KS_FORWARD = 0, CONTINUOUS_KV_FORWARD = -1;
    @Deprecated public static double CONTINUOUS_KS_REVERSE = 0, CONTINUOUS_KV_REVERSE = -1;
    @Deprecated public static double continuousFeedforward(double rate) { return 0; }

    private final Servo leftServo;
    private final Servo light;
    private final Supplier<Pose> robotPose;
    private Supplier<Vector> robotVelocity;
    private TurretStates state = TurretStates.IDLE;
    private Pose goal;
    private double targetAngle, commandedAngle;
    private double manualSpeed = Double.NaN;
    private double clockwiseLimit = Double.NaN, counterclockwiseLimit = Double.NaN;
    private long lastRunNanos, settledSinceNanos;
    private boolean targetReachable;
    private boolean topGoal;
    private String lastSnapshot, flipBefore = "none", flipAfter = "none";
    private double lastTarget, lastWanted;
    private int flipCount;

    public Turret(HardwareMap hardwareMap, Follower drivetrain) {
        this(hardwareMap, drivetrain::getPose);
        robotVelocity = drivetrain::getVelocity;
    }

    public Turret(HardwareMap hardwareMap, Supplier<Pose> robotPose) {
        this.robotPose = robotPose;
        loadCalibration(hardwareMap.appContext);
        leftServo = hardwareMap.get(Servo.class, LEFT_SERVO_NAME);
        configureAxonPwm(leftServo);
        light = hardwareMap.tryGet(Servo.class, LIGHT_NAME);
        setAlliance();
    }

    @Override public void set(TurretStates newState) {
        if (newState == TurretStates.ODOM_TRACKING && state == newState) return;
        state = newState;
        manualSpeed = Double.NaN;
        settledSinceNanos = 0;
        targetReachable = false;
    }
    @Override public TurretStates get() { return state; }
    public void setAlliance() { setAlliance(Common.isRed); }
    public void setAlliance(boolean red) {
        Common.isRed = red;
        Pose pose = robotPose.get();
        goal = realGoal(pose);
        settledSinceNanos = 0;
    }
    public void zeroLeftForward() {
        stow();
        commandedAngle = 0;
        targetAngle = 0;
    }
    public void centerLeftForward() {
        state = TurretStates.MANUAL;
        manualSpeed = Double.NaN;
        commandedAngle = 0;
        targetAngle = 0;
        targetReachable = true;
        settledSinceNanos = 0;
        lastRunNanos = System.nanoTime();
        leftServo.setPosition(Range.clip(SERVO_FORWARD_POSITION, 0, 1));
        ((ServoImplEx) leftServo).setPwmEnable();
        leftServo.setPosition(Range.clip(SERVO_FORWARD_POSITION, 0, 1));
    }
    public void disablePwm() {
        stow();
        ((ServoImplEx) leftServo).setPwmDisable();
    }
    private Pose realGoal(Pose p) {
        if (p.getY() >= Common.FIELD_MIDLINE_Y + MIDLINE_HYSTERESIS_INCHES) topGoal = true;
        else if (p.getY() < Common.FIELD_MIDLINE_Y - MIDLINE_HYSTERESIS_INCHES) topGoal = false;
        return Common.getGoalForAlliance(Common.isRed, topGoal);
    }
    public Pose leadGoal(Pose realGoal) {
        Vector velocity = robotVelocity == null ? null : robotVelocity.get();
        if (!SHOOT_ON_MOVE || velocity == null) return realGoal;
        double vx = velocity.getXComponent(), vy = velocity.getYComponent();
        if (!(Math.hypot(vx, vy) >= MIN_LEAD_SPEED)) return realGoal;
        Pose p = robotPose.get();
        double x = realGoal.getX(), y = realGoal.getY();
        for (int i = 0; i < 3; i++) {
            double distance = Math.hypot(x - p.getX() - vx * LATENCY_SECONDS,
                    y - p.getY() - vy * LATENCY_SECONDS);
            double time = Math.max(0, FLIGHT_TIME_SECONDS + FLIGHT_TIME_PER_INCH * distance)
                    + LATENCY_SECONDS;
            x = realGoal.getX() - vx * time;
            y = realGoal.getY() - vy * time;
        }
        return new Pose(x, y);
    }
    public double getDistance() {
        Pose p = robotPose.get();
        Pose g = leadGoal(realGoal(p));
        return Math.hypot(g.getX() - p.getX(), g.getY() - p.getY());
    }
    public double getLeftTargetAngle() { return targetAngle; }
    @Deprecated public double getLeftEncoderVoltage() { return Double.NaN; }
    @Deprecated public double getRightEncoderVoltage() { return Double.NaN; }
    public double getLeftCommandedAngle() { return commandedAngle; }
    public double getLeftAngle() { return commandedAngle; }
    public double getLeftPower() { return leftServo.getPosition(); }
    public double getLeftSpeed() { return 0; }
    public double getLeftTargetSpeed() { return 0; }
    public double getLeftTrackingError() { return targetAngle - commandedAngle; }
    public boolean isLeftTargetReachable() { return targetReachable; }
    public boolean isLeftControlTripped() { return false; }
    public boolean isPausedForDrive() { return false; }
    public String getLeftFaultReason() { return ""; }
    public void setContinuousTracking(boolean enabled) { }
    public void setPositionHoldTolerance(double stop, double restart) { }
    public void setFullRotation(boolean enabled) { }
    public void setPowerRampPerSecond(double rate) { }
    public void setPowerRampPerSecond(double rate, double brakeRate) { }
    public void setTravelLimits(double clockwise, double counterclockwise) {
        clockwiseLimit = Math.max(0, clockwise);
        counterclockwiseLimit = Math.max(0, counterclockwise);
    }
    private double clockwiseLimit() {
        return Double.isNaN(clockwiseLimit) ? LEFT_MAX_CLOCKWISE_DEGREES : Math.min(clockwiseLimit, LEFT_MAX_CLOCKWISE_DEGREES);
    }
    private double counterclockwiseLimit() {
        return Double.isNaN(counterclockwiseLimit) ? LEFT_MAX_COUNTERCLOCKWISE_DEGREES : Math.min(counterclockwiseLimit, LEFT_MAX_COUNTERCLOCKWISE_DEGREES);
    }
    public double getRightTargetAngle() { return 0; }
    public double getRightAngle() { return 0; }
    public static Pose calculateTurretPosition(Pose p, double forward, double left) {
        double h = p.getHeading();
        return new Pose(p.getX() + forward * Math.cos(h) - left * Math.sin(h),
                p.getY() + forward * Math.sin(h) + left * Math.cos(h), h);
    }
    public double calculateAngleToGoal(Pose p) {
        return Math.toDegrees(Math.atan2(goal.getY() - p.getY(), goal.getX() - p.getX()));
    }
    public static double normalizeDegrees(double angle) {
        double value = (angle + 180) % 360;
        if (value < 0) value += 360;
        return value - 180;
    }

    private double wrapIntoTravel(double target, double min, double max) {
        double best = Double.NaN;
        for (int turns = -1; turns <= 1; turns++) {
            double candidate = target + 360 * turns;
            if (candidate < min || candidate > max) continue;
            if (Double.isNaN(best)
                    || Math.abs(candidate - commandedAngle) < Math.abs(best - commandedAngle))
                best = candidate;
        }
        if (!Double.isNaN(best)) return best;

        boolean onMaxSide = commandedAngle >= (min + max) / 2;
        double currentEnd = onMaxSide ? max : min;
        double otherEnd = onMaxSide ? min : max;
        double currentError = Math.abs(normalizeDegrees(target - currentEnd));
        double otherError = Math.abs(normalizeDegrees(target - otherEnd));
        return currentError - otherError > 2 * WRAP_HYSTERESIS_DEGREES ? otherEnd : currentEnd;
    }

    public void setManualPower(double left, double right) {
        state = TurretStates.MANUAL;
        manualSpeed = Range.clip(left / Math.max(0.001, MANUAL_MAX_POWER), -1, 1)
                * MANUAL_SPEED_DEGREES_PER_SECOND;
        settledSinceNanos = 0;
    }
    public void setManualAngles(double left, double right) {
        state = TurretStates.MANUAL;
        manualSpeed = Double.NaN;
        targetAngle = left;
        settledSinceNanos = 0;
    }
    public void resumeTracking() { set(TurretStates.ODOM_TRACKING); }
    public void stow() { set(TurretStates.IDLE); }

    @Override public void run() {
        long now = System.nanoTime();
        double dt = lastRunNanos == 0 ? 0 : Math.min((now - lastRunNanos) / 1e9, 0.1);
        lastRunNanos = now;
        if (state != TurretStates.ODOM_TRACKING) lastSnapshot = null;
        if (state == TurretStates.IDLE) {
            setLight(false);
            return;
        }
        if (state == TurretStates.ODOM_TRACKING) {
            Pose robot = robotPose.get();
            goal = leadGoal(realGoal(robot));
            double relative = calculateAngleToGoal(calculateTurretPosition(
                    robot, LEFT_OFFSET_X, LEFT_OFFSET_Y)) - Math.toDegrees(robot.getHeading());
            targetAngle = normalizeDegrees((LEFT_AIM_REVERSED ? -relative : relative)
                    + LEFT_AIM_TRIM_DEGREES);
        } else if (Double.isFinite(manualSpeed)) {
            targetAngle = commandedAngle + manualSpeed * dt;
        }
        if (!Double.isFinite(targetAngle) || !Double.isFinite(SERVO_TRAVEL_DEGREES)
                || SERVO_TRAVEL_DEGREES <= 0 || !Double.isFinite(SERVO_FORWARD_POSITION)) {
            targetReachable = false;
            settledSinceNanos = 0;
            return;
        }
        double min = Math.max(-clockwiseLimit(), LEFT_SERVO_REVERSED
                ? (SERVO_FORWARD_POSITION - (1 - SERVO_END_MARGIN)) * SERVO_TRAVEL_DEGREES
                : (SERVO_END_MARGIN - SERVO_FORWARD_POSITION) * SERVO_TRAVEL_DEGREES);
        double max = Math.min(counterclockwiseLimit(), LEFT_SERVO_REVERSED
                ? (SERVO_FORWARD_POSITION - SERVO_END_MARGIN) * SERVO_TRAVEL_DEGREES
                : (1 - SERVO_END_MARGIN - SERVO_FORWARD_POSITION) * SERVO_TRAVEL_DEGREES);
        double wanted = state == TurretStates.ODOM_TRACKING
                ? wrapIntoTravel(targetAngle, min, max) : targetAngle;
        if (state == TurretStates.ODOM_TRACKING) recordFlip(wanted);
        targetReachable = wanted >= min && wanted <= max
                && Math.abs(normalizeDegrees(wanted - targetAngle)) < 1e-6;
        double desiredAngle = Range.clip(wanted, min, max);
        double step = Math.max(0, MAX_COMMAND_SPEED_DEGREES_PER_SECOND) * dt;
        commandedAngle += Range.clip(desiredAngle - commandedAngle, -step, step);
        if (Math.abs(desiredAngle - commandedAngle) > READY_ANGLE_TOLERANCE_DEGREES)
            settledSinceNanos = 0;
        double position = SERVO_FORWARD_POSITION
                + (LEFT_SERVO_REVERSED ? -1 : 1) * commandedAngle / SERVO_TRAVEL_DEGREES;
        leftServo.setPosition(Range.clip(position, SERVO_END_MARGIN, 1 - SERVO_END_MARGIN));
        setLight(state == TurretStates.ODOM_TRACKING && targetReachable);
        if (state == TurretStates.ODOM_TRACKING && targetReachable
                && Math.abs(desiredAngle - commandedAngle) <= READY_ANGLE_TOLERANCE_DEGREES) {
            if (settledSinceNanos == 0) settledSinceNanos = now;
        } else settledSinceNanos = 0;
    }
    private void recordFlip(double wanted) {
        Pose p = robotPose.get();
        String snapshot = String.format(Locale.US,
                "%s aim(%.0f, %.0f) bot(%.1f, %.1f, %.0f deg) target %.0f turret %.0f",
                Common.isRed ? "RED" : "BLUE", goal.getX(), goal.getY(), p.getX(), p.getY(),
                Math.toDegrees(p.getHeading()), targetAngle, wanted);
        if (lastSnapshot != null && (Math.abs(normalizeDegrees(targetAngle - lastTarget)) > 45
                || Math.abs(wanted - lastWanted) > 90)) {
            flipCount++;
            flipBefore = lastSnapshot;
            flipAfter = snapshot;
        }
        lastSnapshot = snapshot;
        lastTarget = targetAngle;
        lastWanted = wanted;
    }
    private void setLight(boolean inRange) {
        if (light != null) light.setPosition(inRange ? LIGHT_GREEN : LIGHT_RED);
    }
    public boolean isReadyToShoot() {
        return state == TurretStates.ODOM_TRACKING && targetReachable && settledSinceNanos != 0
                && (System.nanoTime() - settledSinceNanos) / 1e9 >= SERVO_SETTLE_TIME_SECONDS;
    }
    @Override public void printTelemetry() {
        if (Common.dashTelemetry == null) return;
        Common.dashTelemetry.addData("Turret", "LEFT POSITIONAL SERVO; right disabled");
        Common.dashTelemetry.addData("State / alliance", "%s / %s", state, Common.isRed ? "RED" : "BLUE");
        Common.dashTelemetry.addData("Target / commanded estimate", "%.1f / %.1f deg", targetAngle, commandedAngle);
        Common.dashTelemetry.addData("Flips recorded", flipCount);
        Common.dashTelemetry.addData("Flip before", flipBefore);
        Common.dashTelemetry.addData("Flip after", flipAfter);
        Common.dashTelemetry.addData("Aim point", "%.1f, %.1f", goal.getX(), goal.getY());
        Common.dashTelemetry.addData("Servo position", "%.3f", leftServo.getPosition());
        Common.dashTelemetry.addData("Reachable / ready", "%s / %s", targetReachable, isReadyToShoot());
    }
}