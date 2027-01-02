package org.firstinspires.ftc.teamcode.BioBuzz.Subsystems;
import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
@Config
public class Shooter {
    private MotorEx nectarShooter;
    private MotorEx pollenShooter;
    // Tune these in FTC Dashboard
    public static double kP = 30; // 45 recovered faster in the Dec 27 ball test
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 11.7;

    // kF changes with the battery. Set useVoltageKF to false in Dashboard to tune kF by hand.
    public static boolean useVoltageKF = true;
    // Which one sets kF: true = voltage formula, false = linear regression. Can be switched live.
    public static boolean useKFFormula = true;

    // Linear regression: kF = kFSlope * voltage + kFIntercept
    public static double kFSlope = -0.62313;
    public static double kFIntercept = 18.605;

    // Voltage formula: kF = tunedKF * tunedVoltage / voltage
    // Measure both at the same moment, with the wheel at speed.
    public static double tunedKF = 9.8;
    public static double tunedVoltage = 13.9;
    private final HardwareMap hardwareMap;
    private long lastVoltageCheckMs = 0;



    // Raw power mode bookkeeping, so we only write to the hub when something changes.
    private boolean rawPower = false;
    private double lastRawPower = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
        nectarShooter = new MotorEx(hardwareMap, "nectarShooter", Motor.GoBILDA.BARE);
        pollenShooter = new MotorEx(hardwareMap, "pollenShooter", Motor.GoBILDA.BARE);

        nectarShooter.motor.setDirection(DcMotorSimple.Direction.FORWARD);
        if (pollenShooter != null) pollenShooter.motor.setDirection(DcMotorSimple.Direction.FORWARD);

        nectarShooter.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        pollenShooter.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);


        nectarShooter.resetEncoder();
        pollenShooter.resetEncoder();
// Set velocity PIDF on both motors
        nectarShooter.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        updatePIDF();
    }

    // Called from TeleOp every loop so dashboard changes apply live
    private double lastP = Double.NaN, lastI, lastD, lastF;
    // CHANGE: remembers the PIDF values last sent to the motors.

    // Lowest hub reading, the same way Dashboard shows it. Returns 0 if no hub gives a reading.
    private double getBatteryVoltage() {
        double lowest = Double.MAX_VALUE;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) lowest = Math.min(lowest, voltage);
        }
        return lowest == Double.MAX_VALUE ? 0 : lowest;
    }

    // kF from the linear regression line
    public static double regressionKF(double voltage) {
        return kFSlope * voltage + kFIntercept;
    }

    // kF from the voltage formula: a weaker battery needs a higher kF
    public static double formulaKF(double voltage) {
        return tunedKF * tunedVoltage / voltage;
    }

    // Sets kF from the battery voltage, 4 times a second.
    private void updateVoltageKF() {
        long now = System.currentTimeMillis();
        if (now - lastVoltageCheckMs < 250) return;
        lastVoltageCheckMs = now;

        double voltage = getBatteryVoltage();
        if (voltage < 9 || voltage > 15) return; // bad reading, keep the last kF
        double newKF = useKFFormula ? formulaKF(voltage) : regressionKF(voltage);
        if (Math.abs(newKF - kF) > 0.05) kF = newKF; // ignore tiny battery wiggles
    }

    // Called every loop from Robot.run() so battery and dashboard changes apply live
    public void updatePIDF() {
        if (useVoltageKF) updateVoltageKF();
        if (kP == lastP && kI == lastI && kD == lastD && kF == lastF) return;
        // CHANGE: skips the slow hardware write when nothing changed. It still sends on the
        // first call and whenever you edit kP/kI/kD/kF in Dashboard.
        nectarShooter.motorEx.setPIDFCoefficients(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER,
                new com.qualcomm.robotcore.hardware.PIDFCoefficients(kP, kI, kD, kF)
        );
        pollenShooter.motorEx.setPIDFCoefficients(
                com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_USING_ENCODER,
                new com.qualcomm.robotcore.hardware.PIDFCoefficients(kP, kI, kD, kF)
        );
        // CHANGE: removed the if-check on pollenShooter, and put nectar first then pollen, matching the constructor.
        lastP = kP; lastI = kI; lastD = kD; lastF = kF;
        // CHANGE: records what was just sent.
    }

    // Raw power — used in auto
// Variable velocity — used in TeleOp with distance-based control
    public void setPollenVelocity(double velo) {
        pollenShooter.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.motorEx.setVelocity(velo);
    }
    public void setNectarVelocity(double velo) {
        nectarShooter.motorEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarShooter.motorEx.setVelocity(velo);
    }
    public double getNectarVelocity() {
        return nectarShooter.getVelocity();
    }
    public double getPollenVelocity() {
        return pollenShooter.getVelocity();
    }
    public static double getIdealVelocity(double distance) {
        if (distance < 2.5) {
            return 1300;
        } else if (distance < 4.5) {
            return 1660;
        } else if (distance < 7.5) {
            return 1900;
        } else if (distance < 12.5) {
            return 1900;
        } else {
            return 2100;
        }
    }

    public static double[][] RED_SHOT_SPOTS = {
            {55.5, 8.5, 1550},
            {38.7 , 11, 1525}, // tune all of this
            {27.3, 8.6, 1565},
            {14.2, 15.7, 1585},
            {99.4, 8.5, 1650},
            {13.1, 17.7, 1665},

            {55.5, 132.5, 1565},
            {32,   130.3, 1495},
            {48.3, 118.9, 1430},
            {85,   129.5, 1400},
            {99.4, 132.5, 1575},
            {13.1, 123.3, 1590}
    };

    public static double[][] BLUE_SHOT_SPOTS = {
            {86,    8.5,  1565},
            {109.5, 10.7, 1600},
            {93.2,  22.1, 1530},
            {56.5,  11.5, 1600},
            {42.1,  8.5,  1675},
            {128.4, 17.7, 1690},
            {86,    133,  1565},
            {109.5, 130.8, 1598},
            {93.2,  119.4, 1530},
            {56.5,  130,  1602},
            {42.1,  133,  1675},
            {128.4, 123.8, 1690}
    };

    public static double getClosestVelocity() {
        Pose pose = robot.drivetrain.getPose();
        Pose goal = Common.getGoalForAlliance(Common.isRed, pose.getY() >= Common.FIELD_MIDLINE_Y);
        Pose led = robot.turret.leadGoal(goal);
        double x = pose.getX() + goal.getX() - led.getX();
        double y = pose.getY() + goal.getY() - led.getY();

        double bestDistance = Double.MAX_VALUE;
        double bestVelocity = 0;

        double[][] spots = Common.isRed ? RED_SHOT_SPOTS : BLUE_SHOT_SPOTS;

        for (double[] spot : spots) {
            double distance = Math.hypot(x - spot[0], y - spot[1]);
            if (distance < bestDistance) {
                bestDistance = distance;
                bestVelocity = spot[2];
            }
        }
        return bestVelocity;
    }



//    public static double calcVelocity(double distance) { // d= horizantal distance from goal
//        double theta = Math.toRadians(LAUNCH_ANGLE);
//        double deltaH = GOAL_HEIGHT - LAUNCH_HEIGHT;
//        double cos = Math.cos(theta);
//
//        double denom = 2 * cos * cos * (distance * Math.tan(theta) - deltaH);
//        if (denom <= 0) return -1;                    // too close to reach
//
//        double velo = distance * Math.sqrt(9.81 / denom);    // ball exit speed, m/s
//        double surface = velo / TRANSFER_RATIO;                  // wheel surface speed, m/s
//        double rps = surface / (2 * Math.PI * WHEEL_RADIUS);
//        return rps * TICKS_PER_REV;                   // ticks/sec
//    }
//
//    public void setVelo() {
//        // Fixed-speed velocity controller for now (no turret or pose needed).
//        runAt(POLLEN_TARGET_TPS, NECTAR_TARGET_TPS);
//
//        // Distance-based shooting, commented out for now. Uncomment these lines (and delete the
//        // runAt call above) to bring it back:
//        // double distance = robot.turret.getDistance() * 0.0254;
//        // double ticks = calcVelocity(distance);
//        // if (!Double.isFinite(ticks) || ticks < 0) { stop(); return; }
//        // runAt(Math.max(0, ticks - VELO_OFFSET), Math.max(0, ticks - VELO_OFFSET));
//    }
//
//    // Commands each flywheel and records the SAME numbers atSpeed() checks against.
//    // (Before, the motors got ticks - 1000 but atSpeed compared to ticks, so it could never be true.)
//    private void runAt(double pollenTps, double nectarTps) {
//        rawPower = false; // the velocity setters switch the motors back to RUN_USING_ENCODER
//        pollenTps = Math.max(0, pollenTps);
//        nectarTps = Math.max(0, nectarTps);
//        lastPollenTarget = pollenTps;
//        lastNectarTarget = nectarTps;
//        lastTarget = Math.max(pollenTps, nectarTps); // "controller is running" flag for older code
//        setPollenVelocity(pollenTps);
//        setNectarVelocity(nectarTps);
//    }
//
//    // Raw power for both flywheels (-1..1), no velocity control. Does not touch `enabled`,
//    // so call it only while the velocity controller is off.
//    public void setPower(double power) {
//        power = Math.max(-1, Math.min(1, power));
//        if (rawPower && power == lastRawPower) return; // nothing changed, skip the hub write
//        if (!rawPower) {
//            nectarShooter.motorEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//            pollenShooter.motorEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//            rawPower = true;
//        }
//        lastTarget = lastPollenTarget = lastNectarTarget = -1; // atSpeed() is only meaningful in velocity mode
//        lastRawPower = power;
//        nectarShooter.motorEx.setPower(power);
//        pollenShooter.motorEx.setPower(power);
//    }
//
//
//    public double lastTarget = -1; // to check if its on (higher of the two targets)
//    public double lastPollenTarget = -1, lastNectarTarget = -1; // what each flywheel is commanded
//    public static double SPEED_TOLERANCE_RPM = 100; // can change
//
//    // True when BOTH flywheels are within tolerance of their OWN target.
//    public boolean atSpeed() {
//        if (lastTarget <= 0) return false;
//        double tol = SPEED_TOLERANCE_RPM * TICKS_PER_REV / 60.0;   // RPM → ticks/sec
//        return Math.abs(getNectarVelocity() - lastNectarTarget) <= tol
//                && Math.abs(getPollenVelocity() - lastPollenTarget) <= tol;
//    }
//    public boolean enabled = false;
//
//    public void update() {
//        if (enabled) {
//            updatePIDF();
//            setVelo();
//        }
//    }
//
//    public void stop() {
//        enabled = false;
//        lastTarget = lastPollenTarget = lastNectarTarget = -1;
//        rawPower = true;     // stop() leaves the motors in RUN_WITHOUT_ENCODER at zero power
//        lastRawPower = 0;
//        nectarShooter.motorEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        pollenShooter.motorEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        pollenShooter.set(0);
//        nectarShooter.set(0);
//    }
//
//    // Independent trigger power for the hardware test; no distance calculation.
////    public void setPower(double nectar, double pollen) {
////        enabled = false;
////        lastTarget = -1;
////        nectarShooter.motorEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
////        pollenShooter.motor.setDirection(DcMotorSimple.Direction.FORWARD);
////        nectarShooter.motorEx.setPower(nectar);
////        pollenShooter.motorEx.setPower(nectar);
////    }
}