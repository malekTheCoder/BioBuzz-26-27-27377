package org.firstinspires.ftc.teamcode.BioBuzz.Subsystems;
import static org.firstinspires.ftc.teamcode.BioBuzz.Subsystems.Common.robot;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
@Config
public class Shooter {
    private MotorEx nectarShooter;
    private MotorEx pollenShooter;
    // Tune these in FTC Dashboard
    public static double kP = 18; // tune
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 12.2;



    // Raw power mode bookkeeping, so we only write to the hub when something changes.
    private boolean rawPower = false;
    private double lastRawPower = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        nectarShooter = new MotorEx(hardwareMap, "nectarShooter", Motor.GoBILDA.BARE);
        pollenShooter = new MotorEx(hardwareMap, "pollenShooter", Motor.GoBILDA.BARE);

        nectarShooter.motor.setDirection(DcMotorSimple.Direction.FORWARD);
        if (pollenShooter != null) pollenShooter.motor.setDirection(DcMotorSimple.Direction.REVERSE);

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

    // Called from TeleOp every loop so dashboard changes apply live
    public void updatePIDF() {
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
// raw distance 150 1550
    //raw distance 145  1500
    // raw distance 160  1550
    //raw dist 133  1605
    // Distance -> flywheel velocity (ticks/sec). Keep sorted by distance, smallest first.
    // Distance is whatever RobotActions.getDistanceToGoal() returns (the raw number).
    // These numbers are placeholders. Replace them with your own measured points.
private static final double[] SHOT_DIST = { 125,  130, 145,  150,  160 };
    private static final double[] SHOT_VELO = {1605, 1602, 1500, 1555, 1585 };
    // Interpolates between the table points so speed changes smoothly with distance.
    public static double getVelocityForDistance(double d) {
        if (d <= SHOT_DIST[0]) return SHOT_VELO[0];
        for (int i = 1; i < SHOT_DIST.length; i++) {
            if (d <= SHOT_DIST[i]) {
                double t = (d - SHOT_DIST[i - 1]) / (SHOT_DIST[i] - SHOT_DIST[i - 1]);
                return SHOT_VELO[i - 1] + t * (SHOT_VELO[i] - SHOT_VELO[i - 1]);
            }
        }
        return SHOT_VELO[SHOT_VELO.length - 1];
    }

    public static double [][] SHOT_SPOTS = {
            {57.5, 9.3, 1535},

            {55.5, 8.5, 1530},
            {53.5, 19, 1515},

            {41.7, 11.8, 1565},
            {72, 11, 1555},
            {24.2, 12.8, 1570},
            {41.4, 19, 1495},
//bootoom
            {55.5, 135.5, 1510},
            {41.7, 132.2, 1545},
            {72, 133, 1530},
            {26.5, 136.0, 1545},
            {41, 125.5, 1480},
            {93.5, 135, 1540},
            {62, 129, 1500},


    };

    public static double getClosestVelocity() {
        Pose pose = robot.drivetrain.getPose();
        double x = pose.getX();
        double y = pose.getY();

        double bestDistance = Double.MAX_VALUE;
        double bestVelocity = 0;

        for (double[] spot : SHOT_SPOTS) {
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