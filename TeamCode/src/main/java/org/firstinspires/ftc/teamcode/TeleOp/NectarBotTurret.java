package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class NectarBotTurret {

    private Servo nectar;   // front turret
    private Servo pollen;   // back turret (Limelight is mounted on this one)

    // RED HIVE CELL POINTS (Pedro field coordinates, inches) - VERIFY WITH FIELD CAD
    public static double CELL_LOW_X = 59.6;
    public static double CELL_LOW_Y = 62.6;
    public static double CELL_HIGH_X = 59.6;
    public static double CELL_HIGH_Y = 81.4;

    public static double MIDLINE_Y = 72;
    public static double SWITCH_BAND = 3;
    public static boolean AIM_OTHER_HALF = false;

    public double goalX = CELL_HIGH_X;
    public double goalY = CELL_HIGH_Y;
    public boolean robotOnHighHalf = true;

    // TURRET LOCATIONS along the robot's forward axis (inches from robot center)
    public static double NECTAR_OFFSET = 2;
    public static double POLLEN_OFFSET = -2;

    // GEARING stage 1 (same for both): servo gear -> intermediate gear
    public static double STAGE1_DRIVER = 96, STAGE1_DRIVEN = 24;
    // GEARING stage 2: intermediate gear -> turret gear
    public static double NECTAR_DRIVER = 25, NECTAR_DRIVEN = 90;
    public static double POLLEN_DRIVER = 22, POLLEN_DRIVEN = 73;

    // SERVO SETTINGS
    public static double SERVO_CENTER = 0.5;    // turret pointing straight along ZERO_DEG
    public static double SERVO_DIR = 1;         // -1 if the turret turns the wrong way
    public static double SERVO_RANGE_DEG = 360; // servo travel for 0..1 (check in Axon Studio)
    public static double SERVO_MARGIN = 0.02;   // stay this fraction away from the servo ends
    public static double MAX_ANGLE = 170;       // turret limit for cables (deg each side)

    // Direction each turret faces at servo center, relative to robot forward (deg)
    public static double NECTAR_ZERO_DEG = 0;
    public static double POLLEN_ZERO_DEG = 0;

    // Fine adjustment per turret (deg)
    public static double NECTAR_TRIM = 0;
    public static double POLLEN_TRIM = 0;

    // Wrap: when the target is unreachable, only switch which limit we park at if the
    // other one is closer by more than this (deg)
    public static double WRAP_HYSTERESIS = 10;

    // LIMELIGHT PRECISION ALIGN (camera is on Pollen)
    public static double VISION_KP = 0.6;       // fraction of tx error corrected per new frame
    public static double VISION_SIGN = -1;      // tx>0 means tag is right of center -> turn clockwise (negative)
    public static double VISION_DEADBAND = 0.2; // deg
    public static double TX_OFFSET_DEG = 0;     // tx value when exactly centered on the hive (tag-to-center offset)
    public static double MAX_BIAS = 20;         // max vision correction (deg)
    public static double NECTAR_BIAS_SCALE = 1; // how much of Pollen's correction Nectar gets
    public static double BIAS_DECAY = 0;        // per loop, 0 = hold the correction when the tag is lost
    public static double LOCK_HOLD_SEC = 0.3;   // "locked" telemetry stays true this long after the last tag frame

    // Telemetry
    public double nectarAngle = 0;
    public double pollenAngle = 0;
    public double distanceToGoal = 0;
    public double visionBias = 0;
    public double lastTx = 0;
    public boolean tagLocked = false;
    private double lastTagTime = -100;

    public void init(HardwareMap hw) {
        nectar = hw.get(Servo.class, "NectarTurret");
        pollen = hw.get(Servo.class, "PollenTurret");
        nectar.setPosition(SERVO_CENTER);
        pollen.setPosition(SERVO_CENTER);
    }

    /**
     * @param newTagFrame true only on a NEW Limelight frame that contains a hive tag
     * @param txDeg       horizontal angle to that tag from the Limelight (on Pollen)
     */
    public void update(double x, double y, double heading, boolean newTagFrame, double txDeg) {
        double now = System.nanoTime() / 1e9;

        // Which half of the field (with dead band)
        boolean wasHigh = robotOnHighHalf;
        if (y > MIDLINE_Y + SWITCH_BAND) robotOnHighHalf = true;
        else if (y < MIDLINE_Y - SWITCH_BAND) robotOnHighHalf = false;

        boolean aimHigh = robotOnHighHalf != AIM_OTHER_HALF;
        goalX = aimHigh ? CELL_HIGH_X : CELL_LOW_X;
        goalY = aimHigh ? CELL_HIGH_Y : CELL_LOW_Y;

        // New hive -> old vision correction no longer applies
        if (wasHigh != robotOnHighHalf) visionBias = 0;

        // Vision: Pollen sees the hive error, that correction is stored and shared with Nectar
        if (newTagFrame) {
            lastTagTime = now;
            lastTx = txDeg;
            double err = txDeg - TX_OFFSET_DEG;
            if (Math.abs(err) > VISION_DEADBAND) {
                visionBias = clip(visionBias + VISION_SIGN * VISION_KP * err, -MAX_BIAS, MAX_BIAS);
            }
        } else {
            visionBias *= (1 - BIAS_DECAY);
        }
        tagLocked = (now - lastTagTime) < LOCK_HOLD_SEC;

        nectarAngle = aim(x, y, heading, NECTAR_OFFSET, NECTAR_ZERO_DEG,
                NECTAR_TRIM + visionBias * NECTAR_BIAS_SCALE,
                limit(NECTAR_DRIVER, NECTAR_DRIVEN), nectarAngle, true);
        pollenAngle = aim(x, y, heading, POLLEN_OFFSET, POLLEN_ZERO_DEG,
                POLLEN_TRIM + visionBias,
                limit(POLLEN_DRIVER, POLLEN_DRIVEN), pollenAngle, false);

        nectar.setPosition(toServo(nectarAngle, NECTAR_DRIVER, NECTAR_DRIVEN));
        pollen.setPosition(toServo(pollenAngle, POLLEN_DRIVER, POLLEN_DRIVEN));
    }

    private double aim(double x, double y, double heading, double offset, double zeroDeg,
                       double correction, double limit, double last, boolean setDistance) {
        double tx = x + offset * Math.cos(heading);
        double ty = y + offset * Math.sin(heading);
        double dx = goalX - tx;
        double dy = goalY - ty;
        if (setDistance) distanceToGoal = Math.hypot(dx, dy);

        // Field angle to target - robot heading - turret mount angle + trim/vision correction
        double rel = Math.toDegrees(Math.atan2(dy, dx) - heading) - zeroDeg + correction;
        rel = Math.IEEEremainder(rel, 360);   // -180..180

        return wrap(rel, limit, last);
    }

    // Pick the equivalent angle (rel, rel+-360) that is inside the limits, closest to where we are.
    // If none fits, park at the nearest limit, sticking with the current side unless the other
    // side is clearly closer (hysteresis), so it can't flip back and forth.
    private double wrap(double rel, double limit, double last) {
        double best = Double.NaN, bestCost = Double.MAX_VALUE;
        for (int k = -1; k <= 1; k++) {
            double c = rel + 360 * k;
            if (Math.abs(c) <= limit) {
                double cost = Math.abs(c - last);
                if (cost < bestCost) { bestCost = cost; best = c; }
            }
        }
        if (!Double.isNaN(best)) return best;

        double dPos = Math.abs(Math.IEEEremainder(rel - limit, 360));
        double dNeg = Math.abs(Math.IEEEremainder(rel + limit, 360));
        if (last != 0 && Math.abs(dPos - dNeg) < WRAP_HYSTERESIS) {
            return Math.signum(last) * limit;
        }
        return dPos <= dNeg ? limit : -limit;
    }

    // Turret degrees per servo degree through both gear stages
    private double ratio(double driver, double driven) {
        return (STAGE1_DRIVER / STAGE1_DRIVEN) * (driver / driven);
    }

    // Turret degrees each side of center that the servo and cable limit allow
    private double limit(double driver, double driven) {
        double mech = (SERVO_RANGE_DEG / 2.0) * (1 - SERVO_MARGIN) * ratio(driver, driven);
        return Math.min(MAX_ANGLE, mech);
    }

    private double toServo(double turretAngle, double driver, double driven) {
        double servoDeg = turretAngle / ratio(driver, driven);
        return clip(SERVO_CENTER + SERVO_DIR * servoDeg / SERVO_RANGE_DEG, 0, 1);
    }

    private double clip(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}