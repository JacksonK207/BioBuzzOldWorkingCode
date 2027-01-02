package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@Config
public class NectarBotTurret {

    // Goal cells (Pedro coordinates)
    public static double CELL_LOW_X = 59.6, CELL_LOW_Y = 62.6;
    public static double CELL_HIGH_X = 59.6, CELL_HIGH_Y = 81.4;
    public static double MIDLINE_Y = 72;
    public static double SWITCH_BAND = 3;
    public static boolean AIM_OTHER_HALF = false;

    // Turret position forward (+) / back (-) of robot center, inches
    public static double NECTAR_OFFSET = 2;
    public static double POLLEN_OFFSET = -2;

    // Gearing: CHECK THESE AGAINST THE REAL TOOTH COUNTS
    public static double STAGE1_DRIVER = 96, STAGE1_DRIVEN = 24;
    public static double NECTAR_DRIVER = 27, NECTAR_DRIVEN = 93;
    public static double POLLEN_DRIVER = 24, POLLEN_DRIVEN = 78;

    // Servo
    public static double SERVO_CENTER = 0.5;
    public static double SERVO_DIR = 1;
    public static double SERVO_RANGE_DEG = 355; // MEASURE: servo travel from position 0 to 1
    public static double SERVO_MARGIN = 0.02;
    public static double SERVO_DEADBAND = 0.001; // ignore tiny command changes

    // Travel limits
    public static double MAX_ANGLE = 170;       // wire-safe turret angle, each side
    public static double FLIP_HYSTERESIS = 10;  // stops flip-flopping behind the robot

    public static double NECTAR_ZERO_DEG = 0, POLLEN_ZERO_DEG = 0;
    public static double NECTAR_TRIM = 0, POLLEN_TRIM = 0;

    // Vision correction
    public static double VISION_KP = 0.15;
    public static double VISION_SIGN = -1;
    public static double VISION_DEADBAND = 1.0;
    public static double VISION_MAX_STEP = 2;   // max correction change per camera frame
    public static double TX_OFFSET_DEG = 0;
    public static double MAX_BIAS = 20;
    public static double NECTAR_BIAS_SCALE = 1;
    public static double LOCK_HOLD_SEC = 0.3;
    public static double FLIP_DETECT_DEG = 25;  // a jump this big means the turret is slewing
    public static double SETTLE_SEC = 0.5;      // ignore the camera while it slews

    public static double MAX_SLEW_DEG_PER_SEC = 360; // turret speed limit, cuts current spikes

    // Read by telemetry
    public double nectarCommand = 0, pollenCommand = 0;
    public double goalX = CELL_HIGH_X, goalY = CELL_HIGH_Y;
    public double nectarAngle = 0, pollenAngle = 0;
    public double distanceToGoal = 0;
    public double visionBias = 0;
    public double lastTx = 0;
    public boolean tagLocked = false;

    private ServoImplEx nectar, pollen;
    private boolean robotOnHighHalf = true;
    private double lastTagTime = -100;
    private double settleUntil = 0;
    private double nectarPos = -1, pollenPos = -1;
    private double lastLoopTime = 0;

    public void init(HardwareMap hw) {
        nectar = hw.get(ServoImplEx.class, "NectarTurret");
        pollen = hw.get(ServoImplEx.class, "PollenTurret");

        // Default is 600-2400 us, which does not give full servo travel
        nectar.setPwmRange(new PwmControl.PwmRange(500, 2500));
        pollen.setPwmRange(new PwmControl.PwmRange(500, 2500));

        center();
    }

    public void center() {
        nectarPos = SERVO_CENTER;
        pollenPos = SERVO_CENTER;
        nectar.setPosition(nectarPos);
        pollen.setPosition(pollenPos);
        nectarAngle = 0;
        pollenAngle = 0;
        nectarCommand = 0;
        pollenCommand = 0;
        settleUntil = now() + SETTLE_SEC;
    }

    public void resetVision() {
        visionBias = 0;
        lastTagTime = -100;
        settleUntil = now() + SETTLE_SEC;
    }

    public void update(double x, double y, double heading,
                       boolean newTagFrame, double txDeg) {
        selectGoal(y);

        if (newTagFrame) {
            lastTagTime = now();
            lastTx = txDeg;
            correctFromVision(txDeg);
        }
        tagLocked = now() - lastTagTime < LOCK_HOLD_SEC;

        double oldPollen = pollenAngle;

        nectarAngle = aim(x, y, heading, NECTAR_OFFSET, NECTAR_ZERO_DEG,
                NECTAR_TRIM + visionBias * NECTAR_BIAS_SCALE,
                limit(NECTAR_DRIVER, NECTAR_DRIVEN), nectarAngle);

        pollenAngle = aim(x, y, heading, POLLEN_OFFSET, POLLEN_ZERO_DEG,
                POLLEN_TRIM + visionBias,
                limit(POLLEN_DRIVER, POLLEN_DRIVEN), pollenAngle);

        if (Math.abs(pollenAngle - oldPollen) > FLIP_DETECT_DEG) {
            settleUntil = now() + SETTLE_SEC;
        }

        distanceToGoal = Math.hypot(
                goalX - (x + NECTAR_OFFSET * Math.cos(heading)),
                goalY - (y + NECTAR_OFFSET * Math.sin(heading)));

        double time = now();
        double step = MAX_SLEW_DEG_PER_SEC * Math.min(time - lastLoopTime, 0.05);
        lastLoopTime = time;

        nectarCommand += clip(nectarAngle - nectarCommand, -step, step);
        pollenCommand += clip(pollenAngle - pollenCommand, -step, step);

        double n = toServo(nectarCommand, NECTAR_DRIVER, NECTAR_DRIVEN);
        double p = toServo(pollenCommand, POLLEN_DRIVER, POLLEN_DRIVEN);

        if (Math.abs(n - nectarPos) > SERVO_DEADBAND) {
            nectarPos = n;
            nectar.setPosition(n);
        }
        if (Math.abs(p - pollenPos) > SERVO_DEADBAND) {
            pollenPos = p;
            pollen.setPosition(p);
        }
    }

    private void selectGoal(double y) {
        boolean wasHigh = robotOnHighHalf;

        if (y > MIDLINE_Y + SWITCH_BAND) robotOnHighHalf = true;
        else if (y < MIDLINE_Y - SWITCH_BAND) robotOnHighHalf = false;

        boolean aimHigh = robotOnHighHalf != AIM_OTHER_HALF;
        goalX = aimHigh ? CELL_HIGH_X : CELL_LOW_X;
        goalY = aimHigh ? CELL_HIGH_Y : CELL_LOW_Y;

        if (wasHigh != robotOnHighHalf) resetVision();
    }

    private void correctFromVision(double txDeg) {
        if (now() < settleUntil) return;
        if (Math.abs(pollenAngle - pollenCommand) > 5) return; // camera still moving

        // Don't wind up the correction while the turret is stuck at a limit
        if (Math.abs(pollenAngle) >= limit(POLLEN_DRIVER, POLLEN_DRIVEN) - 0.5) return;

        double err = txDeg - TX_OFFSET_DEG;
        if (Math.abs(err) <= VISION_DEADBAND) return;

        double step = clip(VISION_SIGN * VISION_KP * err, -VISION_MAX_STEP, VISION_MAX_STEP);
        visionBias = clip(visionBias + step, -MAX_BIAS, MAX_BIAS);
    }

    private double aim(double x, double y, double heading, double offset,
                       double zeroDeg, double correction, double limit, double last) {
        double tx = x + offset * Math.cos(heading);
        double ty = y + offset * Math.sin(heading);

        double rel = Math.toDegrees(Math.atan2(goalY - ty, goalX - tx) - heading)
                - zeroDeg + correction;

        // Equivalent angle closest to where the turret already is
        double near = last + Math.IEEEremainder(rel - last, 360);
        if (Math.abs(near) <= limit) return near;

        // Past a limit: only swing around once the other side is clearly reachable
        double other = near - 360 * Math.signum(near);
        if (Math.abs(other) <= limit - FLIP_HYSTERESIS) return other;

        return clip(near, -limit, limit);
    }

    private double ratio(double driver, double driven) {
        return (STAGE1_DRIVER / STAGE1_DRIVEN) * (driver / driven);
    }

    private double limit(double driver, double driven) {
        double mech = (SERVO_RANGE_DEG / 2.0) * (1 - SERVO_MARGIN) * ratio(driver, driven);
        return Math.min(MAX_ANGLE, mech);
    }

    private double toServo(double turretAngle, double driver, double driven) {
        double servoDeg = turretAngle / ratio(driver, driven);
        return clip(SERVO_CENTER + SERVO_DIR * servoDeg / SERVO_RANGE_DEG, 0, 1);
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }

    private static double clip(double v, double min, double max) {
        return Math.max(min, Math.min(max, v));
    }
}