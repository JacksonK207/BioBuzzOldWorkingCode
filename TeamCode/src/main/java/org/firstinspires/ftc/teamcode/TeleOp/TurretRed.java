/*
package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

@Config
public class TurretRed {

    // Tuning
    public static double kP = 0.018;
    public static double kD = 0.003;
    public static double kFF = 0.0006;
    public static double kS = 0.015;

    // Aiming
    public static double TRIM = 0;
    public static double SIDE = 0;
    public static double HIVE_AXIS = 90;

    public static double LIMIT = 150;
    public static double MAX_POWER = 0.9;
    public static double MANUAL_POWER = 0.5;
    public static boolean BEAM_ACTIVE_LOW = false;

    private static final double TICKS_PER_DEG =
            145.1 * (76.0 / 36.0) / 360.0;

    // Actual BIOBUZZ AprilTag positions
    private static final double[] TAG_X = {
            -6.5, -2.75, 2.75, 6.5
    };

    // Telemetry
    public boolean beamOn, tracking, seesTag, newTag, atLimit;
    public int tagID = -1;
    public double error, camError, headingRate, power;
    public double target, speed, delayMs;

    private DcMotorEx turret;
    private DigitalChannel beam;

    private double zero = 0;
    private double fieldAngle = Double.NaN;
    private double lastHeading = Double.NaN;
    private double lastTime = 0;
    private double lastStamp = -1;

    // Perspective-corrected slope
    private double tanPerInch = 0;

    // Camera frame history
    private final double[] times = new double[100];
    private final double[] aims = new double[100];

    private int next = 0;
    private int saved = 0;

    public void init(HardwareMap hw) {

        turret = hw.get(DcMotorEx.class, "Turret");
        beam = hw.get(DigitalChannel.class, "DistanceSensor");

        beam.setMode(DigitalChannel.Mode.INPUT);

        turret.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        turret.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        turret.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        zero = 0;
        reset();
    }

    public double angle() {
        return turret.getCurrentPosition()
                / TICKS_PER_DEG - zero;
    }

    public void resetEncoder() {
        zero = turret.getCurrentPosition()
                / TICKS_PER_DEG;
        reset();
    }

    public void update(LLResult res, double heading) {

        checkBeam();

        double current = angle();

        speed = turret.getVelocity() / TICKS_PER_DEG;

        double now = System.nanoTime() / 1e9;
        double dt = now - lastTime;
        lastTime = now;

        // Robot turning speed
        if (!Double.isNaN(lastHeading)
                && dt > 0.001 && dt < 0.1) {

            double rate =
                    Math.IEEEremainder(
                            heading - lastHeading, 360) / dt;

            headingRate += 0.4 * (rate - headingRate);
        }

        lastHeading = heading;

        remember(now, current + heading);

        // Hold current direction until a target is found
        if (Double.isNaN(fieldAngle)) {
            fieldAngle = current + heading;
        }

        tracking = true;
        newTag = false;

        // Limelight targeting
        if (res == null || !res.isValid()) {

            seesTag = false;

        } else if (res.getTimestamp() != lastStamp) {

            lastStamp = res.getTimestamp();

            delayMs = res.getCaptureLatency()
                    + res.getTargetingLatency()
                    + res.getStaleness();

            double seen = goalAngle(
                    res,
                    aimAt(now - delayMs / 1000));

            seesTag = !Double.isNaN(seen);

            if (seesTag) {

                newTag = true;

                camError = Math.IEEEremainder(
                        seen - fieldAngle, 360);

                // Smooth camera updates
                fieldAngle +=
                        (Math.abs(camError) > 5 ? 0.7 : 0.25)
                                * camError;
            }
        }

        // Required turret direction
        target = Range.clip(
                Math.IEEEremainder(
                        fieldAngle - heading, 360),
                -LIMIT, LIMIT);

        atLimit = Math.abs(target) >= LIMIT;

        error = target - current;

        double wantedSpeed = atLimit ? 0 : -headingRate;

        double p = kP * error
                + kFF * wantedSpeed
                - kD * (speed - wantedSpeed)
                + kS * Range.clip(error / 2, -1, 1);

        drive(Range.clip(p, -MAX_POWER, MAX_POWER));
    }

    // Calculate the center of the BIOBUZZ hive
    private double goalAngle(LLResult res, double aim) {

        // Find the highest visible cell
        FiducialResult top = null;

        for (FiducialResult tag : res.getFiducialResults()) {

            int id = tag.getFiducialId();

            if (id < 30 || id > 37) continue;

            if (top == null
                    || tag.getTargetYDegrees()
                    > top.getTargetYDegrees()) {

                top = tag;
            }
        }

        if (top == null) return Double.NaN;

        tagID = top.getFiducialId();

        int cell = (tagID - 30) / 4;

        // Perspective-corrected center calculation
        double n = 0;
        double sx = 0;
        double sy = 0;
        double sxx = 0;
        double sxy = 0;

        for (FiducialResult tag : res.getFiducialResults()) {

            int id = tag.getFiducialId();

            if (id < 30 || id > 37
                    || (id - 30) / 4 != cell) {
                continue;
            }

            double x = TAG_X[(id - 30) % 4];

            // Convert camera angle to perspective coordinate
            double y = Math.tan(
                    Math.toRadians(tag.getTargetXDegrees()));

            n++;

            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
        }

        if (n == 0) return Double.NaN;

        // Calculate slope using visible tags
        double spread = sxx - sx * sx / n;

        if (spread > 1) {

            double newSlope =
                    (sxy - sx * sy / n) / spread;

            // Smooth slope changes
            tanPerInch +=
                    0.2 * (newSlope - tanPerInch);
        }

        // Estimate camera angle to the cluster center
        double middle =
                (sy - tanPerInch * sx) / n;

        middle = Math.toDegrees(Math.atan(middle));

        double angle = aim - middle;

        double into = HIVE_AXIS + (cell == 0 ? 180 : 0);

        return angle + TRIM
                + SIDE * Math.sin(
                Math.toRadians(angle - into));
    }

    private void remember(double time, double aim) {

        times[next] = time;
        aims[next] = aim;

        next = (next + 1) % times.length;

        if (saved < times.length) saved++;
    }

    private double aimAt(double time) {

        int i = next;

        for (int n = 0; n < saved; n++) {

            i = (i + times.length - 1) % times.length;

            if (times[i] <= time) break;
        }

        return aims[i];
    }

    public void manual(double dir) {

        checkBeam();

        drive(dir * MANUAL_POWER);

        reset();
    }

    public void freeze() {

        checkBeam();

        drive(0);

        lastHeading = Double.NaN;
        headingRate = 0;
        saved = 0;
    }

    public void stop() {
        manual(0);
    }

    private void checkBeam() {

        boolean on = beam.getState() != BEAM_ACTIVE_LOW;

        if (on && !beamOn) {

            double raw =
                    turret.getCurrentPosition()
                            / TICKS_PER_DEG;

            if (!Double.isNaN(fieldAngle)) {
                fieldAngle -= raw - zero;
            }

            zero = raw;
            saved = 0;
        }

        beamOn = on;
    }

    private void drive(double p) {

        double a = angle();

        if ((a >= LIMIT && p > 0)
                || (a <= -LIMIT && p < 0)) {
            p = 0;
        }

        power = p;

        turret.setPower(p);
    }

    private void reset() {

        fieldAngle = Double.NaN;
        lastHeading = Double.NaN;
        headingRate = 0;

        saved = 0;

        error = 0;
        camError = 0;

        tagID = -1;
        tanPerInch = 0;

        tracking = false;
        seesTag = false;
        newTag = false;
        atLimit = false;
    }
}
*/