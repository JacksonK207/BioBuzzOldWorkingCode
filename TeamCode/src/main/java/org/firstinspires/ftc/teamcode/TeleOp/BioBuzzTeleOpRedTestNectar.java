package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.FlyWheel;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp(name = "BioBuzzTeleOpRedNectar", group = "OpMode")
public class BioBuzzTeleOpRedTestNectar extends OpMode {

    private final NectarBotTurret turrets = new NectarBotTurret();
    private final FlyWheel FlyWheel = new FlyWheel();

    private Follower follower;
    private Limelight3A limelight;

    private DcMotor Intake, Transfer;
    private Servo Hood, FlowerMech;

    private boolean intakeOn = false;
    private boolean launcherOn = false;
    private boolean lastRB = false;
    private boolean lastLB = false;

    private boolean flowerOn = false;
    private boolean lastB = false;

    private double headingOffset = 0;

    // Last Limelight frame we used, so each frame only corrects the turrets once
    private double lastLLTimestamp = -1;

    // Ignore Limelight frames older than this (ms)
    public static double MAX_LL_STALENESS_MS = 100;

    // START POSE (Pedro coordinates, heading in degrees)
    public static double START_X = 5;
    public static double START_Y = 140;
    public static double START_HEADING_DEG = 0;

    // RELOCALIZE POINTS (heading in degrees)
    // gamepad2 dpad_left: back of the field - CHECK / TUNE THESE
    public static double RELOC_LEFT_X = 8;
    public static double RELOC_LEFT_Y = 8;
    public static double RELOC_LEFT_HEADING_DEG = 0;

    // gamepad2 dpad_right: 140, 140
    public static double RELOC_RIGHT_X = 140;
    public static double RELOC_RIGHT_Y = 140;
    public static double RELOC_RIGHT_HEADING_DEG = 0;

    // Calibration points: { ta, rpm }, close then far
    private static final double[][] SHOTS = {
            {0.0045, 2700},
            {0.0018, 2950},
    };
    public static double RPM_RAMP_RATE = 1600;

    private double currentRPM = 0;
    private double lastRPMTime = 0;

    private double calculateRPM(double ta) {
        if (ta >= SHOTS[0][0]) return SHOTS[0][1];

        for (int i = 1; i < SHOTS.length; i++) {
            if (ta >= SHOTS[i][0]) {
                double near = distance(SHOTS[i - 1][0]);
                double far = distance(SHOTS[i][0]);
                double t = (distance(ta) - near) / (far - near);
                return SHOTS[i - 1][1] + t * (SHOTS[i][1] - SHOTS[i - 1][1]);
            }
        }
        return SHOTS[SHOTS.length - 1][1];
    }

    // Grows evenly with real distance
    private double distance(double ta) {
        return 1 / Math.sqrt(ta);
    }

    private double smoothRPM(double targetRPM) {
        double now = System.nanoTime() / 1e9;

        if (lastRPMTime == 0) {
            lastRPMTime = now;
            currentRPM = targetRPM;
            return currentRPM;
        }

        double maxChange = RPM_RAMP_RATE * (now - lastRPMTime);
        lastRPMTime = now;

        if (targetRPM > currentRPM) {
            currentRPM = Math.min(targetRPM, currentRPM + maxChange);
        } else {
            currentRPM = Math.max(targetRPM, currentRPM - maxChange);
        }
        return currentRPM;
    }

    @Override
    public void init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Transfer = hardwareMap.get(DcMotor.class, "Transfer");

        Hood = hardwareMap.get(Servo.class, "Hood");
        FlowerMech = hardwareMap.get(Servo.class, "FlowerMech");

        Intake.setDirection(DcMotor.Direction.REVERSE);
        Transfer.setDirection(DcMotor.Direction.REVERSE);
        Hood.setDirection(Servo.Direction.REVERSE);

        Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        turrets.init(hardwareMap);
        FlyWheel.init(hardwareMap);
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {

        // ===== RELOCALIZE =====
        if (gamepad2.dpad_left) {
            follower.setPose(new Pose(RELOC_LEFT_X, RELOC_LEFT_Y,
                    Math.toRadians(RELOC_LEFT_HEADING_DEG)));
            turrets.visionBias = 0;   // pose just changed, old vision correction is stale
        }
        if (gamepad2.dpad_right) {
            follower.setPose(new Pose(RELOC_RIGHT_X, RELOC_RIGHT_Y,
                    Math.toRadians(RELOC_RIGHT_HEADING_DEG)));
            turrets.visionBias = 0;
        }

        // ===== DRIVE =====
        double poseHeading = follower.pose().heading();

        if (gamepad1.dpad_down) headingOffset = poseHeading;

        double k = gamepad1.left_bumper ? 1.0 / 3 : 1;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * k,
                -gamepad1.left_stick_x * k,
                -gamepad1.right_stick_x * k,
                poseHeading - headingOffset
        );

        follower.manual(powers);
        follower.update();

        Pose pose = follower.pose();
        double heading = Math.IEEEremainder(Math.toDegrees(pose.heading()), 360);

        // ===== TOGGLES =====
        if (gamepad2.right_bumper && !lastRB) intakeOn = !intakeOn;
        if (gamepad2.left_bumper && !lastLB) launcherOn = !launcherOn;
        if (gamepad1.b && !lastB) flowerOn = !flowerOn;

        lastRB = gamepad2.right_bumper;
        lastLB = gamepad2.left_bumper;
        lastB = gamepad1.b;

        // ===== INTAKE / TRANSFER =====
        if (gamepad2.dpad_down) {
            Intake.setPower(-1);
            Transfer.setPower(0);
        } else if (gamepad2.dpad_up) {
            Intake.setPower(1);
            Transfer.setPower(1);
        } else {
            Intake.setPower(intakeOn ? 1 : 0);
            Transfer.setPower(gamepad2.y ? 1 : 0);
        }

        // ===== LIMELIGHT (flywheel ta + turret precision align) =====
        LLResult res = limelight.getLatestResult();
        double ta = 0;
        double tx = 0;
        boolean newTagFrame = false;

        if (res != null && res.isValid() && res.getStaleness() < MAX_LL_STALENESS_MS) {
            LLResultTypes.FiducialResult best = null;
            for (LLResultTypes.FiducialResult tag : res.getFiducialResults()) {
                int id = tag.getFiducialId();
                if (id == 31 || id == 32 || id == 35 || id == 36) {
                    if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
                }
            }
            if (best != null) {
                ta = best.getTargetArea();
                tx = best.getTargetXDegrees();

                double ts = res.getTimestamp();
                if (ts != lastLLTimestamp) {   // only correct once per real frame
                    lastLLTimestamp = ts;
                    newTagFrame = true;
                }
            }
        }

        // ===== FLYWHEEL =====
        // Keep the last speed while shooting or when no tag is seen
        double targetRPM = ta > 0 && !gamepad2.y
                ? calculateRPM(ta)
                : currentRPM > 0 ? currentRPM : SHOTS[0][1];

        double rpm = smoothRPM(targetRPM);

        if (launcherOn) {
            FlyWheel.setMotorRPM(rpm);
        } else {
            FlyWheel.stopMotors();
            currentRPM = 0;
            lastRPMTime = 0;
        }

        // ===== HOOD / FLOWER =====
        Hood.setPosition(gamepad2.y ? 0.57 : 0.42);
        FlowerMech.setPosition(flowerOn ? 0.265 : 0.6);

        // ===== TURRETS (Pedro pose, Limelight on Pollen corrects both) =====
        turrets.update(pose.x(), pose.y(), pose.heading(), newTagFrame, tx);

        // ===== TELEMETRY =====
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg", pose.x(), pose.y(), heading);
        telemetry.addData("Target cell", "x %.1f  y %.1f", turrets.goalX, turrets.goalY);
        telemetry.addData("Nectar (front)", "%.1f deg", turrets.nectarAngle);
        telemetry.addData("Pollen (back)", "%.1f deg", turrets.pollenAngle);
        telemetry.addData("Vision", "%s  tx %.2f  bias %.2f deg",
                turrets.tagLocked ? "LOCKED" : "odometry", turrets.lastTx, turrets.visionBias);
        telemetry.addData("Goal distance", "%.1f in", turrets.distanceToGoal);
        telemetry.addData("Flywheel", "%s target %.0f actual %.0f ta %.4f",
                launcherOn ? "ON" : "OFF", rpm, FlyWheel.getRPM(), ta);

        telemetry.update();
    }
}