package org.firstinspires.ftc.teamcode.TeleOp;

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
import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.NectarFlyWheel;
import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.PollenFlyWheel;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "BioBuzzTeleOpRedNectar", group = "OpMode")
public class BioBuzzTeleOpRedTestNectar extends OpMode {

    // Start pose
    public static double START_X = 2, START_Y = 140, START_HEADING_DEG = 0;

    // Relocalize points: the robot CENTER must really be here, at this heading
    public static double RELOC_LEFT_X = 2, RELOC_LEFT_Y = 138, RELOC_LEFT_HEADING_DEG = 0;
    public static double RELOC_RIGHT_X = 138, RELOC_RIGHT_Y = 138, RELOC_RIGHT_HEADING_DEG = 0;

    public static double POLLEN_TARGET_RPM = 5500;
    public static double NECTAR_TARGET_RPM = 6000;
    public static double MAX_LL_STALENESS_MS = 100;

    private final NectarBotTurret turrets = new NectarBotTurret();

    private Follower follower;
    private Limelight3A limelight;
    private DcMotor intake, transfer;
    private Servo nectarHood, pollenHood, flowerMech;

    private boolean launchersOn, intakeOn, flowerOn;
    private boolean lastLB, lastRB, lastB, lastLeft, lastRight;

    private double headingOffset = 0;
    private double lastLLTimestamp = -1;
    private int lastTagId = -1;
    private double ta = 0, tx = 0;

    @Override
    public void init() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        intake = hardwareMap.get(DcMotor.class, "Intake");
        transfer = hardwareMap.get(DcMotor.class, "Transfer");
        nectarHood = hardwareMap.get(Servo.class, "NectarHood");
        pollenHood = hardwareMap.get(Servo.class, "PollenHood");
        flowerMech = hardwareMap.get(Servo.class, "FlowerMech");

        intake.setDirection(DcMotor.Direction.REVERSE);
        transfer.setDirection(DcMotor.Direction.REVERSE);
        transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PollenFlyWheel.init(hardwareMap);
        NectarFlyWheel.init(hardwareMap);
        turrets.init(hardwareMap);
    }

    @Override
    public void start() {
        limelight.start();
    }

    @Override
    public void loop() {
        drive();
        handleToggles();
        runIntake();
        runLaunchersAndServos();
        runTurrets();
        showTelemetry();
    }

    private void drive() {
        double heading = follower.pose().heading();

        // Relocalize once per press, not every loop while held
        boolean left = gamepad2.dpad_left;
        boolean right = gamepad2.dpad_right;

        if (left && !lastLeft) {
            heading = relocalize(RELOC_LEFT_X, RELOC_LEFT_Y, RELOC_LEFT_HEADING_DEG, heading);
        } else if (right && !lastRight) {
            heading = relocalize(RELOC_RIGHT_X, RELOC_RIGHT_Y, RELOC_RIGHT_HEADING_DEG, heading);
        }
        lastLeft = left;
        lastRight = right;

        if (gamepad1.dpad_down) headingOffset = heading;

        double k = gamepad1.left_bumper ? 1.0 / 3 : 1;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * k,
                -gamepad1.left_stick_x * k,
                -gamepad1.right_stick_x * k,
                heading - headingOffset);

        follower.manual(powers);
        follower.update();
    }

    private double relocalize(double x, double y, double headingDeg, double oldHeading) {
        double newHeading = Math.toRadians(headingDeg);
        follower.setPose(new Pose(x, y, newHeading));

        // Keep the driver's field-centric "forward" unchanged
        headingOffset += newHeading - oldHeading;

        turrets.resetVision();
        return newHeading;
    }

    private void handleToggles() {
        if (gamepad2.right_bumper && !lastRB) intakeOn = !intakeOn;
        if (gamepad2.left_bumper && !lastLB) launchersOn = !launchersOn;
        if (gamepad1.b && !lastB) flowerOn = !flowerOn;

        lastRB = gamepad2.right_bumper;
        lastLB = gamepad2.left_bumper;
        lastB = gamepad1.b;
    }

    private void runIntake() {
        if (gamepad2.dpad_down) {
            intake.setPower(-1);
            transfer.setPower(0);
        } else if (gamepad2.dpad_up) {
            intake.setPower(1);
            transfer.setPower(1);
        } else {
            intake.setPower(intakeOn ? 1 : 0);
            transfer.setPower(intakeOn ? 1 : 0);
        }
    }

    private void runLaunchersAndServos() {
        if (launchersOn) {
            PollenFlyWheel.setMotorRPM(POLLEN_TARGET_RPM);
            NectarFlyWheel.setMotorRPM(NECTAR_TARGET_RPM);
        } else {
            PollenFlyWheel.stopMotors();
            NectarFlyWheel.stopMotors();
        }

        double hood = gamepad2.y ? 0.7 : 0.3;
        nectarHood.setPosition(hood);
        pollenHood.setPosition(hood);
        flowerMech.setPosition(flowerOn ? 0.265 : 0.6);
    }

    private boolean readLimelight() {
        ta = 0;
        tx = 0;

        LLResult res = limelight.getLatestResult();
        if (res == null || !res.isValid() || res.getStaleness() >= MAX_LL_STALENESS_MS) {
            return false;
        }

        LLResultTypes.FiducialResult best = null;

        for (LLResultTypes.FiducialResult tag : res.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id != 31 && id != 32 && id != 35 && id != 36) continue;

            // Stay on the same tag while visible, so the aim doesn't hop between tags
            if (id == lastTagId) {
                best = tag;
                break;
            }
            if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
        }

        if (best == null) return false;

        lastTagId = best.getFiducialId();
        ta = best.getTargetArea();
        tx = best.getTargetXDegrees();

        if (res.getTimestamp() == lastLLTimestamp) return false;
        lastLLTimestamp = res.getTimestamp();
        return true;
    }

    private void runTurrets() {
        boolean newTagFrame = readLimelight();

        if (gamepad2.a) {
            turrets.center();
        } else {
            Pose pose = follower.pose();
            turrets.update(pose.x(), pose.y(), pose.heading(), newTagFrame, tx);
        }
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        double headingDeg = Math.IEEEremainder(Math.toDegrees(pose.heading()), 360);

        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg", pose.x(), pose.y(), headingDeg);
        telemetry.addData("Target cell", "x %.1f  y %.1f", turrets.goalX, turrets.goalY);
        telemetry.addData("Nectar turret", "%.1f deg", turrets.nectarAngle);
        telemetry.addData("Pollen turret", "%.1f deg", turrets.pollenAngle);
        telemetry.addData("Turret Control", gamepad2.a ? "CENTERED" : "AUTO AIM");
        telemetry.addData("Vision", "%s  tag %d  tx %.2f  bias %.2f",
                turrets.tagLocked ? "LOCKED" : "odometry",
                lastTagId, turrets.lastTx, turrets.visionBias);
        telemetry.addData("Goal distance", "%.1f in", turrets.distanceToGoal);
        telemetry.addData("Launchers", launchersOn ? "ON" : "OFF");
        telemetry.addData("Pollen RPM", "%.0f / %.0f (%.1f ticks/s)",
                PollenFlyWheel.getRPM(), POLLEN_TARGET_RPM, PollenFlyWheel.getTicksPerSec());
        telemetry.addData("Nectar RPM", "%.0f / %.0f (%.1f ticks/s)",
                NectarFlyWheel.getRPM(), NECTAR_TARGET_RPM, NectarFlyWheel.getTicksPerSec());
        telemetry.addData("Limelight TA", ta);
        telemetry.update();
    }

    @Override
    public void stop() {
        PollenFlyWheel.stopMotors();
        NectarFlyWheel.stopMotors();
        intake.setPower(0);
        transfer.setPower(0);
        limelight.stop();
    }
}