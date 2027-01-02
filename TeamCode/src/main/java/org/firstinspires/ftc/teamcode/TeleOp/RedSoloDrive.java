/*
package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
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
@TeleOp(name = "RedSolo", group = "OpMode")
public class RedSoloDrive extends OpMode {

    // ROBOT SYSTEMS
    private final TurretRed Turret = new TurretRed();
    private final FlyWheel FlyWheel = new FlyWheel();

    private Follower follower;
    private Limelight3A limelight;

    private DcMotor Intake, Transfer;
    private Servo Hood, FlowerMech;

    // TOGGLE STATES
    private boolean autoMode = false;
    private boolean intakeOn = false;
    private boolean launcherOn = false;
    private boolean flowerOn = false;

    // BUTTON TRACKING
    private boolean lastRB = false;
    private boolean lastX = false;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastDpadDown = false;

    // DRIVE
    private double headingOffset = 0;

    // =========================================
    // TA TO RPM SETTINGS
    // =========================================

    public static double TA_CLOSE = 0.0045;
    public static double TA_FAR = 0.0018;

    public static double RPM_CLOSE = 2700;
    public static double RPM_FAR = 2900;

    public static double RPM_RAMP_RATE = 800;

    private double currentRPM = 0;
    private double lastRPMTime = 0;

    // =========================================
    // INIT
    // =========================================

    @Override
    public void init() {

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);

        follower = Constants.create(hardwareMap);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Transfer = hardwareMap.get(DcMotor.class, "Transfer");

        Hood = hardwareMap.get(Servo.class, "Hood");
        FlowerMech = hardwareMap.get(Servo.class, "FlowerMech");

        Intake.setDirection(DcMotor.Direction.REVERSE);
        Transfer.setDirection(DcMotor.Direction.REVERSE);
        Hood.setDirection(Servo.Direction.REVERSE);

        Transfer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        Turret.init(hardwareMap);
        FlyWheel.init(hardwareMap);

        telemetry.addLine("BIOBUZZ SOLO RED INITIALIZED");
        telemetry.update();
    }

    @Override
    public void start() {
        limelight.start();
    }

    // =========================================
    // RPM CALCULATION
    // =========================================

    private double calculateRPM(double ta) {

        if (ta >= TA_CLOSE) {
            return RPM_CLOSE;
        }

        if (ta <= TA_FAR) {
            return RPM_FAR;
        }

        double t = (TA_CLOSE - ta) / (TA_CLOSE - TA_FAR);

        return RPM_CLOSE + t * (RPM_FAR - RPM_CLOSE);
    }

    // =========================================
    // RPM SMOOTHING
    // =========================================

    private double smoothRPM(double targetRPM) {

        double now = System.nanoTime() / 1e9;

        if (lastRPMTime == 0) {
            lastRPMTime = now;
            currentRPM = targetRPM;
            return currentRPM;
        }

        double dt = now - lastRPMTime;
        lastRPMTime = now;

        double maxChange = RPM_RAMP_RATE * dt;

        if (targetRPM > currentRPM) {
            currentRPM = Math.min(targetRPM, currentRPM + maxChange);
        } else {
            currentRPM = Math.max(targetRPM, currentRPM - maxChange);
        }

        return currentRPM;
    }

    // =========================================
    // LOOP
    // =========================================

    @Override
    public void loop() {

        // =========================================
        // DRIVE
        // =========================================

        double poseHeading = follower.pose().heading();

        if (gamepad1.dpad_down && !lastDpadDown) {
            headingOffset = poseHeading;
        }

        lastDpadDown = gamepad1.dpad_down;

        double driveSpeed = gamepad1.left_bumper ? 1.0 / 3.0 : 1.0;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * driveSpeed,
                -gamepad1.left_stick_x * driveSpeed,
                -gamepad1.right_stick_x * driveSpeed,
                poseHeading - headingOffset
        );

        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        double heading = Math.IEEEremainder(
                Math.toDegrees(follower.pose().heading()),
                360
        );

        // =========================================
        // LIMELIGHT
        // =========================================

        LLResult res = limelight.getLatestResult();

        double ta = 0;

        if (res != null && res.isValid()) {

            LLResultTypes.FiducialResult biggest = null;

            for (LLResultTypes.FiducialResult tag :
                    res.getFiducialResults()) {

                int id = tag.getFiducialId();

                if (id != 36 && id != 31 &&
                        id != 32 && id != 35) {
                    continue;
                }

                double area = tag.getTargetArea();

                if (area <= 0) {
                    continue;
                }

                if (biggest == null ||
                        area > biggest.getTargetArea()) {
                    biggest = tag;
                }
            }

            if (biggest != null) {
                ta = biggest.getTargetArea();
            }
        }

        // =========================================
        // INTAKE / TRANSFER
        // =========================================

        if (gamepad1.right_bumper && !lastRB) {
            intakeOn = !intakeOn;
        }

        lastRB = gamepad1.right_bumper;

        if (gamepad1.dpad_down) {

            Intake.setPower(-1);
            Transfer.setPower(0);

        } else if (gamepad1.dpad_up) {

            Intake.setPower(1);
            Transfer.setPower(1);

        } else if (intakeOn) {

            Intake.setPower(1);
            Transfer.setPower(1);

        } else {

            Intake.setPower(0);
            Transfer.setPower(0);
        }

        // =========================================
        // FLYWHEEL
        // =========================================

        double targetRPM = ta > 0
                ? calculateRPM(ta)
                : currentRPM > 0 ? currentRPM : RPM_CLOSE;

        double rpm = smoothRPM(targetRPM);

        if (gamepad1.x && !lastX) {
            launcherOn = !launcherOn;
        }

        lastX = gamepad1.x;

        if (launcherOn) {

            FlyWheel.setMotorRPM(rpm);

        } else {

            FlyWheel.stopMotors();

            currentRPM = 0;
            lastRPMTime = 0;
        }

        // =========================================
        // HOOD
        // =========================================

        Hood.setPosition(gamepad1.y ? 0.57 : 0.42);

        // =========================================
        // FLOWER MECHANISM
        // =========================================

        if (gamepad1.b && !lastB) {
            flowerOn = !flowerOn;
        }

        lastB = gamepad1.b;

        FlowerMech.setPosition(flowerOn ? 0.265 : 0.6);

        // =========================================
        // TURRET
        // =========================================

        if (gamepad1.a && !lastA) {
            autoMode = !autoMode;
        }

        lastA = gamepad1.a;

        // Y resets turret encoder
        if (gamepad1.y) {
            Turret.resetEncoder();
        }

        // Triggers control manual turret movement
        if (gamepad1.left_trigger > 0.15) {

            Turret.manual(gamepad1.left_trigger);

        } else if (gamepad1.right_trigger > 0.15) {

            Turret.manual(-gamepad1.right_trigger);

        } else if (autoMode) {

            Turret.update(res, heading);

        } else {

            Turret.stop();
        }

        // =========================================
        // TELEMETRY
        // =========================================

        telemetry.addData("MODE",
                autoMode ? "TURRET AUTO" : "TURRET MANUAL");

        telemetry.addData("DRIVE SPEED",
                gamepad1.left_bumper ? "SLOW" : "NORMAL");

        telemetry.addData("INTAKE",
                intakeOn ? "ON" : "OFF");

        telemetry.addData("INTAKE DIRECTION",
                gamepad1.dpad_down ? "INTAKE REVERSE / TRANSFER STOP" :
                        gamepad1.dpad_up ? "FORWARD" :
                                intakeOn ? "FORWARD" : "STOPPED");

        telemetry.addData("LAUNCHER",
                launcherOn ? "ON" : "OFF");

        telemetry.addData("Limelight TA", "%.6f", ta);
        telemetry.addData("Target RPM", "%.0f", targetRPM);
        telemetry.addData("Smoothed RPM", "%.0f", rpm);
        telemetry.addData("Actual RPM", "%.0f", FlyWheel.getRPM());

        telemetry.addData("TURRET ANGLE", "%.1f", Turret.angle());
        telemetry.addData("TURRET BEAM", Turret.beamOn);
        telemetry.addData("ROBOT HEADING", "%.1f", heading);

        telemetry.addData("LEFT TRIGGER", gamepad1.left_trigger);
        telemetry.addData("RIGHT TRIGGER", gamepad1.right_trigger);

        telemetry.addData("FLOWER MECH",
                flowerOn ? "ON" : "OFF");

        telemetry.update();
    }

    // =========================================
    // STOP
    // =========================================

    @Override
    public void stop() {

        Intake.setPower(0);
        Transfer.setPower(0);

        FlyWheel.stopMotors();

        Turret.stop();

        limelight.stop();
    }
}
*/