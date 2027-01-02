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
@TeleOp(name = "BioBuzzTeleOpRed", group = "OpMode")
public class BioBuzzTeleOpRed extends OpMode {

    private final TurretRed Turret = new TurretRed();
    private final FlyWheel FlyWheel = new FlyWheel();

    private Follower follower;
    private Limelight3A limelight;

    private DcMotor Intake, Transfer;
    private Servo Hood, FlowerMech;

    private boolean autoMode = false;
    private boolean lastA = false;

    private boolean intakeOn = false;
    private boolean launcherOn = false;
    private boolean lastRB = false;
    private boolean lastLB = false;

    private boolean flowerOn = false;
    private boolean lastB = false;

    private double headingOffset = 0;

    // Your two calibration points: { ta, rpm }, close then far
    private static final double[][] SHOTS = {
            {0.0045, 2700},
            {0.0018, 2950},
    };
    public static double RPM_RAMP_RATE = 1600;

    private double currentRPM = 0;
    private double lastRPMTime = 0;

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
    }

    @Override
    public void start() {
        limelight.start();
    }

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
    public void loop() {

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

        double heading = Math.IEEEremainder(
                Math.toDegrees(follower.pose().heading()), 360);

        // ===== TOGGLES =====
        if (gamepad2.right_bumper && !lastRB) intakeOn = !intakeOn;
        if (gamepad2.left_bumper && !lastLB) launcherOn = !launcherOn;
        if (gamepad2.a && !lastA) autoMode = !autoMode;
        if (gamepad1.b && !lastB) flowerOn = !flowerOn;

        lastRB = gamepad2.right_bumper;
        lastLB = gamepad2.left_bumper;
        lastA = gamepad2.a;
        lastB = gamepad1.b;

        // ===== LIMELIGHT (for flywheel) =====
        LLResult res = limelight.getLatestResult();
        double ta = 0;

        if (res != null && res.isValid()) {
            for (LLResultTypes.FiducialResult tag : res.getFiducialResults()) {
                int id = tag.getFiducialId();
                if (id == 31 || id == 32 || id == 35 || id == 36) {
                    ta = Math.max(ta, tag.getTargetArea());
                }
            }
        }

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

        // ===== TURRET =====
        if (gamepad2.x) Turret.resetEncoder();

        if (gamepad2.y) {
            Turret.freeze();
        } else if (gamepad2.dpad_left) {
            Turret.manual(1);
        } else if (gamepad2.dpad_right) {
            Turret.manual(-1);
        } else if (autoMode) {
            Turret.update(res, heading);
        } else {
            Turret.stop();
        }

        // ===== TELEMETRY =====
        telemetry.addData("Mode", "%s | tag %d %s",
                autoMode ? "AUTO" : "MANUAL",
                Turret.tagID,
                Turret.seesTag ? "SEEN" : "not seen");

        telemetry.addData("Heading", "%.1f deg", heading);
        telemetry.addData("Error", "%.1f deg", Turret.error);
        telemetry.addData("Camera off", "%.1f deg", Turret.camError);
        telemetry.addData("Angle / Target", "%.1f / %.1f", Turret.angle(), Turret.target);
        telemetry.addData("Turret speed", "%.0f deg/s", Turret.speed);
        telemetry.addData("Robot turning", "%.0f deg/s", Turret.headingRate);
        telemetry.addData("Power", "%.3f", Turret.power);
        telemetry.addData("Camera delay", "%.0f ms", Turret.delayMs);
        telemetry.addData("Limit / Beam", "%b / %b", Turret.atLimit, Turret.beamOn);

        telemetry.addData("VALUES", "kP %.4f kD %.4f kFF %.5f kS %.3f",
                TurretRed.kP, TurretRed.kD, TurretRed.kFF, TurretRed.kS);

        telemetry.addData("Flywheel", "%s target %.0f actual %.0f ta %.4f",
                launcherOn ? "ON" : "OFF", rpm, FlyWheel.getRPM(), ta);

        telemetry.update();
    }
}*/