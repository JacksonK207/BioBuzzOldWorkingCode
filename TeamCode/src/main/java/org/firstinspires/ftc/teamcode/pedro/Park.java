/*package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.FlyWheel;
import org.firstinspires.ftc.teamcode.TeleOp.TurretBlue;

@Autonomous(name = "Park", group = "Autonomous")
public class Park extends LinearOpMode {

    private final TurretBlue Turret = new TurretBlue();

    private Limelight3A limelight;

    private DcMotor FL, FR, BL, BR;
    private DcMotor Intake, Transfer;

    private Servo Hood, FlowerMech;

    private Follower follower;

    private FlyWheel FlyWheel = new FlyWheel();

    private double targetRPM = 0;

    private boolean turretOn = true;

    // True while launching: holds the turret still
    private boolean shooting = false;


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose gardenPre = poseFactory.of(8.409, 135.301, 0);
    private final Pose park = poseFactory.of(12.4357, 117.166, 0);



    // =========================================
    // PATH TIMEOUT
    // =========================================

    private Command followTimeout(Path path, double timeoutMs) {
        return race(follow(follower, path), waitMs(timeoutMs));
    }

    // =========================================
    // AUTONOMOUS ROUTINE
    // =========================================

    public Command autoRoutine() {

        return sequential(

                // Start at SHOOT 1

                follow(follower, park())
        );
    }

    // =========================================
    // RUN OP MODE
    // =========================================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        // Robot starts at SHOOT 1
        follower.setPose(gardenPre);
        follower.update();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();

        Turret.init(hardwareMap);
        FlyWheel.init(hardwareMap);

        FL = hardwareMap.get(DcMotor.class, "FL");
        FR = hardwareMap.get(DcMotor.class, "FR");
        BL = hardwareMap.get(DcMotor.class, "BL");
        BR = hardwareMap.get(DcMotor.class, "BR");

        Intake = hardwareMap.get(DcMotor.class, "Intake");
        Transfer = hardwareMap.get(DcMotor.class, "Transfer");

        Hood = hardwareMap.get(Servo.class, "Hood");
        FlowerMech = hardwareMap.get(Servo.class, "FlowerMech");

        FL.setDirection(DcMotor.Direction.REVERSE);
        FR.setDirection(DcMotor.Direction.FORWARD);
        BL.setDirection(DcMotor.Direction.REVERSE);
        BR.setDirection(DcMotor.Direction.FORWARD);

        Intake.setDirection(DcMotor.Direction.REVERSE);
        Transfer.setDirection(DcMotor.Direction.REVERSE);
        Hood.setDirection(Servo.Direction.REVERSE);

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();

            Scheduler.execute();

            // FLYWHEEL
            if (targetRPM > 0) {
                FlyWheel.setMotorRPM(targetRPM);
            } else {
                FlyWheel.stopMotors();
            }

            // TURRET
            double headingDeg =
                    Math.toDegrees(follower.pose().heading());

            LLResult res = limelight.getLatestResult();

            if (shooting) {
                Turret.freeze();
            } else if (turretOn) {
                Turret.update(res, headingDeg);
            } else {
                Turret.stop();
            }

            // TELEMETRY
            telemetry.addData("Turret Status",
                    shooting ? "FROZEN" : turretOn ? "AUTO ON" : "DISABLED");

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", headingDeg);

            telemetry.addData("Turret angle", Turret.angle());
            telemetry.addData("Beam", Turret.beamOn);

            telemetry.addData("Flywheel RPM", FlyWheel.getRPM());

            if (follower.currentPath() != null) {

                telemetry.addData("Current path distance remaining",
                        follower.distanceToEndpoint());

                telemetry.addData("Path number",
                        follower.pathIndex());
            }

            telemetry.update();
        }

        // SAFETY SHUTDOWN
        FlyWheel.stopMotors();

        Intake.setPower(0);
        Transfer.setPower(0);

        Turret.stop();
        limelight.stop();
    }

    // =========================================
    // PATH 1: SHOOT 1 -> POINT 1
    // =========================================

    public Path park() {
        return Paths.line(gardenPre, park).constant(park);
    }
}*/