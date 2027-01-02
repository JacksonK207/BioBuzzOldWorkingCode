/*package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.FlyWheel;
import org.firstinspires.ftc.teamcode.TeleOp.TurretBlue;
import org.firstinspires.ftc.teamcode.TeleOp.TurretRed;

@Autonomous(name = "2TipAutoRed", group = "Autonomous")
public class TipAutoRed extends LinearOpMode {

    private final TurretRed Turret = new TurretRed();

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

    // =========================================
    // STARTING POSITION AND POINT 1
    // =========================================

    private final Pose shoot1 = poseFactory.of(55, 6, 180);
    private final Pose point1 = poseFactory.of(52.5001, 17.1754, 180);
    private final Pose gardenPickUpStart = poseFactory.of(52.5001, 17.1754, 180);
    private final Pose gardenPickUp = poseFactory.of(8.5712, 6.1251, 180);
    private final Pose gardenPickUpControl1 = poseFactory.of(43.3444, 3.2414, 0);
    private final Pose shoot2Start = poseFactory.of(8.5712, 6.1251, 180);
    private final Pose shoot2 = poseFactory.of(58.1019, 124.7473, 0);
    private final Pose shoot2Control1 = poseFactory.of(23.1431, 27.7421, 0);
    private final Pose shoot2Control2 = poseFactory.of(27.3931, 103.6697, 0);
    private final Pose shoot2Control3 = poseFactory.of(39.2442, 96.8062, 0);
    private final Pose preFlower1Start = poseFactory.of(58.1019, 124.7473, 0);
    private final Pose preFlower1 = poseFactory.of(47.2493, 116.9982, 90);
    private final Pose flowerPickUp1Start = poseFactory.of(47.2493, 116.9982, 90);
    private final Pose flowerPickUp1 = poseFactory.of(47.1622, 129.4204, 90);
    private final Pose shoot3Start = poseFactory.of(47.1622, 129.4204, 90);
    private final Pose shoot3 = poseFactory.of(58.3134, 124.9419, 0);
    private final Pose shoot3Control1 = poseFactory.of(52.2619, 124.608, 0);
    private final Pose preFlower2Start = poseFactory.of(58.3134, 124.9419, 0);
    private final Pose preFlower2 = poseFactory.of(26.429, 47.0499, 180);
    private final Pose preFlower2Control1 = poseFactory.of(24.2759, 89.008, 0);
    private final Pose flowerPickUp2 = poseFactory.of(12.5857, 46.8223, 180);
    private final Pose shoot4Start = poseFactory.of(12.5857, 46.8223, 180);
    private final Pose shoot4 = poseFactory.of(58.232, 125.7819, 0);
    private final Pose shoot4Control1 = poseFactory.of(24.5418, 61.3693, 0);
    private final Pose shoot4Control2 = poseFactory.of(36.494, 84.5413, 0);
    private final Pose shoot4Control3 = poseFactory.of(24.6953, 81.1605, 0);
    private final Pose park = poseFactory.of(15.584, 95.5715, 0);
    private final Pose parkControl1 = poseFactory.of(31.2556, 82.6226, 0);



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
                instant(() -> turretOn = true),
                instant(() -> Hood.setPosition(.42)),
                instant(() -> targetRPM = 2700),
                instant(() -> Intake.setPower(1)),
                // FIRST MOVEMENT: SHOOT 1 -> POINT 1
                follow(follower, path1()),
                waitMs(500),


                instant(() -> FlowerMech.setPosition(.6)),

                waitMs(100),


                instant(() -> Transfer.setPower(0.75)),

                waitMs(500),

            //    instant(() -> shooting = true),
                instant(() -> Hood.setPosition(.57)),
                waitMs(800),

                // Disable turret while collecting
                instant(() -> turretOn = false),

            //    instant(() -> shooting = false),
                instant(() -> Hood.setPosition(.42)),

                followTimeout(gardenPickUp(), 1000),
                follow(follower, gardenPickUp()),

                waitMs(0),

                follow(follower, shoot2()),

                // Enable turret for shooting
                instant(() -> turretOn = true),

                waitMs(500),

                instant(() -> Hood.setPosition(.57)),
                waitMs(1000),
                instant(() -> Intake.setPower(-1)),


                instant(() -> FlowerMech.setPosition(.265)),
                instant(() -> Hood.setPosition(.42)),

                // Disable turret while collecting
                instant(() -> turretOn = false),
                instant(() -> Intake.setPower(1)),
                follow(follower, preFlower1()),
                followTimeout(flowerPickUp1(), 1000),

                waitMs(1000),

                instant(() -> FlowerMech.setPosition(.6)),

                follow(follower, shoot3()),

                // Enable turret for shooting
                instant(() -> turretOn = true),

                waitMs(500),

                instant(() -> Hood.setPosition(.57)),
                waitMs(1000),

                instant(() -> Hood.setPosition(.42)),

                // Disable turret while collecting
                instant(() -> turretOn = false),
                instant(() -> Intake.setPower(-1)),
                follow(follower, preFlower2()),

                instant(() -> FlowerMech.setPosition(.265)),
                instant(() -> Intake.setPower(1)),
                waitMs(100),

                followTimeout(flowerPickUp2(), 1000),

                waitMs(1000),

                instant(() -> FlowerMech.setPosition(.6)),

                follow(follower, shoot4()),

                // Enable turret for shooting
                instant(() -> turretOn = true),

                waitMs(800),

                instant(() -> Hood.setPosition(.57)),
                waitMs(1000),

                instant(() -> Hood.setPosition(.42)),

                // Disable turret before parking
                instant(() -> turretOn = false),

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
        follower.setPose(shoot1);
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

    public Path path1() {
        return Paths.line(shoot1, point1).linear(shoot1, point1);
    }

    public Path gardenPickUp() {
        return Paths.curve(gardenPickUpStart, gardenPickUpControl1, gardenPickUp).linear(gardenPickUpStart, gardenPickUp)
                .with(foresightConfig.maxPathSpeed.at(0.6));

    }

    public Path shoot2() {
        return Paths.curve(shoot2Start, shoot2Control1, shoot2Control2, shoot2Control3, shoot2).linear(shoot2Start, shoot2);
    }

    public Path preFlower1() {
        return Paths.line(preFlower1Start, preFlower1).linear(preFlower1Start, preFlower1);
    }

    public Path flowerPickUp1() {
        return Paths.line(flowerPickUp1Start, flowerPickUp1).linear(flowerPickUp1Start, flowerPickUp1);
    }

    public Path shoot3() {
        return Paths.curve(shoot3Start, shoot3Control1, shoot3).linear(shoot3Start, shoot3);
    }

    public Path preFlower2() {
        return Paths.curve(preFlower2Start, preFlower2Control1, preFlower2).linear(preFlower2Start, preFlower2);
    }

    public Path flowerPickUp2() {
        return Paths.line(preFlower2, flowerPickUp2).constant(flowerPickUp2);
    }

    public Path shoot4() {
        return Paths.curve(shoot4Start, shoot4Control1, shoot4Control2, shoot4Control3, shoot4).linear(shoot4Start, shoot4);
    }

    public Path park() {
        return Paths.curve(shoot4, parkControl1, park).constant(park);
    }
}*/