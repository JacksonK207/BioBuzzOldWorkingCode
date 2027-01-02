
package org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class PollenFlyWheel {

    private static DcMotorEx PollenLauncher;

    public static void init(HardwareMap hwMap) {

        PollenLauncher = hwMap.get(
                DcMotorEx.class,
                "PollenLauncher"
        );

        PollenLauncher.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        PollenLauncher.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );
    }

    private static void checkInitialized() {

        if (PollenLauncher == null) {
            throw new IllegalStateException(
                    "PollenLauncher is not initialized. " +
                            "Call FlyWheel.init(hardwareMap) in TeleOp init()."
            );
        }
    }

    public static void setMotorPower(double power) {

        checkInitialized();

        PollenLauncher.setPower(
                Math.max(-1, Math.min(1, power))
        );
    }

    public static void stopMotors() {

        checkInitialized();

        PollenLauncher.setPower(0);
    }

    public static void setMotorRPM(double targetRPM) {

        checkInitialized();

        double currentRPM = getRPM();

        double error = targetRPM - currentRPM;

        double kS = 0.07;
        double kV = 0.000162;
        double kP = 0.00702;

        double ff = (kV * targetRPM) + kS;
        double fb = error * kP;

        double power = ff + fb;

        power = Math.max(0, Math.min(1, power));

        setMotorPower(power);

        TelemetryPacket packet = new TelemetryPacket();

        packet.put("Target RPM", targetRPM);
        packet.put("Current RPM", currentRPM);
        packet.put("Error", error);
        packet.put("Power", power);

        FtcDashboard.getInstance()
                .sendTelemetryPacket(packet);
    }

    public static double getTicksPerSec() {

        checkInitialized();

        return PollenLauncher.getVelocity();
    }

    public static double getRPM() {

        double encoderCPR = 28;

        return (getTicksPerSec() / encoderCPR) * 60;
    }
}