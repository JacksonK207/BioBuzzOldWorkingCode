package org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass;


import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;


public class FlyWheel {
    private static DcMotorEx Launcher;


    //kS overcome friction
    //kV Over shoot/undershoot target rpm = close as possible
    //kP reduce time it takes to get to goal rpm: Undershooting = kP is too low, Overshooting = kP is too high  EX: Oscillation means kP is too high
    public static void init(HardwareMap hwMap){
        Launcher = hwMap.get(DcMotorEx.class, "Launcher");
        //  Launch2 = hwMap.get(DcMotorEx.class, "Launch2");
        Launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //  Launch2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        //  Launch2.setDirection(DcMotor.Direction.REVERSE);
    }


    public static void setMotorPower(double power){
        Launcher.setPower(power);
    }
    public static void stopMotors(){
        Launcher.setPower(0);
    }


    public static void setMotorRPM(double targetRPM){
        TelemetryPacket packet = new TelemetryPacket();
        //Call Every Loop
        double error = targetRPM - getRPM();
        double kS = 0.07;
        double kV = 0.000162;
        double ff = (kV * targetRPM) + kS;
        double kP = 0.00702;
        double fb = error * kP;
        double power = ff + fb;
        setMotorPower(power);


        packet.put("targetRPM", targetRPM);
        packet.put("currentRMP", getRPM());
        packet.put("error", error);
        packet.put("power", power);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }


    public static double getTicksPerSec(){
        return Launcher.getVelocity();
    }


    public static double getRPM(){
        double encoderCPM = 28;
        return ((getTicksPerSec()/ encoderCPM) * 60);
    }


}

