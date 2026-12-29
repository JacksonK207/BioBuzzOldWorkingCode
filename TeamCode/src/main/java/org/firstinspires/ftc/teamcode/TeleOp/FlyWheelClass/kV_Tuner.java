//package org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass;
/*
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.FlyWheel;

@TeleOp(name = "KvTuner", group = "OpMode")

public class kV_Tuner extends OpMode {
    FlyWheel flyWheel = new FlyWheel();

    public double kV = 0.000162;
    public double kS = 0.07;
    public double goalRPM = 2700;

    double [] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementInd = 4;
    @Override
    public void init(){
        flyWheel.init(hardwareMap);
    }

    public void loop(){
        if (gamepad1.dpadRightWasPressed() && incrementInd < 4){
            incrementInd++;
        } else if (gamepad1.dpadLeftWasPressed() && incrementInd > 0){
            incrementInd--;
        }

        if(gamepad1.a){
            goalRPM = 2750;
        }
        else if(gamepad1.b){
            goalRPM = 3500;
        }


        double currentStep = increments[incrementInd];

        if(gamepad1.dpadUpWasPressed()){ kV += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kV -= currentStep;}

        double power = (kV * goalRPM) + kS;
        flyWheel.setMotorPower(power);

        telemetry.addData("Step", "%6f", currentStep);
        telemetry.addData("kV", "%.6f", kV);
        telemetry.addData("RPM", flyWheel.getRPM());
        telemetry.addData("Ticks Per Sec", flyWheel.getTicksPerSec());
    }


}
*/