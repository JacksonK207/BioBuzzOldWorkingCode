/*package org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.FlyWheel;

@TeleOp(name = "KpTuner", group = "OpMode")

public class kP_Tuner extends OpMode {
    FlyWheel flyWheel = new FlyWheel();

    public double kV = 0.000162;
    public double kS = 0.07;
    public double kP = 0.01002;
    public double goalRPM = 2700;

    double [] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementInd = 2;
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
            goalRPM = 2700;
        }
        else if(gamepad1.b){
            goalRPM = 2900;
        }


        double currentStep = increments[incrementInd];

        if(gamepad1.dpadUpWasPressed()){ kP += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kP -= currentStep;}

        double feedForward = (kV * goalRPM) + kS;
        double error = goalRPM - flyWheel.getRPM();
        double feedBack = error * kP;

        flyWheel.setMotorPower(feedForward + feedBack);


        telemetry.addData("Step", "%6f", currentStep);
        telemetry.addData("kV", "%.6f", kP);
        telemetry.addData("Error", error);
        telemetry.addData("RPM", flyWheel.getRPM());
    }


}
*/