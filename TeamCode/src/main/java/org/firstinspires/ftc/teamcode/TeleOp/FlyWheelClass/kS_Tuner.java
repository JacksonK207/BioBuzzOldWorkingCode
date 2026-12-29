/*package org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOp.FlyWheelClass.FlyWheel;

@TeleOp(name = "KsTuner", group = "OpMode")

public class kS_Tuner extends OpMode {

    FlyWheel flyWheel = new FlyWheel();

    public double kS = 0.07;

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

        double currentStep = increments[incrementInd];

        if(gamepad1.dpadUpWasPressed()){ kS += currentStep;}
        if(gamepad1.dpadDownWasPressed()){ kS -= currentStep;}


        flyWheel.setMotorPower(kS);

        telemetry.addData("Step", "%6f", currentStep);
        telemetry.addData("kS", "%.6f", kS);
        telemetry.addData("RPM", flyWheel.getRPM());
        telemetry.addData("Ticks Per Sec", flyWheel.getTicksPerSec());
    }


}
*/