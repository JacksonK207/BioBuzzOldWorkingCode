/*package org.firstinspires.ftc.teamcode.TeleOp;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.TeleOp.TurretRed;

@TeleOp(name = "TurretTuning", group = "OpMode")

public class TurretTuning  extends OpMode {
    private TurretRed Turret = new TurretRed();
    public Limelight3A limelight;
    double [] StepSize = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int StepIndex = 2;

    @Override
    public void init()
    {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");



        Turret.init(hardwareMap);
        
        telemetry.addLine("Init Complete");
    }

    public void start()
    {
        Turret.resetTimer();
        limelight.start();
        telemetry.addLine("Starting...");
    }

    @Override
    public void loop() {
        if (limelight == null)
            telemetry.addLine("LimeLight Object NULL in init");

        LLResult result = limelight.getLatestResult();
        if (result != null) {
            double tx = result.getTx();
            double ta = result.getTa();
       //     telemetry.addData("tx", tx);
       //     telemetry.addData("ta", ta);
            //LLCameraLogic
            if (Turret == null)
                telemetry.addLine("turret null");
            Turret.update(tx,0);

            if (gamepad1.bWasPressed()) {
                StepIndex = (StepIndex + 1) % StepSize.length;
            }

            if (gamepad1.dpadLeftWasPressed()) {
                Turret.setkP(Turret.getkP() - StepSize[StepIndex]);
            }
            if (gamepad1.dpadRightWasPressed()) {
                Turret.setkP(Turret.getkP() + StepSize[StepIndex]);
            }

            if (gamepad1.dpadDownWasPressed()) {
                Turret.setkD(Turret.getkD() - StepSize[StepIndex]);
            }
            if (gamepad1.dpadUpWasPressed()) {
                Turret.setkD(Turret.getkD() + StepSize[StepIndex]);

                telemetry.addLine("---------------------------");
                telemetry.addData("Tuning P", "%.5f(D-Pad L/R)", Turret.getkP());
                telemetry.addData("Tuning D", "%.5f(D-Pad U/D)", Turret.getkD());
                telemetry.addData("Step Size", "%.5f(B Button)", StepSize[StepIndex]);


                telemetry.addLine("LLDetected");
        } else {
          //  telemetry.addLine("LLNoDetected");
        }



        }
    }
}

*/
