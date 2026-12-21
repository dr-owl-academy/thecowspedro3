package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

@TeleOp(name = "Hive Tracker")
public class HiveTracker extends OpMode {

    private Limelight3A limelight;

    @Override
    public void init() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    @Override
    public void loop() {
        LLResult result = limelight.getLatestResult();

        boolean seesBlue = false;

        if (result != null && result.isValid()) {
            for (LLResultTypes.FiducialResult tag
                    : result.getFiducialResults()) {

                int id = tag.getFiducialId();

                if (id >= 38 && id <= 45) {
                    seesBlue = true;
                    break;
                }
            }
        }

        telemetry.addData("Hive", seesBlue ? "UP" : "DOWN");
        telemetry.update();
    }

    @Override
    public void stop() {
        limelight.stop();
    }
}