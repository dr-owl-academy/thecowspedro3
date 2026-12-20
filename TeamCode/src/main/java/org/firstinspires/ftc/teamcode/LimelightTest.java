package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Limelight Test", group = "The Cows")
public class LimelightTest extends OpMode {

    private Limelight3A limelight;

    @Override
    public void init() {
        limelight = hardwareMap.get(
                Limelight3A.class, "limelight");

        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Limelight initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            telemetry.addLine("No target detected");
            telemetry.update();
            return;
        }

        if (result.getStaleness() > 200) {
            telemetry.addLine("Stale camera data");
            telemetry.update();
            return;
        }

        telemetry.addData("Status", "Target detected");
        telemetry.addData("Pipeline", result.getPipelineIndex());
        telemetry.addData("Staleness", result.getStaleness());

        for (LLResultTypes.FiducialResult tag :
                result.getFiducialResults()) {

            int id = tag.getFiducialId();

            telemetry.addLine("----------------");

            telemetry.addData("Tag ID", id);
            telemetry.addData("Horizontal Angle",
                    "%.2f", tag.getTargetXDegrees());

            telemetry.addData("Vertical Angle",
                    "%.2f", tag.getTargetYDegrees());

            Pose3D pose = tag.getTargetPoseCameraSpace();

            if (pose == null) {
                telemetry.addLine("No 3D pose");
                continue;
            }

            Position p = pose.getPosition()
                    .toUnit(DistanceUnit.MM);

            double distance = Math.sqrt(
                    p.x * p.x +
                    p.y * p.y +
                    p.z * p.z);

            telemetry.addData("X (mm)", "%.1f", p.x);
            telemetry.addData("Y (mm)", "%.1f", p.y);
            telemetry.addData("Z (mm)", "%.1f", p.z);

            telemetry.addData("Distance (mm)",
                    "%.1f", distance);

            telemetry.addData("Yaw", "%.2f",
                    pose.getOrientation()
                            .getYaw(AngleUnit.DEGREES));

            telemetry.addData("Pitch", "%.2f",
                    pose.getOrientation()
                            .getPitch(AngleUnit.DEGREES));

            telemetry.addData("Roll", "%.2f",
                    pose.getOrientation()
                            .getRoll(AngleUnit.DEGREES));
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }
}