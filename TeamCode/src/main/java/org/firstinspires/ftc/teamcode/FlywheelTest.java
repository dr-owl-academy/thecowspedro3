package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Flywheel Test")
public class FlywheelTest extends OpMode {

    private DcMotorEx flywheelMotor;

    private double power = 0.2;
    private boolean running = false;

    private boolean lastUp = false;
    private boolean lastDown = false;

    private final double TICKS_PER_REV = 28.0;

    @Override
    public void init() {
        flywheelMotor = hardwareMap.get(
                DcMotorEx.class, "pollenShooter");

        flywheelMotor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheelMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        flywheelMotor.setPower(0);
    }

    @Override
    public void loop() {

        // Start and stop flywheel
        if (gamepad1.a) {
            running = true;
        }

        if (gamepad1.b) {
            running = false;
        }

        // Increase power
        if (gamepad1.dpad_up && !lastUp) {
            power += 0.10;
        }

        // Decrease power
        if (gamepad1.dpad_down && !lastDown) {
            power -= 0.10;
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        // Limit motor power
        if (power > 1.0) {
            power = 1.0;
        }

        if (power < 0.0) {
            power = 0.0;
        }

        // Apply motor power
        if (running) {
            flywheelMotor.setPower(power);
        } else {
            flywheelMotor.setPower(0);
        }

        // Calculate RPM
        double velocity = flywheelMotor.getVelocity();
        double rpm = Math.abs(velocity) * 60 / TICKS_PER_REV;

        // Telemetry
        telemetry.addData("Running", running);
        telemetry.addData("Target Power", "%.0f%%", power * 100);
        telemetry.addData("Actual Power", flywheelMotor.getPower());
        telemetry.addData("RPM", "%.1f", rpm);
        telemetry.addData("Ticks/sec", velocity);
        telemetry.addData("Encoder", flywheelMotor.getCurrentPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        flywheelMotor.setPower(0);
    }
}