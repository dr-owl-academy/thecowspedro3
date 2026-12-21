package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
//wasaup
@TeleOp(name = "Turret Center")
public class setTurret extends OpMode {
    private Servo turretTurner;

    @Override
    public void init() {
        turretTurner = hardwareMap.get(Servo.class, "turretTurner");
    }

    @Override
    public void loop() {
        turretTurner.setPosition(0.5);
    }
}