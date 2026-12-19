package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class LightTest extends LinearOpMode {
    private Servo light;

    @Override
    public void runOpMode(){
        light = hardwareMap.get(Servo.class, "light");
        waitForStart();

        while(opModeIsActive()){
            if(gamepad1.cross) light.setPosition(0.277); //red
            if(gamepad1.circle) light.setPosition(0.388); //orange
            if(gamepad1.square) light.setPosition(0.5); //green
            if(gamepad1.triangle) light.setPosition(0.611); //blue
            if(gamepad1.left_bumper) light.setPosition(0); //off
        }
    }
}