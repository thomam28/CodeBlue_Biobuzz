package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp
public class BasicTeleOpMode extends LinearOpMode {
    private DcMotor FLW, FRW, BLW, BRW;
    private DcMotorEx intake, launcher;
    private CRServo flowerIntakeLeft, flowerIntakeRight, transfer;
    private boolean intakeRunning = false;
    private boolean launcherRunning = false;
    private boolean flowerIntakeRunning = false;

    static final double COUNTS_PER_MOTOR_REV = 28;
    static final double EXTERNAL_GEAR_REDUCTION = 1;
    static final double TARGET_WHEEL_RPM = 1200;
    static final double TARGET_MOTOR_RPM = TARGET_WHEEL_RPM * EXTERNAL_GEAR_REDUCTION;
    static final double ticksPerSecond = (TARGET_MOTOR_RPM / 60) * COUNTS_PER_MOTOR_REV;

    @Override
    public void runOpMode() throws InterruptedException {
        FLW = hardwareMap.get(DcMotor.class, "FLW");
        FRW = hardwareMap.get(DcMotor.class, "FRW");
        BLW = hardwareMap.get(DcMotor.class, "BLW");
        BRW = hardwareMap.get(DcMotor.class, "BRW");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flowerIntakeLeft = hardwareMap.get(CRServo.class, "flowerIntakeLeft");
        flowerIntakeRight = hardwareMap.get(CRServo.class, "flowerIntakeRight");
        transfer = hardwareMap.get(CRServo.class, "transfer");

        FLW.setDirection(DcMotorSimple.Direction.FORWARD);
        BLW.setDirection(DcMotorSimple.Direction.FORWARD);
        FRW.setDirection(DcMotorSimple.Direction.REVERSE);
        BRW.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);

        //flower intake directions
        flowerIntakeLeft.setDirection(CRServo.Direction.FORWARD);
        flowerIntakeRight.setDirection(CRServo.Direction.REVERSE);

        waitForStart();
        while (opModeIsActive()) {
            double y = gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;

            if(Math.abs(y) >= 0.4) {
                FLW.setPower(y);
                FRW.setPower(y);
                BLW.setPower(y);
                BRW.setPower(y);
                telemetry.addData("Y axis value: ", y);
            } else if (Math.abs(x) >= 0.4) {
                FLW.setPower(-x);
                FRW.setPower(x);
                BLW.setPower(-x);
                BRW.setPower(x);
                telemetry.addData("x axis value: ", x);
            } else {
                FLW.setPower(0);
                FRW.setPower(0);
                BLW.setPower(0);
                BRW.setPower(0);
            }

            //make strafing with bumper controls
            //add code here

            //pollen intake
            if(intakeRunning) {
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }

            //normal intake
            if(gamepad1.triangleWasPressed()) {
                intakeRunning = !intakeRunning;
            }

            //flower intake
            //add code for turning off and on

            //launcher
            if(gamepad1.crossWasPressed()) {
                launcherRunning = !launcherRunning;
            }

            //read comments for flower intake
            if(gamepad1.dpad_up){
                flowerIntakeRunning = true;
            }

            if(gamepad1.dpad_down){
                flowerIntakeRunning = false;
            }

            /*FIXME: this is for when the flower intake servos are replaced
            flowerIntakeRight - control hub servo port 4
            flowerIntakeLeft - expansion hub servo port 0
            */

            if(flowerIntakeRunning){
                flowerIntakeRight.setPower(1);
                flowerIntakeLeft.setPower(1);
            } else {
                flowerIntakeRight.setPower(0);
                flowerIntakeLeft.setPower(0);
            }

            if(launcherRunning) {
                launcher.setPower(0.2);
                launcher.setVelocity(ticksPerSecond);
            } else {
                launcher.setPower(0);
                launcher.setVelocity(0);
            }

            if(gamepad1.left_trigger >= 0.5) {
                transfer.setPower(-1);
            } else {
                transfer.setPower(0);
            }

            if(gamepad1.right_trigger >= 0.5) {
                transfer.setPower(1);
            } else {
                transfer.setPower(0);
            }

            telemetry.addData("Status", "Initialized");

            //printing out all power values for debugging
            telemetry.addData("FLW Power: ", FLW.getPower());
            telemetry.addData("FRW Power: ", FRW.getPower());
            telemetry.addData("BLW Power", BLW.getPower());
            telemetry.addData("BRW Power", BRW.getPower());

            telemetry.addData("Intake Power", intake.getPower());
            telemetry.addData("Launcher Power", launcher.getPower());

            telemetry.addData("Flower Intake Left Power", flowerIntakeLeft.getPower());
            telemetry.addData("Flower Intake Right Power", flowerIntakeRight.getPower());
            telemetry.addData("Transfer Power", transfer.getPower());

            telemetry.update();
        }
    }
}