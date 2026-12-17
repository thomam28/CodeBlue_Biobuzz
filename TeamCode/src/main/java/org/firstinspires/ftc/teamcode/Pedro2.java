package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;

//FIXME: This OpMode does not work properly, DO NOT USE
//OpMode made by @Arhan using code from BasicTeleOpMode

@TeleOp
public class Pedro2 extends LinearOpMode {
    private DcMotor FLW, FRW, BLW, BRW;
    private DcMotorEx intake, launcher;
    private CRServo flowerIntakeLeft, flowerIntakeRight, transfer;
    private boolean intakeRunning = false;
    private boolean launcherRunning = false;
    private boolean flowerIntakeRunning = false;
    private Follower follower;

    //the odometry is called pinpointOdometry in the robot configuration
    //if any teleop code needs to use it then refer to that name

    static final double COUNTS_PER_MOTOR_REV = 28;
    static double targetRPM = 3000;

    /*
    extra variables in case external gear reduction changes
    NOTE: when external gear reduction changes, replace the targetRPM...
    ...inside the parentheses with TARGET_MOTOR_RPM
    static final double EXTERNAL_GEAR_REDUCTION = 1;
    static final double TARGET_MOTOR_RPM = targetRPM * EXTERNAL_GEAR_REDUCTION;
     */

    public double toTPS(double rpm){
        return (rpm / 60) * COUNTS_PER_MOTOR_REV;
    }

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

        follower = Constants.create(hardwareMap);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);

        flowerIntakeLeft.setDirection(CRServo.Direction.FORWARD);
        flowerIntakeRight.setDirection(CRServo.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
        waitForStart();
        telemetry.addData("Status", "Started");
        telemetry.update();

        while (opModeIsActive()) {
            follower.manual(-gamepad1.left_stick_y,-gamepad1.left_stick_x,-gamepad1.right_stick_x);

            //strafing
            if(gamepad1.left_bumper){
                FLW.setPower(1);
                FRW.setPower(-1);
                BLW.setPower(-1);
                BRW.setPower(1);
            } else if (gamepad1.right_bumper){
                FLW.setPower(-1);
                FRW.setPower(1);
                BLW.setPower(1);
                BRW.setPower(-1);
            } else {
                FLW.setPower(0);
                FRW.setPower(0);
                BLW.setPower(0);
                BRW.setPower(0);
            }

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

            //launcher
            if(gamepad1.crossWasPressed()) {
                launcherRunning = !launcherRunning;
            }

            //flower intake
            if(gamepad1.dpad_up){
                flowerIntakeRunning = true;
            }

            if(gamepad1.dpad_down){
                flowerIntakeRunning = false;
            }

            if(gamepad1.dpadLeftWasPressed()){
                targetRPM-=20;
            }
            if(gamepad1.dpadUpWasReleased()){
                targetRPM+=20;
            }

            if(flowerIntakeRunning){
                flowerIntakeRight.setPower(1);
                flowerIntakeLeft.setPower(1);
            } else {
                flowerIntakeRight.setPower(0);
                flowerIntakeLeft.setPower(0);
            }

            if(launcherRunning) {
                launcher.setVelocity(toTPS(targetRPM));
            } else {
                launcher.setVelocity(0);
            }

            if(gamepad1.left_trigger >= 0.5) {
                transfer.setPower(-1);
            } else if(gamepad1.right_trigger >= 0.5) {
                transfer.setPower(1);
                intake.setPower(-1);
            } else {
                transfer.setPower(0);
            }

            telemetry.addData("Status", "Running");
            //printing out all power values for debugging
            telemetry.addData("FLW Power: ", FLW.getPower());
            telemetry.addData("FRW Power: ", FRW.getPower());
            telemetry.addData("BLW Power", BLW.getPower());
            telemetry.addData("BRW Power", BRW.getPower());

            telemetry.addData("Intake Power", intake.getPower());
            telemetry.addData("Launcher Power", launcher.getPower());

            telemetry.addData("Target Launcher TPS", toTPS(targetRPM));
            telemetry.addData("Actual Launcher TPS", launcher.getVelocity());

            telemetry.addData("Flower Intake Left Power", flowerIntakeLeft.getPower());
            telemetry.addData("Flower Intake Right Power", flowerIntakeRight.getPower());
            telemetry.addData("Transfer Power", transfer.getPower());

            telemetry.update();
            follower.update();
        }
    }
}