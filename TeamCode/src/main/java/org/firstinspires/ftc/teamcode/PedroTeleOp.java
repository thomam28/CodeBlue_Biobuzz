package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class PedroTeleOp extends LinearOpMode {
    private Follower follower;
    private DcMotorEx intake, launcher;
    private CRServo flowerIntakeLeft, flowerIntakeRight, transfer;

    private boolean intakeRunning = false;
    private boolean launcherRunning = false;
    private boolean flowerIntakeRunning = false;

    private static final double COUNTS_PER_MOTOR_REV = 28;
    private double TARGET_WHEEL_RPM = 2660;

    private double getTicksPerSecond(){
        return (TARGET_WHEEL_RPM / 60) * COUNTS_PER_MOTOR_REV;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        //hardware assignment and directions
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flowerIntakeLeft = hardwareMap.get(CRServo.class, "flowerIntakeLeft");
        flowerIntakeRight = hardwareMap.get(CRServo.class, "flowerIntakeRight");
        transfer = hardwareMap.get(CRServo.class, "transfer");

        intake.setDirection(DcMotor.Direction.FORWARD);
        launcher.setDirection(DcMotor.Direction.FORWARD);

        flowerIntakeLeft.setDirection(CRServo.Direction.FORWARD);
        flowerIntakeRight.setDirection(CRServo.Direction.REVERSE);

        //OpMode status on driver station
        telemetry.addData("Status", "Initialized");
        waitForStart();

        if(isStopRequested()) return;

        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();

        telemetry.addData("Status", "Started");
        telemetry.update();

        while(opModeIsActive()) {
            //driving controls
            //left stick moves forward and backward (y-axis), left and right (strafing, x-axis)
            //right stick turns left and right (z-axis)
            DrivePowers powers = ManualDrive.fieldCentric(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, follower.pose().heading());
            ManualDrive.driveOrHold(follower, powers);

            //intake

            if(gamepad1.triangleWasPressed()) {
                intakeRunning = !intakeRunning;
            }

            if(intakeRunning) {
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }

            //launcher
            if(gamepad1.crossWasPressed()) {
                launcherRunning = !launcherRunning;
            }

            if(launcherRunning) {
                launcher.setVelocity(getTicksPerSecond());
            } else {
                launcher.setVelocity(0);
            }

            //adjust launcher rpm
            if(gamepad1.dpadUpWasPressed()) {
                TARGET_WHEEL_RPM += 20;
                launcher.setVelocity(getTicksPerSecond());
            } else if (gamepad1.dpadDownWasPressed()) {
                TARGET_WHEEL_RPM -= 20;
                launcher.setVelocity(getTicksPerSecond());
            }

            //flower intake
            if(gamepad1.circleWasPressed()) {
                flowerIntakeRunning = !flowerIntakeRunning;
            }

            if(flowerIntakeRunning) {
                flowerIntakeLeft.setPower(1);
                flowerIntakeRight.setPower(1);
            } else {
                flowerIntakeLeft.setPower(0);
                flowerIntakeRight.setPower(0);
            }

            //transfer and total dispense
            if(gamepad1.left_trigger >= 0.5){
                transfer.setPower(-1);
            } else if (gamepad1.right_trigger >= 0.5) {
                transfer.setPower(1);
                intake.setPower(-1);
            } else {
                transfer.setPower(0);
            }

            //telemetry values
            telemetry.addData("Status", "Running");

            telemetry.addData("Follower Mode: ", follower.mode());
            telemetry.addData("Intake Power: ", intake.getPower());
            telemetry.addData("Launcher Power: ", launcher.getPower());

            telemetry.addData("Target Launcher TPS: ", getTicksPerSecond());
            telemetry.addData("Actual Launcher TPS: ", launcher.getVelocity());

            telemetry.addData("Flower Intake Left Power: ", flowerIntakeLeft.getPower());
            telemetry.addData("Flower Intake Right Power: ", flowerIntakeRight.getPower());
            telemetry.addData("Transfer Power: ", transfer.getPower());

            telemetry.update();
            follower.update();
        }
    }
}