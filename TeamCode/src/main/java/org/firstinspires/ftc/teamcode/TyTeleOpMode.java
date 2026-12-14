package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Driver (gamepad 1):
 *   Left stick       = drive/strafe
 *   Right stick      = turn
 *   Y / Triangle     = toggle the positional servo
 *
 * Operator (gamepad 2):
 *   Right trigger    = intake in
 *   Left trigger     = intake out
 *   Right bumper     = run shooter
 *   Left bumper      = reverse shooter slowly to clear a jam
 *   A / Cross        = flower intake forward
 *   B / Circle       = flower intake reverse
 *   D-pad up         = transfer forward
 *   D-pad down       = transfer reverse
 */
@TeleOp
public class TyTeleOpMode extends LinearOpMode {

    private DcMotor FLW;
    private DcMotor FRW;
    private DcMotor BLW;
    private DcMotor BRW;

    private DcMotor intake;
    private DcMotor launcher;

    private CRServo flowerIntakeLeft;
    private CRServo flowerIntakeRight;
    private CRServo transfer;

    private boolean servoAtPosition2 = false;
    private boolean previousServoButton = false;

    double launchSpd = 0.50;
    final double launchUnstuckSpd = 0.10;
    final double flowerIntakeSpd = 1.00;
    final double transferSpinSpd = 1.00;
    final double stickDeadZone = 0.10;
    final double intakePower = 1.00;

    @Override
    public void runOpMode() {
        initializeHardware();

        telemetry.addLine("Robot initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            driveRobot();
            runMechanisms();
            updateServo();
            idle();
        }

        stopAllContinuousMotion();
    }

    public void initializeHardware() {
        FLW = hardwareMap.get(DcMotor.class, "FLW");
        FRW = hardwareMap.get(DcMotor.class, "FRW");
        BLW = hardwareMap.get(DcMotor.class, "BLW");
        BRW = hardwareMap.get(DcMotor.class, "BRW");

        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotor.class, "launcher");

        flowerIntakeLeft = hardwareMap.get(CRServo.class, "flowerIntakeLeft");
        flowerIntakeRight = hardwareMap.get(CRServo.class, "flowerIntakeRight");

        transfer = hardwareMap.get(CRServo.class, "transfer");

        // This matches the direction layout in the original program. If the robot
        // drives backward, reverse all four values. If one wheel is wrong, flip only it.
        FLW.setDirection(DcMotorSimple.Direction.FORWARD);
        BLW.setDirection(DcMotorSimple.Direction.FORWARD);
        FRW.setDirection(DcMotorSimple.Direction.REVERSE);
        BRW.setDirection(DcMotorSimple.Direction.REVERSE);

        FLW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FRW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BLW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BRW.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Start every continuously moving device at zero power for safety.
        stopAllContinuousMotion();
    }

    public void driveRobot() {
        // FTC gamepads report stick-forward as a negative Y value, so negate it.
        double axial = applyDeadZone(-gamepad1.left_stick_y);
        double lateral = applyDeadZone(gamepad1.left_stick_x);
        double yaw = applyDeadZone(-gamepad1.right_stick_x);

        // Mecanum mixing allows forward, strafe, and turn at the same time.
        double frontLeftPower = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower = axial - lateral + yaw;
        double backRightPower = axial + lateral - yaw;

        // Normalize all four values together so none exceeds the legal [-1, 1] range.
        double max = Math.max(1.0, Math.abs(frontLeftPower));
        max = Math.max(max, Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        double speedScale = gamepad1.left_trigger_pressed ? 0.35 : 1.0;
        FLW.setPower(speedScale * frontLeftPower / max);
        FRW.setPower(speedScale * frontRightPower / max);
        BLW.setPower(speedScale * backLeftPower / max);
        BRW.setPower(speedScale * backRightPower / max);
    }

    public void runMechanisms() {
        if (gamepad1.right_bumper) {
            intake.setPower(intakePower);
            flowerIntakeLeft.setPower(flowerIntakeSpd);
            flowerIntakeRight.setPower(-flowerIntakeSpd);
        } else if (gamepad1.left_bumper) {
            intake.setPower(-intakePower);
            flowerIntakeLeft.setPower(-flowerIntakeSpd);
            flowerIntakeRight.setPower(flowerIntakeSpd);
        } else {
            intake.setPower(0.0);
            flowerIntakeLeft.setPower(0.0);
            flowerIntakeRight.setPower(0.0);
        }

        if (gamepad1.right_trigger_pressed) {
            launcher.setPower(launchSpd);
        } else if (gamepad1.left_trigger_pressed) {
            launcher.setPower(-launchUnstuckSpd);
        } else {
            launcher.setPower(0.0);
        }

        if (gamepad1.aWasPressed()) {
            transfer.setPower(-transferSpinSpd);
        } else if (gamepad1.yWasPressed()) {
            transfer.setPower(transferSpinSpd);
        } else if (gamepad1.bWasPressed()) {
            transfer.setPower(0.0);
        }

//        if (gamepad1.dpad_up) {
//            launchSpd += 0.01;
//            telemetry.addData("Launcher speed:", "%.2f", launcher.getPower());
//        } else if (gamepad1.dpad_down) {
//            launchSpd -= 0.01;
//            telemetry.addData("Launcher speed:", "%.2f", launcher.getPower());
//        }
    }

    public void updateServo() {
        // Y is Triangle on a PlayStation controller. Edge detection makes one press
        // produce exactly one toggle, even when the loop runs many times per second.
        boolean servoButton = gamepad1.y;
        if (servoButton && !previousServoButton) {
            servoAtPosition2 = !servoAtPosition2;
        }
        previousServoButton = servoButton;
    }

    public double applyDeadZone(double value) {
        return Math.abs(value) > stickDeadZone ? value : 0.0;
    }

    public void stopAllContinuousMotion() {
        if (FLW != null) FLW.setPower(0.0);
        if (FRW != null) FRW.setPower(0.0);
        if (BLW != null) BLW.setPower(0.0);
        if (BRW != null) BRW.setPower(0.0);
        if (intake != null) intake.setPower(0.0);
        if (launcher != null) launcher.setPower(0.0);
        if (flowerIntakeLeft != null) flowerIntakeLeft.setPower(0.0);
        if (flowerIntakeRight != null) flowerIntakeRight.setPower(0.0);
    }

//    public void showTelemetry() {
//        telemetry.addData("Drive", gamepad1.left_bumper ? "SLOW" : "FULL");
//        telemetry.addData("Intake", "%.2f", intake.getPower());
//        telemetry.addData("Shooter", "%.2f", launcher.getPower());
//        telemetry.addData("Flower CRServo Left", "%.2f", flowerIntakeLeft.getPower());
//        telemetry.addData("Flower CRServo Right", "%.2f", flowerIntakeRight.getPower());
//        telemetry.addData("Transfer CRServo", "%.2f", transfer.getPower());
//        telemetry.update();
//    }
}
