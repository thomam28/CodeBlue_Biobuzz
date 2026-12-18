package org.firstinspires.ftc.teamcode;


import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.loop;
import static com.pedropathing.ivy.groups.Groups.deadline;


import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;




import org.firstinspires.ftc.teamcode.pedro.Constants;


@Autonomous
public class AutoTestTyBlue extends LinearOpMode {


    private Follower follower;


    private DcMotorEx launcher, intake;
    private CRServo transfer, flowerIntakeLeft, flowerIntakeRight;


    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(108.2774, 131.3336, 90);
    private final Pose point1 = poseFactory.of(82.7265, 131.9056, 90);
    private final Pose point2Start = poseFactory.of(82.7265, 131.9056, 90);
    private final Pose point2 = poseFactory.of(132.5572, 33.8714, 180);
    private final Pose point2Control1 = poseFactory.of(126.4101, 91.2658, 0);


    private static final double COUNTS_PER_MOTOR_REV = 28.0;
    private static final double TARGET_WHEEL_RPM = 2660.0;


    private double getTicksPerSecond() {
        return (TARGET_WHEEL_RPM / 60.0) * COUNTS_PER_MOTOR_REV;
    }


    public Command autoRoutine() {
        return sequential(
                instant(() ->
                        launcher.setVelocity(getTicksPerSecond())
                ),


                waitMs(5000),


                follow(follower, path1()),


                deadline(
                        waitMs(15000),


                        Groups.loop(
                                sequential(
                                        instant(() ->
                                                transfer.setPower(-1.0)
                                        ),
                                        waitMs(280),


                                        instant(() -> {
                                            transfer.setPower(0.0);
                                            launcher.setVelocity(getTicksPerSecond());
                                        }),


                                        // Allow launcher speed to recover.
                                        waitMs(1000)
                                )
                        )
                ),


                instant(() -> transfer.setPower(0.0)),


                follow(follower, path2())
        );
    }


    @Override
    public void runOpMode() {
        Scheduler.reset();


        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();


        // These names must match the Robot Configuration.
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake = hardwareMap.get(DcMotorEx.class, "intake");


        transfer = hardwareMap.get(CRServo.class, "transfer");
        flowerIntakeLeft = hardwareMap.get(CRServo.class, "flowerIntakeLeft");
        flowerIntakeRight = hardwareMap.get(CRServo.class, "flowerIntakeRight");


        intake.setDirection(DcMotor.Direction.FORWARD);
        launcher.setDirection(DcMotor.Direction.FORWARD);


        flowerIntakeLeft.setDirection(CRServo.Direction.FORWARD);
        flowerIntakeRight.setDirection(CRServo.Direction.REVERSE);


        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setVelocity(0);
        transfer.setPower(0);


        waitForStart();


        if (isStopRequested()) {
            return;
        }


        schedule(autoRoutine());


        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();


            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData(
                    "Launch target ticks/sec",
                    getTicksPerSecond()
            );


            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Current path distance remaining",
                        follower.distanceToEndpoint()
                );
                telemetry.addData("Path number", follower.pathIndex());
            }


            telemetry.update();
        }


        launcher.setVelocity(0);
        transfer.setPower(0);
    }


    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }


    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }
}

