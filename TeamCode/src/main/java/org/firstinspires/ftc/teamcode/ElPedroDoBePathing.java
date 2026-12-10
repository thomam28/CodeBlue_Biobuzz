package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

@Autonomous(name = "BIOBUZZ | Four Flowers", group = "BIOBUZZ Practice")
public final class ElPedroDoBePathing extends OpMode {
    private final ElapsedTime clock = new ElapsedTime();
    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private Path[] routes;
    private int leg;
    private double legStarted;
    private double settledSince = Double.NaN;
    private boolean active;
    private String status = "Waiting for INIT";

    static Path[] routes(ForesightConfig config) {
        // Poses are (x inches, y inches, heading degrees) from the bottom-left corner.
        return new Path[] {
                // Blue box to bottom Flower.
                path(wallLeg(config, pose(132.5, 35.4, 180), pose(117, 35.4, 180)),
                        turn(config, pose(117, 35.4, 180), new Pose(116, 24), pose(94.3, 26, 270)),
                        wallLeg(config, pose(94.3, 26, 270), pose(94.3, 15, 270))),
                // Bottom to left Flower.
                path(wallLeg(config, pose(94.3, 15, 270), pose(94.3, 26, 270)),
                        turn(config, pose(94.3, 26, 270), new Pose(26, 26), pose(26, 47.2, 180)),
                        wallLeg(config, pose(26, 47.2, 180), pose(15, 47.2, 180))),
                // Left to top Flower.
                path(wallLeg(config, pose(15, 47.2, 180), pose(26, 47.2, 180)),
                        turn(config, pose(26, 47.2, 180), new Pose(26, 115.5), pose(47.2, 115.5, 90)),
                        wallLeg(config, pose(47.2, 115.5, 90), pose(47.2, 126.5, 90))),
                // Top to right Flower.
                path(wallLeg(config, pose(47.2, 126.5, 90), pose(47.2, 115.5, 90)),
                        turn(config, pose(47.2, 115.5, 90), new Pose(115.5, 115.5), pose(115.5, 94.3, 0)),
                        wallLeg(config, pose(115.5, 94.3, 0), pose(126.5, 94.3, 0)))
        };
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }

    private static Path wallLeg(ForesightConfig config, Pose from, Pose to) {
        return line(from, to).constant(to).with(config.maxVelocityConstraint.at(16.0));
    }

    private static Path turn(ForesightConfig config, Pose from, Pose control, Pose to) {
        // Both handles pull the curve into the clear corner and away from the Hive.
        return curve(from, control, control, to).linear(from, to)
                .with(config.maxVelocityConstraint.at(30.0));
    }

    @Override public void init() {
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            follower = Constants.create(hardwareMap);
            if (follower == null || !(follower.algorithm() instanceof Foresight)) {
                throw new IllegalStateException("Constants.create() must return a tuned Foresight follower");
            }
            follower.holdEnd.set(true);
            routes = routes(((Foresight) follower.algorithm()).config);
            status = "Blue box, front pointing left (180 deg)";
        } catch (RuntimeException error) {
            fault(error);
        }
        report();
    }

    @Override public void init_loop() {
        if (routes != null) {
            try {
                follower.update();
            } catch (RuntimeException error) {
                routes = null;
                fault(error);
            }
        }
        report();
    }

    @Override public void start() {
        if (routes == null) {
            return;
        }
        try {
            if (!pinpointReady()) {
                finish("Pinpoint is not ready");
                return;
            }
            follower.setPose(routes[0].get(0));
            follower.update();
            if (!pinpointReady() || !near(follower.pose(), routes[0].get(0), 1.0, 3.0)) {
                finish("Start pose was not accepted");
                return;
            }
            clock.reset();
            active = true;
            followNext(0);
        } catch (RuntimeException error) {
            fault(error);
        }
    }

    @Override public void loop() {
        if (active) {
            try {
                if (clock.seconds() >= 28.5) {
                    finish("AUTO time limit");
                } else {
                    follower.update();
                    advance(clock.seconds());
                }
            } catch (RuntimeException error) {
                fault(error);
            }
        }
        report();
    }

    private void advance(double now) {
        Pose here = follower.pose();
        Velocity velocity = follower.velocity();
        if (now >= 28.5) {
            finish("AUTO time limit");
        } else if (!pinpointReady() || !onField(here)
                || !Double.isFinite(velocity.linSpeed()) || !Double.isFinite(velocity.omega)) {
            finish("Pose or Pinpoint fault");
        } else if (now - legStarted >= 8.0) {
            finish("Timed out approaching " + flowerName());
        } else if (follower.following() || !near(here, routes[leg].endPose(), 1.5, 5)
                || velocity.linSpeed() > 2 || Math.abs(velocity.omega) > Math.toRadians(10)) {
            settledSince = Double.NaN;
        } else if (Double.isNaN(settledSince)) {
            settledSince = now;
            status = "At " + flowerName();
        } else if (now - settledSince >= 0.25) {
            if (++leg == routes.length) {
                finish("Visited all four Flowers");
            } else {
                followNext(now);
            }
        }
    }

    private void followNext(double now) {
        settledSince = Double.NaN;
        legStarted = now;
        status = "Driving to " + flowerName();
        follower.follow(routes[leg]);
    }

    private boolean pinpointReady() {
        return pinpoint != null && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private String flowerName() {
        switch (leg) {
            case 0: return "Bottom Flower";
            case 1: return "Left Flower";
            case 2: return "Top Flower";
            case 3: return "Right Flower";
            default: throw new IllegalStateException("Invalid route leg " + leg);
        }
    }

    private static boolean onField(Pose pose) {
        return pose.x() >= 0 && pose.x() <= 141.5 && pose.y() >= 0 && pose.y() <= 141.5
                && Double.isFinite(pose.heading());
    }

    private static boolean near(Pose actual, Pose target, double inches, double degrees) {
        return actual.distance(target) <= inches
                && Angle.smallestDifference(actual.heading(), target.heading()) <= Math.toRadians(degrees);
    }

    private void report() {
        telemetry.addData("Status", status);
        telemetry.addData("Pinpoint", pinpoint == null ? "Unavailable" : pinpoint.getDeviceStatus());
        if (follower != null) {
            Pose pose = follower.pose();
            telemetry.addData("Pose (in, deg)", "%.1f, %.1f, %.1f",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        telemetry.update();
    }

    private void fault(RuntimeException error) {
        RobotLog.ee("FourFlowerAuto", error, "Route failed");
        finish("Fault: " + error.getMessage());
    }

    private void finish(String reason) {
        status = reason;
        stop();
    }

    @Override public void stop() {
        active = false;
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop(true);
        }
    }
}
