
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "PathTest", group = "Autonomous")
public class PathingTest extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==========================================
    // POSES
    // ==========================================

    private final Pose start = poseFactory.of(56, 8, 90);

    private final Pose lineUpPollen =
            poseFactory.of(7.7502, 15.9123, 270);

    private final Pose intakePollenStart =
            poseFactory.of(7.7502, 15.9123, 270);

    private final Pose intakePollen =
            poseFactory.of(6.7985, 5.7508, 270);

    private final Pose lineUpShotStart =
            poseFactory.of(6.7985, 5.7508, 270);

    private final Pose lineUpShot =
            poseFactory.of(55.9004, 8.1675, 90);

    private final Pose park =
            poseFactory.of(6.0767, 100.6305, -61.6819);

    // ==========================================
    // MOTORS
    // ==========================================

    private DcMotorEx flywheel;
    private DcMotorEx intakeMotor;

    // ==========================================
    // AUTONOMOUS ROUTINE
    // ==========================================

    private Command autoRoutine() {

        return sequential(

                // Spin up flywheel
                instant(() -> flywheel.setVelocity(3000)),

                waitMs(2000),

                // Drive to pollen
                follow(follower, lineUpPollen()),

                // Start intake BEFORE approaching pollen
                instant(() -> intakeMotor.setVelocity(3000)),

                // Drive into pollen
                follow(follower, intakePollen()),

                // Allow time for intake
                waitMs(2000),

                // Stop intake
                instant(() -> intakeMotor.setVelocity(0)),

                // Return to shooting position
                follow(follower, lineUpShot()),

                // Ensure flywheel is running
                instant(() -> flywheel.setVelocity(3000)),

                waitMs(2000),

                // Park
                follow(follower, park()),

                // Stop mechanisms
                instant(() -> {
                    flywheel.setVelocity(0);
                    intakeMotor.setVelocity(0);
                })
        );
    }

    // ==========================================
    // INITIALIZATION
    // ==========================================

    @Override
    public void runOpMode() {

        // Initialize flywheel
        flywheel = hardwareMap.get(
                DcMotorEx.class, "flywheel"
        );

        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients =
                new PIDFCoefficients(20, 0, 0, 20);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        // Initialize intake
        intakeMotor = hardwareMap.get(
                DcMotorEx.class, "intakeMotor"
        );

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                pidfCoefficients
        );

        // Initialize Pedro Pathing
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        follower.setPose(start);

        follower.update();

        telemetry.addLine("Autonomous Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // Start autonomous
        schedule(autoRoutine());

        // ======================================
        // MAIN LOOP
        // ======================================

        while (opModeIsActive()) {

            follower.update();

            Scheduler.execute();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData(
                    "Heading", follower.pose().heading()
            );

            telemetry.addData(
                    "Flywheel Velocity",
                    flywheel.getVelocity()
            );

            telemetry.addData(
                    "Intake Velocity",
                    intakeMotor.getVelocity()
            );

            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Distance Remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path Index",
                        follower.pathIndex()
                );
            }

            telemetry.update();
        }

        // Safety cleanup when OpMode ends
        Scheduler.reset();

        follower.stop();

        flywheel.setVelocity(0);
        intakeMotor.setVelocity(0);
    }

    // ==========================================
    // PATH DEFINITIONS
    // ==========================================

    public Path lineUpPollen() {

        return Paths.line(start, lineUpPollen)
                .linear(start, lineUpPollen);
    }

    public Path intakePollen() {

        return Paths.line(intakePollenStart, intakePollen)
                .linear(intakePollenStart, intakePollen);
    }

    public Path lineUpShot() {

        return Paths.line(lineUpShotStart, lineUpShot)
                .linear(lineUpShotStart, lineUpShot);
    }

    public Path park() {

        return Paths.line(lineUpShot, park)
                .reverseTangent();
    }
}