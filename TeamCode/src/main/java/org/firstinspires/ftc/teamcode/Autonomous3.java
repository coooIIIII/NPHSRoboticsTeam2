package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.RotatedRect;
import org.opencv.core.Scalar;

import java.util.List;

@Autonomous(name="Autonomous3", group="Robot")
public class Autonomous3 extends LinearOpMode {

    // Drive motors
    private DcMotor leftFront, rightFront, leftBack, rightBack;
    private ElapsedTime runtime = new ElapsedTime();

    // Vision
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private ColorBlobLocatorProcessor colorLocatorGreen, colorLocatorPurple;

    // Encoder constants
    static final double COUNTS_PER_MOTOR_REV = 1440;
    static final double WHEEL_DIAMETER_INCHES = 4.0;
    static final double DRIVE_GEAR_REDUCTION = 1.0;
    static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * 3.1415);
    static final double DRIVE_SPEED = 0.6;

    @Override
    public void runOpMode() {
        initHardware();
        initVision();

        telemetry.addData("Status", "Initialized – Camera Active");
        telemetry.update();

// Step 1: Detect AprilTag before start
        int tagId = -1;
        while (!isStarted() && !isStopRequested()) {
            List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
            if (!detections.isEmpty()) {
                tagId = detections.get(0).id;
                telemetry.addData("Tag Detected", tagId);
            } else {
                telemetry.addData("Tag Detected", "None");
            }
            telemetry.update();
        }

        waitForStart();

// Step 2: Stop AprilTag streaming to save resources
        visionPortal.stopStreaming();

// Step 3: Run pattern based on detected tag
        switch (tagId) {
            case 21:
                runPatternA();
                break;
            case 22:
                runPatternB();
                break;
            case 23:
                runPatternC();
                break;
            default:
                runDefaultPattern();
                break;
        }

// Step 4: Switch to Color Detection
        runColorDetection();
    }

    // ----------------------------
// INIT METHODS
// ----------------------------
    private void initHardware() {
        leftFront = hardwareMap.get(DcMotor.class, "lfd");
        rightFront = hardwareMap.get(DcMotor.class, "rfd");
        leftBack = hardwareMap.get(DcMotor.class, "lbd");
        rightBack = hardwareMap.get(DcMotor.class, "rbd");

        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.FORWARD);
        rightBack.setDirection(DcMotor.Direction.FORWARD);
    }

    private void initVision() {
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawTagID(true)
                .build();

        colorLocatorGreen = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(ColorRange.GREEN)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.5, 0.5, 0.5, -0.5))
                .setDrawContours(true)
                .setBlurSize(5)
                .build();

        colorLocatorPurple = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(new ColorRange(
                        ColorSpace.HSV,
                        new Scalar(125, 50, 50), // lower HSV
                        new Scalar(155, 255, 255) // upper HSV
                ))
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.5, 0.5, 0.5, -0.5))
                .setDrawContours(true)
                .setBlurSize(5)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "webcam"))
                .setCameraResolution(new Size(320, 240))
                .addProcessor(aprilTagProcessor)
                .addProcessor(colorLocatorGreen)
                .addProcessor(colorLocatorPurple)
                .build();
    }

    // ----------------------------
// COLOR DETECTION SECTION
// ----------------------------
    private void runColorDetection() {
        telemetry.addLine("Color Detection Active");
        telemetry.update();

        runtime.reset();
        while (opModeIsActive() && runtime.seconds() < 10) { // 10 seconds check
            List<ColorBlobLocatorProcessor.Blob> greenBlobs = colorLocatorGreen.getBlobs();
            List<ColorBlobLocatorProcessor.Blob> purpleBlobs = colorLocatorPurple.getBlobs();

            if (!purpleBlobs.isEmpty()) {
                telemetry.addLine("Detected Purple");
            } else if (!greenBlobs.isEmpty()) {
                telemetry.addLine("Detected Green");
            } else {
                telemetry.addLine("No color detected");
            }
            telemetry.update();
            sleep(100);
        }
        visionPortal.stopStreaming();
    }

    // ----------------------------
// AUTONOMOUS PATTERNS
// ----------------------------
    public void runPatternA() {
        telemetry.addLine("Running Pattern A");
        telemetry.update();
        sleep(2000);
    }

    public void runPatternB() {
        telemetry.addLine("Running Pattern B");
        telemetry.update();
        sleep(2000);
    }

    public void runPatternC() {
        telemetry.addLine("Running Pattern C");
        telemetry.update();
        sleep(2000);
    }

    public void runDefaultPattern() {
        telemetry.addLine("Running Default Pattern");
        telemetry.update();
        sleep(2000);
    }
}
