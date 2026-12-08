/*
 * This is the main code for the Autobots team that allows for human driving during the teleop phase.
 * Controls (controller 1 only (currently)):
 * Left Stick - movement
 * Right Stick (left and right) - rotation
 * Triangle - Reset heading (used for movement)
 * Share - Change teams
 * Right Trigger - Aim at the hive (not fully implemented)
 * Guide (Home Button) - Spin the motor to collect balls
 */


package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.concurrent.TimeUnit;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "TeleOp")
public class TeleOp extends LinearOpMode {
    // Initial definition
    private DcMotor frontLeft; // Front left wheel
    private DcMotor frontRight; // Front right wheel
    private DcMotor backLeft; // Back left wheel
    private DcMotor backRight; // Back right wheel
    private DcMotor collection; // Collect balls motor
    private DcMotor fireSmallBall; // Fire small balls motor
    private DcMotor fireBigBall; // Fire big balls motor
    private IMU imu; // Rotation
    private VisionPortal visionPortal; // Vision processing
    private AprilTagProcessor aprilTag; // April tag processing from the vision portal

    private ElapsedTime lastTurningTime = new ElapsedTime();

    // Constants
    static final String WEBCAM_NAME = "webcam"; // the config webcam name
    static final boolean WHEEL_PAIR_REVERSED = true; // weather to reverse the direction of the pair power (this can change depending on how the robot is built)
    static final double PROPORTIONAL_GAIN = 0.05; // the amount of direction correction
    static final double TIME_BEFORE_HEADING_RESET = 0.5; // time in seconds before resetting our heading after you finish turning
    static final int MINIMUM_CELL_ELEVATION = -300; // the minimum distance (in inches?) of elevation for a cell's april tag cluster to be considered in the up position
    static final int DESIRED_SHOOTING_DISTANCE = 20; // the desired distance (in inches? same as above) we need to be away from the cell's april tag cluster in order to fire
    static final double PI = 3.141592653489793238; // math pi (tasty)
    static final double COLLECTION_MOTOR_SPEED = 0.65; // the power of the collection motor while spinning

    // Initial Definitions
    double desiredHeading;
    boolean onRedAlliance;


    /**
     * Initialize the AprilTag processor
     */
    private void initAprilTag() {
        // Create the AprilTag processor by using a builder.
        aprilTag = new AprilTagProcessor.Builder().build();

        // Adjust Image Decimation to trade-off detection-range for detection-rate.
        aprilTag.setDecimation(2);

        // Create the vision portal by using a builder.
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .addProcessor(aprilTag)
                .build();
    }


    /**
     * Manually set the camera gain and exposure.
     * This can only be called AFTER calling initAprilTag(), and only works for Webcams;
    */
    private void setManualExposure(int exposureMS, int gain) {
        // Wait for the camera to be open, then use the controls

        if (visionPortal == null) {
            return;
        }

        // Make sure camera is streaming before we try to set the exposure controls
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", "Waiting");
            telemetry.update();
            while (!isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                sleep(20);
            }
            telemetry.addData("Camera", "Ready");
            telemetry.update();
        }

        // Set camera controls unless we are stopping.
        if (!isStopRequested())
        {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                sleep(50);
            }
            exposureControl.setExposure((long)exposureMS, TimeUnit.MILLISECONDS);
            sleep(20);
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain(gain);
            sleep(20);
            telemetry.addData("Camera", "Ready");
            telemetry.update();
        }
    }


    /**
     * Converts the input degrees to the same thing between [0, 360).
     * @param inputDegrees is the degrees to convert
     * @return the converted degrees
     */
    private double convertCoterminalDegrees(double inputDegrees) {
        // Literally just a simple modules (remainder) statement
        return Math.abs(inputDegrees % 360);
    }


    /** Moves the robot (does not turn)
     * @param direction is the direction the robot should move (360 degrees from the front going clockwise)
     * @param referenceDirection is the direction that this assumes the robot is facing compared to
     *                           0 degrees (e.g. if the robot is facing -45 and we want to go 45,
     *                           it would move 90)
     * @param power determines the final power of the motors (between 0 and 1)
     */
    private void move(double direction, double referenceDirection, double power) {
        // Change the direction to the corrected target direction
        direction = convertCoterminalDegrees(referenceDirection - direction);

        // initial definitions
        double wheelsPairOnePower = 0.0;
        double wheelsPairTwoPower = 0.0;

        // Figure out the diagonal direction and set the power accordingly
        if (direction <= 90) { // 0-90 deg
            // Set the power
            wheelsPairOnePower = 1; // front left and back right wheels
            wheelsPairTwoPower = (45.0 - direction) / 45.0; // front right and back left wheels
        } else if (direction <= 180) { // 90-180 deg
            // Set the power
            wheelsPairOnePower = (45.0 - (direction - 90)) / 45.0; // front left and back right wheels
            wheelsPairTwoPower = -1; // front right and back left wheels
        } else if (direction <= 270) { // 0-90 deg
            // Set the power
            wheelsPairOnePower = -1; // front left and back right wheels
            wheelsPairTwoPower = (45.0 - (direction - 180)) / -45.0; // front right and back left wheels
        } else if (direction <= 360) { // 90-180 deg
            // Set the power
            wheelsPairOnePower = (45.0 - (direction - 270)) / -45.0; // front left and back right wheels
            wheelsPairTwoPower = 1; // front right and back left wheels
        } else {
            throw new java.lang.RuntimeException("Invalid input for direction. Must be between 0 and 360. Got: " + direction);
        }

        // Change the power to be relative the input power
        wheelsPairOnePower *= power;
        wheelsPairTwoPower *= power;

        // Set the motors to start moving
        if (WHEEL_PAIR_REVERSED) {
            frontLeft.setPower(wheelsPairTwoPower);
            backRight.setPower(wheelsPairTwoPower);
            frontRight.setPower(wheelsPairOnePower);
            backLeft.setPower(wheelsPairOnePower);
        } else {
            frontLeft.setPower(wheelsPairOnePower);
            backRight.setPower(wheelsPairOnePower);
            frontRight.setPower(wheelsPairTwoPower);
            backLeft.setPower(wheelsPairTwoPower);
        }
    }


    /**
     * Adds rotation to the current power. If you want to rotate to a specific degree, change
     * desiredHeading.
     * @param power is the amount to add. Positive numbers move right, negative numbers move left.
     */
    private void add_rotation(double power) {
        // Add the power to the wheels
        frontLeft.setPower(frontLeft.getPower() + power);
        backLeft.setPower(backLeft.getPower() + power);
        frontRight.setPower(frontRight.getPower() - power);
        backRight.setPower(backRight.getPower() - power);
    }


    /**
     * read the Robot heading directly from the IMU (in degrees)
     */
    public double getHeading() {
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        return orientation.getYaw(AngleUnit.DEGREES);
    }


    /**
     * Determines the amount of correction needed to get the robot to face the desired direction
     * @param desiredHeading is the heading we want to face
     */
    public void addSteeringCorrection(double desiredHeading) {
        // Determine the heading error
        double headingError = desiredHeading - getHeading();

        // Normalize the error to be within +/- 180 degrees
        while (headingError > 180)  headingError -= 360;
        while (headingError <= -180) headingError += 360;

        // Multiply the error by the gain to determine the required steering correction/  Limit the result to +/- 1.0
        double correction = -1 * Range.clip(headingError * PROPORTIONAL_GAIN, -1, 1);

        telemetry.addData("Correction", correction);
        // Add the rotation
        add_rotation(correction);
    }


    /**
     * Finds an april tag cluster
     * @param clusterName is the name of the cluster to be found
     * @return the cluster
     */
    public AprilTagClusterDetection findAprilTagCluster(String clusterName) {
        // Step through the list of detected tags and look for a matching tag
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        for (AprilTagDetection detection : currentDetections) {
            // Check if it's a cluster
            if (detection instanceof AprilTagClusterDetection) {
                // Get the cluster
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;

                // Check if it's the cluster we're looking for; if so, return it
                if (clusterDet.metadata.shortName.equals(clusterName) ) {
                    return clusterDet;
                }
            }
        }

        // None were detected, so we return null
        return null;
    }


    public void adjustMovementToCell(double distance) {
        // initial definitions
        String tagClusterName1;
        String tagClusterName2;
        AprilTagClusterDetection tagCluster;

        // Check which team we're on and set the appropriate cluster names
        if (onRedAlliance) {
            tagClusterName1 = "RED SCORING";
            tagClusterName2 = "RED AUDIENCE";
        } else {
            tagClusterName1 = "BLUE SCORING";
            tagClusterName2 = "BLUE AUDIENCE";
        }

        // Look for the first cluster
        tagCluster = findAprilTagCluster(tagClusterName1);
        // check if the cell is not found and in the up position
        if (!(tagCluster != null && tagCluster.ftcPose.elevation >= MINIMUM_CELL_ELEVATION)) {
            // Set the other cluster
            tagCluster = findAprilTagCluster(tagClusterName2);
        }
        // Make sure the april tag cluster is detected
        if (tagCluster != null) {
            telemetry.addData("Going To Cluster", tagCluster.metadata.name);
            // Rotate to face the same direction as the april tag
            desiredHeading = getHeading() - tagCluster.ftcPose.bearing;

            // Move towards the point that's the desired distance away
            // calculate the direction (it's a ton of trigonometry) (the variables names mean nothing outside the ftcPose things, just go with it)
            double yaw = Math.toRadians(tagCluster.ftcPose.yaw);
            double range = Math.toRadians(tagCluster.ftcPose.range);
            double bearing = Math.toRadians(tagCluster.ftcPose.bearing);

            double a = (range * Math.sin(bearing)) / Math.sin(PI - yaw);
            double b = distance - a;
            double c = (range * Math.sin(yaw - bearing)) / Math.sin(180 - yaw);
            double d = Math.sqrt(Math.pow(c, 2) + Math.pow(b, 2) - 2 * c * b * Math.cos(yaw));
            double e = Math.acos((Math.pow(b, 2) - Math.pow(d, 2) - Math.pow(c, 2)) / (-2 * d * c));

            double direction = Math.toDegrees(e);
            // reverse it if it's on the other side
            if (tagCluster.ftcPose.yaw < 0) {
                direction = 360 - direction;
            }

            // Move in that direction
            move(direction, 0, 1);
        }
    }


    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        collection = hardwareMap.get(DcMotor.class, "collection");
        fireSmallBall = hardwareMap.get(DcMotor.class, "fireSmallBall");
        fireBigBall = hardwareMap.get(DcMotor.class, "fireBigBall");

        // Reverse any wheels that need to be reversed
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        // Initialize the imu
        // define the gyro orientation
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection  usbDirection  = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        RevHubOrientationOnRobot orientationOnRobot = new RevHubOrientationOnRobot(logoDirection, usbDirection);
        // initialize it with this orientation
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        // Initialize the april tag processing
        initAprilTag();
        setManualExposure(6, 250);  // Use low exposure time to reduce motion blur

        telemetry.addData("Status", "Initialized");
        telemetry.update();
        // Wait for the game to start (driver presses PLAY)
        waitForStart();

        // Reset the heading
        imu.resetYaw();

        // Set the initial desired heading
        desiredHeading = getHeading();

        // Set the initial team
        onRedAlliance = true;
        // change the controller LED to match
        this.gamepad1.setLedColor(255, 0, 0, 300000);

        // Set the initial toggle buttons
        boolean collectionRunning = false;

        // Run until the end of the match (driver presses STOP)
        // initial variables
        double tgtPower = 0;
        double stickAngle = 0;
        boolean waitingForSpinningEnd = false;
        while (opModeIsActive()) {
            // Calculate the angle of the stick {offset + convertRadiansToDegrees(atan(slope))}
            stickAngle = 90 + Math.toDegrees(Math.atan(this.gamepad1.left_stick_y / this.gamepad1.left_stick_x));
            // figure out if it's the left part of the stick, if so correct it by adding 180
            if (this.gamepad1.left_stick_x < 0) {
                stickAngle += 180;
            }
            // check if it's a number, if not, set it to 0
            if (Double.isNaN(stickAngle)) {
                stickAngle = 0;
            }

            // Calculate the power
            tgtPower = Math.sqrt(Math.pow(this.gamepad1.left_stick_x, 2) + Math.pow(this.gamepad1.left_stick_y, 2));
            // Move that direction
            move(stickAngle, getHeading(), tgtPower);

            // Check if the user wants to aim to fire a ball
            if (this.gamepad1.right_bumper) {
                // Begin or update movement to the cell
                adjustMovementToCell(DESIRED_SHOOTING_DISTANCE);
            }

            // Check if the user is trying to toggle collecting balls
            if (this.gamepad1.guideWasReleased()) {
                // Check what toggle we're on
                if (collectionRunning) {
                    // Stop the collection motor
                    collection.setPower(0);
                    collectionRunning = false;
                } else {
                    // Spin the collection motor
                    collection.setPower(COLLECTION_MOTOR_SPEED);
                    collectionRunning = true;
                }
            }

            // Check if the user wants to fire a small ball
            if (this.gamepad1.left_trigger > 0) {
                // Spin the firing motor
                fireSmallBall.setPower(1);
            } else {
                // Stop the motor
                fireSmallBall.setPower(0);
            }

            // Check if the user wants to fire a big ball
            if (this.gamepad1.right_trigger > 0) {
                // Spin the firing motor
                fireBigBall.setPower(1);
            } else {
                // Stop the motor
                fireBigBall.setPower(0);
            }
            
            // Check if the user is wanting to turn
            if (this.gamepad1.right_stick_x != 0) {
                // turn at the target power
                add_rotation(this.gamepad1.right_stick_x);
                // reset heading
                desiredHeading = getHeading();

                // reset the time since we last turned
                lastTurningTime.reset();
                // set that we are waiting to stop spinning
                waitingForSpinningEnd = true;

            // Check if we are waiting to reset the desired direction
            } else if (waitingForSpinningEnd & lastTurningTime.seconds() > TIME_BEFORE_HEADING_RESET) {
                // reset the desired direction
                desiredHeading = getHeading();
                // set that we are no longer waiting to stop spinning
                waitingForSpinningEnd = false;

            // Steering Correction
            } else if (lastTurningTime.seconds() > TIME_BEFORE_HEADING_RESET) {
                // add steering correction
                addSteeringCorrection(desiredHeading);
            }

            // Check if the user wants to reset the rotation
            if (this.gamepad1.triangleWasReleased()) {
                // reset the heading
                imu.resetYaw();
                // reset the desired direction
                desiredHeading = getHeading();
            }

            // Check if the user is trying to change teams
            if (this.gamepad1.shareWasReleased()) {
                // check if we're on red
                if (onRedAlliance) {
                    // change to blue
                    onRedAlliance = false;
                    // match the controller LED
                    this.gamepad1.setLedColor(0, 0, 255, 300000);
                } else {
                    // change to red
                    onRedAlliance = true;
                    // match the controller LED
                    this.gamepad1.setLedColor(255, 0, 0, 300000);
                }
            }

            telemetry.addData("Direction (yaw)", getHeading());
            telemetry.addData("Desired Heading", desiredHeading);
            telemetry.addData("On Red Alliance", onRedAlliance);
            telemetry.addData("Front Left Motor Power", frontLeft.getPower());
            telemetry.addData("Front Right Motor Power", frontRight.getPower());
            telemetry.addData("Back Left Motor Power", backLeft.getPower());
            telemetry.addData("Back Right Motor Power", backRight.getPower());
            telemetry.addData("Status", "Running");
            telemetry.update();
        }
    }
}