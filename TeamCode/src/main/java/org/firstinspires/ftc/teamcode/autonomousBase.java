/*
 * The base autonomous code to be split into routes and teams
 */


package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class autonomousBase extends LinearOpMode {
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

    private ElapsedTime runtime = new ElapsedTime();

    double desiredHeading;

    // Constants
    static final String WEBCAM_NAME = "webcam"; // the config webcam name
    static final boolean WHEEL_PAIR_REVERSED = true; // weather to reverse the direction of the pair power (this can change depending on how the robot is built)
    static final double ROTATION_PROPORTIONAL_GAIN = 0.05; // the amount of direction correction
    static final double MOVEMENT_PROPORTIONAL_GAIN = 0.05; // the amount of movement power relative to desired destination
    static final double MINIMUM_CELL_ELEVATION = -300; // the minimum distance (in inches?) of elevation for a cell's april tag cluster to be considered in the up position
    static final double DESIRED_SHOOTING_DISTANCE = 20; // the desired distance (in inches?) we need to be away from the cell's april tag cluster in order to fire
    static final double CELL_DISTANCE_ERROR_RANGE = 1; // the amount away the robot can be from the desired distance
    static final double PI = 3.141592653489793238; // math pi (tasty)
    static final boolean ON_RED_ALLIANCE = true; // which alliance we're on
    static final double COLLECTION_MOTOR_SPEED = 0.65; // the power of the collection motor while spinning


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
     * Updates the telemetry to some values such as motor speed
     */
    private void updateTelementry() {
        telemetry.addData("Direction (yaw)", getHeading());
        telemetry.addData("Desired Heading", desiredHeading);
        telemetry.addData("Front Left Motor Power", frontLeft.getPower());
        telemetry.addData("Front Right Motor Power", frontRight.getPower());
        telemetry.addData("Back Left Motor Power", backLeft.getPower());
        telemetry.addData("Back Right Motor Power", backRight.getPower());
        telemetry.addData("Status", "Running");
        telemetry.update();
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


    /** Sets the motors power to move in the desired direction (does not turn)
     * @param direction is the direction the robot should move (360 degrees from the front going clockwise)
     * @param referenceDirection is the direction that this assumes the robot is facing compared to
     *                           0 degrees (e.g. if the robot is facing -45 and we want to go 45,
     *                           it would move 90)
     * @param power determines the final power of the motors (between 0 and 1)
     */
    private void moveInDirection(double direction, double referenceDirection, double power) {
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
            throw new java.lang.RuntimeException("Invalid input for direction.");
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
     * Moves in a direction for the given time
     * @param direction is the direction the robot should move (360 degrees from the front going clockwise)
     * @param referenceDirection is the direction that this assumes the robot is facing compared to
     *                           0 degrees (e.g. if the robot is facing -45 and we want to go 45,
     *                           it would move 90)
     * @param power determines the final power of the motors (between 0 and 1)
     * @param time is the time in seconds that it should move that direction
     */
    private void moveForTime(double direction, double referenceDirection, double power, double time) {
        // Keep them running for the desired amount of time
        runtime.reset();
        while (opModeIsActive() && runtime.seconds() < time) {
            // Start the movement
            moveInDirection(direction, referenceDirection, power);
            // Steering correction
            addSteeringCorrection(desiredHeading);

            updateTelementry();
        }

        // Stop the motors
        frontLeft.setPower(0);
        backRight.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
    }


    /**
     * Adds rotation to the current power.
     * @param power is the amount to add. Positive numbers move right, negative numbers move left.
     */
    private void addRotation(double power) {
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


    /** Determines the amount of correction needed to get the robot to face the desired direction
     * @param desiredHeading is the heading we want to face
     */
    public void addSteeringCorrection(double desiredHeading) {
        // Determine the heading error
        double headingError = desiredHeading - getHeading();

        // Normalize the error to be within +/- 180 degrees
        while (headingError > 180)  headingError -= 360;
        while (headingError <= -180) headingError += 360;

        // Multiply the error by the gain to determine the required steering correction/  Limit the result to +/- 1.0
        double correction = -1 * Range.clip(headingError * ROTATION_PROPORTIONAL_GAIN, -1, 1);

        // Add the rotation
        addRotation(correction);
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


    /**
     * Adjusts the motors and rotation to move to the cell
     * @param distance is the distance (in inches?) from the april tag it should be
     * @return the distance away the robot is from the desired location (-1 if the cell isn't found)
     */
    public double adjustMovementToCell(double distance) {
        // initial definitions
        String tagClusterName1;
        String tagClusterName2;
        AprilTagClusterDetection tagCluster;

        // Check which team we're on and set the appropriate cluster names
        if (ON_RED_ALLIANCE) {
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

            // Calculate the direction we need to go to be the desired distance away (it's a ton of trigonometry) (the variables names mean nothing outside the ftcPose things, just go with it)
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

            // Determine the movement power
            double power = -1 * Range.clip(d * MOVEMENT_PROPORTIONAL_GAIN, -1, 1);

            // move in that direction
            moveInDirection(direction, 0, power);

            return d;
        } else {
            return -1;
        }
    }


    /**
     * Moves to the point where it can fire into a cell
     * @param distance is the distance (in inches?) from the april tag it should be
     */
    public void aimForCell(double distance) {
        // Repeat until we're there
        while (opModeIsActive()) {
            // Set the robot to move
            double distanceAway = adjustMovementToCell(distance);

            // Check if we lost the april tag
            if (distanceAway == -1) {
                // Stop movement
                frontLeft.setPower(0);
                frontRight.setPower(0);
                backLeft.setPower(0);
                backRight.setPower(0);
                // Set it to spin
                desiredHeading = getHeading() + 10;
            // Check if we've made it there
            } else if (distanceAway <= CELL_DISTANCE_ERROR_RANGE) {
                break;
            }

            // Steering correction
            addSteeringCorrection(desiredHeading);

            updateTelementry();
        }

        // Stop the motor movement
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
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

        while (opModeIsActive()) {
            updateTelementry();
        }
    }
}
