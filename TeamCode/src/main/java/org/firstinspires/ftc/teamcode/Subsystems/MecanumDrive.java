package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class MecanumDrive {

    private static final double MAX_DRIVE_POWER = 1;

    private final DcMotor rightFrontMotor;
    private final DcMotor leftFrontMotor;
    private final DcMotor rightBackMotor;
    private final DcMotor leftBackMotor;

    private double leftBackMotorSpeed;
    private double rightBackMotorSpeed;
    private double rightFrontMotorSpeed;
    private double leftFrontMotorSpeed;

    // ----------------------------
    // ODOMETRY (two dead-wheel pods + IMU heading)
    // ----------------------------

    // The odometry encoder cables use the Expansion Hub's second and third
    // encoder channels. Port numbers in the SDK are zero-based, so these are
    // channels 1 and 2. feederMotor is already configured on the second
    // channel and gives us access to its hub's motor controller.
    private static final int FORWARD_POD_PORT = 1;
    private static final int STRAFE_POD_PORT = 2;

    private final DcMotorController podController;

    private int previousForwardTicks;
    private int previousStrafeTicks;

    private double previousHeading = 0.0;
    private boolean headingInitialized = false;

    private Pose2D robotPose = new Pose2D(
            DistanceUnit.INCH,
            0.0,
            0.0,
            AngleUnit.RADIANS,
            0.0
    );

    // CHANGE THESE TO MATCH YOUR PODS
    // (defaults are the goBILDA 4-Bar pod: 2000 ticks/rev, 32 mm wheel)
    private static final double POD_TICKS_PER_REV = 2000.0;
    private static final double POD_WHEEL_DIAMETER_INCHES = 1.2598;

    private static final double INCHES_PER_TICK =
            Math.PI * POD_WHEEL_DIAMETER_INCHES / POD_TICKS_PER_REV;

    // Flip to -1 if a pod counts the wrong way.
    // Forward pod must count UP when the robot is pushed forward.
    // Strafe pod must count UP when the robot is pushed to the RIGHT.
    private static final int FORWARD_POD_DIRECTION = 1;
    private static final int STRAFE_POD_DIRECTION = 1;

    // Calibrate experimentally. Start at 1.0.
    // multiplier = (real distance pushed) / (distance odometry reported)
    private static final double FORWARD_MULTIPLIER = 1.0;
    private static final double STRAFE_MULTIPLIER = 1.0;

    // MEASURE THESE (inches, from the robot's center of rotation).
    //
    // FORWARD_POD_Y_INCHES: how far the forward (parallel) pod is to the
    //   LEFT of center. Left is positive, right is negative.
    // STRAFE_POD_X_INCHES: how far the strafe (perpendicular) pod is
    //   FORWARD of center. Forward is positive, behind is negative.
    //
    // These cancel out the distance the pods "see" when the robot only
    // turns. If a pod sits exactly on the center line, its offset is 0.
    private static final double FORWARD_POD_Y_INCHES = 0.0;
    private static final double STRAFE_POD_X_INCHES = 0.0;

    public MecanumDrive(HardwareMap hardwareMap) {

        rightFrontMotor =
                hardwareMap.get(DcMotor.class, "rightFrontMotor");

        leftFrontMotor =
                hardwareMap.get(DcMotor.class, "leftFrontMotor");

        rightBackMotor =
                hardwareMap.get(DcMotor.class, "rightBackMotor");

        leftBackMotor =
                hardwareMap.get(DcMotor.class, "leftBackMotor");

        leftFrontMotor.setDirection(DcMotor.Direction.FORWARD);
        leftBackMotor.setDirection(DcMotor.Direction.REVERSE);
        rightFrontMotor.setDirection(DcMotor.Direction.REVERSE);
        rightBackMotor.setDirection(DcMotor.Direction.REVERSE);

        // Drive motors no longer feed odometry, so they just run open loop.
        leftFrontMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Read the unconfigured pod encoder channels through the controller
        // for the already-configured feeder motor on this Expansion Hub.
        DcMotor feederMotor = hardwareMap.get(DcMotor.class, "feederMotor");
        podController = feederMotor.getController();

        podController.setMotorMode(FORWARD_POD_PORT, DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        podController.setMotorMode(STRAFE_POD_PORT, DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // RUN_WITHOUT_ENCODER still allows encoder position reads.
        podController.setMotorMode(FORWARD_POD_PORT, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        podController.setMotorMode(STRAFE_POD_PORT, DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        previousForwardTicks = podController.getMotorCurrentPosition(FORWARD_POD_PORT);
        previousStrafeTicks = podController.getMotorCurrentPosition(STRAFE_POD_PORT);
    }

    /**
     * Drive from the standard FTC gamepad axes:
     * left stick up = forward, left stick right = strafe right,
     * right stick right = turn right.
     */
    public void mecanumDrive(Gamepad gamepad) {
        double y = -gamepad.left_stick_y;
        double x = gamepad.left_stick_x;
        double rx = gamepad.right_stick_x;

        mecanumDrive(y, x, rx);
    }

    /**
     * Drive with robot-relative values where positive y is forward,
     * positive x is strafe right, and positive rx turns right.
     */
    public void mecanumDrive(double y, double x, double rx) {

        leftFrontMotorSpeed = y + x + rx;
        rightFrontMotorSpeed = y - x - rx;
        leftBackMotorSpeed = y - x + rx;
        rightBackMotorSpeed = y + x - rx;

        double maxPower = Math.max(
                Math.max(Math.abs(leftFrontMotorSpeed), Math.abs(rightFrontMotorSpeed)),
                Math.max(Math.abs(leftBackMotorSpeed), Math.abs(rightBackMotorSpeed))
        );

        if (maxPower > MAX_DRIVE_POWER) {
            double scale = MAX_DRIVE_POWER / maxPower;
            leftFrontMotorSpeed *= scale;
            rightFrontMotorSpeed *= scale;
            leftBackMotorSpeed *= scale;
            rightBackMotorSpeed *= scale;
        }

        leftFrontMotor.setPower(leftFrontMotorSpeed);
        rightFrontMotor.setPower(rightFrontMotorSpeed);
        leftBackMotor.setPower(leftBackMotorSpeed);
        rightBackMotor.setPower(rightBackMotorSpeed);
    }

    // ----------------------------
    // ODOMETRY UPDATE
    // ----------------------------

    /*
     * headingRadians should come from IMUOrthogonalNew.getYawRadians(),
     * NOT read directly from the raw IMU. That way any correction
     * Limelight has applied to the IMU (via correctYaw()) automatically
     * flows into the position calculation below.
     *
     * Field frame (unchanged from the encoder version):
     *   heading 0 -> robot forward = field +Y, robot right = field +X
     *   heading is counterclockwise-positive
     */
    public void updateOdometry(double headingRadians) {

        // First call: latch the current heading so we don't treat
        // "IMU isn't at zero yet" as a giant rotation.
        if (!headingInitialized) {
            previousHeading = headingRadians;
            headingInitialized = true;
        }

        int currentForwardTicks = podController.getMotorCurrentPosition(FORWARD_POD_PORT);
        int currentStrafeTicks = podController.getMotorCurrentPosition(STRAFE_POD_PORT);

        int deltaForwardTicks = currentForwardTicks - previousForwardTicks;
        int deltaStrafeTicks = currentStrafeTicks - previousStrafeTicks;

        previousForwardTicks = currentForwardTicks;
        previousStrafeTicks = currentStrafeTicks;

        // What each pod physically rolled, in inches.
        double measuredForward =
                deltaForwardTicks * FORWARD_POD_DIRECTION
                        * INCHES_PER_TICK * FORWARD_MULTIPLIER;

        double measuredStrafe =
                deltaStrafeTicks * STRAFE_POD_DIRECTION
                        * INCHES_PER_TICK * STRAFE_MULTIPLIER;

        double deltaHeading =
                normalizeAngle(headingRadians - previousHeading);

        // Remove the part of each pod's reading caused purely by the robot
        // rotating (pods that are off-center travel an arc when you turn).
        double robotForward =
                measuredForward + deltaHeading * FORWARD_POD_Y_INCHES;

        double robotStrafe =
                measuredStrafe + deltaHeading * STRAFE_POD_X_INCHES;

        double averageHeading =
                previousHeading + deltaHeading / 2.0;

        previousHeading = headingRadians;

        double fieldX =
                robotStrafe * Math.cos(averageHeading)
                        - robotForward * Math.sin(averageHeading);

        double fieldY =
                robotStrafe * Math.sin(averageHeading)
                        + robotForward * Math.cos(averageHeading);

        double newX =
                robotPose.getX(DistanceUnit.INCH) + fieldX;

        double newY =
                robotPose.getY(DistanceUnit.INCH) + fieldY;

        robotPose = new Pose2D(
                DistanceUnit.INCH,
                newX,
                newY,
                AngleUnit.RADIANS,
                headingRadians
        );
    }

    // ----------------------------
    // VISION POSITION CORRECTION (Limelight -> Odometry)
    // ----------------------------

    /*
     * Call whenever Limelight has a valid AprilTag detection, using the
     * field X/Y it computed from the tag. Heading is left untouched here
     * since that correction already happened in IMUOrthogonalNew.
     */
    public void applyVisionCorrection(double xInches, double yInches) {

        robotPose = new Pose2D(
                DistanceUnit.INCH,
                xInches,
                yInches,
                AngleUnit.RADIANS,
                robotPose.getHeading(AngleUnit.RADIANS)
        );
    }

    private double normalizeAngle(double angle) {

        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }

        return angle;
    }

    // ----------------------------
    // POSE
    // ----------------------------

    public Pose2D getPose() {
        return robotPose;
    }

    public double getX() {
        return robotPose.getX(DistanceUnit.INCH);
    }

    public double getY() {
        return robotPose.getY(DistanceUnit.INCH);
    }

    public double getHeadingRadians() {
        return robotPose.getHeading(AngleUnit.RADIANS);
    }

    public double getHeadingDegrees() {
        return robotPose.getHeading(AngleUnit.DEGREES);
    }

    public void resetPose() {

        robotPose = new Pose2D(
                DistanceUnit.INCH,
                0.0,
                0.0,
                AngleUnit.RADIANS,
                0.0
        );

        // Re-latch to whatever heading the IMU reports next.
        headingInitialized = false;

        previousForwardTicks = podController.getMotorCurrentPosition(FORWARD_POD_PORT);
        previousStrafeTicks = podController.getMotorCurrentPosition(STRAFE_POD_PORT);
    }

    public void setPose(double x, double y, double headingRadians) {

        robotPose = new Pose2D(
                DistanceUnit.INCH,
                x,
                y,
                AngleUnit.RADIANS,
                headingRadians
        );

        previousHeading = headingRadians;
        headingInitialized = true;

        previousForwardTicks = podController.getMotorCurrentPosition(FORWARD_POD_PORT);
        previousStrafeTicks = podController.getMotorCurrentPosition(STRAFE_POD_PORT);
    }

    // ----------------------------
    // RAW POD TICKS (for checking directions / calibrating)
    // ----------------------------

    public int getForwardPodTicks() {
        return podController.getMotorCurrentPosition(FORWARD_POD_PORT) * FORWARD_POD_DIRECTION;
    }

    public int getStrafePodTicks() {
        return podController.getMotorCurrentPosition(STRAFE_POD_PORT) * STRAFE_POD_DIRECTION;
    }

    // ----------------------------
    // MOTOR POWER GETTERS
    // ----------------------------

    public double getLeftFrontPower() {
        return leftFrontMotorSpeed;
    }

    public double getRightFrontPower() {
        return rightFrontMotorSpeed;
    }

    public double getLeftBackPower() {
        return leftBackMotorSpeed;
    }

    public double getRightBackPower() {
        return rightBackMotorSpeed;
    }
}
