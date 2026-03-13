package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Pedro Hybrid TeleOp RED v2", group = "TeleOp")
public class pedropathingteleopred extends OpMode {

    // =========================================================
    // PIDF COEFFICIENTS (TUNE THESE)
    // =========================================================

    public static double kP = 9.5;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 13.5;

    public static double TARGET_VELOCITY = 1;
    public static double boosterVelocity = -1000;
    boolean shoot_ready = false;

    public static double manualOverrideTargetTPS = -1475;
    public static double manualOverrideFarTargetTPS = -1600;

    private static final double GOAL_X = 144.0;
    private static final double GOAL_Y = 144.0;
    private static final double AUTO_AIM_KP = 0.02;
    private static final double AUTO_AIM_MAX_ROT = 0.7;

    private static final long FORWARD_BOOSTER_DURATION_MS = 240;
    private static final long REVERSE_BOOSTER_DURATION_MS = 150;

    private static final double STICK_DEADZONE = 0.1;

    final static double a = Math.PI*(47.0/180.0);
    final static double Ty = 1.65735 + 0.1 - 0.432;
    final static double g = 9.8;

    // =========================================================
    // DRIVE MOTORS
    // =========================================================

    private DcMotor leftFront, rightFront, leftBack, rightBack;

    // =========================================================
    // MECHANISMS
    // =========================================================

    private DcMotorEx shooter;
    private DcMotorEx shooter2;
    PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);

    private DcMotorEx booster;
    private DcMotor frontIntake;

    private Servo led, led2;
    private ColorSensor colorSensor;
    private DigitalChannel laserInput;

    private Limelight3A limelight;
    private boolean limelightLock = false;
    private boolean lastX1 = false;

    private static final int TARGET_TAG_ID = 24;
    private static final double LL_KP_ROT = 0.022;
    private static final double LL_ROT_MAX = 0.35;
    private static final double TX_DEADZONE = 1.2;

    // =========================================================
    // SENSORS
    // =========================================================

    private IMU imu;

    // =========================================================
    // PEDRO PATHING
    // =========================================================

    private Follower follower;
    private boolean autoActive = false;
    private PathChain currentPath;

    // =========================================================
    // PRESETS
    // =========================================================

    private static class Preset {
        Pose pose;
        double headingDeg;

        Preset(double x, double y, double headingDeg) {
            this.pose = new Pose(x, y, Math.toRadians(headingDeg));
            this.headingDeg = headingDeg;
        }
    }

    private List<Preset> presets = new ArrayList<>();
    private Preset currentTarget;

    // =========================================================
    // STATE VARIABLES
    // =========================================================

    private boolean autoAimLock = false;
    //private boolean lastX1 = false;
    private boolean lastCancel = false;
    private boolean lastSnap = false;
    private boolean lastPreset = false;
    private boolean lastY1 = false;

    private static boolean isManualOverrideEnabled = false;
    private static boolean isManualOverrideFarEnabled = false;

    private double driveSpeed = 0.9;
    private double slowSpeed = 0.3;
    private boolean lastDriveSpeedToggle = false;

    private int intakeState = 0;
    private boolean lastLeftTriggerPressed = false;

    private boolean forwardBoosterRunning = false;
    private boolean reverseBoosterRunning = false;

    private long forwardBoosterStartTime = 0;
    private long reverseBoosterStartTime = 0;
    private long boosterEndTime = 0;

    // =========================================================
    // INIT
    // =========================================================

    @Override
    public void init() {

        // PEDRO
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(new Pose(72,72,0));

        presets.add(new Preset(100,150,45));

        // DRIVE
        leftFront  = hardwareMap.get(DcMotor.class, "leftfront_wheel");
        leftBack   = hardwareMap.get(DcMotor.class, "leftback_wheel");
        rightFront = hardwareMap.get(DcMotor.class, "rightfront_wheel");
        rightBack  = hardwareMap.get(DcMotor.class, "rightback_wheel");

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // SHOOTERS
        shooter  = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");


        limelight   = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
        limelight.pipelineSwitch(0);

        laserInput = hardwareMap.get(DigitalChannel.class, "lasersensor");
        laserInput.setMode(DigitalChannel.Mode.INPUT);
        boolean detected = laserInput.getState();

        PIDFCoefficients pidf = new PIDFCoefficients(kP, kI, kD, kF);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        boolean shooterOn = false;

        // INTAKE / BOOSTER
        booster  = hardwareMap.get(DcMotorEx.class, "booster");
        frontIntake = hardwareMap.get(DcMotor.class, "frontintake");

        // LED + COLOR
        led = hardwareMap.get(Servo.class, "led");
        led2 = hardwareMap.get(Servo.class, "led2");
        colorSensor = hardwareMap.get(ColorSensor.class, "color");

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        ));
    }

    // =========================================================
    // LOOP
    // =========================================================

    @Override
    public void loop() {

    /*
     =========================================================
     LOOP EXECUTION MAP
     ---------------------------------------------------------
     1. Pedro follower update
     2. Shooter velocity calculation
     3. Auto path state check
     4. IMU heading update
     5. Gamepad button controls
     6. Joystick input processing
     7. Limelight auto-aim adjustment
     8. Field-centric transform
     9. Mecanum drive power
     10. Intake control
     11. Booster control
     12. Telemetry output
     =========================================================
    */

        // =====================================================
        // PEDRO FOLLOWER UPDATE
        // =====================================================
        follower.update(); // ALWAYS FIRST


        // =====================================================
        // SHOOTER VELOCITY CALCULATION
        // =====================================================

        double Tx = Math.hypot((0-follower.getPose().getX())*0.0254, (0-follower.getPose().getY())*0.0254);

        //double equationthing = (Tx/Math.cos(a)) * Math.sqrt((g)/(2.0*Tx*Math.tan(a)-2.0*Ty));

        // double TARGET_VELOCIT = 2 * 1.2 * - (equationthing / (Math.PI * 0.096)) * 28.0;

        TARGET_VELOCITY = VelocityFinderRed.findTargetVelocity(
                follower.getPose().getX(),
                follower.getPose().getY()
        );

        telemetry.addData("Target Velocity",TARGET_VELOCITY);
        telemetry.addData("isManualOverrideEnabled ", isManualOverrideEnabled);

        if(isManualOverrideEnabled) {
            shooter.setVelocity(manualOverrideTargetTPS);
            shooter2.setVelocity(manualOverrideTargetTPS);
            isManualOverrideFarEnabled = false;
        }
        if(isManualOverrideFarEnabled)
        {
            shooter.setVelocity(manualOverrideFarTargetTPS);
            shooter2.setVelocity(manualOverrideFarTargetTPS);
            isManualOverrideEnabled = false;
        }

        if(!isManualOverrideEnabled && !isManualOverrideFarEnabled)
        {
            shooter.setVelocity(TARGET_VELOCITY);
            shooter2.setVelocity(TARGET_VELOCITY);
        }
        frontIntake.setPower(-1);

        pidf = new PIDFCoefficients(kP, kI, kD, kF);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);


        // =====================================================
        // AUTO PATHING STATE CHECK
        // =====================================================

        if (autoActive && !follower.isBusy()) {
            autoActive = false;
        }


        // =====================================================
        // ROBOT HEADING (IMU)
        // =====================================================

        double heading = -imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        heading = wrapTo180(heading);


        // =====================================================
        // GAMEPAD CONTROLS
        // =====================================================

        if (gamepad1.y && !lastY1) imu.resetYaw();
        lastY1 = gamepad1.y;

        if (gamepad1.a && !lastX1) {
            limelightLock = !limelightLock;
        }
        lastX1 = gamepad1.a;

        if (gamepad1.x){
            isManualOverrideEnabled = true;
            shooter.setVelocity(manualOverrideTargetTPS);
            shooter2.setVelocity(manualOverrideTargetTPS);
          //  follower.deactivateAllPIDFs();
            telemetry.addData("PIDF deactivated at close launch ", isManualOverrideEnabled);
        }

        if(gamepad1.b){
            isManualOverrideFarEnabled = true;
            shooter.setVelocity(manualOverrideFarTargetTPS);
            shooter2.setVelocity(manualOverrideFarTargetTPS);
      }


        // =====================================================
        // JOYSTICK INPUT PROCESSING
        // =====================================================

        double rawY  = applyDeadzone(-gamepad1.right_stick_y);
        double rawX  = applyDeadzone(gamepad1.right_stick_x);
        double rawRx = applyDeadzone(gamepad1.left_stick_x);

        double y  = Math.copySign(rawY * rawY, rawY);
        double x  = Math.copySign(rawX * rawX, rawX) * 1.1;
        double rx = Math.copySign(rawRx * rawRx, rawRx);

        // =====================================================
// LIMELIGHT AUTO AIM
// =====================================================

        if (limelightLock) {
            rx += getLimelightRotation();
        }


        // =====================================================
        // GEOMETRY AUTO AIM
        // =====================================================

        if (autoAimLock) {
            double targetHeadingDeg = getGoalHeadingDegrees(follower.getPose().getX(), follower.getPose().getY());
            double headingErrorDeg = wrapTo180(targetHeadingDeg - heading);
            double autoAimTurn = clamp(headingErrorDeg * AUTO_AIM_KP, -AUTO_AIM_MAX_ROT, AUTO_AIM_MAX_ROT);
            rx = autoAimTurn;

            telemetry.addData("Auto Aim Target (deg)", targetHeadingDeg);
            telemetry.addData("Auto Aim Error (deg)", headingErrorDeg);
        }


        // =====================================================
        // FIELD CENTRIC TRANSFORM
        // =====================================================

        double rotatedX = x * Math.cos(Math.toRadians(heading)) - y * Math.sin(Math.toRadians(heading));
        double rotatedY = x * Math.sin(Math.toRadians(heading)) + y * Math.cos(Math.toRadians(heading));


        // =====================================================
        // MECANUM DRIVE
        // =====================================================

        double denominator = Math.max(Math.abs(rotatedY) + Math.abs(rotatedX) + Math.abs(rx), 1.0);

        leftFront.setPower((rotatedY + rotatedX + rx) / denominator * driveSpeed);
        leftBack.setPower((rotatedY - rotatedX + rx) / denominator * driveSpeed);
        rightFront.setPower((rotatedY - rotatedX - rx) / denominator * driveSpeed);
        rightBack.setPower((rotatedY + rotatedX - rx) / denominator * driveSpeed);


        // =====================================================
        // INTAKE CONTROL
        // =====================================================

        boolean lt = gamepad1.left_bumper;

        if (gamepad1.left_trigger > 0.5){
            frontIntake.setPower(1);
            ;}

        if (gamepad1.left_bumper){
            frontIntake.setPower(-1);
        }

        if (!gamepad1.left_bumper && frontIntake.getPower() > 0){
            frontIntake.setPower(0);
        }

        if(gamepad1.rightBumperWasPressed() && driveSpeed != 0.9){
            driveSpeed = 0.9;
            leftFront.setPower((rotatedY + rotatedX + rx) / denominator * driveSpeed);
            leftBack.setPower((rotatedY - rotatedX + rx) / denominator * driveSpeed);
            rightFront.setPower((rotatedY - rotatedX - rx) / denominator * driveSpeed);
            rightBack.setPower((rotatedY + rotatedX - rx) / denominator * driveSpeed);
        }
        else if (gamepad1.rightBumperWasPressed() && driveSpeed != 0.3){
            driveSpeed = 0.3;
            leftFront.setPower((rotatedY + rotatedX + rx) / denominator * driveSpeed);
            leftBack.setPower((rotatedY - rotatedX + rx) / denominator * driveSpeed);
            rightFront.setPower((rotatedY - rotatedX - rx) / denominator * driveSpeed);
            rightBack.setPower((rotatedY + rotatedX - rx) / denominator * driveSpeed);
        }


        // =====================================================
        // BOOSTER CONTROL
        // =====================================================

        long now = System.currentTimeMillis();
        telemetry.addData("Right Bumper", gamepad2.right_bumper);

        // 1. Trigger the 3-second window when the button is pressed
       /* if(gamepad2.rightBumperWasPressed()) {
            if(isManualOverrideEnabled) {
                shooter.setVelocity(manualOverrideTargetTPS);
                shooter2.setVelocity(manualOverrideTargetTPS);
            }

            // Set the end time to 3000 milliseconds (3 seconds) from "now"
            boosterEndTime = System.currentTimeMillis() + 3000;
        }*/

// Optional: Keep your telemetry for shooter status
        if(System.currentTimeMillis() < boosterEndTime) {
            telemetry.addData("Target Velocity set to ", TARGET_VELOCITY);
            telemetry.addData("Shooter Actual Velocity ", shooter.getVelocity());
            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
        }

        boolean detected = laserInput.getState();

        if(!detected){
            booster.setVelocity(-100);
            telemetry.addData("detected", detected);
        }

        if(detected && !gamepad2.right_bumper){
            booster.setVelocity(0);
            shoot_ready = true;
            telemetry.addData("shoot_ready status", shoot_ready);
        } else {
            booster.setVelocity(boosterVelocity);
        }

        if(gamepad2.b){
            boosterEndTime = System.currentTimeMillis() + 3000;
            if (System.currentTimeMillis() < boosterEndTime) {
                // We are still within the 3-second window
                booster.setVelocity(boosterVelocity);

                // Telemetry inside the active window
                telemetry.addData("Booster Status", "Running for 3 seconds...");
                telemetry.addData("Time Remaining", (boosterEndTime - System.currentTimeMillis()) / 1000.0);
            } else {
                // 3 seconds have passed, or button wasn't pressed yet
                booster.setVelocity(0);
                shoot_ready = false;

            }
        }



        // =====================================================
        // TELEMETRY
        // =====================================================

        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Y", follower.getPose().getY());
        telemetry.addData("Heading",
                Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("Shooter1 Velocity", shooter.getVelocity());
        telemetry.addData("Shooter2 Velocity", shooter2.getVelocity());
        telemetry.addData("Auto Active", autoActive);
        telemetry.addData("Auto Aim Enabled", autoAimLock);
        telemetry.addData("Limelight Lock", limelightLock);
        telemetry.addData("Target Tag", TARGET_TAG_ID);
        telemetry.update();
    }

    // =========================================================
    // PEDRO ROTATE
    // =========================================================

    private void rotateToHeading(double targetHeadingDeg) {

        Pose start = follower.getPose();

        Pose end = new Pose(
                start.getX() + 0.1,
                start.getY(),
                start.getHeading()
        );

        PathChain rotatePath = follower.pathBuilder()
                .addPath(new BezierLine(start, end))
                .setConstantHeadingInterpolation(
                        Math.toRadians(targetHeadingDeg)
                )
                .build();

        follower.followPath(rotatePath, true);
    }

    // =========================================================
    // MOVE TO PRESET
    // =========================================================

    private void moveToPreset(Preset preset) {

        currentPath = follower.pathBuilder()
                .addPath(new BezierLine(
                        follower.getPose(),
                        preset.pose
                ))
                .setConstantHeadingInterpolation(
                        Math.toRadians(preset.headingDeg)
                )
                .build();

        follower.followPath(currentPath, true);
    }

    // =========================================================
    // HELPERS
    // =========================================================

    private double applyDeadzone(double value){
        return Math.abs(value) > STICK_DEADZONE ? value : 0.0;
    }

    private double getGoalHeadingDegrees(double robotX, double robotY) {
        // x: forward/back, y: left/right (mirrored field system)
        double deltaX = GOAL_X - robotX;
        double deltaY = GOAL_Y - robotY;
        return Math.toDegrees(Math.atan2(deltaY, deltaX));
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private Preset findClosestPreset(Pose currentPose){

        Preset closest = null;
        double bestDist = Double.MAX_VALUE;

        for(Preset p : presets){

            double dx = currentPose.getX() - p.pose.getX();
            double dy = currentPose.getY() - p.pose.getY();
            double dist = Math.hypot(dx, dy);

            if(dist < bestDist){
                bestDist = dist;
                closest = p;
            }
        }

        return closest;
    }

    private double wrapTo180(double angle) {

        angle %= 360.0;
        if (angle >= 180) angle -= 360;
        if (angle < -180) angle += 360;

        return angle;
    }

    // =========================================================
// LIMELIGHT AUTO AIM ROTATION
// =========================================================
    private double getLimelightRotation() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) return 0.0;

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {

            telemetry.addData("Detected Tag", tag.getFiducialId());

            if (tag.getFiducialId() == TARGET_TAG_ID) {

                double tx = result.getTx();

                if (Math.abs(tx) < TX_DEADZONE) return 0.0;

                double rot = -tx * LL_KP_ROT;

                return clamp(rot, -LL_ROT_MAX, LL_ROT_MAX);
            }
        }

        return 0.0;
    }
}
