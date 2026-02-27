package org.firstinspires.ftc.teamcode.Commands.AutoCommands;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.ArrayList;
import java.util.List;

@Autonomous(name = "Blue Side 12 Far", group = "Autonomous")
@Configurable
public class BlueFar12ball extends OpMode {

    private static final double HIGH_VELOCITY         = 910;
    private static final double RAMP_WAIT_SECONDS     = 2.0;
    private static final long   ARM_MOVE_DELAY_MS     = 300;
    private static final double SHOOT_SETTLE_SECONDS  = 0.1;
    private static final double SHOOT_DRAIN_SECONDS   = 0.8;
    private static final int    COLOR_ALPHA_THRESHOLD = 100;
    private static final double FOURTH_SENSOR_CM      = 12.7;
    private static final long   SPIT_DURATION_MS      = 600;
    private static final int    DEBOUNCE_CYCLES       = 3;

    // Shared shooting pose
    private static final double SHOOT_X = 50.077428504832646;
    private static final double SHOOT_Y = 9.7;

    public Follower follower;
    private Paths paths;

    private DcMotor     frontLeft, frontRight, backLeft, backRight;
    private DcMotorEx   s1, s2;
    private DcMotor     fi;
    private Servo       ha;
    private CRServo     tl, tr;
    private ServoImplEx armLeft, armBack, armRight;
    private ColorSensor leftCs, backCs, rightCs;
    private DistanceSensor fourthDs;
    private Limelight3A limelight;
    private GoBildaPrismDriver prism;

    private int pathState = -1;

    private final List<String> armsToLift = new ArrayList<>();
    private int     sequenceStep     = 0;
    private boolean sequenceActive   = false;
    private long    armMoveStartTime = 0;
    private boolean armLifted        = false;

    private int         shootWaitState    = 0;
    private ElapsedTime shootWaitTimer    = new ElapsedTime();
    private ElapsedTime rampTimer         = new ElapsedTime();
    private ElapsedTime shootDrainTimer   = new ElapsedTime();
    private boolean     shootDrainStarted = false;

    private int debounceLeft  = 0;
    private int debounceBack  = 0;
    private int debounceRight = 0;

    private int     cachedBallCount       = 0;
    private boolean cachedFourthDetecting = false;

    private boolean spittingOut       = false;
    private long    spitEndTimeMs     = 0;
    private boolean fourthTriggered   = false;
    private long    spitCooldownEndMs = 0;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(50.077428504832646, 9.7, Math.toRadians(180)));
        paths = new Paths(follower);
        initializeHardware();
        s1.setVelocity(0);
        s2.setVelocity(0);
        fi.setPower(0);
        telemetry.addLine("Initialized.");
        telemetry.update();
    }

    @Override
    public void start() {
        tl.setPower(0);
        tr.setPower(0);
        s1.setVelocity(HIGH_VELOCITY);
        s2.setVelocity(HIGH_VELOCITY);
        fi.setPower(-1.0);
        rampTimer.reset();
        pathState = -1;
    }

    @Override
    public void loop() {
        if (leftCs.alpha()  >= COLOR_ALPHA_THRESHOLD) { debounceLeft++;  } else { debounceLeft  = 0; }
        if (backCs.alpha()  >= COLOR_ALPHA_THRESHOLD) { debounceBack++;  } else { debounceBack  = 0; }
        if (rightCs.alpha() >= COLOR_ALPHA_THRESHOLD) { debounceRight++; } else { debounceRight = 0; }

        cachedBallCount = 0;
        if (debounceLeft  >= DEBOUNCE_CYCLES) cachedBallCount++;
        if (debounceBack  >= DEBOUNCE_CYCLES) cachedBallCount++;
        if (debounceRight >= DEBOUNCE_CYCLES) cachedBallCount++;

        cachedFourthDetecting = fourthDs.getDistance(DistanceUnit.CM) < FOURTH_SENSOR_CM;

        s1.setVelocity(HIGH_VELOCITY);
        s2.setVelocity(HIGH_VELOCITY);
        tl.setPower(0);
        tr.setPower(0);

        // Intake paths: collecting balls before returning to shoot
        boolean inIntakePath = (pathState == 2 || pathState == 3)   // first intake run
                || (pathState == 5 || pathState == 6)                // second intake run
                || (pathState == 8 || pathState == 9);               // third intake run

        if (inIntakePath) {
            updateSpitOut();
        } else {
            spittingOut       = false;
            spitEndTimeMs     = 0;
            fourthTriggered   = false;
            spitCooldownEndMs = 0;
        }

        boolean inCooldown = System.currentTimeMillis() < spitCooldownEndMs;
        if (spittingOut) {
            fi.setPower(1.0);
        } else if (inCooldown) {
            fi.setPower(0);
        } else {
            fi.setPower(-1.0);
        }

        if (pathState == -1) {
            if (rampTimer.seconds() > RAMP_WAIT_SECONDS) {
                pathState = 0;
            }
        } else {
            follower.update();
            autonomousPathUpdate();
        }

        updatePrismLEDs(cachedBallCount);
        updateRobotTelemetry();
    }

    private void updateSpitOut() {
        if (!fourthTriggered && cachedBallCount >= 3 && cachedFourthDetecting) {
            fourthTriggered = true;
            spittingOut     = true;
            spitEndTimeMs   = System.currentTimeMillis() + SPIT_DURATION_MS;
        }
        if (spittingOut) {
            if (cachedFourthDetecting) {
                spitEndTimeMs = System.currentTimeMillis() + SPIT_DURATION_MS;
            }
            if (System.currentTimeMillis() >= spitEndTimeMs) {
                spittingOut       = false;
                spitEndTimeMs     = 0;
                fourthTriggered   = false;
                spitCooldownEndMs = System.currentTimeMillis() + 3000;
            }
        }
    }

    // PATH FLOW:
    //  0    → line1: Start (50.077, 9.7) → Path 1 (37, 60) [curve via Control 51.485, 54.077]
    //  1    → line2: (37, 60) → Path 2 (14.471, 60) [straight]
    //  2    → SHOOT #1: line3 (14.471, 60) → shoot point (50.077, 9.7) [curve via 50.077, 62.685]
    //  3    → line4: (50.077, 9.7) → Path 4 (37, 84) [curve via 52.413, 78.047]
    //  4    → line5: (37, 84) → Path 5 (21.918, 84) [straight]
    //  5    → SHOOT #2: line6 (21.918, 84) → shoot point (50.077, 9.7) [straight]
    //  6    → line7: (50.077, 9.7) → Path 7 (37, 36) [curve via 48.015, 37.871]
    //  7    → line8: (37, 36) → Path 8 (17.358, 36) [straight]
    //  8    → SHOOT #3: line9 (17.358, 36) → shoot point (50.077, 9.7) [straight]
    //  9    → line10: (50.077, 9.7) → Path 10 (10.251, 9.7) [straight]
    //  10   → SHOOT #4: line11 (10.251, 9.7) → shoot point (50.077, 9.7) [straight]
    //  11   → line12: (50.077, 9.7) → Path 12 (33.867, 9.7) → STOP
    public void autonomousPathUpdate() {
        switch (pathState) {

            // --- Drive to first intake zone ---
            case 0:
                follower.followPath(paths.line1, true);
                pathState = 1;
                break;

            case 1:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line2, true);
                    pathState = 2;
                }
                break;

            // --- Shoot #1 ---
            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line3, true);
                    pathState = 3;
                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 30;
                }
                break;

            case 30:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line4, true);
                    pathState = 4;
                }
                break;

            // --- Drive to second intake zone ---
            case 4:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line5, true);
                    pathState = 5;
                }
                break;

            // --- Shoot #2 ---
            case 5:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line6, true);
                    pathState = 6;
                }
                break;

            case 6:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 60;
                }
                break;

            case 60:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line7, true);
                    pathState = 7;
                }
                break;

            // --- Drive to third intake zone ---
            case 7:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line8, true);
                    pathState = 8;
                }
                break;

            // --- Shoot #3 ---
            case 8:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line9, true);
                    pathState = 9;
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 90;
                }
                break;

            case 90:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line10, true);
                    pathState = 10;
                }
                break;

            // --- Drive to fourth intake zone ---
            case 10:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line11, true);
                    pathState = 11;
                }
                break;

            // --- Shoot #4 ---
            case 11:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 110;
                }
                break;

            case 110:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line12, true);
                    pathState = 12;
                }
                break;

            // --- Park ---
            case 12:
                if (!follower.isBusy()) {
                    requestOpModeStop();
                }
                break;
        }
    }

    private boolean handleShoot() {
        switch (shootWaitState) {
            case 0:
                if (shootWaitTimer.seconds() > SHOOT_SETTLE_SECONDS) {
                    buildArmSequence();
                    if (armsToLift.isEmpty()) {
                        shootWaitState = 2;
                    } else {
                        sequenceStep     = 0;
                        armLifted        = false;
                        sequenceActive   = true;
                        armMoveStartTime = System.currentTimeMillis();
                        shootWaitState   = 1;
                    }
                }
                break;

            case 1:
                if (sequenceActive) processArmSequence();
                if (!sequenceActive) shootWaitState = 2;
                break;

            case 2:
                if (!shootDrainStarted) {
                    shootDrainTimer.reset();
                    shootDrainStarted = true;
                }
                if (shootDrainTimer.seconds() > SHOOT_DRAIN_SECONDS) {
                    shootDrainStarted = false;
                    shootWaitState    = 3;
                }
                break;

            case 3:
                lowerAllArms();
                return true;
        }
        return false;
    }

    private void resetShootWait() {
        shootWaitState    = 0;
        shootDrainStarted = false;
        shootWaitTimer.reset();
        armsToLift.clear();
        sequenceStep   = 0;
        armLifted      = false;
        sequenceActive = false;
    }

    private void buildArmSequence() {
        armsToLift.clear();
        armsToLift.add("left");
        armsToLift.add("back");
        armsToLift.add("right");
    }

    private void processArmSequence() {
        long elapsed = System.currentTimeMillis() - armMoveStartTime;
        if (sequenceStep >= armsToLift.size()) {
            sequenceActive = false;
            armsToLift.clear();
            return;
        }
        String arm = armsToLift.get(sequenceStep);
        if (!armLifted && elapsed > ARM_MOVE_DELAY_MS) {
            liftArm(arm);
            armLifted        = true;
            armMoveStartTime = System.currentTimeMillis();
        } else if (armLifted && elapsed > ARM_MOVE_DELAY_MS) {
            lowerArm(arm);
            sequenceStep++;
            armLifted        = false;
            armMoveStartTime = System.currentTimeMillis();
        }
    }

    private void initializeHardware() {
        frontLeft  = hardwareMap.get(DcMotor.class,     "fl");
        frontRight = hardwareMap.get(DcMotor.class,     "fr");
        backLeft   = hardwareMap.get(DcMotor.class,     "bl");
        backRight  = hardwareMap.get(DcMotor.class,     "br");
        s1         = hardwareMap.get(DcMotorEx.class,   "s1");
        s2         = hardwareMap.get(DcMotorEx.class,   "s2");
        fi         = hardwareMap.get(DcMotor.class,     "fi");
        ha         = hardwareMap.get(Servo.class,       "ha");
        tl         = hardwareMap.get(CRServo.class,     "tl");
        tr         = hardwareMap.get(CRServo.class,     "tr");
        armLeft    = hardwareMap.get(ServoImplEx.class, "al");
        armBack    = hardwareMap.get(ServoImplEx.class, "ab");
        armRight   = hardwareMap.get(ServoImplEx.class, "ar");
        leftCs     = hardwareMap.get(ColorSensor.class, "leftCs");
        backCs     = hardwareMap.get(ColorSensor.class, "backCs");
        rightCs    = hardwareMap.get(ColorSensor.class, "rightCs");
        fourthDs   = hardwareMap.get(DistanceSensor.class, "4b");
        prism      = hardwareMap.get(GoBildaPrismDriver.class, "prism");

        armLeft.setPwmRange(new PwmControl.PwmRange(500, 2500));
        armBack.setPwmRange(new PwmControl.PwmRange(500, 2500));
        armRight.setPwmRange(new PwmControl.PwmRange(500, 2500));

        for (Limelight3A ll : hardwareMap.getAll(Limelight3A.class)) {
            limelight = ll;
            break;
        }
        if (limelight != null) {
            limelight.pipelineSwitch(1);
            limelight.start();
        }

        s1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        s2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        s1.setDirection(DcMotor.Direction.REVERSE);
        s2.setDirection(DcMotor.Direction.REVERSE);
        fi.setDirection(DcMotor.Direction.REVERSE);

        PIDFCoefficients shooterPIDF = new PIDFCoefficients(550, 0, 0, 15.9);
        s1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPIDF);
        s2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPIDF);

        ha.setPosition(0.8);
        armLeft.setPosition(.80);
        armBack.setPosition(.9);
        armRight.setPosition(1.0);
    }

    private void lowerAllArms() {
        armLeft.setPosition(.8);
        armBack.setPosition(1.0);
        armRight.setPosition(1.0);
    }

    private void liftArm(String a) {
        if (a.equals("left"))  armLeft.setPosition(0.15);
        if (a.equals("back"))  armBack.setPosition(0.4);
        if (a.equals("right")) armRight.setPosition(0.4);
    }

    private void lowerArm(String a) {
        if (a.equals("left"))  armLeft.setPosition(.8);
        if (a.equals("back"))  armBack.setPosition(1.0);
        if (a.equals("right")) armRight.setPosition(1.0);
    }

    private void updatePrismLEDs(int ballCount) {
        switch (ballCount) {
            case 0:  prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_1); break;
            case 1:  prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_2); break;
            case 2:  prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_3); break;
            default: prism.loadAnimationsFromArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0); break;
        }
    }

    private void updateRobotTelemetry() {
        telemetry.addData("Path State",      pathState);
        telemetry.addData("Ball Count",      cachedBallCount);
        telemetry.addData("4th Detecting",   cachedFourthDetecting);
        telemetry.addData("Spitting Out",    spittingOut);
        telemetry.addData("Arms To Lift",    armsToLift.toString());
        telemetry.addData("Seq Step",        sequenceStep);
        telemetry.addData("Shoot State",     shootWaitState);
        telemetry.addData("Shoot Timer",     shootWaitTimer.seconds());
        telemetry.addData("Debounce L/B/R",  debounceLeft + "/" + debounceBack + "/" + debounceRight);
        telemetry.update();
    }

    public static class Paths {
        public PathChain line1, line2, line3, line4, line5,
                line6, line7, line8, line9, line10, line11, line12;

        public Paths(Follower f) {
            // line1: Start (50.077, 9.7) → Path 1 (37, 60) [curve via Control 1: 51.485, 54.077]
            line1 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(50.077428504832646, 9.7),
                            new Pose(51.485160207601695, 54.07722907666966),
                            new Pose(37.000, 60.000)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line2: Path 1 (37, 60) → Path 2 (14.471, 60) [straight]
            line2 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(37.000, 60.000),
                            new Pose(14.471299375330208, 60.000)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line3: Path 2 (14.471, 60) → Shoot (50.077, 9.7) [curve via Control 1: 50.077, 62.685]
            line3 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(14.471299375330208, 60.000),
                            new Pose(50.077428504832646, 62.68514777636198),
                            new Pose(50.077428504832646, 9.7)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line4: Shoot (50.077, 9.7) → Path 4 (37, 84) [curve via Control 1: 52.413, 78.047]
            line4 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(50.077428504832646, 9.7),
                            new Pose(52.413867047891344, 78.04751841377383),
                            new Pose(37.000, 84.000)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line5: Path 4 (37, 84) → Path 5 (21.918, 84) [straight]
            line5 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(37.000, 84.000),
                            new Pose(21.918824004723874, 84.000)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line6: Path 5 (21.918, 84) → Shoot (50.077, 9.7) [straight]
            line6 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(21.918824004723874, 84.000),
                            new Pose(50.077428504832646, 9.7)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line7: Shoot (50.077, 9.7) → Path 7 (37, 36) [curve via Control 1: 48.015, 37.871]
            line7 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(50.077428504832646, 9.7),
                            new Pose(48.015849830624354, 37.871305590950065),
                            new Pose(37.000, 36.000)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line8: Path 7 (37, 36) → Path 8 (17.358, 36) [straight]
            line8 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(37.000, 36.000),
                            new Pose(17.358423718805355, 36.000)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line9: Path 8 (17.358, 36) → Shoot (50.077, 9.7) [straight]
            line9 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(17.358423718805355, 36.000),
                            new Pose(50.077428504832646, 9.7)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line10: Shoot (50.077, 9.7) → Path 10 (10.251, 9.7) [straight]
            line10 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(50.077428504832646, 9.7),
                            new Pose(10.25151505733908, 9.7)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line11: Path 10 (10.251, 9.7) → Shoot (50.077, 9.7) [straight]
            line11 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(10.25151505733908, 9.7),
                            new Pose(50.077428504832646, 9.7)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();

            // line12: Shoot (50.077, 9.7) → Park (33.867, 9.7) [straight]
            line12 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(50.077428504832646, 9.7),
                            new Pose(33.86732759424434, 9.7)))
                    .setConstantHeadingInterpolation(Math.toRadians(180))
                    .build();
        }
    }
}