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

@Autonomous(name = "Red Side 12 Near", group = "Autonomous")
@Configurable
public class Redside12ball extends OpMode {

    private static final double HIGH_VELOCITY         = 700;
    private static final double RAMP_WAIT_SECONDS     = 2.0;
    private static final long   ARM_MOVE_DELAY_MS     = 300;
    private static final double SHOOT_SETTLE_SECONDS  = 0.1;
    private static final double SHOOT_DRAIN_SECONDS   = 1.0;
    private static final int    COLOR_ALPHA_THRESHOLD = 100;
    private static final double FOURTH_SENSOR_CM      = 12.7;
    // How long to keep ejecting after a 4th ball is detected.
    // Long enough that the ball fully clears and the intake can't grab it back.
    private static final long   SPIT_DURATION_MS      = 600;

    // How many consecutive loop() calls a color sensor must agree before
    // getBallCount() trusts it. Prevents single noisy readings from
    // corrupting the ball count used for LEDs and the 4th-ball trigger.
    private static final int    DEBOUNCE_CYCLES       = 3;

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

    // Debounce state: consecutive loop counts where each sensor reads "ball present"
    private int debounceLeft  = 0;
    private int debounceBack  = 0;
    private int debounceRight = 0;

    private int     cachedBallCount       = 0;
    private boolean cachedFourthDetecting = false;

    private boolean spittingOut     = false;
    private long    spitEndTimeMs   = 0;
    private boolean fourthTriggered = false;
    private long    spitCooldownEndMs = 0; // intake locked out for 3s after ejection

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(122, 123.23734481151133, Math.toRadians(36)));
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
        // --- Update debounced ball count ---
        // Each sensor's debounce counter increments when it sees a ball and
        // resets to 0 when it does not.  A sensor only "counts" once its
        // counter reaches DEBOUNCE_CYCLES, filtering out single-frame noise.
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

        boolean inIntakePath = (pathState == 2 || pathState == 3)
                || (pathState == 5 || pathState == 6)
                || (pathState == 8 || pathState == 9);

        if (inIntakePath) {
            updateSpitOut();
        } else {
            spittingOut       = false;
            spitEndTimeMs     = 0;
            fourthTriggered   = false;
            spitCooldownEndMs = 0;
        }

        // If in cooldown window after ejection, keep fi stopped (power 0) so we
        // don't immediately re-intake the just-ejected ball.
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
            // Re-extend timer if ball re-enters sensor mid-eject
            if (cachedFourthDetecting) {
                spitEndTimeMs = System.currentTimeMillis() + SPIT_DURATION_MS;
            }
            if (System.currentTimeMillis() >= spitEndTimeMs) {
                spittingOut       = false;
                spitEndTimeMs     = 0;
                fourthTriggered   = false;
                spitCooldownEndMs = System.currentTimeMillis() + 3000; // 3s intake lockout
            }
        }
    }

    // PATH FLOW:
    //  0   → line1: start → (48.350, 84)
    //  1   → SHOOT #1
    //  11  → line2: → (26.014, 84)
    //  2   → line3: → (18.974, 74.378) [curve with 2 control points]
    //  3   → line4: → (48.350, 84)
    //  4   → SHOOT #2
    //  40  → line5: → (36, 60) [curve]
    //  5   → line6: → (14.0, 60)
    //  6   → line7: → (48.350, 84) [curve with control point]
    //  7   → SHOOT #3
    //  70  → line8: → (36, 36) [curve]
    //  8   → line9: → (14.0, 36)
    //  9   → line10: → (48.350, 84) [single curve]
    //  100 → SHOOT #4 → STOP
    public void autonomousPathUpdate() {
        switch (pathState) {

            case 0:
                follower.followPath(paths.line1, true);
                pathState = 1;
                break;

            case 1:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 11;
                }
                break;

            case 11:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line2, true);
                    pathState = 2;
                }
                break;

            case 2:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line3, true);
                    pathState = 3;
                }
                break;

            case 3:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line4, true);
                    pathState = 4;
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 40;
                }
                break;

            case 40:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line5, true);
                    pathState = 5;
                }
                break;

            case 5:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line6, true);
                    pathState = 6;
                }
                break;

            case 6:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line7, true);
                    pathState = 7;
                }
                break;

            case 7:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 70;
                }
                break;

            case 70:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line8, true);
                    pathState = 8;
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line9, true);
                    pathState = 9;
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    follower.followPath(paths.line10, true);
                    pathState = 100;
                }
                break;

            case 100:
                if (!follower.isBusy()) {
                    resetShootWait();
                    pathState = 101;
                }
                break;

            case 101:
                if (handleShoot()) {
                    resetShootWait();
                    follower.followPath(paths.line11, true);
                    pathState = 10;
                }
                break;

            case 10:
                if (!follower.isBusy()) {
                    requestOpModeStop();
                }
                break;
        }
    }

    private boolean handleShoot() {
        switch (shootWaitState) {
            case 0:
                // Wait for the robot to settle at the shooting position before doing anything.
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
                // Run the arm lift/lower sequence to push balls toward the shooter.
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
                line6, line7, line8, line9, line10, line11;

        public Paths(Follower f) {
            // line1: Start → Path 1 (straight line)
            line1 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(22.1071391677285, 123.23734481151133).mirror(),
                            new Pose(48.350498803493174, 84.000).mirror()))
                    .setLinearHeadingInterpolation(Math.toRadians(36), Math.toRadians(0))
                    .build();

            // line2: Path 1 → Path 2 (straight line)
            line2 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(48.350498803493174, 84.000).mirror(),
                            new Pose(26.013860832271487, 84.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line3: Path 2 → Path 3 (curve with 2 control points)
            line3 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(26.013860832271487, 84.000).mirror(),
                            new Pose(19.760418932778055, 82.58613295210866).mirror(),
                            new Pose(29.07129315971035, 77.50296795847969).mirror(),
                            new Pose(18.974466761972838, 74.37822046803618).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line4: Path 3 → Path 4 (straight line)
            line4 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(18.974466761972838, 74.37822046803618).mirror(),
                            new Pose(48.350498803493174, 84.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line5: Path 4 → Path 5 (curve with 1 control point)
            line5 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(48.350498803493174, 84.000).mirror(),
                            new Pose(48.350498803493174, 68.88911334182801).mirror(),
                            new Pose(36.000, 60.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line6: Path 5 → Path 6 (straight line)
            line6 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(36.000, 60.000).mirror(),
                            new Pose(22.1071391677285, 60.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line7: Path 6 → Path 7 (curve with 1 control point)
            line7 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(22.1071391677285, 60.000).mirror(),
                            new Pose(39.86931659259721, 64.46732137862448).mirror(),
                            new Pose(48.350498803493174, 84.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line8: Path 7 → Path 8 (curve with 1 control point)
            line8 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(48.350498803493174, 84.000).mirror(),
                            new Pose(57.44951362774654, 52.314852223638).mirror(),
                            new Pose(36.000, 36.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line9: Path 8 → Path 9 (straight line)
            line9 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(36.000, 36.000).mirror(),
                            new Pose(18.974466761972838, 36.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line10: Path 9 → Path 10 (single curve direct to scoring position)
            line10 = f.pathBuilder()
                    .addPath(new BezierCurve(
                            new Pose(18.974466761972838, 36.000).mirror(),
                            new Pose(48.350498803493174, 56.540603536687726).mirror(),
                            new Pose(48.350498803493174, 84.000).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();

            // line11: Path 10 → Path 11 (straight line to final intake position)
            line11 = f.pathBuilder()
                    .addPath(new BezierLine(
                            new Pose(48.350498803493174, 84.000).mirror(),
                            new Pose(36.000, 54.035646579855175).mirror()))
                    .setConstantHeadingInterpolation(Math.toRadians(0))
                    .build();
        }
    }
}