package pedroPathing.opModes.competition;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.pedropathing.util.Constants;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import  com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import pedroPathing.constants.FConstants;
import pedroPathing.constants.LConstants;

/**
 * This is an example auto that showcases movement and control of two servos autonomously.
 * It is a 0+4 (Specimen + Sample) bucket auto. It scores a neutral preload and then pickups 3 samples from the ground and scores them before parking.
 * There are examples of different ways to build paths.
 * A path progression method has been created and can advance based on time, position, or other factors.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @version 2.0, 11/28/2024
 */

@Autonomous(name = "Bucket 0+4", group = "competition")
public class Meet4Bucket extends OpMode {
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private Servo intakeRight,intakeServo, rightLift, claw, wrist,spinServo, liftGrabber;
    private DcMotorEx hang, lift, rightIntakeServo;

    int intakeTarget, liftTarget;


    ElapsedTime timer = new ElapsedTime();
    private double lastError = 0;

    double integralSum = 0;
    double Kp = 0.05;
    double Ki = 0;
    double Kd = 0.001;

    double powerMult = 0.6;

    public double LiftPid(double reference, double state) {
        double error = reference - state;
        integralSum += error * timer.seconds();
        double derivative = (error - lastError) / timer.seconds();
        lastError = error;



        timer.reset();

        double output = (error * Kp) + (derivative * Kd) + (integralSum * Ki);
        return output * powerMult;
    }


    public boolean setLiftTarget(int target) {
        liftTarget = target;
        lift.setPower(LiftPid(liftTarget, lift.getCurrentPosition()));
        return Math.abs(liftTarget - lift.getCurrentPosition()) < 100;
    }

    public boolean liftTo(int target) {
        if(setLiftTarget(target)) {
            return true;
        }
        return false;
    }
    /** This is the variable where we store the state of our auto.
     * It is used by the pathUpdate method. */
    private int pathState;

    /* Create and Define Poses + Paths
     * Poses are built with three constructors: x, y, and heading (in Radians).
     * Pedro uses 0 - 144 for x and y, with 0, 0 being on the bottom left.
     * (For Into the Deep, this would be Blue Observation Zone (0,0) to Red Observation Zone (144,144).)
     * Even though Pedro uses a different coordinate system than RR, you can convert any roadrunner pose by adding +72 both the x and y.
     * This visualizer is very easy to use to find and create paths/pathchains/poses: <https://pedro-path-generator.vercel.app/>
     * Lets assume our robot is 18 by 18 inches
     * Lets assume the Robot is facing the human player and we want to score in the bucket */

    private final Pose startPose = new Pose(8, 112, Math.toRadians(-45));
    private final Pose scorePose = new Pose(9.5, 120, Math.toRadians(-45));
    private final Pose pickUp1 = new Pose(30, 106.2, Math.toRadians(0));
    private final Pose pickUp2 = new Pose(30, 116.3, Math.toRadians(0));
    private final Pose pickUp3 = new Pose(45, 110, Math.toRadians(90));
//    private final Pose controlPoint2 = new Pose(60, 130, Math.toRadians(0));
//    private final Pose parkPose = new Pose(60, 102, Math.toRadians(-90));
//    private final Pose subPickup = new Pose(65, 102, Math.toRadians(0));


    /* These are our Paths and PathChains that we will define in buildPaths() */
    private Path preload, park, scoreFour;
    private PathChain cycleOne, scoreOne, cycleTwo, scoreTwo, cycleThree, scoreThree, cycleFour;

    /** Build the paths for the auto (adds, for example, constant/linear headings while doing paths)
     * It is necessary to do this so that all the paths are built before the auto starts. **/
    public void buildPaths() {

        preload = new Path(new BezierLine(new Point(startPose), new Point(scorePose)));
        preload.setConstantHeadingInterpolation(startPose.getHeading());

        cycleOne = follower.pathBuilder()
                .addPath(new BezierLine(new Point(scorePose), new Point(pickUp1)))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickUp1.getHeading())
                .build();

        scoreOne = follower.pathBuilder()
                .addPath(new BezierLine(new Point(pickUp1), new Point(scorePose)))
                .setLinearHeadingInterpolation(pickUp1.getHeading(), scorePose.getHeading())
                .build();

        cycleTwo = follower.pathBuilder()
                .addPath(new BezierLine(new Point(scorePose), new Point(pickUp2)))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickUp2.getHeading())
                .build();

        scoreTwo = follower.pathBuilder()
                .addPath(new BezierLine(new Point(pickUp2), new Point(scorePose)))
                .setLinearHeadingInterpolation(pickUp2.getHeading(), scorePose.getHeading())
                .build();

        cycleThree = follower.pathBuilder()
                .addPath(new BezierLine(new Point(scorePose), new Point(pickUp3)))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickUp3.getHeading())
                .build();

        scoreThree = follower.pathBuilder()
                .addPath(new BezierLine(new Point(pickUp3), new Point(scorePose)))
                .setLinearHeadingInterpolation(pickUp3.getHeading(), scorePose.getHeading())
                .build();

//        park = new Path(new BezierCurve(new Point(scorePose), new Point(controlPoint2), new Point(parkPose)));
//        park.setLinearHeadingInterpolation(scorePose.getHeading(), parkPose.getHeading());
//
//        cycleFour = follower.pathBuilder()
//                .addPath(new BezierLine(new Point(parkPose), new Point(subPickup)))
//                .setConstantHeadingInterpolation(parkPose.getHeading())
//                .build();
//
//        scoreFour = new Path(new BezierCurve(new Point(subPickup), new Point(controlPoint2), new Point(scorePose)));
//        scoreFour.setLinearHeadingInterpolation(subPickup.getHeading(), scorePose.getHeading());

    }

    /** This switch is called continuously and runs the pathing, at certain points, it triggers the action state.
     * Everytime the switch changes case, it will reset the timer. (This is because ofx the setPathState() method)
     * The followPath() function sets the follower to run the specific path, but does NOT wait for it to finish before moving on. */
    public void autonomousPathUpdate() {

        switch (pathState) {
            case 0:
                wrist.setPosition(0);
                intakeServo.setPosition(0.04);
                rightLift.setPosition(0.25);
                intakeRight.setPosition(1);
                claw.setPosition(0);
                follower.followPath(preload);
                setPathState(1);
                break;
            case 1:
                wrist.setPosition(0);
                intakeServo.setPosition(0.04);
                intakeRight.setPosition(1);
                liftGrabber.setPosition(1);
                claw.setPosition(0);
                liftTo(-1900);
                if(pathTimer.getElapsedTimeSeconds() > 1.5){
                    rightLift.setPosition(0.85);
                    setPathState(2);
                }
                break;
            case 2:
                if(pathTimer.getElapsedTimeSeconds() > 0.5) {
                    liftGrabber.setPosition(0);
                    if(pathTimer.getElapsedTimeSeconds() > 0.75) {
                        rightLift.setPosition(0.25);
                    }
                    if(pathTimer.getElapsedTimeSeconds() > 1) {
                        if (follower.getPose().getX() > (scorePose.getX() - 1) && follower.getPose().getY() > (scorePose.getY() - 1)) {
                            follower.followPath(cycleOne, 1, true);
                            wrist.setPosition(1);
                            intakeServo.setPosition(0.25);
                            intakeRight.setPosition(1);
                            rightLift.setPosition(0.25);
                            liftTo(0);
                            setPathState(3);
                        }
                    }
                }
                break;
            case 3:
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    if (follower.getPose().getX() > (pickUp1.getX() - 1) && follower.getPose().getY() > (pickUp1.getY() - 1)) {
                        follower.followPath(scoreOne, 1, true);
                        intakeServo.setPosition(0.35);
                        claw.setPosition(1);
                        intakeRight.setPosition(1);
                        rightLift.setPosition(0.25);
                    }
                }
                if(pathTimer.getElapsedTimeSeconds() > 3.3) {
                    setPathState(4);
                }
                break;
            case 4:
                wrist.setPosition(0);
                intakeServo.setPosition(0.04);
                rightLift.setPosition(0.25);
                spinServo.setPosition(0);
                if(pathTimer.getElapsedTimeSeconds() > 1.5) {
                    intakeRight.setPosition(1);
                }
                if(pathTimer.getElapsedTimeSeconds() > 2.5) {
                    liftGrabber.setPosition(1);
                    setPathState(5);
                }
                break;
            case 5:
                if(pathTimer.getElapsedTimeSeconds() > 1) {
                    claw.setPosition(0);
                    liftTo(-2000);
                    if(pathTimer.getElapsedTimeSeconds() > 2){
                        rightLift.setPosition(0.85);
                        if(pathTimer.getElapsedTimeSeconds() > 2.5) {
                        liftGrabber.setPosition(0);
                        setPathState(6);
                        }
                    }
                }
                break;
            case 6:
                if(pathTimer.getElapsedTimeSeconds() > 0.5) {
                    if (follower.getPose().getX() > (scorePose.getX() - 1) && follower.getPose().getY() > (scorePose.getY() - 1)) {
                        follower.followPath(cycleTwo, 1, true);
                        wrist.setPosition(1);
                        intakeServo.setPosition(0.25);
                        intakeRight.setPosition(1);
                        rightLift.setPosition(0.25);
                        spinServo.setPosition(0);
                        liftTo(0);
                        setPathState(7);
                    }
                }
                break;
            case 7:
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    if (follower.getPose().getX() > (pickUp2.getX() - 1) && follower.getPose().getY() > (pickUp2.getY() - 1)) {
                        follower.followPath(scoreTwo, 1, true);
                        intakeServo.setPosition(0.35);
                        claw.setPosition(1);
                        intakeRight.setPosition(1);
                        rightLift.setPosition(0.25);
                        if(pathTimer.getElapsedTimeSeconds() > 3.5) {
                            setPathState(8);
                        }
                    }
                }
                break;
            case 8:
                wrist.setPosition(0);
                intakeServo.setPosition(0.04);
                rightLift.setPosition(0.25);
                spinServo.setPosition(0);
                if(pathTimer.getElapsedTimeSeconds() > 1.75) {
                    intakeRight.setPosition(1);
                }
                if(pathTimer.getElapsedTimeSeconds() > 2.5) {
                    liftGrabber.setPosition(1);
                    setPathState(9);
                }
                break;
            case 9:
                if(pathTimer.getElapsedTimeSeconds() > 1) {
                    claw.setPosition(0);
                    liftTo(-2000);
                    if(pathTimer.getElapsedTimeSeconds() > 2){
                        rightLift.setPosition(0.85);
                        if(pathTimer.getElapsedTimeSeconds() > 2.5) {
                            liftGrabber.setPosition(0);
                            setPathState(10);
                        }
                    }
                }
                break;
            case 10:
                if(pathTimer.getElapsedTimeSeconds() > 0.5) {
                    if (follower.getPose().getX() > (scorePose.getX() - 1) && follower.getPose().getY() > (scorePose.getY() - 1)) {
                        follower.followPath(cycleThree, 1, true);
                        wrist.setPosition(1);
                        intakeServo.setPosition(0.25);
                        intakeRight.setPosition(1);
                        rightLift.setPosition(0.25);
                        spinServo.setPosition(0.5);
                        liftTo(0);
                        setPathState(11);
                    }
                }
                break;
            case 11:
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    if (follower.getPose().getX() > (pickUp2.getX() - 1) && follower.getPose().getY() > (pickUp2.getY() - 1)) {
                        follower.followPath(scoreTwo, 0.6, true);
                        intakeServo.setPosition(0.35);
                        claw.setPosition(1);
                        intakeRight.setPosition(1);
                        rightLift.setPosition(0.25);
                        if(pathTimer.getElapsedTimeSeconds() > 3.5) {
                            setPathState(12);
                        }
                    }
                }
                break;
            case 12:
                wrist.setPosition(0);
                intakeServo.setPosition(0.04);
                rightLift.setPosition(0.25);
                spinServo.setPosition(0);
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    intakeRight.setPosition(1);
                }
                if(pathTimer.getElapsedTimeSeconds() > 3) {
                    liftGrabber.setPosition(1);
                    setPathState(13);
                }
                break;
            case 13:
                if(pathTimer.getElapsedTimeSeconds() > 1) {
                    claw.setPosition(0);
                    liftTo(-2000);
                    if(pathTimer.getElapsedTimeSeconds() > 2){
                        rightLift.setPosition(0.85);
                        intakeServo.setPosition(0.25);
                        if(pathTimer.getElapsedTimeSeconds() > 2.5) {
                            liftGrabber.setPosition(0);
                        }
                    }
                }
                break;

        }

    }

    /** These change the states of the paths and actions
     * It will also reset the timers of the individual switches **/
    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    /** This is the main loop of the OpMode, it will run repeatedly after clicking "Play". **/
    @Override
    public void loop() {

        // These loop the movements of the robot
        follower.update();
        autonomousPathUpdate();

        // Feedback to Driver Hub



        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());

        telemetry.update();

    }

    /** This method is called once at the init of the OpMode. **/
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();

        Constants.setConstants(FConstants.class, LConstants.class);
        follower = new Follower(hardwareMap);

        intakeRight = hardwareMap.get(Servo.class, "intakeRight");
        intakeServo = hardwareMap.get(Servo.class, "intakeServo");
        claw =  hardwareMap.get(Servo.class, "grabber");
        hang = hardwareMap.get(DcMotorEx.class, "hang");
        wrist = hardwareMap.get(Servo.class, "wrist");
        lift = hardwareMap.get(DcMotorEx.class, "lift");
        spinServo = hardwareMap.get(Servo.class, "spinServo");
        rightLift = hardwareMap.get(Servo.class, "liftAxon");
        liftGrabber = hardwareMap.get(Servo.class, "liftGrabber");



        double voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        follower.setMaxPower(1);
//        follower.setMaxPower(1);


        follower.setStartingPose(startPose);
        buildPaths();
    }

    /** This method is called continuously after Init while waiting for "play". **/
    @Override
    public void init_loop() {

        wrist.setPosition(0);
        intakeServo.setPosition(0.04);
        spinServo.setPosition(0);
        rightLift.setPosition(0.25);
        intakeRight.setPosition(1);
        liftGrabber.setPosition(1);


    }

    /** This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system **/
    @Override
    public void start() {
    }

    /** We do not use this because everything should automatically disable **/
    @Override
    public void stop() {
    }
}

