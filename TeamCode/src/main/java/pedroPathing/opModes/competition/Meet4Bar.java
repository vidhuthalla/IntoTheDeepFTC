package pedroPathing.opModes.competition;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathBuilder;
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

@Autonomous(name = "Bar 1+0", group = "competition")
public class Meet4Bar extends OpMode {
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private DcMotorEx intake,leftLift, rightLift;
    private Servo leftLiftServo, claw, leftIntakeServo, rightIntakeServo, spinServo, rightLiftServo, claw2;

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

    ElapsedTime timerI = new ElapsedTime();
    private double lastErrorI = 0;

    double integralSumI = 0;
    double KpI = 0.05;
    double KiI = 0;
    double KdI = 0.001;

    double powerMultI = 0.2;

    public double IntakePid(double reference, double state) {
        double error = reference - state;
        integralSumI += error * timerI.seconds();
        double derivative = (error - lastErrorI) / timerI.seconds();
        lastErrorI = error;



        timerI.reset();

        double output = (error * KpI) + (derivative * KdI) + (integralSum * KiI);
        return output * powerMultI;
    }

    public boolean setIntakeTarget(int target) {
        intakeTarget = target;
        intake.setPower(IntakePid(intakeTarget, intake.getCurrentPosition()));
        return Math.abs(intakeTarget - intake.getCurrentPosition()) < 10;

    }

    public void intakeTo(int target) {
        if(setIntakeTarget(target)) {
            intake.setPower(0);
        }
    }

    public boolean setLiftTarget(int target) {
        liftTarget = target;
        leftLift.setPower(LiftPid(liftTarget, rightLift.getCurrentPosition()));
        return Math.abs(liftTarget - rightLift.getCurrentPosition()) < 100;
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

    private final Pose startPose = new Pose(9, 60, Math.toRadians(180));
    private final Pose scorePose1 = new Pose(40, 60, Math.toRadians(180));

    private final Pose controlPoint1 = new Pose(20, 28, 0);
    private final Pose push1 = new Pose(62, 35, 0);

    private final Pose controlPoint2 = new Pose(74, 18, 0);
    private final Pose net1 = new Pose(16, 23, 0);

    private final Pose push2 = new Pose(60, 22, 0);

    private final Pose controlPoint3 = new Pose(65, 9, 0);
    private final Pose net2 = new Pose(15, 12, 0);

    private final Pose push3 = new Pose(60, 12, 0);

    private final Pose controlPoint4 = new Pose(65, 9, 0);
    private final Pose net3 = new Pose(15, 12, 0);

    private final Pose pickUp = new Pose(9, 34, 0);
    private final Pose scorePose2 = new Pose(40, 62, 0);
    private final Pose scorePose3 = new Pose(40, 64, 0);
    private final Pose scorePose4 = new Pose(40, 66, 0);
    private final Pose scorePose5 = new Pose(40, 68, 0);





    /* These are our Paths and PathChains that we will define in buildPaths() */
    private Path preload, pushOne, netOne, netTwo, netThree;
    private PathChain pushTwo, pickUpTwo, scoreOne, pickUpOne, pushThree, scoreTwo, scoreThree, pickUpThree, pickUpFour, scoreFour, park;

    /** Build the paths for the auto (adds, for example, constant/linear headings while doing paths)
     * It is necessary to do this so that all the paths are built before the auto starts. **/
    public void buildPaths() {

        preload = new Path(new BezierCurve(new Point(startPose), new Point(controlPoint1), new Point(scorePose1)));
        preload.setLinearHeadingInterpolation(startPose.getHeading(), scorePose1.getHeading());

        pushOne = new Path(new BezierCurve(new Point(scorePose1), new Point(controlPoint1), new Point(push1)));
        pushOne.setConstantHeadingInterpolation(0);

        netOne = new Path(new BezierCurve(new Point(push1), new Point(controlPoint2), new Point(net1)));
        netOne.setConstantHeadingInterpolation(0);

        pushTwo = follower.pathBuilder()
                .addPath(new BezierLine(new Point(net1), new Point(push2)))
                .setConstantHeadingInterpolation(0)
                .build();

        netTwo = new Path(new BezierCurve(new Point(push2), new Point(controlPoint3), new Point(net2)));
        netTwo.setConstantHeadingInterpolation(0);

        pushThree = follower.pathBuilder()
                .addPath(new BezierLine(new Point(net2), new Point(push3)))
                .setConstantHeadingInterpolation(0)
                .build();

        netThree = new Path(new BezierCurve(new Point(push3), new Point(controlPoint4), new Point(net3)));
        netThree.setConstantHeadingInterpolation(0);

        pickUpOne = follower.pathBuilder()
                .addPath(new BezierLine(new Point(net3), new Point(pickUp)))
                .setConstantHeadingInterpolation(0)
                .build();

        scoreOne = follower.pathBuilder()
                .addPath(new BezierLine(new Point(pickUp), new Point(scorePose2)))
                .setConstantHeadingInterpolation(0)
                .build();

        pickUpTwo = follower.pathBuilder()
                .addPath(new BezierLine(new Point(scorePose2), new Point(pickUp)))
                .setConstantHeadingInterpolation(0)
                .build();

        scoreTwo = follower.pathBuilder()
                .addPath(new BezierLine(new Point(pickUp), new Point(scorePose3)))
                .setConstantHeadingInterpolation(0)
                .build();

        pickUpThree = follower.pathBuilder()
                .addPath(new BezierLine(new Point(scorePose3), new Point(pickUp)))
                .setConstantHeadingInterpolation(0)
                .build();

        scoreThree = follower.pathBuilder()
                .addPath(new BezierLine(new Point(pickUp), new Point(scorePose4)))
                .setConstantHeadingInterpolation(0)
                .build();

        pickUpFour = follower.pathBuilder()
                .addPath(new BezierLine(new Point(scorePose4), new Point(pickUp)))
                .setConstantHeadingInterpolation(0)
                .build();

        scoreFour = follower.pathBuilder()
                .addPath(new BezierLine(new Point(pickUp), new Point(scorePose5)))
                .setConstantHeadingInterpolation(0)
                .build();

        park = follower.pathBuilder()
                .addPath(new BezierLine(new Point(scorePose5), new Point(pickUp)))
                .setConstantHeadingInterpolation(0)
                .build();

    }
    /** This switch is called continuously and runs the pathing, at certain points, it triggers the action state.
     * Everytime the switch changes case, it will reset the timer. (This is because of the setPathState() method)
     * The followPath() function sets the follower to run the specific path, but does NOT wait for it to finish before moving on. */
    public void autonomousPathUpdate() {

        switch (pathState) {
            case 0:
//                intakeTo(500);
                follower.followPath(preload);
                setPathState(-1);
                break;
            case 1:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose1.getX() - 1) && follower.getPose().getY() > (scorePose1.getY() - 1)) {
                        follower.followPath(pushOne, true);
                        setPathState(2);
                    }
                }
                break;
            case 2:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (push1.getX() - 1) && follower.getPose().getY() > (push1.getY() - 1)) {
                        follower.followPath(netOne, true);
                        setPathState(3);
                    }
                }
                break;
            case 3:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (net1.getX() - 1) && follower.getPose().getY() > (net1.getY() - 1)) {
                        follower.followPath(pushTwo, true);
                        setPathState(4);
                    }
                }
                break;
            case 4:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (push2.getX() - 1) && follower.getPose().getY() > (push2.getY() - 1)) {
                        follower.followPath(netTwo, true);
                        setPathState(7);
                    }
                }
                break;
            case 5:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (net2.getX() - 1) && follower.getPose().getY() > (net2.getY() - 1)) {
                        follower.followPath(pushThree, true);
                        setPathState(6);
                    }
                }
                break;
            case 6:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (push3.getX() - 1) && follower.getPose().getY() > (push3.getY() - 1)) {
                        follower.followPath(netThree, true);
                        setPathState(7);
                    }
                }
                break;
            case 7:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (net2.getX() - 1) && follower.getPose().getY() > (net2.getY() - 1)) {
                        follower.followPath(pickUpOne, true);
                        setPathState(8);
                    }
                }
                break;
            case 8:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (pickUp.getX() - 1) && follower.getPose().getY() > (pickUp.getY() - 1)) {
                        follower.followPath(scoreOne, true);
                        setPathState(9);
                    }
                }
                break;
            case 9:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose2.getX() - 1) && follower.getPose().getY() > (scorePose2.getY() - 1)) {
                        follower.followPath(pickUpTwo, true);
                        setPathState(10);
                    }
                }
                break;
            case 10:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (pickUp.getX() - 1) && follower.getPose().getY() > (pickUp.getY() - 1)) {
                        follower.followPath(scoreTwo, true);
                        setPathState(11);
                    }
                }
                break;
            case 11:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose3.getX() - 1) && follower.getPose().getY() > (scorePose3.getY() - 1)) {
                        follower.followPath(pickUpThree, true);
                        setPathState(12);
                    }
                }
                break;
            case 12:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (pickUp.getX() - 1) && follower.getPose().getY() > (pickUp.getY() - 1)) {
                        follower.followPath(scoreThree, true);
                        setPathState(13);
                    }
                }
                break;
            case 13:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose4.getX() - 1) && follower.getPose().getY() > (scorePose4.getY() - 1)) {
                        follower.followPath(pickUpFour, true);
                        setPathState(14);
                    }
                }
                break;
            case 14:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (pickUp.getX() - 1) && follower.getPose().getY() > (pickUp.getY() - 1)) {
                        follower.followPath(scoreFour, true);
                        setPathState(15);
                    }
                }
                break;
            case 15:
                if(pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose5.getX() - 1) && follower.getPose().getY() > (scorePose5.getY() - 1)) {
                        follower.followPath(park, true);
                        setPathState(15);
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
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        leftLift = hardwareMap.get(DcMotorEx.class, "leftLift");
        rightLift = hardwareMap.get(DcMotorEx.class, "rightLift");

        leftLiftServo = hardwareMap.get(Servo.class, "spinServo");
        rightLiftServo = hardwareMap.get(Servo.class, "grabServo");

        claw2 = hardwareMap.get(Servo.class, "dropServo");


        spinServo = hardwareMap.get(Servo.class, "TestServo1");

        claw = hardwareMap.get(Servo.class, "TestServo2");

        leftIntakeServo = hardwareMap.get(Servo.class, "TestServo3");
        rightIntakeServo = hardwareMap.get(Servo.class, "TestServo4");

        double voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();
        follower.setMaxPower(0.8);
//        follower.setMaxPower(1);


        follower.setStartingPose(startPose);
        buildPaths();
    }

    /** This method is called continuously after Init while waiting for "play". **/
    @Override
    public void init_loop() {
        rightLiftServo.setPosition(0.7);
        claw.setPosition(0);
        claw2.setPosition(1);
        leftIntakeServo.setPosition(0.24);
        spinServo.setPosition(0);

    }

    /** This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system **/
    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    /** We do not use this because everything should automatically disable **/
    @Override
    public void stop() {
    }
}

