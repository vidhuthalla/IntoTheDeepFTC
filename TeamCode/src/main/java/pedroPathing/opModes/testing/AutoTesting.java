package pedroPathing.opModes.testing;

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
import com.qualcomm.robotcore.hardware.Servo;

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

@Autonomous(name = "AutoTesting", group = "opModes")
public class AutoTesting extends OpMode {
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private Servo specClaw1, specClaw2, spinServo;

    int intakeTarget, liftTarget;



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

    private final Pose startPose = new Pose(9, 110, Math.toRadians(-90));
    private final Pose controlPoint1 = new Pose(16, 115, Math.toRadians(-90));
    private final Pose scorePose = new Pose(14, 130, Math.toRadians(-45));
    private final Pose pickUp1 = new Pose(22, 130, Math.toRadians(0));
    private final Pose pickUp2 = new Pose(22, 135, Math.toRadians(0));
    private final Pose pickUp3 = new Pose(45, 120, Math.toRadians(90));
    private final Pose controlPoint2 = new Pose(60, 130, Math.toRadians(0));
    private final Pose parkPose = new Pose(60, 95, Math.toRadians(0));
    private final Pose subPickup = new Pose(60, 95, Math.toRadians(0));

    /* These are our Paths and PathChains that we will define in buildPaths() */
    private Path preload, park, scoreFour;
    private PathChain cycleOne, scoreOne, cycleTwo, scoreTwo, cycleThree, scoreThree, cycleFour;

    /** Build the paths for the auto (adds, for example, constant/linear headings while doing paths)
     * It is necessary to do this so that all the paths are built before the auto starts. **/
    public void buildPaths() {

        preload = new Path(new BezierCurve(new Point(startPose), new Point(controlPoint1), new Point(scorePose)));
        preload.setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading());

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

        park = new Path(new BezierCurve(new Point(scorePose), new Point(controlPoint2), new Point(parkPose)));
        park.setLinearHeadingInterpolation(scorePose.getHeading(), parkPose.getHeading());

        cycleFour = follower.pathBuilder()
                .addPath(new BezierLine(new Point(parkPose), new Point(subPickup)))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .build();

        scoreFour = new Path(new BezierCurve(new Point(subPickup), new Point(controlPoint2), new Point(scorePose)));
        park.setLinearHeadingInterpolation(subPickup.getHeading(), parkPose.getHeading());

    }

    /** This switch is called continuously and runs the pathing, at certain points, it triggers the action state.
     * Everytime the switch changes case, it will reset the timer. (This is because of the setPathState() method)
     * The followPath() function sets the follower to run the specific path, but does NOT wait for it to finish before moving on. */
    public void autonomousPathUpdate() {

        switch (pathState) {
            case 0:
//                intakeTo(500);
                follower.followPath(preload);
                setPathState(1);

                break;
            case 1:
                if (follower.getPose().getX() > (scorePose.getX() - 1) && follower.getPose().getY() > (scorePose.getY() - 1)) {
                    follower.followPath(cycleOne, true);
                    setPathState(2);
                }
                break;
            case 2:
                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (pickUp1.getX() - 1) && follower.getPose().getY() > (pickUp1.getY() - 1)) {
                        follower.followPath(scoreOne, true);
                        setPathState(3);
                    }
                }
                break;

            case 3:
                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose.getX() - 1) && follower.getPose().getY() > (scorePose.getY() - 1)) {
                        follower.followPath(cycleTwo, true);
                        setPathState(4);
                    }
                }
                break;

            case 4:
                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (pickUp2.getX() - 1) && follower.getPose().getY() > (pickUp2.getY() - 1)) {
                        follower.followPath(scoreTwo, true);
                        setPathState(5);
                    }
                }
                break;

            case 5:
                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose.getX() - 1) && follower.getPose().getY() > (scorePose.getY() - 1)) {
                        follower.followPath(cycleThree, true);
                        setPathState(6);
                    }
                }
                break;

            case 6:
                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (pickUp3.getX() - 1) && follower.getPose().getY() > (pickUp3.getY() - 1)) {
                        follower.followPath(scoreThree, true);
                        setPathState(7);
                    }
                }
                break;
            case 7:
                if (pathTimer.getElapsedTimeSeconds() > 2) {
                    if (follower.getPose().getX() > (scorePose.getX() - 1) && follower.getPose().getY() > (scorePose.getY() - 1)) {
                        follower.followPath(park, true);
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
        specClaw1 = hardwareMap.get(Servo.class, "specServo1");
        specClaw2 = hardwareMap.get(Servo.class, "specServo2");
        spinServo = hardwareMap.get(Servo.class, "spinServo");

        double voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        follower.setMaxPower(0.6);
//        follower.setMaxPower(1);


        follower.setStartingPose(startPose);
        buildPaths();
    }

    /** This method is called continuously after Init while waiting for "play". **/
    @Override
    public void init_loop() {
        specClaw1.setPosition(1);
        specClaw2.setPosition(0);
        spinServo.setPosition(1);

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

