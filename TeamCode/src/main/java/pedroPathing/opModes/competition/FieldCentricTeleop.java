package pedroPathing.opModes.competition;

import static android.os.SystemClock.sleep;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.pedropathing.util.Constants;
import  com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import pedroPathing.constants.FConstants;
import pedroPathing.constants.LConstants;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.util.ArrayList;

/**
 * This is an example teleop that showcases movement and field-centric driving.
 *
 * @author Baron Henderson - 20077 The Indubitables
 * @version 2.0, 12/30/2024
 */

@TeleOp(name = "Teleop Comp Sample", group = "competition")
public class FieldCentricTeleop extends OpMode {
    private Follower follower;
    private DcMotorEx intake,leftLift, rightLift;
    private Servo leftLiftServo, claw, leftIntakeServo, rightIntakeServo, spinServo, rightLiftServo, claw2;
    private final Pose startPose = new Pose(0,0,Math.toRadians(0));
    private PathChain reCenter;


    /** This method is call once when init is played, it initializes the follower **/
    @Override
    public void init() {
        Constants.setConstants(FConstants.class, LConstants.class);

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

        follower = new Follower(hardwareMap);
        follower.setStartingPose(startPose);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

    }

    /** This method is called continuously after Init while waiting to be started. **/
    @Override
    public void init_loop() {
    }

    /** This method is called once at the start of the OpMode. **/
    @Override
    public void start() {
        follower.startTeleopDrive();
    }

    /** This is the main loop of the opmode and runs continuously after play **/
    @Override
    public void loop() {

        /* Update Pedro to move the robot based on:
        - Forward/Backward Movement: -gamepad1.left_stick_y
        - Left/Right Movement: -gamepad1.left_stick_x
        - Turn Left/Right Movement: -gamepad1.right_stick_x
        - Robot-Centric Mode: false
        */

        boolean rotPar = gamepad2.right_bumper;
        boolean rotPerp = gamepad2.left_bumper;

        boolean up = gamepad2.dpad_up;
        boolean down = gamepad2.dpad_down;
        boolean grab = gamepad2.b;

        boolean out = gamepad2.dpad_right;
        boolean in = gamepad2.dpad_left;

        if(gamepad2.x) {
        } else if(gamepad2.b) {
            leftIntakeServo.setPosition(0.24);
            spinServo.setPosition(0);

        } else if(intake.getCurrentPosition() > -50) {
            spinServo.setPosition(0);
            leftIntakeServo.setPosition(0.24);
//            rightIntakeServo.setPosition(0.8);
        } else {
            leftIntakeServo.setPosition(0.75);
//            rightIntakeServo.setPosition(0.25);
        }

        if(up && rightLift.getCurrentPosition() > -1900) {
            leftLift.setPower(-1);
        } else if (down) {
            leftLift.setPower(0.5);
        } else {
            leftLift.setPower(-0.1);
        }



        if(gamepad2.a) {
//            leftLiftServo.setPosition(0.04);
            rightLiftServo.setPosition(0.96);
        }else {
            if (rightLift.getCurrentPosition() < -1500) {
//                leftLiftServo.setPosition(0.9);
                rightLiftServo.setPosition(0.22);
            } else {
//                leftLiftServo.setPosition(0.3);
                rightLiftServo.setPosition(0.7);
            }
        }

        if(gamepad2.y) {
            claw2.setPosition(1);
            claw.setPosition(0);
        }


        if(gamepad2.x) {
            leftIntakeServo.setPosition(1);
//            rightIntakeServo.setPosition(0);
            claw2.setPosition(0);
            if(leftIntakeServo.getPosition() == 1) {
                claw.setPosition(1);
            } else {
                claw.setPosition(0);
            }
        }

        if(rotPar) {
            spinServo.setPosition(0);
        }
        if(rotPerp) {
            spinServo.setPosition(1);
        }

        if(out && intake.getCurrentPosition() < 0) {
            intake.setPower(0.6);
        } else if(in && intake.getCurrentPosition() > -1000) {
            intake.setPower(-0.6);
        } else {
            intake.setPower(0);
        }


        follower.setTeleOpMovementVectors(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, true);
        follower.update();



        /* Telemetry Outputs of our Follower */
        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Y", follower.getPose().getY());
        telemetry.addData("Heading in Degrees", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.addData("Intake Encoder", intake.getCurrentPosition());
        telemetry.addData("Right Lift Encoder", rightLift.getCurrentPosition());



        /* Update Telemetry to the Driver Hub */
        telemetry.update();

    }

    /** We do not use this because everything automatically should disable **/
    @Override
    public void stop() {
    }
}