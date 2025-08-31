package pedroPathing.opModes.testing;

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

@TeleOp(name = "TeleopTest Individual", group = "opModes")
public class TeleopTestInd extends OpMode {
    private Follower follower;
    private Servo intakeRight,intakeServo, rightLift, claw, wrist,spinServo, liftGrabber;
    private DcMotorEx hang, lift, rightIntakeServo;
    private final Pose startPose = new Pose(0,0,Math.toRadians(0));
    private PathChain reCenter;


    /** This method is call once when init is played, it initializes the follower **/
    @Override
    public void init() {
        Constants.setConstants(FConstants.class, LConstants.class);

        intakeRight = hardwareMap.get(Servo.class, "intakeRight");
        intakeServo = hardwareMap.get(Servo.class, "intakeServo");
        claw =  hardwareMap.get(Servo.class, "grabber");
        hang = hardwareMap.get(DcMotorEx.class, "hang");
        wrist = hardwareMap.get(Servo.class, "wrist");
        lift = hardwareMap.get(DcMotorEx.class, "lift");
        spinServo = hardwareMap.get(Servo.class, "spinServo");
        rightLift = hardwareMap.get(Servo.class, "liftAxon");
        liftGrabber = hardwareMap.get(Servo.class, "liftGrabber");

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
    double pos = 1;
    boolean hangB = false;

    /** This is the main loop of the opmode and runs continuously after play **/
    @Override
    public void loop() {

        /* Update Pedro to move the robot based on:
        - Forward/Backward Movement: -gamepad1.left_stick_y
        - Left/Right Movement: -gamepad1.left_stick_x
        - Turn Left/Right Movement: -gamepad1.right_stick_x
        - Robot-Centric Mode: false
        */



        boolean up = gamepad1.dpad_up;


        boolean out = gamepad2.dpad_right;
        boolean in = gamepad2.dpad_left;


        if(gamepad1.right_bumper) {
            hangB = true;
        }
        if(up) {
            hang.setPower(1);
        } else if (gamepad1.dpad_down) {
            hang.setPower(-1);
        } else if (hangB) {
            hang.setPower(1);
        } else {
            hang.setPower(0);
        }

        if(in && pos > 0.66) {
            pos = pos - 0.001;
            intakeRight.setPosition(pos);
        } else if(out && pos < 1) {
            pos = pos + 0.001;
            intakeRight.setPosition(pos);
        } else {
            if(gamepad2.right_trigger != 0) {
                rightLift.setPosition(1);
                pos = 1;
            } else if (gamepad2.left_trigger != 0) {
                rightLift.setPosition(0.66);
                pos = 0.66;
            } else {
                intakeRight.setPosition(pos);
            }
        }

        if(gamepad2.a) {
            rightLift.setPosition(0.84);
        } else {
            rightLift.setPosition(0.24);
        }

        if(gamepad2.b) {
            liftGrabber.setPosition(1);
        }


        if(gamepad1.a) {
            claw.setPosition(0);
        }

        if(gamepad2.y) {
            liftGrabber.setPosition(0);
        }

        boolean rotPar = gamepad2.right_bumper;
        boolean rotPerp = gamepad2.left_bumper;
        boolean upside = gamepad1.left_bumper;


        if(rotPar) {
            spinServo.setPosition(0);
        }
        if(rotPerp) {
            spinServo.setPosition(0.7 );
        }
        if(upside) {
            spinServo.setPosition(1);
        }
        if(pos < 0.9) {
            wrist.setPosition(1);
            if(gamepad2.x) {
                intakeServo.setPosition(0.35);
                claw.setPosition(1);
                liftGrabber.setPosition(0);
            } else {
                intakeServo.setPosition(0.27);
            }
        } else {
            wrist.setPosition(0);
            intakeServo.setPosition(0.04);
        }

        if(gamepad2.dpad_up) {
            lift.setPower(-1);
            claw.setPosition(0);
        } else if(gamepad2.dpad_down){
            lift.setPower(1);
        } else {
            lift.setPower(0.1);
        }




        follower.setTeleOpMovementVectors(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, true);
        follower.update();



        /* Telemetry Outputs of our Follower */




        /* Update Telemetry to the Driver Hub */
        telemetry.addData("Position:", pos);
        telemetry.addData("Lift Encoder", lift.getCurrentPosition());
        telemetry.update();

    }

    /** We do not use this because everything automatically should disable **/
    @Override
    public void stop() {
    }
}