package pedroPathing.tuners_tests.pid;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@Autonomous(name = "LiftPID", group = "PIDF Testing")
public class LiftPID extends LinearOpMode {

    ElapsedTime timer = new ElapsedTime();
    private double lastError = 0;

    DcMotorEx rightLift, leftLift;

    double integralSum = 0;
    double Kp = 0.05;
    double Ki = 0;
    double Kd = 0.001;

    double powerMult = 0.6;
    @Override
    public void runOpMode() throws InterruptedException {
        rightLift = hardwareMap.get(DcMotorEx.class, "rightLift");
        rightLift.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        leftLift = hardwareMap.get(DcMotorEx.class, "leftLift");


        telemetry.addData("Encoder Pos:", rightLift.getCurrentPosition());
        waitForStart();

        while (opModeIsActive()) {
            double power = LiftPid(-1000, rightLift.getCurrentPosition());
            telemetry.addData("Encoder Pos:", rightLift.getCurrentPosition());
            telemetry.update();
            leftLift.setPower(power*powerMult);
        }
    }

    public double LiftPid(double reference, double state) {
        double error = reference - state;
        integralSum += error * timer.seconds();
        double derivative = (error - lastError) / timer.seconds();
        lastError = error;



        timer.reset();

        double output = (error * Kp) + (derivative * Kd) + (integralSum * Ki);
        telemetry.addData("Encoder Pos:", rightLift.getCurrentPosition());
        telemetry.addData("Power:", output);
        telemetry.update();
        return output;
    }
}
