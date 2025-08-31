package pedroPathing.tuners_tests.pid;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@Autonomous(name = "IntakePID", group = "PIDF Testing")
public class IntakePID extends LinearOpMode {

    ElapsedTime timer = new ElapsedTime();
    private double lastError = 0;

    DcMotorEx intake;

    double integralSum = 0;
    double Kp = 0.05;
    double Ki = 0;
    double Kd = 0.001;

    double powerMult = 0.2;
    @Override
    public void runOpMode() throws InterruptedException {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Encoder Pos:", intake.getCurrentPosition());
        waitForStart();

        while (opModeIsActive()) {
            double power = IntakePid(-500, intake.getCurrentPosition());
            telemetry.addData("Encoder Pos:", intake.getCurrentPosition());
            telemetry.update();
            intake.setPower(power*powerMult);
        }
    }

    public double IntakePid(double reference, double state) {
        double error = reference - state;
        integralSum += error * timer.seconds();
        double derivative = (error - lastError) / timer.seconds();
        lastError = error;



        timer.reset();

        double output = (error * Kp) + (derivative * Kd) + (integralSum * Ki);
        telemetry.addData("Encoder Pos:", intake.getCurrentPosition());
        telemetry.addData("Power:", output);
        telemetry.update();
        return output;
    }
}
