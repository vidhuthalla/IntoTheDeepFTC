package pedroPathing.opModes.camera;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.util.ArrayList;

@TeleOp(name = "TeleopCam")
public class TeleopCam extends LinearOpMode {
    OpenCvCamera webcam;
    SampleDetectionPipelinePNP pipeline;

    private boolean buttonPreviouslyPressed = false; // Track button state
    private boolean captureRequested = false; // Track if capture should occur
    private String lastTelemetryData = "No Data Captured"; // Store last frame data

    int counter = 0;

    @Override
    public void runOpMode() {
        // Initialize camera
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier(
                "cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        webcam = OpenCvCameraFactory.getInstance().createWebcam(hardwareMap.get(WebcamName.class, "Webcam 1"), cameraMonitorViewId);

        pipeline = new SampleDetectionPipelinePNP();
        webcam.setPipeline(pipeline);

        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                telemetry.addData("Camera", "Initialized");
                telemetry.update();
            }

            @Override
            public void onError(int errorCode) {
                telemetry.addData("Error", "Camera failed to open");
                telemetry.update();
            }
        });

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean buttonPressed = gamepad1.a; // Change to your preferred button


            counter++;

            // Detect button press
            if (buttonPressed && !buttonPreviouslyPressed) {
                captureRequested = !captureRequested; // Toggle capture mode
                if (captureRequested) {
                    webcam.startStreaming(640, 480); // Start streaming for one frame
                    ArrayList<SampleDetectionPipelinePNP.AnalyzedStone> objectCount = pipeline.getDetectedStones();
                    double averageAngle = 0;
                    StringBuilder detectedObjects = new StringBuilder();

                    for (SampleDetectionPipelinePNP.AnalyzedStone analyzedStone : objectCount) {
                        if (analyzedStone.getAngle() % 10 != 0) {
                            if (analyzedStone.getColor().equals("Yellow")) {
                                telemetry.addData("Angle:", analyzedStone.getAngle() + ", Color: " + analyzedStone.getColor() + ", Center: " + analyzedStone.getCenterX() + ", " + analyzedStone.getCenterY());
                                averageAngle += analyzedStone.getAngle();
                            }
                        }
                    }


                    telemetry.addData("Angle", averageAngle);
                    telemetry.update();
                }
            }
            if(gamepad1.b) {
                webcam.stopStreaming(); // Stop streaming
            }
            // Update button state
            buttonPreviouslyPressed = buttonPressed;

            // Display last telemetry data

        }
        webcam.stopStreaming();
    }
}
