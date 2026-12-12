package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;
import org.firstinspires.ftc.teamcode.neuronpathing.Pose2D;

/**
 * Example autonomous showing the exact shape of code the Neuron Path Planner
 * (tools/neuron-path-planner.html) generates: set a starting pose, then chain
 * splineToPoint()/goToPoint() calls, each followed by driveToTarget(). Plan a
 * path visually in the tool, copy the generated block, and drop it in where
 * the TODO is below.
 *
 * Also shows how a subsystem's public methods drop into that same sequence: claw
 * calls sit right next to the drive calls, in whatever order the auto needs.
 * See docs/subsystems.md for the full pattern.
 */
@Autonomous(name = "Neuron Spline Auto!!!!!USE THIS ONE!!!!")
public class RegularNeuronSplineAuto extends LinearOpMode {
    NeuronLocalizer localizer;
    NeuronDrive drive;
    private static final double LAUNCHER_TARGET_VELOCITY = 1200;
    private static final double LAUNCHER_MIN_VELOCITY = 1150;
    private DcMotorEx launcher;
    private DcMotor intake;

    private Servo leftIntakeServo;
    private Servo rightIntakeServo;
    private CRServo windmillServo;

    @Override
    public void runOpMode() throws InterruptedException {

        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");

        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(Servo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(Servo.class, "right_intake_servo");

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        rightIntakeServo.setDirection(Servo.Direction.FORWARD);
        leftIntakeServo.setDirection(Servo.Direction.REVERSE);

        windmillServo.setDirection(CRServo.Direction.REVERSE);

        localizer = new NeuronLocalizer(hardwareMap, telemetry, /*xOffsetMm=*/0, /*yOffsetMm=*/0);
        drive = new NeuronDrive(hardwareMap, localizer, /*trackWidthIn=*/14);

        // Set this to wherever your robot actually starts on the field.
        localizer.calibrate(true);

        localizer.setPosition(new Pose2D(136, 60, Math.toRadians(0)));

        waitForStart();
        if (isStopRequested()) return;



        shoot();
        waitMs(500);

        drive.splineToPoint(new Pose2D(118, 10, Math.toRadians(0)), false, true, 1, 0.8);
        driveToTarget();
        intake.setPower(1.0);
        waitMs(50);
        drive.goToPoint(new Pose2D(139, 10, Math.toRadians(0)), false, 1);
        timeDrive(900);
        waitMs(500);
        drive.goToPoint(new Pose2D(130, 10, Math.toRadians(0)), false, 1);
        driveToTarget();
        drive.goToPoint(new Pose2D(139, 10, Math.toRadians(0)), false, 1);
        timeDrive(900);
        waitMs(500);
        drive.goToPoint(new Pose2D(125, 18.5, Math.toRadians(0)), false, 1);
        driveToTarget();
        setFlowerPosition(0.8);
        intake.setPower(0);
        drive.goToPoint(new Pose2D(109.5, 61.5, Math.toRadians(0)), false, 1);
        driveToTarget();
        drive.goToPoint(new Pose2D(23.5, 61.5, Math.toRadians(0)), false, 1);
        driveToTarget();
        drive.goToPoint(new Pose2D(12, 61.5, Math.toRadians(180)), false, 1);
        shoot();
        drive.goToPoint(new Pose2D(24, 48, Math.toRadians(180)), false, 1);
        driveToTarget();
        setFlowerPosition(0.3);
        intake.setPower(1.0);
        waitMs(1000);
        drive.goToPoint(new Pose2D(9.5, 48, Math.toRadians(180)), false, 1);
        timeDrive(900);
        waitMs(600);
        drive.goToPoint(new Pose2D(32, 54.5, Math.toRadians(180)), false, 1);
        driveToTarget();
        setFlowerPosition(0.8);
        intake.setPower(0);
        drive.goToPoint(new Pose2D(13.5, 61, Math.toRadians(180)), false, 1);
        driveToTarget();
        shoot();
        drive.goToPoint(new Pose2D(45, 27.5, Math.toRadians(270)), false, 1);
        driveToTarget();
        drive.goToPoint(new Pose2D(96, 20, Math.toRadians(270)), false, 1);
        driveToTarget();
        setFlowerPosition(0.3);
        intake.setPower(1.0);
        waitMs(1000);
        drive.goToPoint(new Pose2D(96, 15.5, Math.toRadians(270)), false, 1);
        timeDrive(900);
        waitMs(600);
        drive.goToPoint(new Pose2D(96, 28, Math.toRadians(270)), false, 1);
        driveToTarget();
        setFlowerPosition(0.8);
        intake.setPower(0);
        drive.splineToPoint(new Pose2D(48, 12, Math.toRadians(180)), false, false, 1, 1);
        driveToTarget();




    }

    // Blocks until the active goToPoint()/splineToPoint() move finishes. NeuronDrive
    // only moves while update() is being called, so every move needs one of these.
    private void driveToTarget() {
        double startTime = System.currentTimeMillis();
        while (opModeIsActive() && drive.isBusy() && System.currentTimeMillis() - startTime < 3000) {
            drive.update();
//            claw.update();
            telemetry.addData("state", drive.driveState);
            telemetry.addData("x", drive.pose.x);
            telemetry.addData("y", drive.pose.y);
            telemetry.update();
        }
    }
    private void timeDrive(long ms) {
        double startTime = System.currentTimeMillis();
        while (opModeIsActive() && drive.isBusy() && System.currentTimeMillis() - startTime < ms) {
            drive.update();
//            claw.update();
            telemetry.addData("state", drive.driveState);
            telemetry.addData("x", drive.pose.x);
            telemetry.addData("y", drive.pose.y);
            telemetry.update();
        }
    }
    // Pauses for ms milliseconds while still actively holding position and
    // updating subsystems (so a claw mid-motion, etc. keeps running).
    private void waitMs(double ms) {
        double start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < ms) {
            drive.update();
            idle();
        }
    }

    private void setFlowerPosition(double position) {
        leftIntakeServo.setPosition(position);
        rightIntakeServo.setPosition(position);
    }
    private void shoot() {
        //  SPIN UP LAUNCHER

        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

        ElapsedTime spinUpTimer = new ElapsedTime();

        while (opModeIsActive()
                && launcher.getVelocity() < LAUNCHER_MIN_VELOCITY
                && spinUpTimer.seconds() < 5.0) {

            drive.update();


            telemetry.addData("Launcher Velocity", launcher.getVelocity());
            telemetry.addLine("Spinning up launcher...");
            telemetry.update();

            idle();
        }


        if (opModeIsActive() && launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY) {

            telemetry.addLine("Launcher ready!");
            telemetry.update();

            intake.setPower(1.0);

            windmillServo.setPower(0.5);

            waitMs(4000);


            intake.setPower(0);

            windmillServo.setPower(0);

        }
        else {

            telemetry.addLine("Launcher failed to reach speed.");
            telemetry.update();
        }




        launcher.setVelocity(0);

        sleep(300);
    }
}
