/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:
 *
 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.
 *
 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/*
 * Teleop (driver-controlled) OpMode for the goBILDA StarterBot with mecanum wheels.
 * Mechanisms: a mecanum drivetrain, one intake roller motor, two "flower" servos that pull
 * elements out of the corners, a windmill feeder (continuous servo) and a high-speed launcher
 * motor run with closed-loop velocity control (RUN_USING_ENCODER + tuned PIDF).
 *
 * Controls (gamepad1):
 *   Left stick          drive / strafe
 *   Right stick X       rotate
 *   Right trigger       intake in      Left trigger  intake out
 *   Right bumper        spin up launcher, feed windmill once up to speed
 *   Left bumper         reverse windmill
 */
@TeleOp(name = "Mec BioBuzz StarterBot Teleop", group = "StarterBot")
//@Disabled
public class BioBuzzStarterbotTeleopMecanum extends OpMode {

    // Hardware
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotor intake = null;
    private DcMotorEx launcher = null;
    private Servo leftIntakeServo = null;
    private Servo rightIntakeServo = null;
    private DcMotor windmillLeft = null;
    private DcMotor windmillRight = null;

    /*
     * Launcher velocities in encoder ticks per second (28 ticks per revolution,
     * so RPM = ticks / 28 * 60). The windmill only feeds once the launcher is above the minimum.
     */
    public final int LAUNCHER_TARGET_VELOCITY = 1250; // ~2678 RPM
    public final int LAUNCHER_MIN_VELOCITY = 1200;    // ~2571 RPM

    /*
     * Flower servo position. The left servo is REVERSED in init(), so the SAME value
     * on both servos moves them as mirror images (forward/down together).
     * Tune this one number (e.g. 0.4) and both sides follow.
     */
    public final double FLOWER_POSITION = 0.33;

    // Drive powers (class-level so telemetry can read them)
    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;

    // Intake power, set from triggers and possibly adjusted by launch()
    private double intakePower;

    @Override
    public void init() {
        // Names must match the robot configuration on the Driver Hub.
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillLeft = hardwareMap.get(DcMotor.class, "windmill_left");
        windmillRight = hardwareMap.get(DcMotor.class, "windmill_right");
        leftIntakeServo = hardwareMap.get(Servo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(Servo.class, "right_intake_servo");

        // Drivetrain directions. Pushing the left stick forward MUST drive the robot forward;
        // adjust these on your first test drive if not.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

        // Brake mode so the robot stops quickly.
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // Launcher: closed-loop velocity control with PIDF tuned for a flywheel.
        // If velocity jumps way past the target, check the encoder cable and motor polarity.
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        // Windmill feeder.
        windmillRight.setPower(0);
        windmillLeft.setPower(0);
        windmillRight.setDirection(CRServo.Direction.REVERSE);

        // The two flower servos face each other, so one must be reversed for them
        // to move in unison. The right side is known-good; the left is the mirrored one.
        rightIntakeServo.setDirection(Servo.Direction.FORWARD);
        leftIntakeServo.setDirection(Servo.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void start() {


        // Move the flower servos once at start instead of re-commanding them every loop.

    }

    @Override
    public void loop() {

        // Joystick forward is negative on most gamepads, so invert Y.
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        // Proportional intake: right trigger in, left trigger out.
        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        // launch() may add to intakePower, so it must run before we write to the motor.
        launch();

        if (gamepad1.a){
            setFlowerPosition(FLOWER_POSITION);
        }

        if (gamepad1.y){
            setFlowerPosition(.9);
        }

        intake.setPower(Range.clip(intakePower, -1.0, 1.0));

        telemetry.addData("Flower servos", "left (%.2f), right (%.2f)",
                leftIntakeServo.getPosition(), rightIntakeServo.getPosition());
        telemetry.addData("Drive front", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        telemetry.addData("Drive back", "left (%.2f), right (%.2f)", leftBackPower, rightBackPower);
        telemetry.addData("Triggers", "left (%.2f), right (%.2f)",
                gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Launcher", "velocity (%.0f) / target (%d)",
                launcher.getVelocity(), LAUNCHER_TARGET_VELOCITY);
    }

    @Override
    public void stop() {
        // Make sure nothing keeps running.
        mecanumDrive(0, 0, 0);
        intake.setPower(0);
        launcher.setVelocity(0);
        windmillLeft.setPower(0);
        windmillRight.setPower(0);
    }

    private void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        // Scale all powers down together if any exceeds 1.0 to keep the drive direction.
        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }

    private void launch() {
        // Spin up while the right bumper is held, otherwise spin down.
        if (gamepad1.right_bumper) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setVelocity(0);
        }

        // Feed only once the launcher is fast enough for a good shot. Extra intake power
        // helps dislodge stuck elements in the hopper.
        if (gamepad1.right_bumper && launcher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
            windmillLeft.setPower(0.18);
            windmillRight.setPower(0.18);
            intakePower += 0.5;
        } else if (gamepad1.left_bumper) {
            windmillRight.setPower(-1);
            windmillLeft.setPower(-1);
        } else {
            windmillRight.setPower(0);
            windmillLeft.setPower(0);
        }
    }

    // Sets both flower servos to the same logical position; direction handling in init()
    // makes them move as mirror images.
    private void setFlowerPosition(double position) {
        leftIntakeServo.setPosition(position);
        rightIntakeServo.setPosition(position);
    }
}