package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;



public class Turret {
    private Telemetry telemetry;
    public ServoImplEx turret1,
            turret2;

    //gear ratio put hear
    public static double amtOfServoDegFor1TurretDeg = Double.NaN;


    public NeuronDrive drive;
    public double targetDegrees = 0;
    public double manualOffset = 0;
    public static double servoRange = 355;

    public double targetX = 0;
    public double targetY = 0;

    public boolean xAbove72 = false;

    public static double servoAtZero = Double.NaN;

    private double dx;
    private double dy;

    public static double turretDegreesToServoPos(double degrees) {
        return servoAtZero + (degrees * amtOfServoDegFor1TurretDeg / servoRange);
    }

    public Turret(HardwareMap hwMap, NeuronDrive drive) {
        turret1 = hwMap.get(ServoImplEx.class, "turret1");
        turret2 = hwMap.get(ServoImplEx.class, "turret2");

        this.drive = drive;
    }

    public void turretToPosition(double position) {
        double safePosition = restrictServoPosition(position);

        turret1.setPosition(safePosition);
        turret2.setPosition(safePosition);
    }
    public static double restrictServoPosition(double pos) {
        return  Math.max(0.0, Math.min(1.0, pos));
    }

    public void turretByAngle(double angle) {
        targetDegrees = angle;
        turretToPosition(turretDegreesToServoPos(targetDegrees));

    }

    boolean targetIdentified = false;
    public void identifyGoalPosition() {
        drive.update();
        if (drive.pose.x>=72) {
            xAbove72 = true;
            targetX = 88;
            targetY = 58.5;

            targetIdentified = true;

        }
        else if (drive.pose.x < 72){
            xAbove72 = false;
            targetX = 56;
            targetY = 58.5;

            targetIdentified = true;

        }
    }
    public void autoAim() {

        if (!targetIdentified) {
            return;
        }
        dx = targetX - drive.pose.x;
        dy = targetY - drive.pose.y;
        double angleDegrees = Math.toDegrees(Math.atan2(dy, dx));
        double turretAngle = angleDegrees - Math.toDegrees(drive.pose.h);
        double normalizedAngle = ((turretAngle + 180) % 360 + 360) % 360 - 180;
        turretByAngle(normalizedAngle);
    }
    public void updateAutoAim() {
        identifyGoalPosition();
        autoAim();
    }

}
