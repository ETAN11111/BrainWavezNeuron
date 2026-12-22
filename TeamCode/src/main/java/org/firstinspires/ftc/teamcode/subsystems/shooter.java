package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.neuronpathing.NeuronDrive;
import org.firstinspires.ftc.teamcode.neuronpathing.NeuronLocalizer;

//import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;


public class shooter {
    private HardwareMap hardwareMap;
    private Telemetry telemetry;
    public boolean currentlyRunning69 = false;



    private DcMotorEx launcher1;
    private DcMotorEx launcher2;

    private DcMotor transfer;
    private DcMotor intake;

    public enum shootLocation {

        // Row 1
        area1(Double.NaN), area2(Double.NaN), area3(Double.NaN), area4(Double.NaN),
        area5(Double.NaN), area6(Double.NaN), area7(Double.NaN), area8(Double.NaN),
        area9(Double.NaN), area10(Double.NaN), area11(Double.NaN), area12(Double.NaN),

        // Row 2
        area13(Double.NaN), area14(Double.NaN), area15(Double.NaN), area16(Double.NaN),
        area17(Double.NaN), area18(Double.NaN), area19(Double.NaN), area20(Double.NaN),
        area21(Double.NaN), area22(Double.NaN), area23(Double.NaN), area24(Double.NaN),

        // Row 3
        area25(Double.NaN), area26(Double.NaN), area27(Double.NaN), area28(Double.NaN),
        area29(Double.NaN), area30(Double.NaN), area31(Double.NaN), area32(Double.NaN),
        area33(Double.NaN), area34(Double.NaN), area35(Double.NaN), area36(Double.NaN),

        // Row 4
        area37(Double.NaN), area38(Double.NaN), area39(Double.NaN), area40(Double.NaN),
        area41(Double.NaN), area42(Double.NaN), area43(Double.NaN), area44(Double.NaN),
        area45(Double.NaN), area46(Double.NaN), area47(Double.NaN), area48(Double.NaN),

        // Row 5
        area49(Double.NaN), area50(Double.NaN), area51(Double.NaN), area52(Double.NaN),
        area53(Double.NaN), area54(Double.NaN), area55(Double.NaN), area56(Double.NaN),
        area57(Double.NaN), area58(Double.NaN), area59(Double.NaN), area60(Double.NaN),

        // Row 6
        area61(Double.NaN), area62(Double.NaN), area63(Double.NaN), area64(Double.NaN),
        area65(Double.NaN), area66(Double.NaN), area67(Double.NaN), area68(Double.NaN),
        area69(Double.NaN), area70(Double.NaN), area71(Double.NaN), area72(Double.NaN),

        // Row 7
        area73(Double.NaN), area74(Double.NaN), area75(Double.NaN), area76(Double.NaN),
        area77(Double.NaN), area78(Double.NaN), area79(Double.NaN), area80(Double.NaN),
        area81(Double.NaN), area82(Double.NaN), area83(Double.NaN), area84(Double.NaN),

        // Row 8
        area85(Double.NaN), area86(Double.NaN), area87(Double.NaN), area88(Double.NaN),
        area89(Double.NaN), area90(Double.NaN), area91(Double.NaN), area92(Double.NaN),
        area93(Double.NaN), area94(Double.NaN), area95(Double.NaN), area96(Double.NaN),

        // Row 9
        area97(Double.NaN), area98(Double.NaN), area99(Double.NaN), area100(Double.NaN),
        area101(Double.NaN), area102(Double.NaN), area103(Double.NaN), area104(Double.NaN),
        area105(Double.NaN), area106(Double.NaN), area107(Double.NaN), area108(Double.NaN),

        // Row 10
        area109(Double.NaN), area110(Double.NaN), area111(Double.NaN), area112(Double.NaN),
        area113(Double.NaN), area114(Double.NaN), area115(Double.NaN), area116(Double.NaN),
        area117(Double.NaN), area118(Double.NaN), area119(Double.NaN), area120(Double.NaN),

        // Row 11
        area121(Double.NaN), area122(Double.NaN), area123(Double.NaN), area124(Double.NaN),
        area125(Double.NaN), area126(Double.NaN), area127(Double.NaN), area128(Double.NaN),
        area129(Double.NaN), area130(Double.NaN), area131(Double.NaN), area132(Double.NaN),

        // Row 12
        area133(Double.NaN), area134(Double.NaN), area135(Double.NaN), area136(Double.NaN),
        area137(Double.NaN), area138(Double.NaN), area139(Double.NaN), area140(Double.NaN),
        area141(Double.NaN), area142(Double.NaN), area143(Double.NaN), area144(Double.NaN);

        public final double targetSpeed;

        shootLocation(double targetSpeed) {
            this.targetSpeed = targetSpeed;
        }
    }
    public void shootPowerRightSide(HardwareMap hwMap, Telemetry telemetry, NeuronDrive drive){


        intake = hwMap.get(DcMotor.class, "intake");
        launcher1 = hwMap.get(DcMotorEx.class, "launcher1");
        launcher2 = hwMap.get(DcMotorEx.class, "launcher2");
        transfer = hwMap.get(DcMotor.class, "transfer");

        launcher1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        ElapsedTime stallTimer = new ElapsedTime();
        ElapsedTime feedTimer = new ElapsedTime();

        double tolerance = 10.0;

        double targetSpeed = 0;

        double minStallSeconds = 0.1;



        while (currentlyRunning69) {
            drive.update();
            if (drive.pose.x >= 0 && drive.pose.x < 144 &&
                    drive.pose.y >= 0 && drive.pose.y < 144) {

                int xArea = (int) (drive.pose.x / 12);
                int yArea = (int) (drive.pose.y / 12);

                int areaCalc = xArea * 12 + yArea;

                shootLocation currentLocation = shootLocation.values()[areaCalc];

                targetSpeed = currentLocation.targetSpeed;


            }



            launcher1.setVelocity(targetSpeed);
            launcher2.setVelocity(targetSpeed);

            boolean atSpeed1 = Math.abs(targetSpeed - launcher1.getVelocity()) <= tolerance;
            boolean atSpeed2 = Math.abs(targetSpeed - launcher2.getVelocity()) <= tolerance;

            if (atSpeed1 == false | atSpeed2 == false ){
                stallTimer.reset();
            }

            boolean shooterReady = (targetSpeed > 0) && atSpeed1 && atSpeed2 && (stallTimer.seconds() >= minStallSeconds);

            if (shooterReady){
                feedTimer.reset();
                transfer.setPower(.8);
            }

            if (feedTimer.milliseconds() > 2500){
                transfer.setPower(0);
            }







        }





    }
}
