package org.firstinspires.ftc.teamcode.Biobuzz.Autonomous;

import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

public class Locations {

    public static SparkFunOTOS.Pose2D shootRightPos = new SparkFunOTOS.Pose2D(200,-520,Math.toRadians(-90));
    public static SparkFunOTOS.Pose2D shootLeftPos = new SparkFunOTOS.Pose2D(3050,-520,Math.toRadians(90));


    public static SparkFunOTOS.Pose2D prepareTakeGarden = new SparkFunOTOS.Pose2D(200,780,Math.toRadians(90));
    public static SparkFunOTOS.Pose2D takeGarden = new SparkFunOTOS.Pose2D(50,780,Math.toRadians(90));

    public static SparkFunOTOS.Pose2D prepareRightFlower = new SparkFunOTOS.Pose2D(1050,430,0);
    public static SparkFunOTOS.Pose2D takeRightFlower = new SparkFunOTOS.Pose2D(1050,740,0);

    public static SparkFunOTOS.Pose2D prepareLeftFlower = new SparkFunOTOS.Pose2D(2800,-220,Math.toRadians(-90));
    public static SparkFunOTOS.Pose2D takeLeftFlower = new SparkFunOTOS.Pose2D(3145,-220,Math.toRadians(-90));

    public static SparkFunOTOS.Pose2D parkLeft = new SparkFunOTOS.Pose2D(2850,700,0);
    public static SparkFunOTOS.Pose2D parkRight = new SparkFunOTOS.Pose2D(2200,700,0);


    //custom loc

    public static SparkFunOTOS.Pose2D leftThroughMid = new SparkFunOTOS.Pose2D(2400, -520, Math.toRadians(90));


}
