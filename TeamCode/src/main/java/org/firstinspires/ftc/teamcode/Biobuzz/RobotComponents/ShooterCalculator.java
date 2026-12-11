package org.firstinspires.ftc.teamcode.Biobuzz.RobotComponents;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;

import org.firstinspires.ftc.teamcode.Biobuzz.MathHelpers.LinearFunction;
import org.firstinspires.ftc.teamcode.Biobuzz.TeleopLogic.MainHandler;

@Config
public class ShooterCalculator {



    public static double FlywheelDiameter = 0.076;

    public static double PosMaxPitch = 163, LowestPitch = 65.659;
    public static double PosMinPitch = 96.3, HighestPitch = 79.4;
    public static double pitchOffset = 96.3;

    public static double TurretOffsetStatic = 0;

    public static SparkFunOTOS.Pose2D goalPosition1 = new SparkFunOTOS.Pose2D(1200,-520,0), goalPosition2 = new SparkFunOTOS.Pose2D(2050,-520,0);
    public static double pos1Mod = 0, pos2Mod = 0;
    public static double halfFieldDist = 1600;
    public static boolean usedPos1 = true;

    public double NeededServoPosForPitchGiven(double pitch){
        pitch = Math.max(LowestPitch, Math.min(HighestPitch, pitch));
        //RobotInitializers.Dashtelemetry.addData("PitchIn", pitch);

        double angle = 0.0008724202 * pitch * pitch * pitch * pitch
                - 0.2466545 * pitch * pitch * pitch
                + 25.82175 * pitch * pitch
                - 1179.99294 * pitch
                + 19761.1581;
        angle += pitchOffset;

        double lo = Math.min(PosMinPitch, PosMaxPitch);
        double hi = Math.max(PosMinPitch, PosMaxPitch);
        angle = Math.max(lo, Math.min(angle, hi));

        // inversare: lo <-> hi
        angle = lo + hi - angle;

        //RobotInitializers.Dashtelemetry.addData("PitchOut", angle);
        return angle;
    }

    public double givePitch(double Angle){
        Angle = Math.max(LowestPitch,Math.min(Angle,HighestPitch));
        return NeededServoPosForPitchGiven(Angle);
    }

    public double FromBallVelocityToRPM(double velocity){
        return velocity * 60 / (Math.PI * FlywheelDiameter);
    }

    public double FromRPMToBallVelocity(double rpm){
        return rpm * Math.PI * FlywheelDiameter / 60.0;
    }





    public double CompensateRPMSagWitchHood(double ErrorRPM,double currHood,double modifier){
        return currHood + ErrorRPM * modifier;
    }


    public static class ShootData{
        public double hoodAngleDegrees,YawOffset,wheelRPM;
        public boolean canShoot = true;
        public ShootData(double hoodAngleDegrees,double YawOffset,double wheelRPM){
            this.hoodAngleDegrees = hoodAngleDegrees;
            this.YawOffset = YawOffset;
            this.wheelRPM = wheelRPM;
        }
    }

    private static final double g = 9.81;
    public static boolean shouldCompensateHood = true;
    public static double compensationConst = 0.006;


    public static double h = 1.27; //0.243
    public static double alfa = 30;
    public static double e = 0.673;

    public static double lastValidRPM = 0;
    public static double MaxFlywheelRPM = 3000;

    public static boolean shootWhileMoving = false;
    public static double sec = 0.2;

    public ShootData CalculateFormula(double ErrorRPM){
        SparkFunOTOS.Pose2D pos = Localizer.getCurrentPosition();

        if(shootWhileMoving) pos = Localizer.GetFuturePose(sec);

        double dx = Turret.goalPosition.x - pos.x;
        double dy = Turret.goalPosition.y - pos.y;
        double distanceToGoal = Math.hypot(dx, dy) / 1000;
        if(MainHandler.PinpointDown) distanceToGoal = 1.15;
        //RobotInitializers.Dashtelemetry.addData("goalDist", distanceToGoal);

        //unghi ideal
        double thetaIdeal = Math.atan((2 * h / distanceToGoal) + Math.tan(Math.toRadians(alfa)));
        //RobotInitializers.Dashtelemetry.addData("thetaIdeal", Math.toDegrees(thetaIdeal));
        //clamp hood

        double hood_angle = Math.max(Math.toRadians(LowestPitch),
                Math.min(thetaIdeal, Math.toRadians(HighestPitch)));

        //RobotInitializers.Dashtelemetry.addData("clampedTheta", Math.toDegrees(hood_angle));

        //double hood_angle = thetaIdeal;
        boolean hoodAtLimit = hood_angle != thetaIdeal;

        //rpm
        double denom = distanceToGoal * Math.tan(hood_angle) - h;
        boolean canShoot = denom > 0;
        double flywheelRPM = lastValidRPM;

        if (canShoot) {
            double ball_speed = distanceToGoal / Math.cos(hood_angle) * Math.sqrt(g / (2 * denom));
            flywheelRPM = (ball_speed * 60) / (e * Math.PI * FlywheelDiameter);
            if (flywheelRPM > MaxFlywheelRPM) {
                flywheelRPM = MaxFlywheelRPM;
                canShoot = false;
            }
            lastValidRPM = flywheelRPM;
        }

        //compensare
        double newHood = Math.toDegrees(hood_angle);
        //RobotInitializers.Dashtelemetry.addData("errorrpmcomp", ErrorRPM);
        if (shouldCompensateHood && canShoot) {
            newHood += ErrorRPM * compensationConst;

            //RobotInitializers.Dashtelemetry.addData("compensating", ErrorRPM * compensationConst);



            /*
            double measuredRPM = flywheelRPM - ErrorRPM;
            newHood = CompensateHoodForRPM(measuredRPM, flywheelRPM, distanceToGoal, newHood);
            newHood = Math.max(LowestPitch, Math.min(newHood, HighestPitch));

            */
        }


        //RobotInitializers.Dashtelemetry.addData("hoodAtLimit", hoodAtLimit);
        //RobotInitializers.Dashtelemetry.addData("canShoot", canShoot);
        //RobotInitializers.Dashtelemetry.addData("compensatedCalculatedHood", newHood);

        ShootData data = new ShootData(newHood, 0, flywheelRPM);
        data.canShoot = canShoot;
        return data;
    }

    public static double CompDeadbandRPM = 100;
    public static double RPMFilterGain = 1;
    private double filteredRPM = 0;

    public double CompensateHoodForRPM(double measuredRPM, double targetRPM,
                                       double distM, double nominalHoodDeg) {
        filteredRPM += RPMFilterGain * (measuredRPM - filteredRPM);

        if (Math.abs(targetRPM - filteredRPM) < CompDeadbandRPM) return nominalHoodDeg;

        double v  = filteredRPM * e * Math.PI * FlywheelDiameter / 60.0;
        double v2 = v * v;
        double delta = v2 * v2 - g * (g * distM * distM + 2 * h * v2);

        if (delta < 0) {
            return Math.toDegrees(Math.PI / 4 + Math.atan2(h, distM) / 2);
        }

        double low  = Math.toDegrees(Math.atan((v2 - Math.sqrt(delta)) / (g * distM)));
        double high = Math.toDegrees(Math.atan((v2 + Math.sqrt(delta)) / (g * distM)));

        return Math.abs(low - nominalHoodDeg) < Math.abs(high - nominalHoodDeg) ? low : high;
    }






    public SparkFunOTOS.Pose2D GetPredictedPosition(double distanceToGoal, double flywheelRPM, double hoodRad) {
        SparkFunOTOS.Pose2D currentPos = Localizer.getCurrentPosition();
        Localizer.VectorDescriptor velocity = Localizer.GetVelocityVectorOfRobot();

        RobotInitializers.Dashtelemetry.addData("orientation",velocity.orientation);
        RobotInitializers.Dashtelemetry.addData("value",velocity.value);
        // Calculate time of flight
        double v_ball = FromRPMToBallVelocity(flywheelRPM);

        RobotInitializers.Dashtelemetry.addData("v_ball",v_ball);
        double horizontalVelocity = v_ball * Math.cos(hoodRad);

        RobotInitializers.Dashtelemetry.addData("horizontalVelocity",horizontalVelocity);
        double timeOfFlight = distanceToGoal / horizontalVelocity;

        RobotInitializers.Dashtelemetry.addData("timeOfFlight",timeOfFlight);
        // Calculate predicted position
        return new SparkFunOTOS.Pose2D(
                currentPos.x + velocity.value * Math.cos(velocity.orientation) * timeOfFlight,
                currentPos.y + velocity.value * Math.sin(velocity.orientation) * timeOfFlight,
                0
        );
    }
    //public static double goalHeight = 750;

}
