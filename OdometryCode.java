package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

//import static com.qualcomm.hardware.rev.RevHubOrientationOnRobot.xyzOrientation;
import com.qualcomm.robotcore.hardware.IMU;

@TeleOp

public class CurveOdometry3 extends LinearOpMode {
   
    public enum MovePattern {
        moveStart,
        move1,
        move2,
        pause,
        move3,
        move4,
        done
    };
    MovePattern movePattern = MovePattern.moveStart;

    public enum ProfileState {
        accel,
        slew1,
        slew2,
        decel,
        done
    };
    ProfileState profileState = ProfileState.done;
    
    public enum CurveState {
        calculatingCoefficients,
        calculatingCommands,
        done
    };
    CurveState curveState = CurveState.done;
    
    IMU imu;
    YawPitchRollAngles orientation;
    
    double newTarget;
    double inverseTarget;

    double thetakp = 0.1; // 0.045
    double xkp = 0.2; // .3
    double ykp = 0.2; // .15
    double xKv = 0.4; //.4
    double yKv = 0.4;
    double thetaKv = 0.05; // velocity constant
    
    double botProfileVelocity = 0;
    double botProfileAcceleration = 0;

    double unboundedPower;
    int state = 0;
    
    double thetaCommand = 0;
    double xCommand = 0;
    double yCommand = 0;
    double botProgressCommand = 0;
    
    double xPositionSlope = 0;
    double yPositionSlope = 0;
    double thetaPositionSlope = 0;
    
    double xStartPosition = 0;
    double yStartPosition = 0;
    double thetaStartPosition = 0;

    boolean includeTheta = true;
    boolean includex = true;
    boolean includey = true;
    
    double slewSpeed = 1.2;
    int accelTime = 25; // num of loops to take when accelerating
    double halfTargetDistance = 0;

    double xTarget = 0;
    double yTarget = 0;
    double thetaTarget = 90;
    double botTarget = 0;
    
    double leftFrontPower = 0;
    double rightFrontPower = 0;
    
    double leftBackPower = 0;
    double rightBackPower = 0;
    
    double thetaLeftFrontPower = 0;
    double thetaRightFrontPower = 0;
    double thetaLeftBackPower = 0;
    double thetaRightBackPower = 0;
    
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    
    double portInitial = 0;
    double starboardInitial = 0;
    double perpInitial = 0;
    
    double thetaErrorNm1 = 0; //error 1 step before
    double thetaErrorN = 0; // current error
    double thetaVelocity = 0; //difference between current and previous error
    
    double xErrorNm1 = 0;
    double xErrorN = 0;
    double xVelocity = 0;

    double yErrorNm1 = 0;
    double yErrorN = 0;
    double yVelocity = 0;
    
    double nport = 0;
    double nstarboard = 0;
    double nperp = 0;
    
    double nm1port = 0;
    double nm1starboard = 0;
    double nm1perp = 0;
    
    double deltaport = 0;
    double deltastarboard = 0;
    double deltaperp = 0;
    
    double botx = 0;
    double boty = 0;
    
    double deltax = 0;
    double deltay = 0;
    
    double inchesPerCount = 0.002844488;
    double averagePar = 0;
    double thetaRadians = 0;
    
    double botDirectionToGo = 0;
    double powerVectorDirection = 0;
    double linearPower = 0;
    
    double xPower = 0;
    double yPower = 0;
    
    int delayCounter = 0;
    int moveCounter = 0;
    int pauseCounter = 0;
    int counter = 0;
    
    int halfTime = 0;
    int halfSlewTime = 0;

    double thetaScale = 0.3;
    double powerCompensation = 0.03;
    
    double perpCompensation = 0;
    double perpRadius = -9;
    
    double xThird = 0;
    double xSecond = 0;
    double xFirst = 0;
    double xZero = 0;
    
    double segmentDuration = 50;
    double xInitPosition = 0;
    double xInitVelocity = 0;
    double xInitAcceleration = 0;
    
    double xFinalPosition = 0;
    double xFinalVelocity = 0;
    double xFinalAcceleration = 0;
    
    double yThird = 0;
    double ySecond = 0;
    double yFirst = 0;
    double yZero = 0;
    double yInitPosition = 0;
    double yInitVelocity = 0;
    double yInitAcceleration = 0;
    double yFinalPosition = 0;
    double yFinalVelocity = 0;
    double yFinalAcceleration = 0;
    
    double thetaThird = 0;
    double thetaSecond = 0;
    double thetaFirst = 0;
    double thetaZero = 0;
    double thetaInitPosition = 0;
    double thetaInitVelocity = 0;
    double thetaInitAcceleration = 0;
    double thetaFinalPosition = 0;
    double thetaFinalVelocity = 0;
    double thetaFinalAcceleration = 0;
    
    int PVT_index = -1;
    int PVT_length = 10;
    
    //PVT Table
    double[] Xp = new double[PVT_length];
    double[] Yp = new double[PVT_length];
    double[] Tp = new double[PVT_length];
    
    double[] Xv = new double[PVT_length];
    double[] Yv = new double[PVT_length];
    double[] Tv = new double[PVT_length];
    
    int currentIndex = 1;
    int value = 25;
    double[] PVTsegmentDuration = new double[PVT_length];
    
    private DcMotor armSwing = null;
    private DcMotor slide = null;
    
    @Override
    public void runOpMode() {
        
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "leftFrontDrive");
        leftBackDrive  = hardwareMap.get(DcMotor.class, "leftBackDrive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rightFrontDrive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rightBackDrive");
        
        armSwing = hardwareMap.get(DcMotor.class, "armMotor");
        slide = hardwareMap.get(DcMotor.class,"slideMotor");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);
        
        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        
        // leftFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // leftBackDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // rightFrontDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        
        portInitial = -leftFrontDrive.getCurrentPosition();
        starboardInitial = leftBackDrive.getCurrentPosition();
        perpInitial = -rightFrontDrive.getCurrentPosition();
        
        botProfileAcceleration =  slewSpeed/accelTime;
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        
        
        armSwing.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        armSwing.setTargetPosition(0);
        armSwing.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        armSwing.setPower(0.1);
        
        // slide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // slide.setTargetPosition(-5);
      // slide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        // slide.setPower(1);
        
        
        waitForStart();
        
        while (opModeIsActive()) {
            leftFrontPower = 0;
            rightFrontPower = 0;
            leftBackPower = 0;
            rightBackPower = 0;
            
            int armPos=armSwing.getCurrentPosition();
            
            double max;
            double min;
            telemetry.addData("arm pos", armPos);
                  telemetry.update();

            
            switch (movePattern) {
                case moveStart:
                    clearPVTtable();
                  // armSwing.setTargetPosition(4000);
                  // armSwing.setPower(0.75);
                    
                  appendPVTtable(0, 5, 0, 0, 0.1, 0, 50);
                    
                //   appendPVTtable(0, 0, 0, 0, 0, 0, 70); 
                  // for running three times
                   
                //      appendPVTtable(-35, -40, 90, 0, -0.2, 0.5, 70);
                    
                //   appendPVTtable(0, 0, 0, 0, 0, 0, 70);  
                   
                //      appendPVTtable(-35, -40, 90, 0, -0.2, 0.5, 70);
                    
                //   appendPVTtable(0, 0, 0, 0, 0, 0, 70);  
                   
                    //slide.setTargetPosition(100);
                    //slide.setPower(0.5);
                    
                    // armSwing.setTargetPosition(0);
                  // appendPVTtable(-35, -40, 90, 0, 0, 0, 70);
                   

                    
                    // appendPVTtable(-35, -40, 90, 0, 0, 0, 70);
                    // appendPVTtable(0, 0, 0, 0, 0, 0, 70);
                    
                    
                    movePath();
                    movePattern = MovePattern.done;
                    break;
                    
                case move1:
                    //armSwing.setTargetPosition(0);
                    //armSwing.setPower(0.75);
                    if (botHasSettled()){
                        moveTo(96,48,0);
                        movePattern = MovePattern.move2;
                    }
                    break;
                    
                case move2:
                    if (botHasSettled()){
                        moveTo(110,0,0);
                        pauseCounter = 500;
                        movePattern = MovePattern.pause;
                    }
                    break;
                
                case pause:
                    if (pauseCounter > 0) {
                        pauseCounter -= 1;
                    }
                    else {
                        movePattern = MovePattern.move3;
                    }
                    //claw
                    break;
                
                case move3:
                    moveTo(0,0,0);
                    movePattern = MovePattern.move4;
                    break;
                    
                case move4:
                    if (botHasSettled()){
                        movePattern = MovePattern.done;
                    }
                    break;
                    
                case done:
                    break;
                    
                default:
                    movePattern = MovePattern.moveStart;
            }
            
            switch (profileState) {
                case accel:
                    if(botProgressCommand>=halfTargetDistance){ // check if we passed half the distance, triangle case
                        profileState = ProfileState.decel;
                    }
                    else if(botProfileVelocity<slewSpeed){ // keep accelerating 
                        botProfileVelocity+=botProfileAcceleration;
                        // telemetry.addData("in state ", moveCounter);
                    }
                    else { // go to slew 1, stop accelerating
                        botProfileVelocity = slewSpeed;
                        profileState = ProfileState.slew1;
                    }
                    break;
                    
                case slew1:
                    if(botProgressCommand>=halfTargetDistance){
                        halfTime = moveCounter;
                        profileState = ProfileState.slew2;
                        halfSlewTime = halfTime - accelTime;
                    }
                    break;
                    
                case slew2:
                    if(moveCounter==halfSlewTime+halfTime){
                        profileState = ProfileState.decel;
                    }
                    break;
                    
                case decel:
                    botProfileVelocity -= botProfileAcceleration;
                    if (botProfileVelocity < 0.001){
                        botProfileVelocity = 0.001;
                    }
                    if(botProgressCommand >= botTarget){
                        botProgressCommand = botTarget;
                        profileState = ProfileState.done;
                    }
                    break;
                    
                case done:
                    botProfileVelocity = 0;
                    break;
                    
                default:
                    profileState = ProfileState.done;
            }
            
            switch (curveState){
                case calculatingCoefficients:
                    calculateCoefficients(currentIndex);
                    curveState = CurveState.calculatingCommands;
                    break;
                    
                case calculatingCommands:
                    if (moveCounter > PVTsegmentDuration[currentIndex]){
                        currentIndex += 1;
                        if (currentIndex > PVT_index){
                            curveState = CurveState.done;
                        } else {
                            calculateCoefficients(currentIndex);

                        }
                    }
                    xCommand = ((xThird*Math.pow(moveCounter,3)) + (xSecond*Math.pow(moveCounter,2)) + (xFirst*moveCounter) + (xZero));
                    yCommand = ((yThird*Math.pow(moveCounter,3)) + (ySecond*Math.pow(moveCounter,2)) + (yFirst*moveCounter) + (yZero));
                    thetaCommand = ((thetaThird*Math.pow(moveCounter,3)) + (thetaSecond*Math.pow(moveCounter,2)) + (thetaFirst*moveCounter) + (thetaZero));


                    

                    break;
                    
                case done:
                    
                    break;
                    
                default:
                    curveState = CurveState.done;
            }
            
            
            
            // yCommand = (yTarget-yStartPosition)*(botProgressCommand/botTarget)+yStartPosition;
            // thetaCommand = (thetaTarget-thetaStartPosition)*(botProgressCommand/botTarget)+thetaStartPosition;
            
            if (botProgressCommand < botTarget){
                botProgressCommand += botProfileVelocity;
            }
            
            thetaErrorN = thetaError();
            thetaVelocity = thetaErrorN - thetaErrorNm1;
            
            thetaLeftFrontPower = -(thetaErrorN*thetakp + thetaVelocity*thetaKv);
            thetaRightFrontPower =(thetaErrorN*thetakp + thetaVelocity*thetaKv);
            thetaLeftBackPower = -(thetaErrorN*thetakp + thetaVelocity*thetaKv);
            thetaRightBackPower =(thetaErrorN*thetakp + thetaVelocity*thetaKv); 
            
            thetaErrorNm1 = thetaErrorN;
            
            xErrorN = xError();
            xVelocity = xErrorN - xErrorNm1; // how much the error changed from current cycle to previous cycle.
            xPower = xErrorN*xkp + xVelocity * xKv;
            
            yErrorN = yError();
            yVelocity = yErrorN - yErrorNm1;
            yPower = yErrorN*ykp + yVelocity * yKv;
            
            xErrorNm1 = xErrorN;
            yErrorNm1 = yErrorN;
            
            // Theta is angle of robot on the field
            // Error is the direction the bot should travel to from theta=0
            // botDirectionToGo is the direction the bot should travel to from its current theta
            linearPower = Math.sqrt(xPower*xPower + yPower*yPower);
            powerVectorDirection = Math.atan2(yPower,xPower)*(180/Math.PI);
            botDirectionToGo = powerVectorDirection - thetaPos();
            
            double leftFrontPower  = hysteresisPower(Math.cos((botDirectionToGo +45)*(Math.PI/180))* linearPower + thetaLeftFrontPower); 
            double rightFrontPower = hysteresisPower(Math.cos((botDirectionToGo -45)*(Math.PI/180))* linearPower + thetaRightFrontPower); 
            double leftBackPower   = hysteresisPower(Math.cos((botDirectionToGo -45)*(Math.PI/180))* linearPower + thetaLeftBackPower); 
            double rightBackPower  = hysteresisPower(Math.cos((botDirectionToGo +45)*(Math.PI/180))* linearPower + thetaRightBackPower); 
            
            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));
            
            if (max > 1.0) {
                leftFrontPower  /= max;
                rightFrontPower /= max;
                leftBackPower   /= max;
                rightBackPower  /= max;
            }
            
            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            leftBackDrive.setPower(leftBackPower);
            rightBackDrive.setPower(rightBackPower);
            
            moveCounter+=1;
            counter +=1;
            
            perpCompensation = -((perpRadius*2*Math.PI)*(thetaPos()/360))/inchesPerCount;
            
            nport = portPosition();
            nstarboard = starboardPosition();
            nperp = perpPosition()-perpCompensation;
            
            deltaport = nport - nm1port;
            deltastarboard = nstarboard - nm1starboard;
            deltaperp = nperp - nm1perp;
            
            nm1port = nport;
            nm1starboard = nstarboard;
            nm1perp = nperp;
            
            averagePar = (deltastarboard+deltaport)/2;
            thetaRadians = thetaPos()*(Math.PI/180);
            
            deltax = averagePar*Math.cos(thetaRadians)  +  deltaperp*Math.sin(thetaRadians);
            deltay = averagePar*Math.sin(thetaRadians) - deltaperp*Math.cos(thetaRadians); 
            
            botx += deltax*inchesPerCount;
            boty += deltay*inchesPerCount;
            
            // telemetry.addData("lfmotor", leftFrontPower);
            // telemetry.addData("lbmotor", leftBackPower);
            // telemetry.addData("rfmotor", rightFrontPower);
            // telemetry.addData("rbmotor", rightBackPower);
            
            telemetry.addData("port", portPosition());
            telemetry.addData("starboard", starboardPosition());
            telemetry.addData("perp", perpPosition());
            
            telemetry.addData("botx", botx);
            telemetry.addData("boty", boty);
            telemetry.addData("angle", thetaPos());
            
            telemetry.addData("X target", xTarget);
            telemetry.addData("Y target", yTarget);
            telemetry.addData("Theta target", thetaTarget);
            
            telemetry.addData("xError", xError());
            telemetry.addData("yError", yError());
            telemetry.addData("theta error: ", thetaError());
            
            // telemetry.addData("linear power", linearPower);
            // telemetry.addData("error angle", powerVectorDirection);
            
            // telemetry.addData("Profile State: ", profileState);
            // telemetry.addData("Movement State: ", movePattern);
            // telemetry.addData("pause: ", pauseCounter);
            telemetry.addData("move counter: ", moveCounter);
            // telemetry.addData("counts: ", counter);
            
            // telemetry.addData("bot profile velocity: ", botProfileVelocity);
            // telemetry.addData("bot profile acceleration", botProfileAcceleration);
            // telemetry.addData("botProgressCommand", botProgressCommand);
            // telemetry.addData("botTarget", botTarget);
            
            // telemetry.addData("xThird",xThird);
            // telemetry.addData("xSecond",xSecond);
            // telemetry.addData("xFirst",xFirst);
            // telemetry.addData("xZero",xZero);
            telemetry.addData("xCommand",xCommand);
            
            // telemetry.addData("yThird",yThird);
            // telemetry.addData("ySecond",ySecond);
            // telemetry.addData("yFirst",yFirst);
            // telemetry.addData("yZero",yZero);
            telemetry.addData("yCommand",yCommand);
            
            // telemetry.addData("thetaThird",thetaThird);
            // telemetry.addData("thetaSecond",thetaSecond);
            // telemetry.addData("thetaFirst",thetaFirst);
            // telemetry.addData("thetaZero",thetaZero);
            telemetry.addData("thetaCommand",thetaCommand);
            telemetry.addData("curve state: ", curveState);
            telemetry.addData("current index", currentIndex);
            telemetry.addData("pvt segment duration", PVTsegmentDuration[currentIndex]);
            telemetry.update();
            // if(value > 20 ){
            //     throw new RuntimeException("value is not high");
            
            // }
            
        }
    }
    
    public double portPosition(){
        return -leftFrontDrive.getCurrentPosition() - portInitial;
    }
    
    public double starboardPosition(){
        return leftBackDrive.getCurrentPosition() - starboardInitial;
    }
    
    public double perpPosition(){
        return -rightFrontDrive.getCurrentPosition() - perpInitial;
    }
    
    public void moveTo (double x, double y, double theta){
        // yTarget = y;
        // thetaTarget = theta;
        // yStartPosition = yCommand;
        // thetaStartPosition = thetaCommand;
        botTarget = 0;
        botProfileVelocity = 0;
        botProgressCommand = 0;
        halfTargetDistance = botTarget/2;
        xFinalPosition = x;
        yFinalPosition = y;
        thetaFinalPosition = theta;

        
        
        // xZero = xInitPosition;
        // xFirst = xInitVelocity;
        // xThird = (2*(xFinalPosition - xInitPosition - xInitVelocity*segmentDuration)-(xFinalVelocity-xInitVelocity)*Math.pow(segmentDuration,2))/Math.pow(segmentDuration,3);
        // xSecond = (xFinalVelocity - xInitVelocity - (3*xThird*Math.pow(segmentDuration,2)))/(2*segmentDuration);
        
        // yZero = yInitPosition;
        // yFirst = yInitVelocity;
        // yThird = (2*(yFinalPosition - yInitPosition - yInitVelocity*segmentDuration)-(yFinalVelocity-yInitVelocity)*Math.pow(segmentDuration,2))/Math.pow(segmentDuration,3);
        // ySecond = (yFinalVelocity - yInitVelocity - (3*yThird*Math.pow(segmentDuration,2)))/(2*segmentDuration);
        
        // thetaZero = thetaInitPosition;
        // thetaFirst = thetaInitVelocity;
        // thetaThird = (2*(thetaFinalPosition - thetaInitPosition - thetaInitVelocity*segmentDuration)-(thetaFinalVelocity-thetaInitVelocity)*Math.pow(segmentDuration,2))/Math.pow(segmentDuration,3);
        // thetaSecond = (thetaFinalVelocity - thetaInitVelocity - (3*thetaThird*Math.pow(segmentDuration,2)))/(2*segmentDuration);
        
        
        
        moveCounter = 0;
        profileState = ProfileState.accel;
    }
    
    public double boundedPower (double unboundedPower) {
        if (unboundedPower>1){
            return 1;
        }
        else if (unboundedPower<-1){
            return -1;
        }
        else {
            return unboundedPower;
        }
    }
    
    public double thetaPos (){
        return -(portPosition() - starboardPosition()) * 0.01125; // 90/8000
    }
    
    public double thetaError (){
        return thetaCommand-thetaPos();
    }
    
    public double xError(){
        return xCommand-botx; // -0.5 - 0 → error is -0.5
    }
    
    public double yError(){
        return yCommand-boty;
    }
    
    public boolean botHasReachedTarget(){
        if (Math.abs(botTarget - botProgressCommand) >= 0.001){
            return false;
        }
        return true;
    }
    
    public boolean botHasSettled(){
        if (!botHasReachedTarget()){
            delayCounter = 10;
            return false;
        } 
        if (delayCounter > 0){
            delayCounter -= 1;
            return false;
        }
        return true;
    }
    
    public double hysteresisPower(double powerIn){
        if (powerIn > 0){
            return powerIn+powerCompensation;
        }
        else if (powerIn < 0){
            return powerIn-powerCompensation;
        }
        else {
            return 0;
        }
    }
    
    public void clearPVTtable(){
        PVT_index = -1;
        
        appendPVTtable(botx, boty, thetaPos(), 0, 0, 0, 0);
    }
    
    public void appendPVTtable(double Xp_p, double Yp_p, double Tp_p, double Xv_p, double Yv_p, double Tv_p, double PVTsegmentDuration_p){
        PVT_index ++;
        if (PVT_index > PVT_length-1){
            telemetry.addData("PVT Table index out of bounds!!", "):<");
        }
        else {
            Xp[PVT_index] = Xp_p;
            Yp[PVT_index] = Yp_p;
            Tp[PVT_index] = Tp_p;
            
            Xv[PVT_index] = Xv_p;
            Yv[PVT_index] = Yv_p;
            Tv[PVT_index] = Tv_p;
            PVTsegmentDuration[PVT_index] = PVTsegmentDuration_p;
        }
        
    }
    
    public void calculateCoefficients(int N){
        moveCounter = 0;
        
        if (N<1){
            throw new RuntimeException("n is less than 1");
        }
        
        
        xInitPosition = Xp[N-1];
        xFinalPosition = Xp[N];
        xInitVelocity = Xv[N-1];
        xFinalVelocity = Xv[N];
        
        yInitPosition = Yp[N-1];
        yFinalPosition = Yp[N];
        yInitVelocity = Yv[N-1];
        yFinalVelocity = Yv[N];
        
        thetaInitPosition =  Tp[N-1];
        thetaFinalPosition = Tp[N];
        thetaInitVelocity = Tv[N-1];
        thetaFinalVelocity = Tv[N];
        
        segmentDuration = PVTsegmentDuration[N];
      
        xZero = xInitPosition ;
        xFirst =xInitVelocity ;
        xSecond = (3*(xFinalPosition - xInitPosition)/Math.pow(segmentDuration,2) - ((2*xInitVelocity) + xFinalVelocity)/segmentDuration);
        xThird = ((xFinalVelocity+xInitVelocity)/Math.pow(segmentDuration,2)) + ((2*(xInitPosition-xFinalPosition))/Math.pow(segmentDuration,3));
        
        // xThird = (2*(xFinalPosition - xInitPosition  - xInitVelocity*segmentDuration)-(xFinalVelocity-xInitVelocity)*Math.pow(segmentDuration,2))/Math.pow(segmentDuration,3);
        // xSecond = (xFinalVelocity - xInitVelocity - (3*xThird*Math.pow(segmentDuration,2)))/(2*segmentDuration);
        
        yZero = yInitPosition;
        yFirst = yInitVelocity;
        ySecond = (3*(yFinalPosition - yInitPosition)/Math.pow(segmentDuration,2) - ((2*yInitVelocity) + yFinalVelocity)/segmentDuration);
        yThird = ((yFinalVelocity+yInitVelocity)/Math.pow(segmentDuration,2)) + ((2*(yInitPosition-yFinalPosition))/Math.pow(segmentDuration,3));
        
        thetaZero = thetaInitPosition;
        thetaFirst = thetaInitVelocity;
        thetaSecond = (3*(thetaFinalPosition - thetaInitPosition)/Math.pow(segmentDuration,2) - ((2*thetaInitVelocity) + thetaFinalVelocity)/segmentDuration);
        thetaThird = ((thetaFinalVelocity+thetaInitVelocity)/Math.pow(segmentDuration,2)) + ((2*(thetaInitPosition-thetaFinalPosition))/Math.pow(segmentDuration,3));
        
        
    }
    
    public void movePath(){
        if (PVT_index <= 0){
            throw new RuntimeException("table is empty :(");
        }
        currentIndex = 1;
        curveState = CurveState.calculatingCoefficients;

    }

}
