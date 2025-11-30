package Javadi;

import java.util.concurrent.atomic.AtomicBoolean;

import javax.inject.Inject;

import UsefullClasses.CsvLogger;
import UsefullClasses.UdpDoubleSender;


import com.kuka.common.ThreadUtil;
import com.kuka.connectivity.motionModel.smartServo.ISmartServoRuntime;
import com.kuka.connectivity.motionModel.smartServo.ServoMotion;
import com.kuka.connectivity.motionModel.smartServo.SmartServo;
import com.kuka.generated.ioAccess.MediaFlangeIOGroup;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;

import static com.kuka.roboticsAPI.motionModel.BasicMotions.*;

import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.CartDOF;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.World;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import com.kuka.roboticsAPI.uiModel.ApplicationDialogType;

/**
 * Impedance-controlled circular motion with logging.
 */
public class JPnnSocket extends RoboticsAPIApplication {

    @Inject
    private LBR lbr;
    @Inject
    private MediaFlangeIOGroup MediaHS;

    
    private static final String PC_IP = "172.31.1.200";
    private static final int UDP_PORT = 30001;

    UdpDoubleSender udp ;
    
    private static final double maxJointVelocity   = 0.25;
    private static final double maxCartVelocity   = 50;
    private static final double radius            = 100;
    private static final double stiffnessLinearZ   = 2000.0;
    private static final double stiffnessLinearXY  = 0;

    private static final double stiffnessRotation  = 200.0;
    private static final double dampingZ          = 0.7;
    private static final double dampingXY         = 0.1;
    private static final double dampingROT        = 0.7;



    private final AtomicBoolean stopRequested = new AtomicBoolean(false);

    private static final String informationText =
            "This application is intended for floor mounted robots!" + "\n" +
            "\n" +
            "The robot moves to the transportation position.";



    private final JointPosition circleCenterJointPosition = new JointPosition(
            Math.toRadians(90), Math.toRadians(40), 0,
            Math.toRadians(-75), 0, Math.toRadians(65), 0
    );

    private Frame destination;
    private Frame circleCenterFrame;  // forward kinematics
    private JointPosition circleStartingJointPosition;

    // Logger class
    private final CsvLogger log = new CsvLogger();

    @Override
    public void initialize() {
        lbr = getContext().getDeviceFromType(LBR.class);

    }

    @Override
    public void run() {
        getLogger().info("Show modal dialog and wait for user to confirm");
        int isCancel = getApplicationUI().displayModalDialog(
                ApplicationDialogType.QUESTION, informationText, "OK", "Cancel"
        );
        if (isCancel == 1) {
            return;
        }

        CartesianImpedanceControlMode controlMode = new CartesianImpedanceControlMode();

        controlMode.parametrize(CartDOF.X).setStiffness(stiffnessLinearXY).setDamping(dampingXY);
        controlMode.parametrize(CartDOF.Y).setStiffness(stiffnessLinearXY).setDamping(dampingXY);
        controlMode.parametrize(CartDOF.Z).setStiffness(stiffnessLinearZ).setDamping(dampingZ);
        controlMode.parametrize(CartDOF.A).setStiffness(stiffnessRotation).setDamping(dampingROT);
        controlMode.parametrize(CartDOF.B).setStiffness(stiffnessRotation).setDamping(dampingROT);
        controlMode.parametrize(CartDOF.C).setStiffness(stiffnessRotation).setDamping(dampingROT);

        controlMode.setNullSpaceStiffnessToDefaultValue();
        controlMode.setMaxControlForceToDefaultValue();
        controlMode.setMaxPathDeviation(
                80, 80, 80,
                Math.toRadians(30), Math.toRadians(30), Math.toRadians(30)
        );

        // Compute circle center frame from joint position
        circleCenterFrame = lbr.getForwardKinematic(circleCenterJointPosition);

        // Move to center
        lbr.move(ptp(circleCenterJointPosition).setJointVelocityRel(maxJointVelocity));

        // Move to start of circle (X offset = radius)
        Frame circleStart = circleCenterFrame.copyWithRedundancy();
        circleStart.setX(circleStart.getX() + radius);
        lbr.move(lin(circleStart).setCartVelocity(maxCartVelocity));

        circleStartingJointPosition = lbr.getCurrentJointPosition();

        
        // check valid position
        if (!ServoMotion.validateForImpedanceMode(lbr))
        {
           getLogger().error(" validateForImpedanceMode failed");
           return;
        }
        
        
        SmartServo smartServoMotion = new SmartServo(circleStartingJointPosition);
        smartServoMotion.setMinimumTrajectoryExecutionTime(0.03); // 20 ms
        smartServoMotion.setMode(controlMode);

        lbr.moveAsync(smartServoMotion);
        ISmartServoRuntime smartServoRuntime = smartServoMotion.getRuntime();

        stopRequested.set(false);


        long timestamp   = 0;
        long loopCounter = 0;

        destination = circleCenterFrame.copyWithRedundancy();



        ForceSensorData externalFT    = null;
        double zCenter = circleCenterFrame.getZ(); // fixed Z
        double xCenter = circleCenterFrame.getX();
        double yCenter = circleCenterFrame.getY();
        double[] udpData = {0,0} ;
        
        isCancel = getApplicationUI().displayModalDialog(
                ApplicationDialogType.QUESTION, "starting to record data after 5 seconds", "OK", "Cancel"
        );
        if (isCancel == 1) {
            return;
        }
        
        
        ThreadUtil.milliSleep(2000);

        // UI thread to stop motion
        new Thread(new Runnable() {
            @Override
            public void run() {
                int result = getApplicationUI().displayModalDialog(
                        ApplicationDialogType.QUESTION,
                        "Circle motion running.\nPress STOP to end.",
                        "STOP"
                );
                if (result == 0) {
                    stopRequested.set(true);
                }
            }
        }).start();
        
        
        ThreadUtil.milliSleep(3000);
        
        log.init("JPnnSocket_log.csv","t,x,y,Fx,Fy"	);
        
        udp = new UdpDoubleSender(PC_IP, UDP_PORT);

        double startTick = System.currentTimeMillis();
    	MediaHS.setLEDBlue(true);

        try {
            while (!stopRequested.get() && timestamp != -1) {

                loopCounter++;

                Frame current = lbr.getCurrentCartesianPosition(lbr.getFlange());
                

                double xCurrent = current.getX();
                double yCurrent = current.getY();
               
                
                double dx = xCurrent - xCenter;
                double dy = yCurrent - yCenter;
                double length = Math.sqrt(dx * dx + dy * dy);

                if (length < 1e-3) {
                    dx = radius;
                    dy = 0.0;
                    length = radius;
                }

                double scale = radius / length;
                double xOnCircle = xCenter + dx * scale;
                double yOnCircle = yCenter + dy * scale;

                destination.setX(xOnCircle);
                destination.setY(yOnCircle);
                destination.setZ(zCenter); // constant height

                timestamp = smartServoRuntime.setDestination(destination);
                
                udpData[0] = xCurrent;
                udpData[1] = yCurrent;
                
                udp.send(udpData);

                if (loopCounter % 10 == 0) {

                    externalFT    = lbr.getExternalForceTorque(lbr.getFlange(),World.Current.getRootFrame());

                    // Cache force/torque
                    double Fx = externalFT.getForce().getX();
                    double Fy = externalFT.getForce().getY();


                    // Cache joint angles

                    log.write(
                    		// t
                    		(System.currentTimeMillis() - startTick)/1000.0,
                            // pose
                            current.getX(), current.getY(),
                            // external force 
                            Fx, Fy);
                
                }//  if (loopCounter % 15 == 0)

                ThreadUtil.milliSleep(15);
            
            }// while

        } finally {
        	MediaHS.setLEDBlue(false);
            log.close();
            
            if (udp != null) {
                udp.close();
            }
            if (smartServoRuntime != null) {
                smartServoRuntime.stopMotion();
            
            }
        }
    }
}
