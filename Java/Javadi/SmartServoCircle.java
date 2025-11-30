package Javadi;


import java.util.concurrent.atomic.AtomicBoolean;

import javax.inject.Inject;

import com.kuka.common.ThreadUtil;
import com.kuka.connectivity.motionModel.smartServo.ISmartServoRuntime;
import com.kuka.connectivity.motionModel.smartServo.ServoMotion;
import com.kuka.connectivity.motionModel.smartServo.SmartServo;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import static com.kuka.roboticsAPI.motionModel.BasicMotions.*;

import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.uiModel.ApplicationDialogType;

/**
 * Implementation of a robot application.
 * <p>
 * The application provides a {@link RoboticsAPITask#initialize()} and a 
 * {@link RoboticsAPITask#run()} method, which will be called successively in 
 * the application lifecycle. The application will terminate automatically after 
 * the {@link RoboticsAPITask#run()} method has finished or after stopping the 
 * task. The {@link RoboticsAPITask#dispose()} method will be called, even if an 
 * exception is thrown during initialization or run. 
 * <p>
 * <b>It is imperative to call <code>super.dispose()</code> when overriding the 
 * {@link RoboticsAPITask#dispose()} method.</b> 
 * 
 * @see UseRoboticsAPIContext
 * @see #initialize()
 * @see #run()
 * @see #dispose()
 */
public class SmartServoCircle extends RoboticsAPIApplication {
	@Inject
	private LBR lbr;
	private static final double maxJointVelocity = 0.25;
    private static final double radius  = 100;

    

    private static final double omega0 = 0.4 / Math.PI;
	double X;
	double Y;

	private final AtomicBoolean stopRequested = new AtomicBoolean(false);


	private final static String informationText =
            "This application is intended for floor mounted robots!" + "\n" +
            "\n" +
            "The robot moves to the transportation position.";

	
	Frame destination  = new Frame();
	
	
	JointPosition TransposePosition = new JointPosition(Math.toRadians(-90) , Math.toRadians(25) , 0 , 
														Math.toRadians( 90) ,   0    ,   0  ,   0);
	
	JointPosition circleCenterJointPosition = new JointPosition(  Math.toRadians(90) , Math.toRadians(40)  , 0 ,
			                                         Math.toRadians(-75) ,      0       , Math.toRadians(65) , 0);
	Frame circleCenterFrame ;  // forward kinematics 
	JointPosition circleStartingJointPosition;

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
        
        
        circleCenterFrame = lbr.getForwardKinematic(circleCenterJointPosition);
   
        lbr.move(ptp(circleCenterJointPosition).setJointVelocityRel(maxJointVelocity));
        lbr.move(linRel(radius,0,0).setJointVelocityRel(maxJointVelocity)); // staring position (radius , 0)(relative to circle center)
        circleStartingJointPosition = lbr.getCurrentJointPosition();
        
        if (!ServoMotion.validateForImpedanceMode(lbr)){
        	getLogger().error("not valid");
        }
        
		SmartServo smartServoMotion  = new SmartServo(circleStartingJointPosition);
		smartServoMotion.setMinimumTrajectoryExecutionTime(0.02); // 20 ms

		lbr.moveAsync(smartServoMotion);
		ISmartServoRuntime smartServoRuntime = smartServoMotion.getRuntime();
		
		stopRequested.set(false);
		
		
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
		
		
		long startTick = System.currentTimeMillis();
		long timestamp = 0;
		double dt = 0;
		
		double xCenter = circleCenterFrame.getX();
		double yCenter = circleCenterFrame.getY();

        destination = circleCenterFrame.copyWithRedundancy();
        
		while (!stopRequested.get()  &&  timestamp!=-1){
					
			dt = (System.currentTimeMillis() - startTick)/1000.0 ;
			
			X = xCenter + radius * Math.cos(omega0 * dt);
			Y = yCenter + radius * Math.sin(omega0 * dt);
			
			destination.setY(Y);
			destination.setX(X);
						
			timestamp = smartServoRuntime.setDestination(destination);
			ThreadUtil.milliSleep(5);
		}
		smartServoRuntime.stopMotion(); 
		
		lbr.move(ptp(TransposePosition).setJointVelocityRel(maxJointVelocity));
	}
}