package Javadi;

import java.util.concurrent.atomic.AtomicBoolean;

import javax.inject.Inject;

import UsefullClasses.CsvLogger;

import com.kuka.common.ThreadUtil;
import com.kuka.connectivity.motionModel.smartServo.ISmartServoRuntime;
import com.kuka.connectivity.motionModel.smartServo.ServoMotion;
import com.kuka.connectivity.motionModel.smartServo.SmartServo;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;

import static com.kuka.roboticsAPI.motionModel.BasicMotions.*;

import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.CartDOF;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.World;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import com.kuka.roboticsAPI.sensorModel.TorqueSensorData;
import com.kuka.roboticsAPI.uiModel.ApplicationDialogType;

/**
 * Impedance-controlled circular motion with logging.
 */
public class JPNNImpedance extends RoboticsAPIApplication {

    @Inject
    private LBR lbr;

    private static final double maxJointVelocity   = 0.25;
    private static final double maxCartVelocity   = 50;
    private static final double radius            = 100;
    private static final double stiffnessLinear   = 1000.0;
    private static final double stiffnessRotaion  = 200.0;
    private static final double damping           = 0.7;

    private final AtomicBoolean stopRequested = new AtomicBoolean(false);

    private static final String informationText =
            "This application is intended for floor mounted robots!" + "\n" +
            "\n" +
            "The robot moves to the transportation position.";

    private final JointPosition TransposePosition = new JointPosition(
            Math.toRadians(-90), Math.toRadians(25), 0,
            Math.toRadians(90), 0, 0, 0
    );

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

        controlMode.parametrize(CartDOF.X).setStiffness(stiffnessLinear).setDamping(damping);
        controlMode.parametrize(CartDOF.Y).setStiffness(stiffnessLinear).setDamping(damping);
        controlMode.parametrize(CartDOF.Z).setStiffness(stiffnessLinear).setDamping(damping);
        controlMode.parametrize(CartDOF.A).setStiffness(stiffnessRotaion).setDamping(damping);
        controlMode.parametrize(CartDOF.B).setStiffness(stiffnessRotaion).setDamping(damping);
        controlMode.parametrize(CartDOF.C).setStiffness(stiffnessRotaion).setDamping(damping);

        controlMode.setMaxPathDeviationToDefaultValue();
        controlMode.setNullSpaceStiffnessToDefaultValue();
        controlMode.setMaxControlForceToDefaultValue();
        controlMode.setMaxPathDeviation(
                20, 20, 20,
                Math.toRadians(10), Math.toRadians(10), Math.toRadians(10)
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
           getLogger()
           .info("Validation of torque model failed - correct your mass property settings");
           getLogger()
           .info("Servo motion will be available for position controlled mode only, until validation is performed");
        }
        
        
        SmartServo smartServoMotion = new SmartServo(circleStartingJointPosition);
        smartServoMotion.setMinimumTrajectoryExecutionTime(0.02); // 20 ms
        smartServoMotion.setMode(controlMode);

        lbr.moveAsync(smartServoMotion);
        ISmartServoRuntime smartServoRuntime = smartServoMotion.getRuntime();

        stopRequested.set(false);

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

        long timestamp   = 0;
        long loopCounter = 0;

        destination = circleCenterFrame.copyWithRedundancy();

        log.init(	"JPNNImpedance_log.csv",
                "t_ms,x,y,z,Fx,Fy,Fz,Mx,My,Mz," +
                "tau_meas_1,tau_meas_2,tau_meas_3,tau_meas_4,tau_meas_5,tau_meas_6,tau_meas_7," +
                "tau_ext_1,tau_ext_2,tau_ext_3,tau_ext_4,tau_ext_5,tau_ext_6,tau_ext_7," +
                "q1,q2,q3,q4,q5,q6,q7"	);

        ForceSensorData externalFT    = null;
        TorqueSensorData motorTorques = null;
        JointPosition jp              = null;
        TorqueSensorData externalJoint = null;   // external at joints
        
        double[] q = new double[7];
        double[] tau_meas = new double[7];
        double[] tau_ext  = new double[7];
        
        
        double zCenter = circleCenterFrame.getZ(); // fixed Z
        double xCenter = circleCenterFrame.getX();
        double yCenter = circleCenterFrame.getY();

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

                if (loopCounter % 15 == 0) {

                    externalFT    = lbr.getExternalForceTorque(lbr.getFlange(),World.Current.getRootFrame());
                    motorTorques  = lbr.getMeasuredTorque();
                    externalJoint = lbr.getExternalTorque();
                    jp            = lbr.getCurrentJointPosition();
                    

                    // Cache arrays
                    tau_meas = motorTorques.getTorqueValues();
                    tau_ext  = externalJoint.getTorqueValues();

                    // Cache force/torque
                    double Fx = externalFT.getForce().getX();
                    double Fy = externalFT.getForce().getY();
                    double Fz = externalFT.getForce().getZ();
                    double Mx = externalFT.getTorque().getX();
                    double My = externalFT.getTorque().getY();
                    double Mz = externalFT.getTorque().getZ();

                    // Cache joint angles
                    for (int i = 0; i < 7; i++) {
                        q[i] = jp.get(i);
                    }

                    log.write(
                            System.currentTimeMillis(),

                            // pose
                            current.getX(), current.getY(), current.getZ(),

                            // external force / torque
                            Fx, Fy, Fz, Mx, My, Mz,

                            // measured torques
                            tau_meas[0], tau_meas[1], tau_meas[2],
                            tau_meas[3], tau_meas[4], tau_meas[5], tau_meas[6],

                            // external joint torques
                            tau_ext[0], tau_ext[1], tau_ext[2],
                            tau_ext[3], tau_ext[4], tau_ext[5], tau_ext[6],

                            // joint angles
                            q[0], q[1], q[2],
                            q[3], q[4], q[5], q[6]
                    );
                
                }//  if (loopCounter % 15 == 0)

                ThreadUtil.milliSleep(10);
            
            }// while

        } finally {
            log.close();
            smartServoRuntime.stopMotion();
            try {
                lbr.move(ptp(TransposePosition).setJointVelocityRel(maxJointVelocity));
            } catch (Exception e) {
                getLogger().error("error PTP TransposePosition " + e.getMessage(), e);
            }
        }
    }
}
