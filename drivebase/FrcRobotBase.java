/*
 * Copyright (c) 2024 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package frclib.drivebase;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.system.DCMotor;

import java.util.function.Function;

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcMotorActuator;
import frclib.sensor.FrcPigeon2;
import trclib.controller.TrcPidController;
import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcDriveBaseOdometry;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPidDrive;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.sensor.TrcGyro;
import trclib.simulation.TrcSimGyro;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimulator;
import trclib.vision.TrcVision;

/**
 * This class is intended to be extended by subclasses implementing different robot drive bases.
 */
public class FrcRobotBase extends SubsystemBase
{
    public enum ImuType
    {
        Pigeon2
    }   //enum ImuType

    /**
     * This class contains LED Indicator parameters.
     */
    public static class LEDInfo
    {
        public String ledName = null;
        public int ledChannel = -1;
        public int numLEDs = 0;

        public LEDInfo(String ledName, int ledChannel, int numLEDs)
        {
            this.ledName = ledName;
            this.ledChannel = ledChannel;
            this.numLEDs = numLEDs;
        }   //LEDInfo
    }   //class LEDInfo

    /**
     * This class contains the Common Robot Info.
     */
    public static class RobotInfo
    {
        // IMU
        public String imuName = null;
        public ImuType imuType = null;
        public boolean imuInverted = false;
        public int imuCanId = 0;
        public String imuCanBusName = null;
        // Drive Motors
        public FrcMotorActuator.MotorType driveMotorType = null;
        public String driveMotorCanBusName = null;
        public SparkMaxMotorParams driveMotorSparkMaxParams = null;
        public String[] driveMotorNames = null;
        public int[] driveMotorIds = null;
        public boolean[] driveMotorInverted = null;
        public Double driveMotorPosScale = null;
        // Drive motor current limit config.
        public Double driveMotorCurrentLimit = null;
        public Double driveMotorCurrentTriggerThreshold = null;
        public Double driveMotorCurrentTriggerPeriod = null;
        public Double driveMotorStatorCurrentLimit = null;
        // Method to create the odometry driver, null if none.
        public Function<FrcRobotBase, TrcDriveBaseOdometry> odometryCreator = null;
        // DriveBase Parameters
        public TrcDriveBase.BaseParams baseParams = null;
        // PID Ramp Rates
        public Double xDriveMaxPidRampRate = null;
        public Double yDriveMaxPidRampRate = null;
        public Double turnMaxPidRampRate = null;
        // Drive base ramp rates
        public Double driveOpenLoopRampRate = null;
        public Double driveCloseLoopRampRate = null;
        // PID Stall Detection
        public boolean pidStallDetectionEnabled = false;
        // PidDrive Parameters
        public boolean usePidDrive = false;
        public boolean enablePidDriveSquareRootPid = false;
        // PurePursuit Parameters
        public boolean usePurePursuitDrive = false;
        public boolean enablePurePursuitDriveSquareRootPid = false;
        public double ppdFollowingDistance = 0.0;
        public boolean fastModeEnabled = true;
        // Vision
        public TrcVision.CameraInfo[] camInfos = null;
        // Miscellaneous
        public LEDInfo[] ledInfos = null;
        // Only used in simulation: robot mass in kg and the data of one drive or steer motor.
        public double simRobotMass = 60.0;
        public DCMotor simMotor = DCMotor.getKrakenX60Foc(1);

        /**
         * This methods sets Pigeon2 IMU info.
         *
         * @param imuName specifies the IMU instance name.
         * @param canId specifies the CAN ID for the IMU.
         * @param canBusName specifies the CAN Bus name the IMU is connected to, set to null for default.
         * @return this object for chaining.
         */
        public RobotInfo setPigeon2ImuInfo(String imuName, int canId, String canBusName)
        {
            this.imuName = imuName;
            this.imuType = ImuType.Pigeon2;
            // FrcPigeon2 reports yaw counter-clockwise positive like the TRC frame.
            this.imuInverted = false;
            this.imuCanId = canId;
            this.imuCanBusName = canBusName;
            return this;
        }   //setPigeon2ImuInfo

        /**
         * This method sets the drive motor info.
         *
         * @param motorType specifies the motor type.
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxMotorParams specifies the extra motor parameters for SparkMax, null if not SparkMax.
         * @param names specifies an array of motor names.
         * @param canIds specifies an array of CAN IDs for the motors.
         * @param motorInverted specifies an array indicating whether each motor should be inverting its direction.
         * @return this object for chaining.
         */
        public RobotInfo setDriveMotorInfo(
            FrcMotorActuator.MotorType motorType, String canBusName, SparkMaxMotorParams sparkMaxMotorParams,
            String[] names, int[] canIds, boolean[] motorInverted)
        {
            this.driveMotorType = motorType;
            this.driveMotorCanBusName = canBusName;
            this.driveMotorSparkMaxParams = sparkMaxMotorParams;
            this.driveMotorNames = names;
            this.driveMotorIds = canIds;
            this.driveMotorInverted = motorInverted;
            return this;
        }   //setDriveMotorInfo

        /**
         * This method sets the drive motor position scale.
         *
         * @param driveMotorPosScale specifies the drive motor position scale in inches per encoder unit.
         * @return this object for chaining.
         */
        public RobotInfo setDriveMotorPosScale(double driveMotorPosScale)
        {
            this.driveMotorPosScale = driveMotorPosScale;
            return this;
        }   //setDriveMotorPosScale

        /**
         * This method sets the drive motor current limit configurations.
         *
         * @param currentLimit specifies the current limit.
         * @param triggerThreshold specifies the current threshold to trigger current limit.
         * @param triggerPeriod specifies the trigger period in seconds the current must remain beyond threshold.
         * @param statorCurrentLimit specifies the motor stator current limit.
         * @return this object for chaining.
         */
        public RobotInfo setDriveMotorCurrentLimits(
            Double currentLimit, Double triggerThreshold, Double triggerPeriod, Double statorCurrentLimit)
        {
            this.driveMotorCurrentLimit = currentLimit;
            this.driveMotorCurrentTriggerThreshold = triggerThreshold;
            this.driveMotorCurrentTriggerPeriod = triggerPeriod;
            this.driveMotorStatorCurrentLimit = statorCurrentLimit;
            return this;
        }   //setDriveMotorCurrentLimits

        /**
         * This method sets how to create the odometry driver that tracks the robot. It is called after the motors, the
         * IMU and the drive base are created, so the driver can use them, for example:
         * <pre>
         * base -> new TrcWheelOdometry(base.driveBase, base.imu)
         * </pre>
         * TrcWheelOdometry needs the drive motor position scale and the wheel base dimensions. The driver of an
         * odometry computer usually only needs its own configuration.
         *
         * @param odometryCreator specifies the method that creates the odometry driver for the given robot base.
         * @return this object for chaining.
         */
        public RobotInfo setDriveBaseOdometry(Function<FrcRobotBase, TrcDriveBaseOdometry> odometryCreator)
        {
            this.odometryCreator = odometryCreator;
            return this;
        }   //setDriveBaseOdometry

        /**
         * This method sets the Drive Base tunable parameters.
         *
         * @param baseParams specifies the tunable parameters.
         * @return this object for chaining.
         */
        public RobotInfo setBaseParams(TrcDriveBase.BaseParams baseParams)
        {
            this.baseParams = baseParams;
            return this;
        }   //setBaseParams

        /**
         * This method sets the maximum ramp rate for each DOF.
         *
         * @param xMaxPidRampRate specifies maximum ramp rate for the X (forward) direction.
         * @param yMaxPidRampRate specifies maximum ramp rate for the Y (left) direction.
         * @param turnMaxPidRampRate specifies maximum ramp rate for turn.
         * @return this object for chaining.
         */
        public RobotInfo setPidRampRates(double xMaxPidRampRate, double yMaxPidRampRate, double turnMaxPidRampRate)
        {
            this.xDriveMaxPidRampRate = xMaxPidRampRate;
            this.yDriveMaxPidRampRate = yMaxPidRampRate;
            this.turnMaxPidRampRate = turnMaxPidRampRate;
            return this;
        }   //setPidRampRates

        /**
         * This method sets the maximum ramp rate for each DOF.
         *
         * @param xMaxPidRampRate specifies maximum ramp rate for the X (forward) direction.
         * @param turnMaxPidRampRate specifies maximum ramp rate for turn.
         * @return this object for chaining.
         */
        public RobotInfo setPidRampRates(double xMaxPidRampRate, double turnMaxPidRampRate)
        {
            this.xDriveMaxPidRampRate = xMaxPidRampRate;
            this.yDriveMaxPidRampRate = null;
            this.turnMaxPidRampRate = turnMaxPidRampRate;
            return this;
        }   //setPidRampRates

        /**
         * This method sets the drive base ramp rates.
         *
         * @param openLoopRampRate specifies the open-loop ramp rate.
         * @param closeLoopRampRate specifies the close-loop ramp rate.
         * @return this object for chaining.
         */
        public RobotInfo setDriveRampRate(Double openLoopRampRate, Double closeLoopRampRate)
        {
            this.driveOpenLoopRampRate = openLoopRampRate;
            this.driveCloseLoopRampRate = closeLoopRampRate;
            return this;
        }   //setDriveRampRate

        /**
         * This method sets PID stall detection enabled or disabled.
         *
         * @param enabled specifies true to enable PID stall detection, false to disable.
         * @return this object for chaining.
         */
        public RobotInfo setPidStallDetectionEnabled(boolean enabled)
        {
            this.pidStallDetectionEnabled = enabled;
            return this;
        }   //setPidStallDetectionEnabled

        /**
         * This method sets PID Drive parameters.
         *
         * @param enableSquid specifies true to enable Squid mode, false to disable.
         * @return this object for chaining.
         */
        public RobotInfo setPidDriveParams(boolean enableSquid)
        {
            this.usePidDrive = true;
            this.enablePidDriveSquareRootPid = enableSquid;
            return this;
        }   //setPidDriveParams

        /**
         * This method sets PurePursuit Drive parameters.
         *
         * @param followDistance specifies the PurePursuit Drive following distance.
         * @param useFastMode specifies true to enable FastMode, false to disable.
         * @param enableSquid specifies true to enable Squid mode, false to disable.
         * @return this object for chaining.
         */
        public RobotInfo setPurePursuitDriveParams(double followDistance, boolean useFastMode, boolean enableSquid)
        {
            this.usePurePursuitDrive = true;
            this.ppdFollowingDistance = followDistance;
            this.fastModeEnabled = useFastMode;
            this.enablePurePursuitDriveSquareRootPid = enableSquid;
            return this;
        }   //setPurePursuitDriveParams

        /**
         * This method sets Vision Info for each camera.
         *
         * @param camInfos specifies an array of camera info.
         * @return this object for chaining.
         */
        public RobotInfo setVisionInfo(TrcVision.CameraInfo... camInfos)
        {
            this.camInfos = camInfos;
            return this;
        }   //setVisionInfo

        /**
         * This method sets LED indicator names.
         *
         * @param indicatorNames specifies an array of LED indicator names.
         * @return this object for chaining.
         */
        public RobotInfo setIndicators(LEDInfo... ledInfos)
        {
            this.ledInfos = ledInfos;
            return this;
        }   //setIndicators

        /**
         * This method sets the data of the drive base that only the simulation needs. The default is a robot of 60 kg
         * with Kraken X60 motors.
         *
         * @param robotMass specifies the mass of the robot with battery and bumpers in kg.
         * @param motor specifies the data of one drive motor, it is also used for the steer motors.
         * @return this object for chaining.
         */
        public RobotInfo setSimulationInfo(double robotMass, DCMotor motor)
        {
            this.simRobotMass = robotMass;
            this.simMotor = motor;
            return this;
        }   //setSimulationInfo

    }   //class RobotInfo

    // Typical motor voltage it takes to get a robot moving, for simulation.
    private static final double SIM_DRIVE_FRICTION = 0.25;

    public final RobotInfo robotInfo;
    public final TrcGyro imu;
    public final TrcMotor[] driveMotors;
    public TrcDriveBase driveBase = null;
    public TrcPidDrive pidDrive = null;
    public TrcPurePursuitDrive purePursuitDrive = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robotInfo specifies the Robot Info.
     */
    public FrcRobotBase(RobotInfo robotInfo)
    {
        super();
        this.robotInfo = robotInfo;
        imu = robotInfo.imuName != null? createIMU(robotInfo) : null;
        driveMotors = new TrcMotor[robotInfo.driveMotorNames.length];
        for (int i = 0; i < driveMotors.length; i++)
        {
            if (TrcSimulator.isHardwareSimulated() && robotInfo.driveMotorPosScale != null)
            {
                TrcSimulator.addMechanism(
                    robotInfo.driveMotorNames[i],
                    TrcSimMechanism.createDriveWheel(
                        robotInfo.simMotor, robotInfo.driveMotorPosScale, robotInfo.simRobotMass/driveMotors.length)
                    .setFriction(SIM_DRIVE_FRICTION));
            }

            FrcMotorActuator.Params motorParams= new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    robotInfo.driveMotorNames[i], robotInfo.driveMotorType, robotInfo.driveMotorInverted[i], true,
                    true, robotInfo.driveMotorIds[i], robotInfo.driveMotorCanBusName,
                    robotInfo.driveMotorSparkMaxParams);
            driveMotors[i] = new FrcMotorActuator(motorParams).getMotor();

            if (robotInfo.driveMotorPosScale != null)
            {
                // Wheel odometry and drive velocity control need it.
                driveMotors[i].setPositionSensorScaleAndOffset(robotInfo.driveMotorPosScale, 0.0);
            }
            // Drive motor velocity PID (BaseParams.setDriveVelocityControl) is set up by configDriveBase.
        }
    }   //FrcRobotBase

    /**
     * This method returns the simulated mechanisms that the given motors move, for creating the simulated drive base.
     *
     * @param motorNames specifies the names of the motors.
     * @return simulated mechanisms, null if the wheels aren't simulated: hardware isn't simulated or the drive motors
     *         have no position scale (see RobotInfo.setDriveMotorPosScale).
     */
    protected TrcSimMechanism[] getSimMechanisms(String[] motorNames)
    {
        TrcSimMechanism[] mechanisms = null;

        if (TrcSimulator.isHardwareSimulated() && robotInfo.driveMotorPosScale != null)
        {
            mechanisms = new TrcSimMechanism[motorNames.length];
            for (int i = 0; i < mechanisms.length; i++)
            {
                mechanisms[i] = TrcSimulator.getMechanism(motorNames[i]);
            }
        }

        return mechanisms;
    }   //getSimMechanisms

    /**
     * This method cancels any drive operation still in progress.
     *
     * @param owner specifies the owner that requested the cancel.
     */
    public void cancel(String owner)
    {
        if (pidDrive != null && pidDrive.isActive())
        {
            pidDrive.cancel(owner);
        }

        if (purePursuitDrive != null && purePursuitDrive.isActive())
        {
            purePursuitDrive.cancel(owner);
        }

        driveBase.stop(owner);
    }   //cancel

    /**
     * This method cancels any drive operation still in progress.
     */
    public void cancel()
    {
        cancel(null);
    }   //cancel

    /**
     * This method creates the IMU from the info in RobotInfo, or a simulated one in simulation.
     *
     * @param robotInfo specifies the robot info.
     * @return created IMU.
     */
    private TrcGyro createIMU(RobotInfo robotInfo)
    {
        TrcGyro imu;

        if (TrcSimulator.isHardwareSimulated())
        {
            return new TrcSimGyro(robotInfo.imuName);
        }

        switch (robotInfo.imuType)
        {
            case Pigeon2:
                imu = new FrcPigeon2(robotInfo.imuName, robotInfo.imuCanId, robotInfo.imuCanBusName);
                break;

            default:
                imu = null;
                break;
        }

        if (imu != null)
        {
            imu.setZInverted(robotInfo.imuInverted);
        }

        return imu;
    }   //createIMU

    /**
     * This method configures the rest of drive base after it has been created.
     *
     * @param driveBase specifies the created drive base.
     */
    protected void configDriveBase(TrcDriveBase driveBase)
    {
        boolean supportHolonomic = driveBase.supportsHolonomicDrive();
        TrcPidController pidCtrl;

        this.driveBase = driveBase;
        if (robotInfo.baseParams.driveVelocityParams != null)
        {
            if (robotInfo.driveMotorPosScale == null)
            {
                throw new IllegalStateException("Drive velocity control needs setDriveMotorPosScale.");
            }
            driveBase.setMaxWheelVelocity(robotInfo.baseParams.maxWheelVelocity);
            // Every drive motor gets the velocity PID (firmware velocity control on FRC motors: DriveVelocityParams
            // setSoftwarePidEnabled(false)), and the drive commands become wheel velocities.
            driveBase.setDriveVelocityControl(robotInfo.baseParams.driveVelocityParams);
        }
        // Create and initialize PID controllers.
        if (robotInfo.usePidDrive)
        {
            if (supportHolonomic)
            {
                pidDrive = new TrcPidDrive(
                    "pidDrive", driveBase,
                    robotInfo.baseParams.xDrivePidCoeffs, robotInfo.baseParams.drivePidTolerance,
                    driveBase::getXPosition,
                    robotInfo.baseParams.yDrivePidCoeffs, robotInfo.baseParams.drivePidTolerance,
                    driveBase::getYPosition,
                    robotInfo.baseParams.turnPidCoeffs, robotInfo.baseParams.turnPidTolerance,
                    driveBase::getHeading);
                pidCtrl = pidDrive.getYPidCtrl();
                pidCtrl.setOutputLimit(robotInfo.baseParams.yDrivePowerLimit);
                pidCtrl.setRampRate(robotInfo.yDriveMaxPidRampRate);
            }
            else
            {
                pidDrive = new TrcPidDrive(
                    "pidDrive", driveBase,
                    robotInfo.baseParams.xDrivePidCoeffs, robotInfo.baseParams.drivePidTolerance,
                    driveBase::getXPosition,
                    robotInfo.baseParams.turnPidCoeffs, robotInfo.baseParams.turnPidTolerance,
                    driveBase::getHeading);
            }

            pidCtrl = pidDrive.getXPidCtrl();
            pidCtrl.setOutputLimit(robotInfo.baseParams.xDrivePowerLimit);
            pidCtrl.setRampRate(robotInfo.xDriveMaxPidRampRate);

            pidCtrl = pidDrive.getTurnPidCtrl();
            pidCtrl.setOutputLimit(robotInfo.baseParams.turnPowerLimit);
            pidCtrl.setRampRate(robotInfo.turnMaxPidRampRate);
            pidCtrl.setAbsoluteSetPoint(true);
            // AbsoluteTargetMode eliminates cumulative errors on multi-segment runs because drive base is keeping track
            // of the absolute target position.
            pidDrive.setAbsoluteTargetModeEnabled(true);
            pidDrive.setStallDetectionEnabled(robotInfo.pidStallDetectionEnabled);
            pidDrive.setSquidModeEnabled(robotInfo.enablePidDriveSquareRootPid);
        }

        if (robotInfo.usePurePursuitDrive)
        {
            purePursuitDrive = new TrcPurePursuitDrive(
                "purePursuitDrive", driveBase, robotInfo.ppdFollowingDistance,
                robotInfo.baseParams.drivePidTolerance, robotInfo.baseParams.turnPidTolerance,
                robotInfo.baseParams.xDrivePidCoeffs, robotInfo.baseParams.yDrivePidCoeffs,
                robotInfo.baseParams.turnPidCoeffs, robotInfo.baseParams.pathVelPidCoeffs);
            purePursuitDrive.setMoveOutputLimit(robotInfo.baseParams.xDrivePowerLimit);
            purePursuitDrive.setRotOutputLimit(robotInfo.baseParams.turnPowerLimit);
            purePursuitDrive.setStallDetectionEnabled(robotInfo.pidStallDetectionEnabled);
            purePursuitDrive.setSquidModeEnabled(robotInfo.enablePurePursuitDriveSquareRootPid);
            purePursuitDrive.setFastModeEnabled(robotInfo.fastModeEnabled);
            purePursuitDrive.setMotionProfileParameters(
                robotInfo.baseParams.profiledMaxDriveVelocity,
                robotInfo.baseParams.profiledMaxDriveAcceleration,
                robotInfo.baseParams.profiledMaxDriveDeceleration);
        }

        if (robotInfo.odometryCreator != null)
        {
            driveBase.setDriveBaseOdometry(robotInfo.odometryCreator.apply(this));
        }

        // if (robotInfo.xTippingPidCoeffs != null && robotInfo.yTippingPidCoeffs)
        // {
        //     driveBase.enableAntiTipping(
        //         robotInfo.xTippingPidCoeffs, robotInfo.xTippingPidTolerance, this::getGyroRoll,
        //         robotInfo.yTippingPidCoeffs, robotInfo.yTippingPidTolerance, this::getGyroPitch);
        // }
        // else if (robotInfo.yTippingPidCoeffs)
        // {
        //     driveBase.enableAntiTipping(
        //         robotInfo.yTippingPidCoeffs, robotInfo.yTippingPidTolerance, this::getGyroPitch);
        // }
    }   //configDriveBase

    /**
     * This method returns the gyro pitch.
     *
     * @return gyro pitch.
     */
    public double getGyroPitch()
    {
        return imu != null? imu.getXHeading().value: 0.0;
    }   //getGyroPitch

    /**
     * This method returns the gyro roll.
     *
     * @return gyro roll.
     */
    public double getGyroRoll()
    {
        return imu != null? imu.getYHeading().value: 0.0;
    }   //getGyroRoll

    /**
     * This method returns the gyro yaw.
     *
     * @return gyro yaw.
     */
    public double getGyroYaw()
    {
        return imu != null? imu.getZHeading().value: 0.0;
    }   //getGyroYaw

}   //class FrcRobotBase
