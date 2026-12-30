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

import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcCANTalonFX;
import frclib.motor.FrcMotorActuator;
import frclib.sensor.FrcCANCoder;
import frclib.sensor.FrcEncoder;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.drivebase.TrcSwerveDrive;
import trclib.drivebase.TrcSwerveModule;
import trclib.drivebase.TrcSwerveSteerCalibration;
import trclib.drivebase.TrcWheelOdometry;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.sensor.TrcEncoder;
import trclib.simulation.TrcSimEncoder;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimSwerveDrive;
import trclib.simulation.TrcSimulator;

/**
 * This class creates the FrcSwerve drive base subsystem that consists of wheel motors and related objects for
 * driving a swerve robot.
 */
public class FrcSwerveBase extends FrcRobotBase
{
    public enum SteerEncoderMode
    {
        SyncToMotorEncoder,
        ExternalEncoder,
        CtreFusedCanCoder,
        CtreSyncCanCoder
    }   //enum SteerEncoderMode

    /**
     * This class contains Swerve Robot Info.
     */
    public static class SwerveInfo extends RobotInfo
    {
        // Steer Encoder parameters.
        public FrcEncoder.EncoderType steerEncoderType = null;
        public String[] steerEncoderNames = null;
        public int[] steerEncoderIds = null;
        public boolean[] steerEncoderInverted = null;
        public String steerEncoderCanBusName = null;
        public double steerEncoderScale = 1.0;
        public double[] steerEncoderZeros = null;
        public SteerEncoderMode steerEncoderMode = null;
        public String steerZerosFilePath = null;
        // Steer Motor parameters.
        public FrcMotorActuator.MotorType steerMotorType = null;
        public String steerMotorCanBusName = null;
        public SparkMaxMotorParams steerMotorSparkMaxParams = null;
        public String[] steerMotorNames = null;
        public int[] steerMotorIds = null;
        public boolean[] steerMotorInverted = null;
        public double steerGearRatio = 1.0;
        public double steerMotorPosScale = 1.0;
        // Robot turn velocity at full turn power in degrees per second.
        public double maxTurnVelocity = 0.0;
        // Swerve Parameters.
        public TrcSwerveDrive.SwerveParams swerveParams = null;
        // Swerve Module parameters.
        public String[] swerveModuleNames = null;

        /**
         * This method sets steer encoder info.
         *
         * @param type specifies the Steer Encoder type.
         * @param canBusName specifies the CAN Bus name the encoder is connected to, set to null for default.
         * @param names specifies an array of encoder names.
         * @param ids specifies an array encoder IDs (CAN ID for CAN encoders and ChannelNum for Analog encoders).
         * @param inverted specifies an array indicating the steer encoders are inverted.
         * @param encoderScale specifies the encoder scale.
         * @param zeroOffsets specifies the zero offset of each encoder in raw encoder units, used when the zero
         *        offset file doesn't exist.
         * @param steerEncoderMode specifies the steer encoder mode.
         * @param zeroOffsetFilePath specifies the zero offset file path to read/write zero offset data (written by
         *        the steer zero calibration, read at startup if it exists), null if none.
         * @return this object for chaining.
         */
        public SwerveInfo setSteerEncoderInfo(
            FrcEncoder.EncoderType type, String canBusName, String[] names, int[] ids, boolean[] inverted,
            double encoderScale, double[] zeroOffsets, SteerEncoderMode steerEncoderMode, String zeroOffsetFilePath)
        {
            this.steerEncoderType = type;
            this.steerEncoderCanBusName = canBusName;
            this.steerEncoderNames = names;
            this.steerEncoderIds = ids;
            this.steerEncoderInverted = inverted;
            this.steerEncoderScale = encoderScale;
            this.steerEncoderZeros = zeroOffsets;
            this.steerEncoderMode = steerEncoderMode;
            this.steerZerosFilePath = zeroOffsetFilePath;
            return this;
        }   //setSteerEncoderInfo

        /**
         * This method sets the steer motor info.
         *
         * @param type specifies the steer motor type.
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameter for SparkMax motors, can be null if motor is not SparkMax.
         * @param names specifies the steer motor names.
         * @param ids specifies an array motor IDs (CAN ID for CAN motors and PWM channel for PWM motors).
         * @param motorInverted specifies whether the steer motors are inverted.
         * @return this object for chaining.
         */
        public SwerveInfo setSteerMotorInfo(
            FrcMotorActuator.MotorType type, String canBusName, SparkMaxMotorParams sparkMaxParams,
            String[] names, int[] ids, boolean[] motorInverted)
        {
            this.steerMotorType = type;
            this.steerMotorCanBusName = canBusName;
            this.steerMotorSparkMaxParams = sparkMaxParams;
            this.steerMotorNames = names;
            this.steerMotorIds = ids;
            this.steerMotorInverted = motorInverted;
            return this;
        }   //setSteerMotorInfo

        /**
         * This method sets the steer position scale.
         *
         * @param steerGearRatio specifies the steer gear ratio.
         * @param steerMotorPosScale specifies the steer motor position scale in degrees per encoder unit.
         * @return this object for chaining.
         */
        public SwerveInfo setSteerPosScale(double steerGearRatio, double steerMotorPosScale)
        {
            this.steerGearRatio = steerGearRatio;
            this.steerMotorPosScale = steerMotorPosScale;
            return this;
        }   //setSteerPosScale

        /**
         * This method sets the Swerve specific parameters.
         *
         * @param swerveParams specifies the swerve tune parameters.
         * @return this object for chaining.
         */
        public SwerveInfo setSwerveParams(TrcSwerveDrive.SwerveParams swerveParams)
        {
            this.swerveParams = swerveParams;
            return this;
        }   //setSwerveParams

        /**
         * This method sets the robot turn velocity at full turn power. The max drive velocity is the max wheel velocity
         * (see TrcDriveBase.BaseParams.setMaxWheelVelocity).
         *
         * @param maxTurnVelocity specifies the robot max turn velocity in degrees per second.
         * @return this object for chaining.
         */
        public SwerveInfo setMaxTurnVelocity(double maxTurnVelocity)
        {
            this.maxTurnVelocity = maxTurnVelocity;
            return this;
        }   //setMaxTurnVelocity

        /**
         * This method sets the swerve module names.
         *
         * @param moduleNames specifies swerve module names.
         * @return this object for chaining.
         */
        public SwerveInfo setSwerveModuleNames(String... moduleNames)
        {
            this.swerveModuleNames = moduleNames;
            return this;
        }   //setSwerveModuleNames

    }   //class SwerveInfo

    private static final String moduleName = FrcSwerveBase.class.getSimpleName();
    // Typical inertia of the steering of a wheel in kg*m^2 and the motor voltage it takes to turn it, for simulation.
    private static final double SIM_STEER_INERTIA = 0.02;
    private static final double SIM_STEER_FRICTION = 0.2;

    public final TrcDbgTrace tracer;
    public final SwerveInfo swerveInfo;
    public final TrcEncoder[] steerEncoders;
    public final TrcMotor[] steerMotors;
    public final TrcSwerveModule[] swerveModules;
    public final TrcSwerveSteerCalibration steerCalibration;

    // True if the steer zeros are applied in the steer encoders themselves (CANcoder magnet offset in the CTRE
    // modes): their raw readings then already have the zeros taken out.
    private final boolean steerZerosInEncoders;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param swerveInfo specifies the Swerve Robot Info.
     */
    public FrcSwerveBase(SwerveInfo swerveInfo)
    {
        super(swerveInfo);
        this.tracer = new TrcDbgTrace();
        this.swerveInfo = swerveInfo;
        // The parent class FrcRobotDrive is creating all the drive motors with generic parameters (e.g. Brake mode
        // on with VoltageComp).
        steerCalibration = new TrcSwerveSteerCalibration(
            swerveInfo.steerEncoderNames, swerveInfo.steerEncoderZeros, swerveInfo.steerZerosFilePath,
            this::readSteerEncoder, this::applySteerZero);
        steerZerosInEncoders =
            swerveInfo.steerEncoderMode == SteerEncoderMode.CtreFusedCanCoder ||
            swerveInfo.steerEncoderMode == SteerEncoderMode.CtreSyncCanCoder;
        if (TrcSimulator.isHardwareSimulated())
        {
            addSimSteerMechanisms();
        }
        steerEncoders = createSteerEncoders();
        steerMotors = createSteerMotors();
        if (steerZerosInEncoders && !TrcSimulator.isHardwareSimulated())
        {
            configureCtreSteerFeedback();
        }
        swerveModules = createSwerveModules();
        TrcSwerveDrive driveBase = new TrcSwerveDrive(
            swerveInfo.baseParams.wheelBaseWidth, swerveInfo.baseParams.wheelBaseLength,
            swerveInfo.baseParams.maxWheelVelocity, swerveInfo.maxTurnVelocity,
            swerveModules[MotorIndex.FrontLeft.value], swerveModules[MotorIndex.FrontRight.value],
            swerveModules[MotorIndex.BackLeft.value], swerveModules[MotorIndex.BackRight.value]);
        if (TrcSimulator.isHardwareSimulated() && swerveInfo.driveMotorPosScale != null)
        {
            createSimDriveBase();
        }
        super.configDriveBase(driveBase);
    }   //FrcSwerveBase

    /**
     * This method adds the steering of each wheel to the simulation. All wheels point forward at the start.
     */
    private void addSimSteerMechanisms()
    {
        // Turns of the steer motor's position sensor per turn of the wheel. It is 1.0 if the sensor is on the wheel
        // (e.g. CtreFusedCanCoder), the gears are then between the motor and the sensor.
        double sensorRatio = 360.0/swerveInfo.steerMotorPosScale;

        for (String motorName: swerveInfo.steerMotorNames)
        {
            TrcSimulator.addMechanism(
                motorName,
                TrcSimMechanism.createRotary(
                    swerveInfo.simMotor.withReduction(swerveInfo.steerGearRatio/sensorRatio), sensorRatio,
                    SIM_STEER_INERTIA, null, null)
                .setFriction(SIM_STEER_FRICTION));
        }
    }   //addSimSteerMechanisms

    /**
     * This method creates the simulated drive base that moves the robot when its wheels turn.
     */
    private void createSimDriveBase()
    {
        TrcSimMechanism[] driveMechanisms = new TrcSimMechanism[driveMotors.length];
        TrcSimMechanism[] steerMechanisms = new TrcSimMechanism[steerMotors.length];

        for (int i = 0; i < driveMechanisms.length; i++)
        {
            driveMechanisms[i] = TrcSimulator.getMechanism(swerveInfo.driveMotorNames[i]);
            steerMechanisms[i] = TrcSimulator.getMechanism(swerveInfo.steerMotorNames[i]);
        }

        TrcSimulator.setDriveBase(
            new TrcSimSwerveDrive(
                driveMechanisms, steerMechanisms,
                TrcWheelOdometry.getWheelLocations(
                    swerveInfo.baseParams.wheelBaseWidth, swerveInfo.baseParams.wheelBaseLength)));
    }   //createSimDriveBase

    /**
     * This method creates and configures all steer encoders.
     *
     * @return an array of created steer encoders.
     */
    private TrcEncoder[] createSteerEncoders()
    {
        TrcEncoder[] encoders = new TrcEncoder[swerveInfo.steerEncoderNames.length];

        for (int i = 0; i < encoders.length; i++)
        {
            // In the CTRE modes, the zero is the CANcoder magnet offset (see configureCtreSteerFeedback).
            double zeroOffset = steerZerosInEncoders? 0.0: steerCalibration.getZero(i);

            encoders[i] =
                TrcSimulator.isHardwareSimulated()?
                    new TrcSimEncoder(
                        swerveInfo.steerEncoderNames[i], TrcSimulator.getMechanism(swerveInfo.steerMotorNames[i]),
                        zeroOffset):
                    FrcEncoder.createEncoder(
                        swerveInfo.steerEncoderNames[i], swerveInfo.steerEncoderType,
                        swerveInfo.steerEncoderInverted[i], swerveInfo.steerEncoderIds[i],
                        swerveInfo.steerEncoderCanBusName);
            encoders[i].setScaleAndOffset(swerveInfo.steerEncoderScale, 0.0, zeroOffset);
        }

        return encoders;
    }   //createSteerEncoders

    /**
     * This method creates and configures all steer motors.
     *
     * @return an array of created steer motors.
     */
    private TrcMotor[] createSteerMotors()
    {
        TrcMotor[] motors = new TrcMotor[swerveInfo.steerMotorNames.length];

        for (int i = 0; i < motors.length; i++)
        {
            FrcMotorActuator.Params motorParams= new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    swerveInfo.steerMotorNames[i], swerveInfo.steerMotorType, swerveInfo.steerMotorInverted[i],
                    true, true, swerveInfo.steerMotorIds[i], swerveInfo.steerMotorCanBusName,
                    swerveInfo.steerMotorSparkMaxParams);
            if (swerveInfo.steerEncoderMode == SteerEncoderMode.ExternalEncoder)
            {
                motorParams.setExternalEncoder(steerEncoders[i]);
            }
            motors[i] = new FrcMotorActuator(motorParams).getMotor();
            motors[i].setPositionSensorScaleAndOffset(swerveInfo.steerMotorPosScale, 0.0);
            motors[i].setPositionPidParameters(swerveInfo.swerveParams.steerMotorPidParams, null);
        }

        return motors;
    }   //createSteerMotors

    /**
     * This method configures the CTRE steer feedback (CtreFusedCanCoder or CtreSyncCanCoder mode): each CANcoder
     * gets its steer zero as its magnet offset, and its TalonFX steer motor uses it as the feedback device.
     */
    private void configureCtreSteerFeedback()
    {
        for (int i = 0; i < steerEncoders.length; i++)
        {
            if (!(steerEncoders[i] instanceof FrcCANCoder) || !(steerMotors[i] instanceof FrcCANTalonFX))
            {
                throw new IllegalArgumentException(
                    swerveInfo.steerEncoderMode + " needs CANcoder steer encoders and TalonFX steer motors.");
            }

            FrcCANCoder cancoder = (FrcCANCoder) steerEncoders[i];
            cancoder.setAbsoluteRange(false);
            cancoder.setZeroOffset(steerCalibration.getZero(i));
            ((FrcCANTalonFX) steerMotors[i]).setFeedbackDevice(
                swerveInfo.steerEncoderMode == SteerEncoderMode.CtreFusedCanCoder?
                    FeedbackSensorSourceValue.FusedCANcoder: FeedbackSensorSourceValue.SyncCANcoder,
                cancoder.getDeviceID(), swerveInfo.steerGearRatio, 1.0, true);
        }
    }   //configureCtreSteerFeedback

    /**
     * This method reads a steer encoder for the steer zero calibration: its absolute reading without any zero. In the
     * CTRE modes the CANcoder reading already has the zero in effect taken out, so it is added back.
     *
     * @param index specifies the swerve module index.
     * @return absolute reading in raw encoder units.
     */
    private double readSteerEncoder(int index)
    {
        double rawPos = steerEncoders[index].getRawPosition();
        return steerZerosInEncoders? rawPos + steerCalibration.getZero(index): rawPos;
    }   //readSteerEncoder

    /**
     * This method applies a steer zero to a steer encoder: the CANcoder magnet offset in the CTRE modes, the encoder
     * zero offset otherwise. In SyncToMotorEncoder mode the steer motors are synced to the steer encoders at startup,
     * so the new zero takes effect on the steer motor at the next startup.
     *
     * @param index specifies the swerve module index.
     * @param zero specifies the steer zero in raw encoder units.
     */
    private void applySteerZero(int index, double zero)
    {
        if (steerZerosInEncoders)
        {
            // A simulated encoder has no magnet offset, its zero is always right.
            if (steerEncoders[index] instanceof FrcCANCoder)
            {
                ((FrcCANCoder) steerEncoders[index]).setZeroOffset(zero);
            }
        }
        else
        {
            steerEncoders[index].setScaleAndOffset(swerveInfo.steerEncoderScale, 0.0, zero);
            if (swerveInfo.steerEncoderMode == SteerEncoderMode.SyncToMotorEncoder)
            {
                tracer.traceWarn(
                    moduleName, "%s: restart the robot code to sync the steer motor to the new zero.",
                    swerveInfo.steerMotorNames[index]);
            }
        }
    }   //applySteerZero

    /**
     * This method creates and configures all swerve modules.
     *
     * @return an array of created swerve modules.
     */
    private TrcSwerveModule[] createSwerveModules()
    {
        TrcSwerveModule[] modules = new TrcSwerveModule[swerveInfo.swerveModuleNames.length];

        for (int i = 0; i < modules.length; i++)
        {
            modules[i] = new TrcSwerveModule(swerveInfo.swerveModuleNames[i], driveMotors[i], steerMotors[i]);
        }

        return modules;
    }   //createSwerveModules

}   //class FrcSwerveBase
