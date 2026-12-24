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

import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.FileReader;
import java.io.PrintStream;
import java.util.Arrays;
import java.util.Scanner;

import frclib.driverio.FrcDashboard;
import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcCANTalonFX;
import frclib.motor.FrcMotorActuator;
import frclib.sensor.FrcCANCoder;
import frclib.sensor.FrcEncoder;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.drivebase.TrcDriveBase.OdometryType;
import trclib.drivebase.TrcSwerveDrive;
import trclib.drivebase.TrcSwerveModule;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.sensor.TrcEncoder;
import trclib.timer.TrcTimer;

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
        // Robot max velocities for the WPILib swerve kinematics (FrcSwerveDrive).
        public double maxDriveVelocity = 0.0;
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
         * This method sets the robot max velocities, used by the WPILib swerve kinematics to scale drive powers to
         * wheel speeds and to desaturate the wheel speeds.
         *
         * @param maxDriveVelocity specifies the robot max drive velocity in inches per second.
         * @param maxTurnVelocity specifies the robot max turn velocity in degrees per second.
         * @return this object for chaining.
         */
        public SwerveInfo setMaxVelocities(double maxDriveVelocity, double maxTurnVelocity)
        {
            this.maxDriveVelocity = maxDriveVelocity;
            this.maxTurnVelocity = maxTurnVelocity;
            return this;
        }   //setMaxVelocities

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

    public final TrcDbgTrace tracer;
    public final SwerveInfo swerveInfo;
    public final TrcEncoder[] steerEncoders;
    public final TrcMotor[] steerMotors;
    public final TrcSwerveModule[] swerveModules;
    private final FrcDashboard dashboard;

    // Steer zeros in effect, in raw encoder units: from the zero offset file if it exists, else from SwerveInfo.
    private final double[] steerZeros;
    // True if the steer zeros are applied in the steer encoders themselves (CANcoder magnet offset in the CTRE
    // modes): their raw readings then already have the zeros taken out.
    private final boolean steerZerosInEncoders;
    // Steer zero calibration: sums of the sine and cosine of each steer encoder's raw reading (as an angle), so the
    // average is a circular mean that works across the encoder's wrap point.
    private final double[] calSteerSin;
    private final double[] calSteerCos;
    private int steerZeroCalibrationCount = 0;
    // Timed steer zero calibration: the task sampling the steer encoders, and when the sampling ends (null if not
    // running).
    private TrcTaskMgr.TaskObject steerZeroCalTaskObj = null;
    private Double steerZeroCalEndTime = null;
    private String xModeOwner = null;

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
        steerZeros = readSteeringCalibrationData();
        steerZerosInEncoders =
            swerveInfo.steerEncoderMode == SteerEncoderMode.CtreFusedCanCoder ||
            swerveInfo.steerEncoderMode == SteerEncoderMode.CtreSyncCanCoder;
        steerEncoders = createSteerEncoders();
        calSteerSin = new double[steerEncoders.length];
        calSteerCos = new double[steerEncoders.length];
        steerMotors = createSteerMotors();
        if (steerZerosInEncoders)
        {
            configureCtreSteerFeedback();
        }
        swerveModules = createSwerveModules();
        FrcSwerveDrive driveBase = new FrcSwerveDrive(
            imu, swerveInfo.baseParams.wheelBaseWidth, swerveInfo.baseParams.wheelBaseLength,
            swerveInfo.maxDriveVelocity, swerveInfo.maxTurnVelocity,
            swerveModules[MotorIndex.FrontLeft.value], swerveModules[MotorIndex.FrontRight.value],
            swerveModules[MotorIndex.BackLeft.value], swerveModules[MotorIndex.BackRight.value]);
        if (swerveInfo.odometryType == OdometryType.AbsoluteOdometry && swerveInfo.absoluteOdometry == null)
        {
            // Use WpiOdometry.
            driveBase.setDriveBaseOdometry(driveBase, null, null);
        }
        super.configDriveBase(driveBase);
        this.dashboard = FrcDashboard.getInstance();
    }   //FrcSwerveBase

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
            encoders[i] = FrcEncoder.createEncoder(
                swerveInfo.steerEncoderNames[i], swerveInfo.steerEncoderType, swerveInfo.steerEncoderInverted[i],
                swerveInfo.steerEncoderIds[i], swerveInfo.steerEncoderCanBusName);
            // In the CTRE modes, the zero is the CANcoder magnet offset (see configureCtreSteerFeedback).
            encoders[i].setScaleAndOffset(swerveInfo.steerEncoderScale, 0.0, steerZerosInEncoders? 0.0: steerZeros[i]);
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
            cancoder.setZeroOffset(steerZeros[i]);
            ((FrcCANTalonFX) steerMotors[i]).setFeedbackDevice(
                swerveInfo.steerEncoderMode == SteerEncoderMode.CtreFusedCanCoder?
                    FeedbackSensorSourceValue.FusedCANcoder: FeedbackSensorSourceValue.SyncCANcoder,
                cancoder.getDeviceID(), swerveInfo.steerGearRatio, 1.0, true);
        }
    }   //configureCtreSteerFeedback

    /**
     * This method applies a steer zero to a steer encoder: the CANcoder magnet offset in the CTRE modes, the encoder
     * zero offset otherwise.
     *
     * @param index specifies the swerve module index.
     * @param zero specifies the steer zero in raw encoder units.
     */
    private void applySteerZero(int index, double zero)
    {
        if (steerZerosInEncoders)
        {
            ((FrcCANCoder) steerEncoders[index]).setZeroOffset(zero);
        }
        else
        {
            steerEncoders[index].setScaleAndOffset(swerveInfo.steerEncoderScale, 0.0, zero);
        }
        steerZeros[index] = zero;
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

    /**
     * This method set all the wheels into an X configuration so that nobody can bump us out of position. If owner
     * is specifies, it will acquire execlusive ownership of the drivebase on behalf of the specified owner. On
     * disable, it will release the ownership.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param enabled   specifies true to enable anti-defense mode, false to disable.
     */
    public void setXModeEnabled(String owner, boolean enabled)
    {
        if (enabled)
        {
            if (owner != null && !driveBase.hasOwnership(owner) && driveBase.acquireExclusiveAccess(owner))
            {
                xModeOwner = owner;
            }

            ((TrcSwerveDrive) driveBase).setXMode(owner);
        }
        else if (xModeOwner != null)
        {
            driveBase.releaseExclusiveAccess(xModeOwner);
            xModeOwner = null;
        }
    }   //setXModeEnabled

    /**
     * This method displays the steer zero calibration progress to the dashboard: the sample count, and for each steer
     * encoder its raw reading and the zero averaged so far.
     *
     * @param lineNum specifies the starting line number to display the info on the dashboard.
     * @return updated line number to the next available line on the dashboard.
     */
    public int displaySteerZeroCalibration(int lineNum)
    {
        if (steerZeroCalibrationCount > 0)
        {
            double[] zeros = getSteerZeroCalibration();

            dashboard.displayPrintf(lineNum++, "Count = %d", steerZeroCalibrationCount);
            for (int i = 0; i < steerEncoders.length; i++)
            {
                dashboard.displayPrintf(
                    lineNum++, "Encoder: %s=%.3f/%f",
                    swerveInfo.steerEncoderNames[i], steerEncoders[i].getRawPosition(), zeros[i]);
            }
        }

        return lineNum;
    }   //displaySteerZeroCalibration

    /**
     * This method clears the steer zero calibration samples.
     */
    private void startSteeringCalibration()
    {
        steerZeroCalibrationCount = 0;
        Arrays.fill(calSteerSin, 0.0);
        Arrays.fill(calSteerCos, 0.0);
    }   //startSteeringCalibration

    /**
     * This method starts a timed steer zero calibration: all wheels must be pointing straight forward. A task on the
     * main robot thread samples the steer encoders for the given time, then saves and applies the zeros (see
     * stopSteeringCalibration).
     *
     * @param sampleTime specifies how long to sample the steer encoders in seconds.
     */
    public void startSteeringCalibration(double sampleTime)
    {
        startSteeringCalibration();
        steerZeroCalEndTime = TrcTimer.getCurrentTime() + sampleTime;
        if (steerZeroCalTaskObj == null)
        {
            steerZeroCalTaskObj = TrcTaskMgr.createTask(moduleName + ".steerZeroCalTask", this::steerZeroCalTask);
        }
        steerZeroCalTaskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
    }   //startSteeringCalibration

    /**
     * This method checks if a timed steer zero calibration is running.
     *
     * @return true if a timed steer zero calibration is running, false otherwise.
     */
    public boolean isSteeringCalibrationActive()
    {
        return steerZeroCalEndTime != null;
    }   //isSteeringCalibrationActive

    /**
     * This method samples the steer encoders periodically on the main robot thread until the sample time of a timed
     * steer zero calibration is over, then saves and applies the zeros.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void steerZeroCalTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        runSteeringCalibration();
        if (TrcTimer.getCurrentTime() >= steerZeroCalEndTime)
        {
            stopSteeringCalibration();
        }
    }   //steerZeroCalTask

    /**
     * This method stops the task of a timed steer zero calibration if it is running.
     */
    private void stopSteerZeroCalTask()
    {
        if (steerZeroCalEndTime != null)
        {
            steerZeroCalTaskObj.unregisterTask();
            steerZeroCalEndTime = null;
        }
    }   //stopSteerZeroCalTask

    /**
     * This method is called periodically to sample the steer encoders for averaging the zero positions. A sample is
     * the encoder's absolute reading without any zero: in the CTRE modes the CANcoder reading already has the zero
     * in effect taken out, so it is added back.
     */
    private void runSteeringCalibration()
    {
        for (int i = 0; i < steerEncoders.length; i++)
        {
            double rawPos = steerEncoders[i].getRawPosition() + (steerZerosInEncoders? steerZeros[i]: 0.0);
            double angle = rawPos*2.0*Math.PI;

            calSteerSin[i] += Math.sin(angle);
            calSteerCos[i] += Math.cos(angle);
        }
        steerZeroCalibrationCount++;
    }   //runSteeringCalibration

    /**
     * This method returns the steer zeros averaged so far: the circular mean of each steer encoder's raw readings,
     * in raw units (0.0 to 1.0).
     * <p>
     * A plain average fails when a wheel's forward position is at the encoder's wrap point: readings jittering
     * between 0.99 and 0.01 average to 0.50, half a turn off. The circular mean treats each reading as a point on a
     * circle (the tip of a clock hand: cos and sin of the reading as an angle), averages the points, and takes the
     * angle of the average point (atan2). Points at 0.99 and 0.01 sit on either side of 12 o'clock, so their average
     * is at 12 o'clock, i.e. 0.00.
     * </p>
     *
     * @return steer zeros averaged so far, null if no sample has been taken.
     */
    public double[] getSteerZeroCalibration()
    {
        double[] zeros = null;

        if (steerZeroCalibrationCount > 0)
        {
            zeros = new double[steerEncoders.length];
            for (int i = 0; i < zeros.length; i++)
            {
                double zero = Math.atan2(calSteerSin[i], calSteerCos[i])/(2.0*Math.PI);
                zeros[i] = zero < 0.0? zero + 1.0: zero;
            }
        }

        return zeros;
    }   //getSteerZeroCalibration

    /**
     * This method stops the steer zero calibration. It saves the averaged zeros to the zero offset file, which is
     * read at the next startup, and applies them right away. In SyncToMotorEncoder mode the steer motors are synced
     * to the steer encoders at startup, so the new zeros take effect on the steer motors at the next startup.
     *
     * @return true if the zeros were saved and applied, false if no sample was taken (nothing is saved).
     */
    public boolean stopSteeringCalibration()
    {
        double[] zeros = getSteerZeroCalibration();
        boolean success = zeros != null;

        stopSteerZeroCalTask();
        steerZeroCalibrationCount = 0;
        if (success)
        {
            saveSteeringCalibrationData(zeros);
            for (int i = 0; i < zeros.length; i++)
            {
                applySteerZero(i, zeros[i]);
            }
            tracer.traceInfo(moduleName, "Steer zeros saved and applied: %s", Arrays.toString(zeros));
            if (swerveInfo.steerEncoderMode == SteerEncoderMode.SyncToMotorEncoder)
            {
                tracer.traceWarn(
                    moduleName,
                    "SyncToMotorEncoder: restart the robot code to sync the steer motors to the new zeros.");
            }
        }
        else
        {
            tracer.traceWarn(moduleName, "Steer zero calibration stopped without samples, nothing saved.");
        }

        return success;
    }   //stopSteeringCalibration

    /**
     * This method cancels the steer zero calibration without saving or applying anything.
     */
    public void cancelSteeringCalibration()
    {
        stopSteerZeroCalTask();
        steerZeroCalibrationCount = 0;
    }   //cancelSteeringCalibration

    /**
     * This method saves the calibration data to a file on the Robot Controller.
     *
     * @param zeros specifies the steering zero calibration data to be saved.
     */
    public void saveSteeringCalibrationData(double[] zeros)
    {
        try (PrintStream out = new PrintStream(new FileOutputStream(swerveInfo.steerZerosFilePath)))
        {
            for (int i = 0; i < zeros.length; i++)
            {
                out.println(swerveInfo.steerEncoderNames[i] + ": " + zeros[i]);
            }
            out.close();
            tracer.traceInfo(
                moduleName,
                "SteeringCalibrationData" + Arrays.toString(swerveInfo.steerEncoderNames) +
                "=" + Arrays.toString(zeros));
        }
        catch (FileNotFoundException e)
        {
            TrcDbgTrace.printThreadStack();
        }
    }   //saveSteeringCalibrationData

    /**
     * This method reads the steering zero calibration data from the calibration data file if it exists, otherwise it
     * returns the zeros in SwerveInfo (all 0.0 if none).
     *
     * @return steer zeros of all swerve modules in raw encoder units.
     */
    public double[] readSteeringCalibrationData()
    {
        double[] steerZeros = null;

        if (swerveInfo.steerZerosFilePath != null)
        {
            String line = null;

            try (Scanner in = new Scanner(new FileReader(swerveInfo.steerZerosFilePath)))
            {
                steerZeros = new double[swerveInfo.steerEncoderNames.length];

                for (int i = 0; i < steerZeros.length; i++)
                {
                    line = in.nextLine();
                    int colonPos = line.indexOf(':');
                    String name = colonPos == -1 ? null : line.substring(0, colonPos);

                    if (name == null || !name.equals(swerveInfo.steerEncoderNames[i]))
                    {
                        throw new RuntimeException("Invalid steer encoder name: " + line);
                    }

                    steerZeros[i] = Double.parseDouble(line.substring(colonPos + 1));
                }
                tracer.traceInfo(
                    moduleName,
                    "SteeringCalibrationData" + Arrays.toString(swerveInfo.steerEncoderNames) +
                    "=" + Arrays.toString(steerZeros));
            }
            catch (FileNotFoundException e)
            {
                tracer.traceWarn(moduleName, "Steering calibration data file not found, using built-in defaults.");
                steerZeros = null;
            }
            catch (NumberFormatException e)
            {
                throw new RuntimeException("Invalid zero position value: " + line);
            }
        }

        if (steerZeros == null)
        {
            steerZeros = swerveInfo.steerEncoderZeros != null?
                swerveInfo.steerEncoderZeros.clone(): new double[swerveInfo.steerEncoderNames.length];
        }

        return steerZeros;
    }   //readSteeringCalibrationData

}   //class FrcSwerveBase
