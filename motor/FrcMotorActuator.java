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

package frclib.motor;

import java.util.ArrayList;
import java.util.Arrays;

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.sensor.FrcDigitalInput;
import frclib.sensor.FrcEncoder;
import frclib.sensor.FrcEncoder.EncoderType;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.sensor.TrcDigitalInput;
import trclib.sensor.TrcEncoder;
import trclib.simulation.TrcSimEncoder;
import trclib.simulation.TrcSimLimitSwitch;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimMotor;
import trclib.simulation.TrcSimulator;

/**
 * This class creates an FRC platform specific motor with the specified parameters.
 */
public class FrcMotorActuator
{
    private static boolean revFirmwareEnabled = true;

    public enum MotorType
    {
        CanTalonFx,
        CanTalonSrx,
        CanSparkMax,
        PwmTalonFx,
        PwmTalonSrx,
        PwmSparkMax,
        PwmVictorSpx,
        CRServo
    }   //enum MotorType

    public static class MotorInfo
    {
        public String name = null;
        public MotorType motorType = null;
        public boolean inverted = false;
        public boolean voltageCompEnabled = false;
        public boolean brakeModeEnabled = false;
        public int motorId = -1;
        public String canBusName = null;
        public SparkMaxMotorParams sparkMaxParams = null;

        public MotorInfo(
            String name, MotorType motorType, boolean inverted, boolean voltageCompEnabled, boolean brakeModeEnabled,
            int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams)
        {
            this.name = name;
            this.motorType = motorType;
            this.inverted = inverted;
            this.voltageCompEnabled = voltageCompEnabled;
            this.brakeModeEnabled = brakeModeEnabled;
            this.motorId = motorId;
            this.canBusName = canBusName;
            this.sparkMaxParams = sparkMaxParams;
        }   //MotorInfo

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @Override
        public String toString()
        {
            return "name=" + name +
                   ", type=" + motorType +
                   ", inverted=" + inverted +
                   ", voltageComp=" + voltageCompEnabled +
                   ", brakeMode=" + brakeModeEnabled +
                   ", motorId=" + motorId +
                   ", canBus=" + canBusName +
                   ", sparkMaxParams=" + sparkMaxParams;
        }   //toString
    }   //class MotorInfo

    /**
     * This class contains all the parameters for creating the motor.
     */
    public static class Params
    {
        public MotorInfo primaryMotor = null;
        public ArrayList<MotorInfo> followerMotors = null;

        public String lowerLimitSwitchName = null;
        public int lowerLimitSwitchChannel = -1;
        public boolean lowerLimitSwitchInverted = false;

        public String upperLimitSwitchName = null;
        public int upperLimitSwitchChannel = -1;
        public boolean upperLimitSwitchInverted = false;

        public TrcEncoder externalEncoder = null;
        public String externalEncoderName = null;
        public EncoderType externalEncoderType = null;
        public boolean externalEncoderInverted = false;
        public int externalEncoderChannel = -1;
        public String externalEncoderCanBusName = null;
        public boolean externalEncoderWrapped = true;

        public boolean useMotorAbsoluteEncoder = false;
        public boolean motorAbsoluteEncoderInverted = false;
        public double motorAbsoluteEncoderZeroOffset = 0.0;
        // True if the absolute encoder is only read once, to sync the motor's own encoder to it.
        public boolean motorAbsoluteEncoderSyncOnly = false;
        public double motorAbsoluteEncoderScale = 1.0;
        public double motorAbsoluteEncoderOffset = 0.0;

        public double positionScale = 1.0;
        public double positionOffset = 0.0;
        public double positionZeroOffset = 0.0;

        public double[] positionPresets = null;
        public double positionPresetTolerance = 0.0;

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @Override
        public String toString()
        {
            return "primaryMotor=(" + primaryMotor +
                   ")\nfollowerMotors=" + followerMotors +
                   "\nlowerLimitName=" + lowerLimitSwitchName +
                   ",lowerLimitChannel=" + lowerLimitSwitchChannel +
                   ",lowerLimitInverted=" + lowerLimitSwitchInverted +
                   "\nupperLimitName=" + upperLimitSwitchName +
                   ",upperLimitChannel=" + upperLimitSwitchChannel +
                   ",upperLimitInverted=" + upperLimitSwitchInverted +
                   "\nencoderName=" + externalEncoderName +
                   ",encoderType=" + externalEncoderType +
                   ",encoderInverted=" + externalEncoderInverted +
                   ",encoderChannel=" + externalEncoderChannel +
                   ",encoderCardBusName=" + externalEncoderCanBusName +
                   ",encoderWrapped=" + externalEncoderWrapped +
                   "\nuseMotorAbsEncoder=" + useMotorAbsoluteEncoder +
                   ",motorAbsEncoderInverted=" + motorAbsoluteEncoderInverted +
                   ",motorAbsEncoderZeroOffset=" + motorAbsoluteEncoderZeroOffset +
                   ",motorAbsEncoderSyncOnly=" + motorAbsoluteEncoderSyncOnly +
                   ",motorAbsEncoderScale=" + motorAbsoluteEncoderScale +
                   ",motorAbsEncoderOffset=" + motorAbsoluteEncoderOffset +
                   "\nposScale=" + positionScale +
                   ",posOffset=" + positionOffset +
                   ",posZeroOffset=" + positionZeroOffset +
                   "\nposPresets=" + Arrays.toString(positionPresets) +
                   ",posPresetTolerance=" + positionPresetTolerance;
        }   //toString

        /**
         * This method sets the parameters of the primary motor.
         *
         * @param name specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param inverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @return this object for chaining.
         */
        public Params setPrimaryMotor(
            String name, MotorType motorType, boolean inverted, boolean voltageCompEnabled, boolean brakeModeEnabled,
            int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams)
        {
            if (motorId == -1)
            {
                throw new IllegalArgumentException("Must provide a valid primary motor ID.");
            }

            if (primaryMotor != null)
            {
                throw new IllegalStateException("Primary motor is already set.");
            }

            primaryMotor = new MotorInfo(
                name, motorType, inverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName, sparkMaxParams);
            return this;
        }   //setPrimaryMotor

        /**
         * This method sets the parameters of the follower motor.
         *
         * @param name specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param inverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @return this object for chaining.
         */
        public Params addFollowerMotor(
            String name, MotorType motorType, boolean inverted, boolean voltageCompEnabled, boolean brakeModeEnabled,
            int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams)
        {
            if (primaryMotor == null)
            {
                throw new IllegalStateException("Must set the primary motor first.");
            }

            if (followerMotors == null)
            {
                followerMotors = new ArrayList<>();
            }

            followerMotors.add(
                new MotorInfo(
                    name, motorType, inverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                    sparkMaxParams));
            return this;
        }   //addFollowerMotor

        /**
         * This method sets the lower limit switch parameters.
         *
         * @param name specifies the name of the limit switch.
         * @param channel specifies the digital input channel if there is a lower limit switch, -1 otherwise.
         * @param inverted specifies true if the limit switch is normally open, false if normally close.
         * @return this object for chaining.
         */
        public Params setLowerLimitSwitch(String name, int channel, boolean inverted)
        {
            this.lowerLimitSwitchName = name;
            this.lowerLimitSwitchChannel = channel;
            this.lowerLimitSwitchInverted = inverted;
            return this;
        }   //setLowerLimitSwitch

        /**
         * This method sets the upper limit switch parameters.
         *
         * @param name specifies the name of the limit switch.
         * @param channel specifies the digital input channel if there is a lower limit switch, -1 otherwise.
         * @param inverted specifies true if the limit switch is normally open, false if normally close.
         * @return this object for chaining.
         */
        public Params setUpperLimitSwitch(String name, int channel, boolean inverted)
        {
            this.upperLimitSwitchName = name;
            this.upperLimitSwitchChannel = channel;
            this.upperLimitSwitchInverted = inverted;
            return this;
        }   //setUpperLimitSwitch

        /**
         * This method sets the external encoder. It keeps the direction the encoder is set to.
         *
         * @param encoder specifies the external encoder.
         * @return this object for chaining.
         */
        public Params setExternalEncoder(TrcEncoder encoder)
        {
            if (this.externalEncoderName != null)
            {
                throw new IllegalStateException("Can only specify encoder or encode name but not both.");
            }
            this.externalEncoder = encoder;
            this.externalEncoderInverted = encoder.isInverted();
            return this;
        }   //setExternalEncoder

        /**
         * This method sets the external encoder parameters.
         *
         * @param name specifies the name of the encoder.
         * @param type specifies the encoder type.
         * @param inverted specifies true if the encoder is inverted, false otherwise.
         * @param channel specifies channel/ID if there is an external encoder, -1 otherwise.
         * @param canBusName specifies the CAN Bus name the encoder is connected to, set to null for default.
         * @param wrapped specifies true to count the turns of an analog encoder on a mechanism that turns it more
         *        than once, false if the position within one turn is enough. Not used by the CAN encoders.
         * @return this object for chaining.
         */
        public Params setExternalEncoder(
            String name, EncoderType type, boolean inverted, int channel, String canBusName, boolean wrapped)
        {
            if (this.externalEncoder != null)
            {
                throw new IllegalStateException("Can only specify encoder or encode name but not both.");
            }
            this.externalEncoderName = name;
            this.externalEncoderType = type;
            this.externalEncoderInverted = inverted;
            this.externalEncoderChannel = channel;
            this.externalEncoderCanBusName = canBusName;
            this.externalEncoderWrapped = wrapped;
            return this;
        }   //setExternalEncoder

        /**
         * This method sets the external encoder parameters.
         *
         * @param name specifies the name of the encoder.
         * @param type specifies the encoder type.
         * @param inverted specifies true if the encoder is inverted, false otherwise.
         * @param channel specifies channel/ID if there is an external encoder, -1 otherwise.
         * @return this object for chaining.
         */
        public Params setExternalEncoder(String name,  EncoderType type, boolean inverted,int channel)
        {
            return setExternalEncoder(name, type, inverted, channel, null, true);
        }   //setExternalEncoder

        /**
         * This method makes the motor controller use the absolute encoder that is wired to its data port as its
         * position sensor, also for its own PID control. Use setPositionScaleAndOffset to scale it. For an encoder
         * that isn't wired to the motor controller, use setExternalEncoder. The motor controllers that support it:
         * <ul>
         *   <li>SPARK MAX: the position is in rotations and wraps around from 1 to 0.</li>
         *   <li>Talon SRX with a CTRE Mag Encoder: the position is in units of 1/4096 rotation. It starts between 0
         *       and 1 rotation and doesn't wrap around.</li>
         * </ul>
         * The reading jumps between 0 and 1 rotation at the zero offset, so the zero offset must be outside of the
         * range of travel. Use the offset of setPositionScaleAndOffset to have the zero position somewhere else.
         *
         * @param inverted specifies true to invert the direction of the encoder. It doesn't depend on the direction of
         *        the motor. The position must increase when the motor has positive power.
         * @param zeroOffset specifies the reading of the encoder at the zero position in rotations (0.0 to less than
         *        1.0), without zero offset and not inverted. It is 0.0 if the encoder has its own zero calibration.
         * @return this object for chaining.
         */
        public Params setMotorAbsoluteEncoder(boolean inverted, double zeroOffset)
        {
            useMotorAbsoluteEncoder = true;
            motorAbsoluteEncoderInverted = inverted;
            motorAbsoluteEncoderZeroOffset = zeroOffset;
            return this;
        }   //setMotorAbsoluteEncoder

        /**
         * This method syncs the motor's own encoder once, when the motor is created, to the absolute encoder that is
         * wired to the data port of the motor controller. After that, only the motor's own encoder is used, also for
         * the PID control of the motor controller. It has a finer resolution because it turns faster than the
         * mechanism, and it doesn't wrap around. But the position becomes wrong if the gears skip.
         * setPositionScaleAndOffset is for the motor's own encoder.
         * <p>
         * Only the SPARK MAX supports it. For a Talon SRX, setMotorAbsoluteEncoder already does something similar with
         * the two outputs of the CTRE Mag Encoder. The zero offset must be outside of the range of travel, see
         * setMotorAbsoluteEncoder.
         *
         * @param inverted specifies true to invert the direction of the absolute encoder.
         * @param zeroOffset specifies the reading of the absolute encoder at the zero position in rotations (0.0 to
         *        less than 1.0), without zero offset and not inverted.
         * @param scale specifies the scale of the absolute encoder: scaled position units per rotation.
         * @param offset specifies the scaled position where the absolute encoder reads 0.
         * @return this object for chaining.
         */
        public Params setMotorAbsoluteEncoderSync(boolean inverted, double zeroOffset, double scale, double offset)
        {
            setMotorAbsoluteEncoder(inverted, zeroOffset);
            motorAbsoluteEncoderSyncOnly = true;
            motorAbsoluteEncoderScale = scale;
            motorAbsoluteEncoderOffset = offset;
            return this;
        }   //setMotorAbsoluteEncoderSync

        /**
         * This method sets the position sensor scale factor and offset.
         *
         * @param scale specifies scale factor to multiply the position sensor reading.
         * @param offset specifies offset added to the scaled sensor reading.
         * @param zeroOffset specifies the zero offset for absolute encoder.
         * @return this object for chaining.
         */
        public Params setPositionScaleAndOffset(double scale, double offset, double zeroOffset)
        {
            positionScale = scale;
            positionOffset = offset;
            positionZeroOffset = zeroOffset;
            return this;
        }   //setPositionScaleAndOffset

        /**
         * This method sets the position sensor scale factor and offset.
         *
         * @param scale specifies scale factor to multiply the position sensor reading.
         * @param offset specifies offset added to the scaled sensor reading.
         * @return this object for chaining.
         */
        public Params setPositionScaleAndOffset(double scale, double offset)
        {
            return setPositionScaleAndOffset(scale, offset, 0.0);
        }   //setPositionScaleAndOffset

        /**
         * This method sets an array of preset positions.
         *
         * @param tolerance specifies the preset tolerance.
         * @param posPresets specifies an array of preset positions in scaled unit.
         * @return this object for chaining.
         */
        public Params setPositionPresets(double tolerance, double... posPresets)
        {
            positionPresets = posPresets;
            positionPresetTolerance = tolerance;
            return this;
        }   //setPositionPresets

    }   //class Params

    private final TrcMotor motor;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param params specifies the motor parameters.
     */
    public FrcMotorActuator(Params params)
    {
        TrcDigitalInput lowerLimitSwitch =
            params.lowerLimitSwitchChannel != -1?
                createLimitSwitch(
                    params, params.lowerLimitSwitchName, params.lowerLimitSwitchChannel, false,
                    params.lowerLimitSwitchInverted): null;
        TrcDigitalInput upperLimitSwitch =
            params.upperLimitSwitchChannel != -1?
                createLimitSwitch(
                    params, params.upperLimitSwitchName, params.upperLimitSwitchChannel, true,
                    params.upperLimitSwitchInverted): null;
        TrcEncoder encoder =
            params.externalEncoderChannel == -1?
                params.externalEncoder:
                createExternalEncoder(params);

        TrcMotor.ExternalSensors sensors = null;
        if (lowerLimitSwitch != null || upperLimitSwitch != null || encoder != null)
        {
            sensors = new TrcMotor.ExternalSensors();

            if (lowerLimitSwitch != null)
            {
                sensors.setLowerLimitSwitch(lowerLimitSwitch, params.lowerLimitSwitchInverted);
            }

            if (upperLimitSwitch != null)
            {
                sensors.setUpperLimitSwitch(upperLimitSwitch, params.upperLimitSwitchInverted);
            }

            if (encoder != null)
            {
                sensors.setEncoder(encoder, params.externalEncoderInverted);
            }
        }

        motor = createMotor(params.primaryMotor, sensors);
        if (params.useMotorAbsoluteEncoder && !params.motorAbsoluteEncoderSyncOnly)
        {
            enableMotorAbsoluteEncoder(params);
        }

        if (params.followerMotors != null)
        {
            for (MotorInfo motorInfo: params.followerMotors)
            {
                TrcMotor followerMotor = createMotor(motorInfo, null);
                // If motor natively supports following, it will override the follow method.
                followerMotor.follow(motor, params.primaryMotor.inverted != motorInfo.inverted);
            }
        }

        motor.setPositionSensorScaleAndOffset(params.positionScale, params.positionOffset, params.positionZeroOffset);
        if (params.motorAbsoluteEncoderSyncOnly)
        {
            syncToMotorAbsoluteEncoder(params);
        }

        if (params.positionPresets != null)
        {
            motor.setPresets(false, params.positionPresetTolerance, params.positionPresets);
        }
    }   //FrcMotorActuator

    /**
     * This method returns the created primary motor.
     *
     * @return primary motor.
     */
    public TrcMotor getMotor()
    {
        return motor;
    }   //getMotor

    /**
     * This method creates a limit switch. A simulated one is pressed when the mechanism is at its hard stop.
     *
     * @param params specifies the motor parameters.
     * @param name specifies the instance name of the limit switch.
     * @param channel specifies the digital input channel.
     * @param upperLimit specifies true for the upper limit switch, false for the lower one.
     * @param inverted specifies true if the limit switch is inverted, false otherwise.
     * @return created limit switch.
     */
    private TrcDigitalInput createLimitSwitch(
        Params params, String name, int channel, boolean upperLimit, boolean inverted)
    {
        TrcSimMechanism mechanism =
            TrcSimulator.isHardwareSimulated()? TrcSimulator.getMechanism(params.primaryMotor.name): null;

        return mechanism != null?
            new TrcSimLimitSwitch(name, mechanism, upperLimit, inverted): new FrcDigitalInput(name, channel);
    }   //createLimitSwitch

    /**
     * This method creates the external encoder. A simulated one reads the position of the mechanism, which must have
     * the unit of the scaled position.
     *
     * @param params specifies the motor parameters.
     * @return created encoder.
     */
    private TrcEncoder createExternalEncoder(Params params)
    {
        TrcSimMechanism mechanism =
            TrcSimulator.isHardwareSimulated()? TrcSimulator.getMechanism(params.primaryMotor.name): null;

        return mechanism != null?
            new TrcSimEncoder(
                params.externalEncoderName, mechanism, params.positionScale,
                params.positionZeroOffset - params.positionOffset/params.positionScale):
            FrcEncoder.createEncoder(
                params.externalEncoderName, params.externalEncoderType, params.externalEncoderInverted,
                params.externalEncoderChannel, params.externalEncoderCanBusName, params.externalEncoderWrapped);
    }   //createExternalEncoder

    /**
     * This method makes the motor controller use the absolute encoder wired to it. A simulated one reads the position
     * of the mechanism, which must have the unit of the scaled position.
     *
     * @param params specifies the motor parameters.
     */
    private void enableMotorAbsoluteEncoder(Params params)
    {
        MotorType motorType = params.primaryMotor.motorType;

        if (motorType != MotorType.CanSparkMax && motorType != MotorType.CanTalonSrx)
        {
            throw new IllegalArgumentException(
                params.primaryMotor.name + ": " + motorType + " can't use an absolute encoder wired to it.");
        }

        if (motor instanceof FrcCANSparkMax && !TrcSimulator.isHardwareSimulated())
        {
            ((FrcCANSparkMax) motor).enableAbsoluteEncoder(
                params.motorAbsoluteEncoderInverted, params.motorAbsoluteEncoderZeroOffset);
        }
        else if (motor instanceof FrcCANTalonSRX)
        {
            ((FrcCANTalonSRX) motor).enableAbsoluteEncoder(
                params.motorAbsoluteEncoderInverted, params.motorAbsoluteEncoderZeroOffset);
        }
        else
        {
            TrcSimMechanism mechanism = TrcSimulator.getMechanism(params.primaryMotor.name);

            if (mechanism != null)
            {
                motor.resetMotorPosition(
                    (mechanism.getPosition() - params.positionOffset)/params.positionScale +
                    params.positionZeroOffset);
            }
        }
    }   //enableMotorAbsoluteEncoder

    /**
     * This method syncs the motor's own encoder to the absolute encoder wired to the motor controller. A simulated one
     * reads the position of the mechanism, which must have the unit of the scaled position.
     *
     * @param params specifies the motor parameters.
     */
    private void syncToMotorAbsoluteEncoder(Params params)
    {
        Double absPosition = null;

        if (params.primaryMotor.motorType != MotorType.CanSparkMax)
        {
            throw new IllegalArgumentException(
                params.primaryMotor.name + ": " + params.primaryMotor.motorType +
                " can't sync its encoder to an absolute encoder wired to it.");
        }

        if (motor instanceof FrcCANSparkMax && !TrcSimulator.isHardwareSimulated())
        {
            Double reading = ((FrcCANSparkMax) motor).readAbsoluteEncoder(
                params.motorAbsoluteEncoderInverted, params.motorAbsoluteEncoderZeroOffset);

            if (reading != null)
            {
                absPosition = reading*params.motorAbsoluteEncoderScale + params.motorAbsoluteEncoderOffset;
            }
        }
        else
        {
            TrcSimMechanism mechanism = TrcSimulator.getMechanism(params.primaryMotor.name);

            absPosition = mechanism != null? mechanism.getPosition(): 0.0;
        }

        if (absPosition != null)
        {
            motor.resetScaledPosition(absPosition);
            motor.tracer.traceInfo(
                params.primaryMotor.name, "Synced to the absolute encoder: absPos=%f, motorPos=%f",
                absPosition, motor.getPosition());
        }
        else
        {
            motor.tracer.traceErr(
                params.primaryMotor.name, "Not synced to the absolute encoder, the position is wrong.");
        }
    }   //syncToMotorAbsoluteEncoder

    /**
     * This method creates a motor with the specified parameters and initializes it. A CAN motor controller is reset
     * to factory default first, so that a motor taken from another robot starts in a known state. This erases any
     * setting made outside the code (e.g. with Phoenix Tuner X or the REV Hardware Client): every setting the robot
     * needs must be set by code (e.g. absolute encoder zero offsets in code parameters, as the swerve steer zero
     * calibration does). In simulation, it creates a simulated motor whatever the motor type is (see TrcSimulator).
     *
     * @param motorInfo specifies the motor info.
     * @param sensors specifies external sensors, can be null if none.
     * @return created motor.
     */
    public TrcMotor createMotor(MotorInfo motorInfo, TrcMotor.ExternalSensors sensors)
    {
        TrcMotor motor =
            TrcSimulator.isHardwareSimulated()?
                createSimMotor(motorInfo, sensors): createRealMotor(motorInfo, sensors);

        if (motor != null)
        {
            // Perform motor configurations here.
            // Most of the configurations are supported by all motors, but some may not and may throw
            // UnsupportedOperationException. For those configurations, we will put them in a try-catch
            // block and ignore the exception.
            motor.setMotorInverted(motorInfo.inverted);

            if (motorInfo.voltageCompEnabled)
            {
                motor.setVoltageCompensationEnabled(TrcUtil.BATTERY_NOMINAL_VOLTAGE);
            }

            try
            {
                motor.setBrakeModeEnabled(motorInfo.brakeModeEnabled);
            }
            catch (UnsupportedOperationException e)
            {
            }
        }

        return motor;
    }   //createMotor

    /**
     * This method chooses how a SPARK MAX is simulated from now on. The firmware of REV is exact but takes about 16
     * microseconds for each motor in every millisecond, so turn it off for many fast runs.
     *
     * @param enabled specifies true to use the simulated firmware of REV (default), false to use TrcSimMotor.
     */
    public static void setRevFirmwareEnabled(boolean enabled)
    {
        revFirmwareEnabled = enabled;
    }   //setRevFirmwareEnabled

    /**
     * This method creates a simulated motor that moves the mechanism added for it (see TrcSimulator.addMechanism). A
     * SPARK MAX on the CAN bus has the simulated firmware of REV (see setRevFirmwareEnabled), all others are a
     * TrcSimMotor.
     *
     * @param motorInfo specifies the motor info.
     * @param sensors specifies external sensors, can be null if none.
     * @return created motor.
     */
    private TrcMotor createSimMotor(MotorInfo motorInfo, TrcMotor.ExternalSensors sensors)
    {
        TrcSimMechanism mechanism = TrcSimulator.getMechanism(motorInfo.name);

        if (motorInfo.motorType == MotorType.CanSparkMax && revFirmwareEnabled)
        {
            TrcMotor sparkMax = new FrcSimSparkMax(
                motorInfo.name, motorInfo.motorId, motorInfo.canBusName,
                motorInfo.sparkMaxParams != null && motorInfo.sparkMaxParams.brushless, mechanism, sensors);
            sparkMax.resetFactoryDefault();
            return sparkMax;
        }

        TrcSimMotor motor = new TrcSimMotor(motorInfo.name, mechanism, sensors);
        // The gains of a TalonFX have other output units than the ones of a SPARK MAX.
        motor.setPidOutputInVolts(motorInfo.motorType == MotorType.CanTalonFx);

        return motor;
    }   //createSimMotor

    /**
     * This method creates a real motor.
     *
     * @param motorInfo specifies the motor info.
     * @param sensors specifies external sensors, can be null if none.
     * @return created motor, null if the motor type is unknown.
     */
    private TrcMotor createRealMotor(MotorInfo motorInfo, TrcMotor.ExternalSensors sensors)
    {
        TrcMotor motor;

        switch (motorInfo.motorType)
        {
            case CanTalonFx:
                motor = new FrcCANTalonFX(motorInfo.name, motorInfo.motorId, motorInfo.canBusName, sensors);
                motor.resetFactoryDefault();
                break;

            case CanTalonSrx:
                motor = new FrcCANTalonSRX(motorInfo.name, motorInfo.motorId, motorInfo.canBusName, sensors);
                motor.resetFactoryDefault();
                break;

            case CanSparkMax:
                motor = new FrcCANSparkMax(
                    motorInfo.name, motorInfo.motorId, motorInfo.canBusName,
                    motorInfo.sparkMaxParams != null && motorInfo.sparkMaxParams.brushless,
                    sensors);
                motor.resetFactoryDefault();
                break;

            case PwmTalonFx:
                motor = new FrcPWMTalonFX(motorInfo.name, motorInfo.motorId, sensors);
                break;

            case PwmTalonSrx:
                motor = new FrcPWMTalonSRX(motorInfo.name, motorInfo.motorId, sensors);
                break;

            case PwmSparkMax:
                motor = new FrcPWMSparkMax(motorInfo.name, motorInfo.motorId, sensors);
                break;

            case PwmVictorSpx:
                motor = new FrcPWMVictorSPX(motorInfo.name, motorInfo.motorId, sensors);
                break;

            case CRServo:
                motor = new FrcCRServo(motorInfo.name, motorInfo.motorId, sensors);
                break;

            default:
                motor = null;
                break;
        }

        return motor;
    }   //createRealMotor

}   //class FrcMotorActuator
