/*
 * Copyright (c) 2019 Titan Robotics Club (http://www.titanrobotics.com)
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

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.LimitSwitchConfig.Behavior;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.util.Signal;

import org.wpilib.driverstation.RobotState;

import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcCANBus;
import trclib.timer.TrcTimer;

/**
 * This class implements a SparkMAX motor controller by REV robototics. It extends the TrcMotor class and
 * implements the abstract methods required by TrcMotor to be compatible with the TRC library.
 * Reference manual and API doc of the motor controller can be found here:
 * http://www.revrobotics.com/sparkmax-users-manual/?mc_cid=a60a44dc08&mc_eid=1935741b98#section-2-3
 * https://codedocs.revrobotics.com/java/com/revrobotics/cansparkmax
 * https://docs.revrobotics.com/revlib/24-to-25
 */
public class FrcCANSparkMax extends TrcMotor
{
    /**
     * This class contains all the extra parameters for SparkMax motors.
     */
    public static class SparkMaxMotorParams
    {
        public boolean brushless;

        public SparkMaxMotorParams(boolean brushless)
        {
            this.brushless = brushless;
        }   //SparkMaxMotorParams

        @Override
        public String toString()
        {
            return "(brushless=" + brushless + ")";
        }   //toString

    }   //class SparkMaxMotorParams

    private static final int ABS_ENCODER_PERIOD             = 20;       //in msec
    // The absolute encoder readings sent before this time may not have its configuration yet.
    private static final long ABS_ENCODER_CONFIG_TIME       = 100;      //in msec
    private static final long ABS_ENCODER_POLL_INTERVAL     = 10;       //in msec
    private static final double ABS_ENCODER_TIMEOUT         = 0.5;      //in seconds
    private static final ClosedLoopSlot PIDSLOT_POSITION = ClosedLoopSlot.kSlot0;
    private static final ClosedLoopSlot PIDSLOT_VELOCITY = ClosedLoopSlot.kSlot1;
    private static final ClosedLoopSlot PIDSLOT_CURRENT = ClosedLoopSlot.kSlot2;
    private static final double MSEC_PER_SEC = 1000.0;
    private static final double RPM_PER_RPS = 60.0;

    public final SparkMax motor;
    private final SparkClosedLoopController pidCtrl;
    private RelativeEncoder relativeEncoder;
    private SparkAbsoluteEncoder absoluteEncoder;
    public SparkMaxConfig config;
    private boolean useMotionProfile = false;
    private Double prevPowerLimit = null;
    // Unit of the feedforward sent with a set point: volts with voltage compensation, motor power without it.
    private ArbFFUnits feedForwardUnits = ArbFFUnits.kPercentOut;

    // The number of non-success error codes reported by the device after sending a command.
    private int errorCount = 0;
    private REVLibError lastError = null;
    private double zeroOffset = 0.0;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param canId specifies the CAN ID of the device.
     * @param canBusName specifies the CAN Bus name the motor is connected to (e.g. "can_s0"), null for the default
     *        (TrcCANBus.getDefaultBusName).
     * @param brushless specifies true if the motor is brushless, false otherwise.
     * @param sensors specifies external sensors, can be null if none.
     */
    public FrcCANSparkMax(
        String instanceName, int canId, String canBusName, boolean brushless, TrcMotor.ExternalSensors sensors)
    {
        super(instanceName, sensors);
        motor = new SparkMax(
            TrcCANBus.getCANPort(canBusName), canId, brushless? MotorType.kBrushless: MotorType.kBrushed);
        pidCtrl = motor.getClosedLoopController();
        initConfig();
    }   //FrcCANSparkMax

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param canId specifies the CAN ID of the device.
     * @param brushless specifies true if the motor is brushless, false otherwise.
     */
    public FrcCANSparkMax(String instanceName, int canId, boolean brushless)
    {
        this(instanceName, canId, null, brushless, null);
    }   //FrcCANSparkMax

    /**
     * This method creates the default configuration and sets the motor's own encoder as the feedback sensor. It only
     * sets up the local state, it doesn't send anything to the motor controller.
     */
    private void initConfig()
    {
        config = new SparkMaxConfig();
        relativeEncoder = motor.getEncoder();
        absoluteEncoder = null;
        config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        // By default, the motor controller only starts sending a reading after it was asked for, so the first reading
        // would be 0.
        config.signals.primaryEncoderPositionAlwaysOn(true);
        config.signals.primaryEncoderVelocityAlwaysOn(true);
    }   //initConfig

    /**
     * This method returns the number of error responses seen from the motor after sending a command.
     *
     * @return The number of non-OK error code responses seen from the motor
     * after sending a command.
     */
    public int getErrorCount()
    {
        return errorCount;
    }   //getErrorCount

    /**
     * The method returns the last error code. If there is none, null is returned.
     *
     * @return last error code.
     */
    public REVLibError getLastError()
    {
        return lastError;
    }   //getLastError

    /**
     * This method checks for error code returned by the motor controller executing the last command. If there was
     * an error, the error count is incremented.
     *
     * @param operation specifies the operation that failed.
     * @param errorCode specifies the error code returned by the motor controller.
     */
    private REVLibError recordResponseCode(String operation, REVLibError errorCode)
    {
        lastError = errorCode;
        if (errorCode != null && !errorCode.equals(REVLibError.kOk))
        {
            errorCount++;
            tracer.traceErr(instanceName, operation + " (ErrCode=" + errorCode + ")");
        }
        return errorCode;
    }   //recordResponseCode

    /**
     * This method sends the whole configuration to the motor controller. It also saves it in the flash memory of the
     * motor controller, so the settings survive a brownout, but only while the robot is disabled: the motor controller
     * refuses to save while it is enabled. A setting changed while enabled works, but it is lost when the motor
     * controller loses power.
     *
     * @param operation specifies the operation for the trace if it fails.
     * @param resetMode specifies whether to reset the safe parameters to their defaults first.
     * @return error code returned by the motor controller.
     */
    private REVLibError configure(String operation, ResetMode resetMode)
    {
        return recordResponseCode(
            operation,
            motor.configure(
                config, resetMode,
                RobotState.isEnabled()? PersistMode.kNoPersistParameters: PersistMode.kPersistParameters));
    }   //configure

    /**
     * This method enables the absolute encoder support of the SparkMax and provides the configuration parameters. The
     * position is in rotations. Use setPositionSensorScaleAndOffset to scale it to other units.
     *
     * @param inverted specifies true to invert the direction of the encoder.
     * @param zeroOffset specifies the reading of the encoder at the zero position in rotations (0.0 to less than 1.0),
     *        without zero offset and not inverted, can be null if not provided.
     */
    public void enableAbsoluteEncoder(boolean inverted, Double zeroOffset)
    {
        tracer.traceInfo(
            instanceName, "enableAbsoluteEncoder(inverted=%s, zeroOffset=%s)", inverted, zeroOffset);

        relativeEncoder = null;
        absoluteEncoder = motor.getAbsoluteEncoder();
        config.absoluteEncoder.inverted(inverted);
        if (zeroOffset != null)
        {
            config.absoluteEncoder.zeroOffset(zeroOffset);
        }
        config.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder);
        // The same as for the motor's own encoder in initConfig.
        config.signals.absoluteEncoderPositionAlwaysOn(true);
        config.signals.absoluteEncoderVelocityAlwaysOn(true);
        configure("enableAbsoluteEncoder", ResetMode.kNoResetSafeParameters);
    }   //enableAbsoluteEncoder

    /**
     * This method disables absolute encoder of the SparkMax and default back to motor internal encoder.
     */
    public void disableAbsoluteEncoder()
    {
        relativeEncoder = motor.getEncoder();
        absoluteEncoder = null;
        config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
        configure("disableAbsoluteEncoder", ResetMode.kNoResetSafeParameters);
    }   //disableAbsoluteEncoder

    /**
     * This method reads the absolute encoder of the SparkMax without using it as the position sensor, to sync the
     * motor's own encoder to it. It waits for the reading, so call it when the robot code starts.
     *
     * @param inverted specifies true to invert the direction of the encoder.
     * @param zeroOffset specifies the reading of the encoder at the zero position in rotations (0.0 to less than 1.0),
     *        without zero offset and not inverted.
     * @return position in rotations (0.0 to less than 1.0), null if there is no reading.
     */
    public Double readAbsoluteEncoder(boolean inverted, double zeroOffset)
    {
        SparkAbsoluteEncoder encoder = motor.getAbsoluteEncoder();

        config.absoluteEncoder.inverted(inverted);
        config.absoluteEncoder.zeroOffset(zeroOffset);
        config.signals.absoluteEncoderPositionPeriodMs(ABS_ENCODER_PERIOD);
        config.signals.absoluteEncoderPositionAlwaysOn(true);
        configure("readAbsoluteEncoder", ResetMode.kNoResetSafeParameters);
        TrcTimer.sleep(ABS_ENCODER_CONFIG_TIME);

        double timeoutTime = TrcTimer.getCurrentTime() + ABS_ENCODER_TIMEOUT;
        Signal<Double> position = encoder.getPosition();
        while (!position.isValid() && TrcTimer.getCurrentTime() < timeoutTime)
        {
            TrcTimer.sleep(ABS_ENCODER_POLL_INTERVAL);
            position = encoder.getPosition();
        }

        if (!position.isValid())
        {
            tracer.traceErr(instanceName, "Can't read the absolute encoder (ErrCode=" + position.getError() + ").");
        }

        return position.isValid()? position.get(): null;
    }   //readAbsoluteEncoder

    /**
     * This method returns the motor type.
     *
     * @return true if the motor is brushless, false otherwise.
     */
    public boolean isBrushless()
    {
        return motor.getMotorType() == MotorType.kBrushless;
    }   //isBrushless

    //
    // Implements TrcMotorController interface.
    //

    // /**
    //  * This method is used to check if the motor controller supports close loop control natively.
    //  *
    //  * @return true if motor controller supports close loop control, false otherwise.
    //  */
    // public boolean supportCloseLoopControl()
    // {
    //     return true;
    // }   // supportCloseLoopControl

    // /**
    //  * This method checks if the device is connected to the robot.
    //  *
    //  * @return true if the device is connected, false otherwise.
    //  */
    // @Override
    // public boolean isConnected()
    // {
    //     // Hacky, but should work
    //     return motor.getFirmwareString() != null;
    // }   //isConnected

    /**
     * This method resets the motor controller configurations to factory default so that everything is at known state.
     * This is the only configure call that resets the safe parameters: the others send the whole accumulated config
     * without a reset, so a change at run time doesn't briefly put the motor at its defaults.
     */
    @Override
    public void resetFactoryDefault()
    {
        prevPowerLimit = null;
        feedForwardUnits = ArbFFUnits.kPercentOut;
        initConfig();
        configure("resetFactoryDefault", ResetMode.kResetSafeParameters);
    }   //resetFactoryDefault

    /**
     * This method returns the bus voltage of the motor controller.
     *
     * @return bus voltage of the motor controller.
     */
    @Override
    public double getBusVoltage()
    {
        return motor.getBusVoltage().get();
    }   //getBusVoltage

    /**
     * This method sets the current limit of the motor.
     *
     * @param currentLimit specifies the current limit (holding current) in amperes when feature is activated.
     * @param triggerThresholdCurrent not used. SparkMax does not support this.
     * @param triggerThresholdTime not used. SparkMax does not support this.
     */
    @Override
    public void setCurrentLimit(double currentLimit, double triggerThresholdCurrent, double triggerThresholdTime)
    {
        config.smartCurrentLimit((int) currentLimit);
        configure("setCurrentLimit", ResetMode.kNoResetSafeParameters);
    }   //setCurrentLimit

    /**
     * This method sets the stator current limit of the motor.
     *
     * @param currentLimit specifies the stator current limit in amperes.
     */
    @Override
    public void setStatorCurrentLimit(double currentLimit)
    {
        throw new UnsupportedOperationException("Motor controller does not support setStatorCurrentLimit.");
    }   //setStatorCurrentLimit

    // /**
    //  * This method sets the close loop percentage output limits. By default the limits are set to the max at -1 to 1.
    //  * By setting a non-default limits, it effectively limits the output power of the close loop control.
    //  *
    //  * @param revLimit specifies the percentage output limit of the reverse direction.
    //  * @param fwdLimit specifies the percentage output limit of the forward direction.
    //  */
    // @Override
    // public void setCloseLoopOutputLimits(double revLimit, double fwdLimit)
    // {
    //     recordResponseCode("setOutputRange", pidCtrl.setOutputRange(revLimit, fwdLimit));
    // }   //setCloseLoopOutputLimits

    /**
     * This method sets the close loop ramp rate.
     *
     * @param rampTime specifies the ramp time in seconds from neutral to full speed.
     */
    @Override
    public void setCloseLoopRampRate(double rampTime)
    {
        config.closedLoopRampRate(rampTime);
        configure("setClosedLoopRampRate", ResetMode.kNoResetSafeParameters);
    }   //setCloseLoopRampRate

    /**
     * This method sets the open loop ramp rate.
     *
     * @param rampTime specifies the ramp time in seconds from neutral to full speed.
     */
    @Override
    public void setOpenLoopRampRate(double rampTime)
    {
        config.openLoopRampRate(rampTime);
        configure("setOpenLoopRampRate", ResetMode.kNoResetSafeParameters);
    }   //setOpenLoopRampRate

    /**
     * This method enables/disables motor brake mode. In motor brake mode, set power to 0 would stop the motor very
     * abruptly by shorting the motor wires together using the generated back EMF to stop the motor. When not enabled,
     * (i.e. float/coast mode), the motor wires are just disconnected from the motor controller so the motor will
     * stop gradually.
     *
     * @param enabled specifies true to enable brake mode, false otherwise.
     */
    @Override
    public void setBrakeModeEnabled(boolean enabled)
    {
        config.idleMode(enabled? IdleMode.kBrake: IdleMode.kCoast);
        configure("setIdleMode", ResetMode.kNoResetSafeParameters);
    }   //setBrakeModeEnabled

    /**
     * This method enables the reverse limit switch and configures it to the specified type.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    @Override
    public void enableMotorRevLimitSwitch(boolean normalClose)
    {
        // sparkMaxRevLimitSwitch = motor.getReverseLimitSwitch();
        config.limitSwitch.reverseLimitSwitchType(normalClose? Type.kNormallyClosed: Type.kNormallyOpen);
        config.limitSwitch.reverseLimitSwitchTriggerBehavior(Behavior.kStopMovingMotor);
        configure("enableRevLimitSwitch", ResetMode.kNoResetSafeParameters);
    }   //enableMotorRevLimitSwitch

    /**
     * This method enables the forward limit switch and configures it to the specified type.
     *
     * @param normalClose specifies true as the normal close switch type, false as normal open.
     */
    @Override
    public void enableMotorFwdLimitSwitch(boolean normalClose)
    {
        // sparkMaxFwdLimitSwitch = motor.getForwardLimitSwitch();
        config.limitSwitch.forwardLimitSwitchType(normalClose? Type.kNormallyClosed: Type.kNormallyOpen);
        config.limitSwitch.forwardLimitSwitchTriggerBehavior(Behavior.kStopMovingMotor);
        configure("enableFwdLimitSwitch", ResetMode.kNoResetSafeParameters);
    }   //enableMotorFwdLimitSwitch

    /**
     * This method disables the reverse limit switch.
     */
    @Override
    public void disableMotorRevLimitSwitch()
    {
        config.limitSwitch.reverseLimitSwitchTriggerBehavior(Behavior.kKeepMovingMotor);
        configure("disableRevLimitSwitch", ResetMode.kNoResetSafeParameters);
    }   //disableMotorRevLimitSwitch

    /**
     * This method disables the forward limit switch.
     */
    @Override
    public void disableMotorFwdLimitSwitch()
    {
        config.limitSwitch.forwardLimitSwitchTriggerBehavior(Behavior.kKeepMovingMotor);
        configure("disableFwdLimitSwitch", ResetMode.kNoResetSafeParameters);
    }   //disableMotorFwdLimitSwitch

    /**
     * This method checks if the reverse limit switch is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    @Override
    public boolean isMotorRevLimitSwitchEnabled()
    {
        return motor.configAccessor.limitSwitch.getReverseLimitSwitchTriggerBehavior() == Behavior.kStopMovingMotor;
    }   //isMotorRevLimitSwitchEnabled

    /**
     * This method checks if the forward limit switch is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    @Override
    public boolean isMotorFwdLimitSwitchEnabled()
    {
        return motor.configAccessor.limitSwitch.getForwardLimitSwitchTriggerBehavior() == Behavior.kStopMovingMotor;
    }   //isMotorFwdLimitSwitchEnabled

    /**
     * This method inverts the active state of the reverse limit switch, typically reflecting whether the switch is
     * wired normally open or normally close.
     *
     * @param inverted specifies true to invert the limit switch to normal close, false to normal open.
     */
    @Override
    public void setMotorRevLimitSwitchInverted(boolean inverted)
    {
        throw new UnsupportedOperationException(
            "SparkMax does not support inverting limit switch. Use enableMotorRevLimitSwitch to configure its type.");
    }   //setMotorRevLimitSwitchInverted

    /**
     * This method inverts the active state of the forward limit switch, typically reflecting whether the switch is
     * wired normally open or normally close.
     *
     * @param inverted specifies true to invert the limit switch to normal close, false to normal open.
     */
    @Override
    public void setMotorFwdLimitSwitchInverted(boolean inverted)
    {
        throw new UnsupportedOperationException(
            "SparkMax does not support inverting limit switch. Use enableMotorFwdLimitSwitch to configure its type.");
    }   //setMotorFwdLimitSwitchInverted

    /**
     * This method returns the state of the reverse limit switch.
     *
     * @return true if reverse limit switch is active, false otherwise.
     */
    @Override
    public boolean isMotorRevLimitSwitchActive()
    {
        return motor.getReverseLimitSwitch().isPressed().get();
    }   //isMotorRevLimitSwitchActive

    /**
     * This method returns the state of the forward limit switch.
     *
     * @return true if forward limit switch is active, false otherwise.
     */
    @Override
    public boolean isMotorFwdLimitSwitchActive()
    {
        return motor.getForwardLimitSwitch().isPressed().get();
    }   //isMotorFwdLimitSwitchActive

    /**
     * This method sets the soft position limit for the reverse direction.
     *
     * @param limit specifies the limit in sensor units, null to disable.
     */
    @Override
    public void setMotorRevSoftPositionLimit(Double limit)
    {
        if (limit != null)
        {
            config.softLimit.reverseSoftLimit(limit);
            config.softLimit.reverseSoftLimitEnabled(true);
        }
        else
        {
            config.softLimit.reverseSoftLimitEnabled(false);
        }
        configure("setReverseSoftLimit", ResetMode.kNoResetSafeParameters);
    }   //setMotorRevSoftPositionLimit

    /**
     * This method sets the soft position limit for the forward direction.
     *
     * @param limit specifies the limit in sensor units, null to disable.
     */
    @Override
    public void setMotorFwdSoftPositionLimit(Double limit)
    {
        if (limit != null)
        {
            config.softLimit.forwardSoftLimit(limit);
            config.softLimit.forwardSoftLimitEnabled(true);
        }
        else
        {
            config.softLimit.forwardSoftLimitEnabled(false);
        }
        configure("setForwardSoftLimit", ResetMode.kNoResetSafeParameters);

    }   //setMotorFwdSoftPositionLimit

    /**
     * This method inverts the position sensor direction. This may be rare but there are scenarios where the motor
     * encoder may be mounted somewhere in the power train that it rotates opposite to the motor rotation. This will
     * cause the encoder reading to go down when the motor is receiving positive power. This method can correct this
     * situation.
     *
     * @param inverted specifies true to invert position sensor direction, false otherwise.
     */
    @Override
    public void setMotorPositionSensorInverted(boolean inverted)
    {
        if (absoluteEncoder != null)
        {
            config.absoluteEncoder.inverted(inverted);
        }
        else
        {
            config.encoder.inverted(inverted);
        }
        configure("setEncoderInverted", ResetMode.kNoResetSafeParameters);
    }   //setMotorPositionSensorInverted

    /**
     * This method returns the state of the position sensor direction.
     *
     * @return true if the motor direction is inverted, false otherwise.
     */
    @Override
    public boolean isMotorPositionSensorInverted()
    {
        if (absoluteEncoder != null)
        {
            return motor.configAccessor.absoluteEncoder.getInverted();
        }
        else
        {
            return motor.configAccessor.encoder.getInverted();
        }
    }   //isMotorPositionSensorInverted

    /**
     * This method resets the motor position sensor, typically an encoder to the given position.
     *
     * @param position specifies the motor position in rotations.
     */
    public void resetMotorPosition(double position, boolean hardware)
    {
        if (hardware)
        {
            // Only relative encoder allows reset its position.
            if (absoluteEncoder != null)
            {
                // Move the zero offset in use by the difference between the current and the new position. The offset
                // is for an encoder that is not inverted, so an inverted one moves it the other way.
                double positionChange = absoluteEncoder.getPosition().get() - position;
                double newOffset = motor.configAccessor.absoluteEncoder.getZeroOffset() +
                                   (motor.configAccessor.absoluteEncoder.getInverted()?
                                        -positionChange: positionChange);
                // The offset must be at least 0 and less than 1 rotation.
                config.absoluteEncoder.zeroOffset(newOffset - Math.floor(newOffset));
                configure("absEncoderReset", ResetMode.kNoResetSafeParameters);
            }
            else if (relativeEncoder != null)
            {
                recordResponseCode("relEncoderReset", relativeEncoder.setPosition(position));
            }
        }
        else
        {
            zeroOffset = getRawMotorPosition();
        }
    }   //resetMotorPosition

    /**
     * This method resets the motor position sensor, typically an encoder.
     *
     * @param position specifies the motor position in rotations.
     */
    @Override
    public void resetMotorPosition(double position)
    {
        resetMotorPosition(position, true);
    }   //resetMotorPosition

    /**
     * This method inverts the spinning direction of the motor.
     *
     * @param inverted specifies true to invert motor direction, false otherwise.
     */
    @Override
    public void setMotorInverted(boolean inverted)
    {
        config.inverted(inverted);
        configure("setMotorInverted", ResetMode.kNoResetSafeParameters);
    }   //setMotorInverted

    /**
     * This method checks if the motor direction is inverted.
     *
     * @return true if motor direction is inverted, false otherwise.
     */
    @Override
    public boolean isMotorInverted()
    {
        return motor.configAccessor.getInverted();
    }   //isMotorInverted

    /**
     * This method sets the raw motor power.
     *
     * @param power specifies the percentage power (range -1.0 to 1.0) to be set.
     */
    @Override
    public void setMotorPower(double power)
    {
        motor.setThrottle(power);
    }   //setMotorPower

    /**
     * This method gets the current motor power.
     *
     * @return current motor power.
     */
    @Override
    public double getMotorPower()
    {
        // Motor power might have changed by closed loop controls, so get it directly from the motor.
        return motor.getAppliedOutput().get();
    }   //getMotorPower

    /**
     * This method commands the motor to spin at the given velocity using close loop control.
     *
     * @param velocity specifies the motor velocity in rotations per second.
     * @param acceleration specifies the max motor acceleration rotations per second square (not supported).
     * @param feedForward specifies feedforward in volts if voltage comp is ON, otherwise fractional unit between
     *        -1 and 1.
     */
    @Override
    public void setMotorVelocity(double velocity, double acceleration, double feedForward)
    {
        // setVelocity takes a velocity value in RPM.
        ControlType controlType = useMotionProfile? ControlType.kMAXMotionVelocityControl: ControlType.kVelocity;
        recordResponseCode(
            "setVelocity",
            pidCtrl.setSetpoint(
                velocity*RPM_PER_RPS, controlType, PIDSLOT_VELOCITY, feedForward, feedForwardUnits));
    }   //setMotorVelocity

    /**
     * This method returns the current motor velocity.
     *
     * @return current motor velocity in rotations per second.
     */
    @Override
    public double getMotorVelocity()
    {
        return (relativeEncoder != null?
            relativeEncoder.getVelocity().get(): absoluteEncoder.getVelocity().get()) / RPM_PER_RPS;
    }   //getMotorVelocity

    /**
     * This method commands the motor to go to the given position using close loop control and optionally limits the
     * power of the motor movement.
     *
     * @param position specifies the position in rotations.
     * @param powerLimit specifies the maximum power output limits, can be null if not provided. If not provided, the
     *        previous set limit is applied.
     * @param velocity specifies the max motor veloicty rotations per second (not supportec).
     * @param feedForward specifies feedforward in volts if voltage comp is ON, otherwise fractional unit between
     *        -1 and 1.
     */
    @Override
    public void setMotorPosition(double position, Double powerLimit, double velocity, double feedForward)
    {
        if (powerLimit != null && !powerLimit.equals(prevPowerLimit))
        {
            config.closedLoop.outputRange(-powerLimit, powerLimit, PIDSLOT_POSITION);
            recordResponseCode(
                "setOutputRange",
                motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters));
            prevPowerLimit = powerLimit;
        }

        ControlType controlType = useMotionProfile? ControlType.kMAXMotionPositionControl: ControlType.kPosition;
        recordResponseCode(
            "setPosition",
            pidCtrl.setSetpoint(position, controlType, PIDSLOT_POSITION, feedForward, feedForwardUnits));
    }   //setMotorPosition

    /**
     * This method returns the motor position by reading the position sensor.
     *
     * @return current motor position in number of rotations.
     */
    private double getRawMotorPosition()
    {
        return relativeEncoder != null? relativeEncoder.getPosition().get(): absoluteEncoder.getPosition().get();
    }   //getRawMotorPosition

    /**
     * This method returns the motor position by reading the position sensor.
     *
     * @return current motor position in number of rotations.
     */
    @Override
    public double getMotorPosition()
    {
        return getRawMotorPosition() - zeroOffset;
    }   //getMotorPosition

    /**
     * This method commands the motor to spin at the given current value using close loop control.
     *
     * @param current specifies current in amperes.
     */
    @Override
    public void setMotorCurrent(double current)
    {
        recordResponseCode("setCurrent", pidCtrl.setSetpoint(current, ControlType.kCurrent, PIDSLOT_CURRENT));
    }   //setMotorCurrent

    /**
     * This method returns the motor current.
     *
     * @return motor current in amperes.
     */
    @Override
    public double getMotorCurrent()
    {
        return motor.getOutputCurrent().get();
    }   //getMotorCurrent

    /**
     * This method returns how many units of the motor controller are in one of ours, for the controlled value of a
     * slot. The motor controller controls velocity in RPM, ours is in rotations per second.
     *
     * @param pidSlot specifies the PID slot.
     * @return 60.0 for velocity control, 1.0 for the others.
     */
    private double getControllerUnits(ClosedLoopSlot pidSlot)
    {
        return pidSlot == PIDSLOT_VELOCITY? RPM_PER_RPS: 1.0;
    }   //getControllerUnits

    /**
     * This method sets the PID coefficients of the specified slot. The output of kP, kI and kD is motor power, the one
     * of kF is always in volts. Time is in seconds for ours and in msec for the kI and kD of the motor controller. kF is
     * for the velocity in every slot (position control only uses it with the native motion profile), so it is always
     * converted from RPS to RPM.
     *
     * @param pidSlot specifies the PID slot.
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    private void setPidCoefficients(ClosedLoopSlot pidSlot, TrcPidController.PidCoefficients pidCoeffs)
    {
        double units = getControllerUnits(pidSlot);

        config.closedLoop.pid(
            pidCoeffs.kP/units, pidCoeffs.kI/units/MSEC_PER_SEC, pidCoeffs.kD/units*MSEC_PER_SEC, pidSlot);
        config.closedLoop.feedForward.kV(pidCoeffs.kF/RPM_PER_RPS, pidSlot);
        config.closedLoop.iZone(pidCoeffs.iZone*units, pidSlot);
        configure("setPIDF", ResetMode.kNoResetSafeParameters);
    }   //setPidCoefficients

    /**
     * This method returns the PID coefficients of the specified slot.
     *
     * @param pidSlot specifies the PID slot.
     * @return PID coefficients of the motor's PID controller.
     */
    private TrcPidController.PidCoefficients getPidCoefficients(ClosedLoopSlot pidSlot)
    {
        double units = getControllerUnits(pidSlot);

        return new TrcPidController.PidCoefficients(
            motor.configAccessor.closedLoop.getP(pidSlot)*units,
            motor.configAccessor.closedLoop.getI(pidSlot)*units*MSEC_PER_SEC,
            motor.configAccessor.closedLoop.getD(pidSlot)*units/MSEC_PER_SEC,
            motor.configAccessor.closedLoop.feedForward.getkV(pidSlot)*RPM_PER_RPS,
            motor.configAccessor.closedLoop.getIZone(pidSlot)/units);
    }   //getPidCoefficients

    /**
     * This method sets the FeedForward coefficients of the specified slot. They are always in volts. kV and kA are for
     * the velocity in every slot (position control only uses them with the native motion profile), so they are always
     * converted from RPS to RPM.
     *
     * @param pidSlot specifies the PID slot.
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    private void setFFCoefficients(ClosedLoopSlot pidSlot, TrcPidController.FFCoefficients ffCoeffs)
    {
        config.closedLoop.feedForward.sva(ffCoeffs.kS, ffCoeffs.kV/RPM_PER_RPS, ffCoeffs.kA/RPM_PER_RPS, pidSlot);
        configure("setFFCoefficients", ResetMode.kNoResetSafeParameters);
    }   //setFFCoefficients

    /**
     * This method returns the FeedForward coefficients of the specified slot.
     *
     * @param pidSlot specifies the PID slot.
     * @return FeedForward coefficients of the specified slot.
     */
    private TrcPidController.FFCoefficients getFFCoefficients(ClosedLoopSlot pidSlot)
    {
        return new TrcPidController.FFCoefficients(
            motor.configAccessor.closedLoop.feedForward.getkS(pidSlot),
            motor.configAccessor.closedLoop.feedForward.getkV(pidSlot)*RPM_PER_RPS,
            motor.configAccessor.closedLoop.feedForward.getkA(pidSlot)*RPM_PER_RPS);
    }   //getFFCoefficients

    /**
     * This method sets the PID coefficients of the motor controller's velocity PID controller.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorVelocityPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        setPidCoefficients(PIDSLOT_VELOCITY, pidCoeffs);
    }   //setMotorVelocityPidCoefficients

    /**
     * This method returns the PID coefficients of the motor controller's velocity PID controller.
     *
     * @return PID coefficients of the motor's veloicty PID controller.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorVelocityPidCoefficients()
    {
        return getPidCoefficients(PIDSLOT_VELOCITY);
    }   //getMotorVelocityPidCoefficients

    /**
     * This method sets the PID coefficients of the motor controller's position PID controller.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorPositionPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        setPidCoefficients(PIDSLOT_POSITION, pidCoeffs);
    }   //setMotorPositionPidCoefficients

    /**
     * This method returns the PID coefficients of the motor controller's position PID controller.
     *
     * @return PID coefficients of the motor's position PID controller.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorPositionPidCoefficients()
    {
        return getPidCoefficients(PIDSLOT_POSITION);
    }   //getMotorPositionPidCoefficients

    /**
     * This method sets the PID coefficients of the motor controller's current PID controller.
     *
     * @param pidCoeffs specifies the PID coefficients to set.
     */
    @Override
    public void setMotorCurrentPidCoefficients(TrcPidController.PidCoefficients pidCoeffs)
    {
        setPidCoefficients(PIDSLOT_CURRENT, pidCoeffs);
    }   //setMotorCurrentPidCoefficients

    /**
     * This method returns the PID coefficients of the motor controller's current PID controller.
     *
     * @return PID coefficients of the motor's current PID controller.
     */
    @Override
    public TrcPidController.PidCoefficients getMotorCurrentPidCoefficients()
    {
        return getPidCoefficients(PIDSLOT_CURRENT);
    }   //getMotorCurrentPidCoefficients

    /**
     * This method sets the FeedForward coefficients of the motor controller's velocity PID controller.
     *
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    @Override
    public void setMotorVelocityFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        setFFCoefficients(PIDSLOT_VELOCITY, ffCoeffs);
    }   //setMotorVelocityFFCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor controller's velocity PID controller.
     *
     * @return FeedForward coefficients of the motor's veloicty PID controller.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorVelocityFFCoefficients()
    {
        return getFFCoefficients(PIDSLOT_VELOCITY);
    }   //getMotorVelocityFFCoefficients

    /**
     * This method sets the FeedForward coefficients of the motor controller's position PID controller.
     *
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    @Override
    public void setMotorPositionFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        setFFCoefficients(PIDSLOT_POSITION, ffCoeffs);
    }   //setMotorPositionFFCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor controller's position PID controller.
     *
     * @return FeedForward coefficients of the motor's position PID controller.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorPositionFFCoefficients()
    {
        return getFFCoefficients(PIDSLOT_POSITION);
    }   //getMotorPositionFFCoefficients

    /**
     * This method sets the FeedForward coefficients of the motor controller's current PID controller.
     *
     * @param ffCoeffs specifies the FeedForward coefficients to set.
     */
    @Override
    public void setMotorCurrentFFCoefficients(TrcPidController.FFCoefficients ffCoeffs)
    {
        throw new UnsupportedOperationException("Controller does not support FeedForward coefficients.");
    }   //setMotorCurrentFFCoefficients

    /**
     * This method returns the FeedForward coefficients of the motor controller's current PID controller.
     *
     * @return FeedForward coefficients of the motor's current PID controller.
     */
    @Override
    public TrcPidController.FFCoefficients getMotorCurrentFFCoefficients()
    {
        throw new UnsupportedOperationException("Controller does not support FeedForward coefficients.");
    }   //getMotorCurrentFFCoefficients

    //
    // The following methods override the software simulation in TrcMotor providing direct support in hardware.
    //

    /**
     * This method enables/disables voltage compensation so that it will maintain the motor output regardless of
     * battery voltage.
     *
     * @param batteryNominalVoltage specifies the nominal voltage of the battery to enable, null to disable.
     */
    @Override
    public void setVoltageCompensationEnabled(Double batteryNominalVoltage)
    {
        if (batteryNominalVoltage != null)
        {
            config.voltageCompensation(batteryNominalVoltage);
            feedForwardUnits = ArbFFUnits.kVoltage;
        }
        else
        {
            config.disableVoltageCompensation();
            feedForwardUnits = ArbFFUnits.kPercentOut;
        }
        configure("setVoltageCompensation", ResetMode.kNoResetSafeParameters);
    }   //setVoltageCompensationEnabled

    /**
     * This method checks if voltage compensation is enabled.
     *
     * @return true if voltage compensation is enabled, false if disabled.
     */
    @Override
    public boolean isVoltageCompensationEnabled()
    {
        return motor.configAccessor.getVoltageCompensationEnabled();
    }   //isVoltageCompensationEnabled

    /**
     * This method returns how many volts the motor controller applies when the output of its own PID controller is 1.
     * The output is motor power, and full power is the nominal voltage with voltage compensation.
     *
     * @return volts per unit of PID output.
     */
    @Override
    protected Double getMotorPidOutputVolts()
    {
        return isVoltageCompensationEnabled()?
            motor.configAccessor.getVoltageCompensation(): TrcUtil.BATTERY_NOMINAL_VOLTAGE;
    }   //getMotorPidOutputVolts

    /**
     * This method returns how many volts the motor controller applies when the output of its own FeedForward is 1.
     *
     * @return 1.0, the FeedForward is always in volts.
     */
    @Override
    protected Double getMotorFFOutputVolts()
    {
        return 1.0;
    }   //getMotorFFOutputVolts

    /**
     * This method enables the native motion profile (MAXMotion) for the motor's native position and velocity
     * control. For a software motion profile with software PID control, see TrcMotor.enableMotionProfile.
     * <p>
     * The motor must be able to follow the profile: give the position control a kF (or kV). If the motor lags behind by
     * more than the tolerance, the motor controller restarts the profile from where the motor is, again and again, so
     * it moves much slower than asked for. REV recommends to start with 1 rotation.
     *
     * @param velocity specifies cruise velocity in the unit of rps.
     * @param acceleration specifies acceleration in the unit of rot per sec^2.
     * @param jerk not applicable.
     * @param tolerance specifies how far the motor may be off the profile in the unit of rot. It is not the tolerance
     *        of the target position.
     */
    @Override
    public void enableNativeMotionProfile(double velocity, double acceleration, double jerk, double tolerance)
    {
        // MAXMotion is in RPM and RPM per second. Velocity control only uses the acceleration.
        config.closedLoop.maxMotion.cruiseVelocity(velocity*RPM_PER_RPS, PIDSLOT_POSITION)
                                .maxAcceleration(acceleration*RPM_PER_RPS, PIDSLOT_POSITION)
                                .allowedProfileError(tolerance, PIDSLOT_POSITION)
                                .maxAcceleration(acceleration*RPM_PER_RPS, PIDSLOT_VELOCITY);
        if (configure("setMotionProfile", ResetMode.kNoResetSafeParameters) == REVLibError.kOk)
        {
            useMotionProfile = true;
        }
    }   //enableNativeMotionProfile

    /**
     * This method disables the native motion profile (MAXMotion).
     */
    @Override
    public void disableNativeMotionProfile()
    {
        useMotionProfile = false;
    }   //disableNativeMotionProfile

    /**
     * This method sets this motor to follow another motor.
     *
     * @param otherMotor specifies the other motor to follow.
     * @param inverted specifies true if this motor is inverted from the motor it is following, false otherwise.
     * @param scale specifies the value scale for the follower motor, 1.0 by default.
     */
    @Override
    public void follow(TrcMotor otherMotor, boolean inverted, double scale)
    {
        // Can only follow the same type of motor natively and scale must be 1.0.
        if (scale == 1.0 && otherMotor instanceof FrcCANSparkMax)
        {
            ((FrcCANSparkMax) otherMotor).addFollower(this, scale, true);
            config.follow(((FrcCANSparkMax) otherMotor).motor, inverted);
            configure("follow", ResetMode.kNoResetSafeParameters);
        }
        else
        {
            super.follow(otherMotor, inverted, scale);
        }
    }   //follow

}   //class FrcCANSparkMax
