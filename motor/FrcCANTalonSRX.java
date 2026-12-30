/*
 * Copyright (c) 2020 Titan Robotics Club (http://www.titanrobotics.com)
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

import com.ctre.phoenix.ErrorCode;
import com.ctre.phoenix.motorcontrol.FeedbackDevice;
import com.ctre.phoenix.motorcontrol.SensorCollection;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;

import trclib.motor.TrcMotor;
import trclib.robotcore.TrcCANBus;
import trclib.timer.TrcTimer;

/**
 * This class implements a CanTalonSrx motor controller. It extends the TrcMotor class and
 * implements the abstract methods required by TrcMotor to be compatible with the TRC library.
 */
public class FrcCANTalonSRX extends FrcCANPhoenix5Controller<TalonSRX>
{
    // CTRE Mag Encoder.
    public static final double SENSOR_UNITS_PER_ROTATION    = 4096.0;
    private static final double ABS_ENCODER_TIMEOUT         = 0.5;      //in seconds
    private static final long ABS_ENCODER_POLL_INTERVAL     = 10;       //in msec

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param canId specifies the CAN ID of the device.
     * @param canBusName specifies the CAN Bus name the motor is connected to (e.g. "can_s0"), null for the default
     *        (TrcCANBus.getDefaultBusName).
     * @param sensors specifies external sensors, can be null if none.
     */
    public FrcCANTalonSRX(String instanceName, int canId, String canBusName, TrcMotor.ExternalSensors sensors)
    {
        super(
            instanceName, new TalonSRX(canId, canBusName != null? canBusName: TrcCANBus.getDefaultBusName()), sensors);
    }   //FrcCANTalonSRX

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param canId specifies the CAN ID of the device.
     * @param sensors specifies external sensors, can be null if none.
     */
    public FrcCANTalonSRX(String instanceName, int canId, TrcMotor.ExternalSensors sensors)
    {
        this(instanceName, canId, null, sensors);
    }   //FrcCANTalonSRX

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param canId specifies the CAN ID of the device.
     */
    public FrcCANTalonSRX(String instanceName, int canId)
    {
        this(instanceName, canId, null, null);
    }   //FrcCANTalonSRX

    /**
     * This method makes the motor controller use a CTRE Mag Encoder on its data port as the position sensor. The
     * encoder has an absolute output and a faster relative output, both with SENSOR_UNITS_PER_ROTATION. The relative
     * output is used, starting at the absolute position. The position starts between 0 and 1 rotation, but it doesn't
     * wrap around after that. It waits a short time for the encoder, so call it when the robot code starts.
     * <p>
     * If the zero position is inside the range of travel, the mechanism may start just below it, which reads almost a
     * rotation. Use a zeroOffset outside of the range of travel then, or setAbsoluteZeroOffset.
     * <p>
     * A Talon SRX also inverts its sensor when the motor is inverted. This method makes up for that, so the direction
     * of the encoder doesn't depend on the direction of the motor. Set the motor direction first (setMotorInverted).
     *
     * @param inverted specifies true to invert the direction of the encoder.
     * @param zeroOffset specifies the absolute reading of the encoder at the zero position in rotations (0.0 to less
     *        than 1.0), without zero offset and not inverted.
     */
    public void enableAbsoluteEncoder(boolean inverted, double zeroOffset)
    {
        SensorCollection sensorCollection = motor.getSensorCollection();

        setFeedbackDevice(FeedbackDevice.CTRE_MagEncoder_Relative);
        motor.setSensorPhase(inverted != motor.getInverted());
        if (waitForAbsoluteEncoder(sensorCollection))
        {
            int rawPosition = sensorCollection.getPulseWidthPosition();
            double position = getAbsolutePosition(rawPosition, inverted, zeroOffset);

            resetMotorPosition(position);
            tracer.traceInfo(
                instanceName, "enableAbsoluteEncoder(inverted=%s, zeroOffset=%f): rawPosition=%d, position=%.0f",
                inverted, zeroOffset, rawPosition, position);
        }
        else
        {
            tracer.traceErr(instanceName, "There is no absolute encoder on the data port, the position is wrong.");
        }
    }   //enableAbsoluteEncoder

    /**
     * This method synchronizes the internal encoder to the absolute zero position.
     *
     * @param rangeLow specifies the low range of the absolute encoder reading.
     * @param rangeHigh specifies the high range of the absolute encoder reading.
     * @param crossZeroOnInterval specifies true if the absoulte encoder will cross the zero point.
     * @param zeroOffset specifies the encoder offset of the absolute zero position.
     */
    public void setAbsoluteZeroOffset(int rangeLow, int rangeHigh, boolean crossZeroOnInterval, int zeroOffset)
    {
        ErrorCode error;
        SensorCollection sensorCollection = motor.getSensorCollection();

        error = sensorCollection.syncQuadratureWithPulseWidth(
            rangeLow, rangeHigh, crossZeroOnInterval, -zeroOffset, 10);
        if (error != ErrorCode.OK)
        {
            tracer.traceErr(instanceName, "syncQuadratureWithPulseWidth failed (error=" + error.name() + ").");
        }

        error = motor.configSelectedFeedbackSensor(FeedbackDevice.QuadEncoder, 0, 10);
        if (error != ErrorCode.OK)
        {
            tracer.traceErr(instanceName, "configSelectedFeedbackSensor failed (error=" + error.name() + ").");
        }

        tracer.traceDebug(
            instanceName,
            "zeroOffset=" + zeroOffset +
            ", pwmPos=" + sensorCollection.getPulseWidthPosition() +
            ", quadPos=" + sensorCollection.getQuadraturePosition() +
            ", selectedPos=" + motor.getSelectedSensorPosition());
    }   //setAbsoluteZeroOffset

    /**
     * This method waits until the motor controller has received the signal of the absolute encoder.
     *
     * @param sensorCollection specifies the sensors of the motor controller.
     * @return true if there is a signal, false if there is none after ABS_ENCODER_TIMEOUT.
     */
    private boolean waitForAbsoluteEncoder(SensorCollection sensorCollection)
    {
        double timeoutTime = TrcTimer.getCurrentTime() + ABS_ENCODER_TIMEOUT;

        // The period of the signal is 0 if there is no signal.
        while (sensorCollection.getPulseWidthRiseToRiseUs() == 0)
        {
            if (TrcTimer.getCurrentTime() >= timeoutTime)
            {
                return false;
            }
            TrcTimer.sleep(ABS_ENCODER_POLL_INTERVAL);
        }

        return true;
    }   //waitForAbsoluteEncoder

    /**
     * This method calculates the position from the reading of the absolute encoder.
     *
     * @param rawPosition specifies the reading in sensor units, it may be more than a rotation.
     * @param inverted specifies true if the encoder is inverted.
     * @param zeroOffset specifies the reading at the zero position in rotations, not inverted.
     * @return position in sensor units, from 0 to less than a rotation.
     */
    private static double getAbsolutePosition(int rawPosition, boolean inverted, double zeroOffset)
    {
        double rotations = rawPosition/SENSOR_UNITS_PER_ROTATION - zeroOffset;

        if (inverted)
        {
            rotations = -rotations;
        }

        return (rotations - Math.floor(rotations))*SENSOR_UNITS_PER_ROTATION;
    }   //getAbsolutePosition

}   //class FrcCANTalonSRX
