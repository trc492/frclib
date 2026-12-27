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

import org.wpilib.hardware.motor.PWMMotorController;

import trclib.motor.TrcMotor;

/**
 * This class implements a continuous rotation servo connected to a PWM port. It is controlled like a PWM motor
 * controller, but with the pulses of a servo. The servo must have its own power source: a Smart I/O port can only
 * provide the signal. A servo has no feedback and no limit switch input, but external sensors can be provided.
 */
public class FrcCRServo extends FrcPWMMotorController<PWMMotorController>
{
    /**
     * This class generates the servo pulses. WPILib's motor controller classes don't fit because they send shorter
     * pulses at a higher rate than a servo expects.
     */
    private static class ServoController extends PWMMotorController
    {
        // Same pulse range and period as FrcServo and the WPILib ExpansionHubCRServo.
        private static final int MIN_PULSE_WIDTH_US = 600;
        private static final int CENTER_PULSE_WIDTH_US = 1500;
        private static final int MAX_PULSE_WIDTH_US = 2400;
        private static final int PWM_PERIOD_MS = 20;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param pwmChannel specifies the PWM channel the servo is connected to.
         */
        private ServoController(int pwmChannel)
        {
            super(pwmChannel);
            // No deadband: the servo has its own around the center.
            setBoundsMicroseconds(
                MAX_PULSE_WIDTH_US, CENTER_PULSE_WIDTH_US, CENTER_PULSE_WIDTH_US, CENTER_PULSE_WIDTH_US,
                MIN_PULSE_WIDTH_US);
            m_pwm.setOutputPeriod(PWM_PERIOD_MS);
            setThrottle(0.0);
        }   //ServoController
    }   //class ServoController

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param pwmChannel specifies the PWM channel the servo is connected to.
     * @param sensors specifies external sensors, can be null if none.
     */
    public FrcCRServo(String instanceName, int pwmChannel, TrcMotor.ExternalSensors sensors)
    {
        super(instanceName, new ServoController(pwmChannel), sensors);
    }   //FrcCRServo

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param pwmChannel specifies the PWM channel the servo is connected to.
     */
    public FrcCRServo(String instanceName, int pwmChannel)
    {
        this(instanceName, pwmChannel, null);
    }   //FrcCRServo

}   //class FrcCRServo
