/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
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

package frclib.subsystem;

import frclib.motor.FrcMotorActuator;
import trclib.subsystem.TrcDifferentialMotorWrist;

/**
 * This class implements a platform dependent Differential Motor Wrist Subsystem (see TrcDifferentialMotorWrist): it
 * creates the two motors from FrcMotorActuator parameters and the TrcDifferentialMotorWrist.
 * <p>
 * With analog absolute encoders that count turns (FrcMotorActuator.Params.setExternalEncoder with wrapped true, needed
 * when a motor turns its encoder more than once over the wrist's travel), the wrist must power up in a known pose and
 * its positions must be synced before position control: set WristParams.setPositionSyncRequired(true) and call
 * TrcDifferentialMotorWrist.syncPosition with that pose once during init.
 * </p>
 */
public class FrcDifferentialMotorWrist
{
    /**
     * This class contains all the parameters of the Differential Motor Wrist.
     */
    public static class Params
    {
        private FrcMotorActuator.Params motor1Params = null;
        private FrcMotorActuator.Params motor2Params = null;
        private TrcDifferentialMotorWrist.WristParams wristParams = null;

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @Override
        public String toString()
        {
            return "motor1Params=" + motor1Params +
                   ",motor2Params=" + motor2Params +
                   ",wristParams=" + wristParams;
        }   //toString

        /**
         * This method sets the parameters of the two motors: motor, encoder, and position scale and offset (each
         * motor's position in wrist degrees, zero at tilt 0 and rotate 0, with the inversion set so that positive
         * power on both tilts up; see TrcDifferentialMotorWrist).
         *
         * @param motor1Params specifies the motor 1 parameters (m1 = tilt + rotate/rotateScale).
         * @param motor2Params specifies the motor 2 parameters (m2 = tilt - rotate/rotateScale).
         * @return this object for chaining.
         */
        public Params setMotors(FrcMotorActuator.Params motor1Params, FrcMotorActuator.Params motor2Params)
        {
            this.motor1Params = motor1Params;
            this.motor2Params = motor2Params;
            return this;
        }   //setMotors

        /**
         * This method sets the wrist parameters.
         *
         * @param wristParams specifies the wrist parameters.
         * @return this object for chaining.
         */
        public Params setWristParams(TrcDifferentialMotorWrist.WristParams wristParams)
        {
            this.wristParams = wristParams;
            return this;
        }   //setWristParams

    }   //class Params

    private final TrcDifferentialMotorWrist wrist;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param params specifies the wrist parameters.
     * @throws IllegalArgumentException if the motors or the wrist parameters are not set.
     */
    public FrcDifferentialMotorWrist(String instanceName, Params params)
    {
        if (params.motor1Params == null || params.motor2Params == null || params.wristParams == null)
        {
            throw new IllegalArgumentException(instanceName + ": motors and wrist parameters must be set.");
        }

        wrist = new TrcDifferentialMotorWrist(
            instanceName, new FrcMotorActuator(params.motor1Params).getMotor(),
            new FrcMotorActuator(params.motor2Params).getMotor(), params.wristParams);
    }   //FrcDifferentialMotorWrist

    /**
     * This method returns the created differential motor wrist.
     *
     * @return differential motor wrist.
     */
    public TrcDifferentialMotorWrist getWrist()
    {
        return wrist;
    }   //getWrist

}   //class FrcDifferentialMotorWrist
