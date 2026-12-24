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

package frclib.subsystem;

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import trclib.motor.TrcMotor;
import trclib.subsystem.TrcShooter;

/**
 * This class implements a platform dependent Shooter Subsystem. A Shooter consists of one or two shooter motors.
 * Optionally, it may have a pan motor and a tilt motor.
 */
public class FrcShooter
{
    /**
     * This class contains all the parameters related to the shooter.
     */
    public static class Params
    {
        private FrcMotorActuator.Params shootMotor1Params = null;
        private FrcMotorActuator.Params shootMotor2Params = null;

        private FrcMotorActuator.Params tiltMotorParams = null;
        private TrcShooter.PanTiltParams tiltParams = null;

        private FrcMotorActuator.Params panMotorParams = null;
        private TrcShooter.PanTiltParams panParams = null;

        /**
         * This method returns the string format of the Params info.
         *
         * @return string format of the params info.
         */
        @Override
        public String toString()
        {
            return "shootMotor1Params=" + shootMotor1Params +
                   "\nshootMotor2Params=" + shootMotor2Params +
                   "\ntiltMotorParams=" + tiltMotorParams +
                   ",tiltParams=" + tiltParams +
                   "\npanMotorParams=" + panMotorParams +
                   ",panParams=" + panParams;
        }   //toString

        /**
         * This method sets the parameters of the shoot motor 1.
         *
         * @param motorName specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param motorInverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @return this object for chaining.
         */
        public Params setShootMotor1(
            String motorName, MotorType motorType, boolean motorInverted, boolean voltageCompEnabled,
            boolean brakeModeEnabled, int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams)
        {
            this.shootMotor1Params = new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    motorName, motorType, motorInverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                    sparkMaxParams);
            return this;
        }   //setShootMotor1

        /**
         * This method sets the parameters of the shoot motor 2.
         *
         * @param motorName specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param motorInverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @param isFollower specifies true if motor2 is a follower of motor1, false otherwise.
         * @return this object for chaining.
         */
        public Params setShootMotor2(
            String motorName, MotorType motorType, boolean motorInverted, boolean voltageCompEnabled,
            boolean brakeModeEnabled, int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams,
            boolean isFollower)
        {
            if (shootMotor1Params == null)
            {
                throw new IllegalStateException("Need to set motor1 parameters first.");
            }

            if (isFollower)
            {
                shootMotor1Params.addFollowerMotor(
                    motorName, motorType, motorInverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                    sparkMaxParams);
                this.shootMotor2Params = null;
            }
            else
            {
                this.shootMotor2Params = new FrcMotorActuator.Params()
                    .setPrimaryMotor(
                        motorName, motorType, motorInverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                        sparkMaxParams);
            }

            return this;
        }   //setShootMotor2

        /**
         * This method sets the parameters of tilt if there is one.
         *
         * @param motorName specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param motorInverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @param tiltParams specifies tilt parameters.
         * @return this object for chaining.
         */
        public Params setTiltMotor(
            String motorName, MotorType motorType, boolean motorInverted, boolean voltageCompEnabled,
            boolean brakeModeEnabled, int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams,
            TrcShooter.PanTiltParams tiltParams)
        {
            this.tiltMotorParams = new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    motorName, motorType, motorInverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                    sparkMaxParams);
            this.tiltParams = tiltParams;
            return this;
        }   //setTiltMotor

        /**
         * This method adds the parameters of a tilt follower motor.
         *
         * @param motorName specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param motorInverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @return this object for chaining.
         */
        public Params addTiltFollower(
            String motorName, MotorType motorType, boolean motorInverted, boolean voltageCompEnabled,
            boolean brakeModeEnabled, int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams)
        {
            if (tiltMotorParams == null)
            {
                throw new IllegalStateException("Must call setTiltMotor first.");
            }

            tiltMotorParams.addFollowerMotor(
                motorName, motorType, motorInverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                sparkMaxParams);
            return this;
        }   //addTiltFollower

        /**
         * This method sets the position presets for the Tilt Motor.
         *
         * @param presetTolerance specifies the preset position tolerance.
         * @param posPresets specifies an array of preset positions.
         * @return this object for chaining.
         */
        public Params setTiltMotorPosPresets(double presetTolerance, double... posPresets)
        {
            if (tiltMotorParams == null)
            {
                throw new IllegalStateException("Must call setTiltMotor first.");
            }

            tiltMotorParams.setPositionPresets(presetTolerance, posPresets);
            return this;
        }   //setTiltMotorPosPresets

        /**
         * This method sets the parameters of pan if there is one.
         *
         * @param motorName specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param motorInverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @param panParams specifies pan parameters.
         * @return this object for chaining.
         */
        public Params setPanMotor(
            String motorName, MotorType motorType, boolean motorInverted, boolean voltageCompEnabled,
            boolean brakeModeEnabled, int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams,
            TrcShooter.PanTiltParams panParams)
        {
            this.panMotorParams = new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    motorName, motorType, motorInverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                    sparkMaxParams);
            this.panParams = panParams;
            return this;
        }   //setPanMotor

        /**
         * This method adds the parameters of a pan follower motor.
         *
         * @param motorName specifies the name of the motor.
         * @param motorType specifies the motor type.
         * @param motorInverted specifies true to invert the motor direction, false otherwise.
         * @param voltageCompEnabled specifies true to enable voltage compensation, false otherwise.
         * @param brakeModeEnabled specifies true to enable brake mode, false for coast mode.
         * @param motorId specifies the ID for the motor (CAN ID for CAN motor, PWM channel for PWM motor).
         * @param canBusName specifies the CAN Bus name the motor is connected to, set to null for default.
         * @param sparkMaxParams specifies extra parameters for SparkMax motor, null if motor type is not SparkMax.
         * @return this object for chaining.
         */
        public Params addPanFollower(
            String motorName, MotorType motorType, boolean motorInverted, boolean voltageCompEnabled,
            boolean brakeModeEnabled, int motorId, String canBusName, SparkMaxMotorParams sparkMaxParams)
        {
            if (panMotorParams == null)
            {
                throw new IllegalStateException("Must call setPanMotor first.");
            }

            panMotorParams.addFollowerMotor(
                motorName, motorType, motorInverted, voltageCompEnabled, brakeModeEnabled, motorId, canBusName,
                sparkMaxParams);
            return this;
        }   //addPanFollower

        /**
         * This method sets the position presets for the Pan Motor.
         *
         * @param presetTolerance specifies the preset position tolerance.
         * @param posPresets specifies an array of preset positions.
         * @return this object for chaining.
         */
        public Params setPanMotorPosPresets(double presetTolerance, double... posPresets)
        {
            if (panMotorParams == null)
            {
                throw new IllegalStateException("Must call setPanMotor first.");
            }

            panMotorParams.setPositionPresets(presetTolerance, posPresets);
            return this;
        }   //setPanMotorPosPresets

    }   //class Params

    private final TrcShooter shooter;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param params specifies the shooter parameters.
     */
    public FrcShooter(String instanceName, Params params)
    {
        if (params.shootMotor1Params == null || params.shootMotor1Params.primaryMotor == null)
        {
            throw new IllegalArgumentException("Shooter must have the primary motor.");
        }

        TrcMotor shootMotor1 = new FrcMotorActuator(params.shootMotor1Params).getMotor();

        TrcMotor shootMotor2 = null;
        if (params.shootMotor2Params != null && params.shootMotor2Params.primaryMotor != null)
        {
            shootMotor2 = new FrcMotorActuator(params.shootMotor2Params).getMotor();
        }

        TrcMotor tiltMotor =
            params.tiltMotorParams != null? new FrcMotorActuator(params.tiltMotorParams).getMotor(): null;
        TrcMotor panMotor =
            params.panMotorParams != null? new FrcMotorActuator(params.panMotorParams).getMotor(): null;

        shooter = new TrcShooter(
            instanceName, shootMotor1, shootMotor2, tiltMotor, params.tiltParams, panMotor, params.panParams);
    }   //FrcShooter

    /**
     * This method returns the shooter object.
     *
     * @return shooter object.
     */
    public TrcShooter getShooter()
    {
        return shooter;
    }   //getShooter

}   //class FrcShooter
