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

package frclib.motor;

import com.revrobotics.sim.REVSim;
import com.revrobotics.sim.SparkLimitSwitchSim;
import com.revrobotics.sim.SparkMaxSim;

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import trclib.motor.TrcMotor;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimMotor;

/**
 * This class implements a simulated SPARK MAX. The motor controller is the simulated firmware of REV, so everything the
 * robot code calls runs the same code as on the robot. A simulated motor (TrcSimMotor) gets the voltage of the firmware
 * and moves the mechanism with it. As in TrcSimMotor, a positive power always moves the mechanism in its positive
 * direction, whether the motor is inverted or not.
 * <p>
 * The firmware runs when WPILib's simulated clock runs: every millisecond if the clock is stepped, otherwise once per
 * loop of the robot code.
 * <p>
 * The simulation of REV has no current limit in the reverse direction and reports 0 A there. So the limit and
 * getMotorCurrent come from the simulated motor.
 * <p>
 * The simulation does not represent these:
 * - The filter of the measured velocity is faster (7 msec) than the one of a real SPARK MAX, so don't tune its velocity
 *   control here.
 * - The direction of a follower.
 * - TrcSimMotor.setTimingVariation doesn't change the timing of this motor.
 * - An absolute encoder wired to the SPARK MAX: FrcMotorActuator reads the position of the mechanism instead.
 */
public class FrcSimSparkMax extends FrcCANSparkMax
{
    private final TrcSimMotor simMotor;
    private final SparkMaxSim sparkSim;
    private final SparkLimitSwitchSim revLimitSwitchSim;
    private final SparkLimitSwitchSim fwdLimitSwitchSim;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param canId specifies the CAN ID of the device.
     * @param canBusName specifies the CAN Bus name the motor is connected to, null for the default.
     * @param brushless specifies true if the motor is brushless, false otherwise.
     * @param mechanism specifies the mechanism the motor moves, null if none: the motor spins freely, or follows
     *        another motor.
     * @param sensors specifies external sensors, can be null if none.
     */
    public FrcSimSparkMax(
        String instanceName, int canId, String canBusName, boolean brushless, TrcSimMechanism mechanism,
        TrcMotor.ExternalSensors sensors)
    {
        super(instanceName, canId, canBusName, brushless, sensors);
        // TrcSimulator has the battery of the whole robot.
        REVSim.autoWriteRobotControllerVoltage(false);
        simMotor = new TrcSimMotor(instanceName + ".sim", mechanism);
        // The firmware needs the motor to calculate its current.
        sparkSim = new SparkMaxSim(motor, simMotor.getMotorModel());
        revLimitSwitchSim = new SparkLimitSwitchSim(motor, false);
        fwdLimitSwitchSim = new SparkLimitSwitchSim(motor, true);
        simMotor.setPidOutputInVolts(false);
        simMotor.setVoltageSource(this::step);
    }   //FrcSimSparkMax

    /**
     * This method tells the firmware what its sensors measure. It is called in every step of the simulation.
     *
     * @param batteryVoltage specifies the battery voltage in volts.
     * @param position specifies the reading of the encoder in rotations.
     * @param velocity specifies the velocity of the motor in rotations per second.
     * @param atRevLimit specifies true if the mechanism is at its lower hard stop.
     * @param atFwdLimit specifies true if the mechanism is at its upper hard stop.
     * @return voltage in volts that the firmware applies to the motor.
     */
    private double step(
        double batteryVoltage, double position, double velocity, boolean atRevLimit, boolean atFwdLimit)
    {
        sparkSim.setBusVoltage(batteryVoltage);
        revLimitSwitchSim.setPressed(atRevLimit);
        fwdLimitSwitchSim.setPressed(atFwdLimit);
        return sparkSim.iterate(RotationsPerSecond.of(velocity), Rotations.of(position)).in(Volts);
    }   //step

    /**
     * This method resets the motor controller configurations to factory default so that everything is at known state.
     */
    @Override
    public void resetFactoryDefault()
    {
        super.resetFactoryDefault();
        // A hard stop is only a limit switch if the robot code enables one. The factory default is enabled.
        disableMotorRevLimitSwitch();
        disableMotorFwdLimitSwitch();
        simMotor.resetFactoryDefault();
    }   //resetFactoryDefault

    /**
     * This method sets the current limit of the motor.
     *
     * @param currentLimit specifies the current limit in amperes.
     * @param triggerThresholdCurrent not supported by this motor controller.
     * @param triggerThresholdTime not supported by this motor controller.
     */
    @Override
    public void setCurrentLimit(double currentLimit, double triggerThresholdCurrent, double triggerThresholdTime)
    {
        super.setCurrentLimit(currentLimit, triggerThresholdCurrent, triggerThresholdTime);
        simMotor.setCurrentLimit(currentLimit, triggerThresholdCurrent, triggerThresholdTime);
    }   //setCurrentLimit

    /**
     * This method returns the motor current.
     *
     * @return motor current in amperes, never negative.
     */
    @Override
    public double getMotorCurrent()
    {
        return Math.abs(simMotor.getMotorCurrent());
    }   //getMotorCurrent

    /**
     * This method enables/disables motor brake mode. When not enabled, the motor coasts while its power is 0.
     *
     * @param enabled specifies true to enable brake mode, false otherwise.
     */
    @Override
    public void setBrakeModeEnabled(boolean enabled)
    {
        super.setBrakeModeEnabled(enabled);
        simMotor.setBrakeModeEnabled(enabled);
    }   //setBrakeModeEnabled

    /**
     * This method resets the motor position sensor, typically an encoder.
     *
     * @param position specifies the motor position in rotations.
     * @param hardware specifies true to reset the encoder of the motor, false to only remember the position.
     */
    @Override
    public void resetMotorPosition(double position, boolean hardware)
    {
        // The simulation of REV takes over the position it gets in every step, so both need the same zero position.
        if (hardware) simMotor.resetMotorPosition(position);
        super.resetMotorPosition(position, hardware);
    }   //resetMotorPosition

    /**
     * This method sets this motor to follow another motor. If that is a simulated SPARK MAX and the scale is 1.0, this
     * motor drives the mechanism of the other motor with it, instead of its own.
     *
     * @param otherMotor specifies the other motor to follow.
     * @param inverted specifies true if this motor is inverted from the motor it is following, false otherwise.
     * @param scale specifies the value scale for the follower motor, 1.0 by default.
     */
    @Override
    public void follow(TrcMotor otherMotor, boolean inverted, double scale)
    {
        super.follow(otherMotor, inverted, scale);
        if (scale == 1.0 && otherMotor instanceof FrcSimSparkMax)
        {
            simMotor.follow(((FrcSimSparkMax) otherMotor).simMotor, inverted, scale);
        }
    }   //follow

}   //class FrcSimSparkMax
