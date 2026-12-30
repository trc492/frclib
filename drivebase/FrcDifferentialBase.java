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

import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.drivebase.TrcDifferentialDrive;
import trclib.simulation.TrcSimDifferentialDrive;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimulator;

/**
 * This class creates the FrcDifferential drive base subsystem that consists of wheel motors and related objects for
 * driving a differential robot.
 */
public class FrcDifferentialBase extends FrcRobotBase
{
    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robotInfo specifies the Differential Robot Info.
     */
    public FrcDifferentialBase(RobotInfo robotInfo)
    {
        super(robotInfo);
        TrcDifferentialDrive driveBase;
        int numMotors = robotInfo.driveMotorNames.length;

        switch (numMotors)
        {
            case 2:
                driveBase = new TrcDifferentialDrive(
                    robotInfo.baseParams.wheelBaseWidth,
                    driveMotors[MotorIndex.FrontLeft.value], driveMotors[MotorIndex.FrontRight.value]);
                break;

            case 4:
                driveBase = new TrcDifferentialDrive(
                    robotInfo.baseParams.wheelBaseWidth,
                    driveMotors[MotorIndex.FrontLeft.value], driveMotors[MotorIndex.FrontRight.value],
                    driveMotors[MotorIndex.BackLeft.value], driveMotors[MotorIndex.BackRight.value]);
                break;

            case 6:
                driveBase = new TrcDifferentialDrive(
                    robotInfo.baseParams.wheelBaseWidth,
                    driveMotors[MotorIndex.FrontLeft.value], driveMotors[MotorIndex.FrontRight.value],
                    driveMotors[MotorIndex.BackLeft.value], driveMotors[MotorIndex.BackRight.value],
                    driveMotors[MotorIndex.CenterLeft.value], driveMotors[MotorIndex.CenterRight.value]);
                break;

            default:
                throw new IllegalArgumentException("Differential Drive only supports 2, 4 or 6 motors.");
        }

        TrcSimMechanism[] simWheels = getSimMechanisms(robotInfo.driveMotorNames);
        if (simWheels != null)
        {
            TrcSimulator.setDriveBase(
                new TrcSimDifferentialDrive(simWheels, robotInfo.baseParams.wheelBaseWidth));
        }
        configDriveBase(driveBase);
    }   //FrcDifferentialBase

}   //class FrcDifferentialBase
