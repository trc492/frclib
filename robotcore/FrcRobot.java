/*
 * Copyright (c) 2015 Titan Robotics Club (http://www.titanrobotics.com)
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

package frclib.robotcore;

import frclib.drivebase.FrcRobotBase;
import frclib.driverio.FrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcRobot;

/**
 * This class is the FRC platform's robot class. It adds the FRC drive base and dashboard to TrcRobot, which does
 * everything else. The season's robot class extends this class and calls setRobotBase after creating its drive base.
 */
public abstract class FrcRobot extends TrcRobot
{
    // Global objects.
    public final FrcDashboard dashboard;
    // Robot Drive.
    public FrcRobotBase.RobotInfo robotInfo = null;
    public FrcRobotBase robotBase = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robotName specifies the robot name.
     * @param params specifies the robot parameters.
     */
    protected FrcRobot(String robotName, Params params)
    {
        super(robotName, params);
        dashboard = FrcDashboard.getInstance();
        dashboard.clearDisplay();
    }   //FrcRobot

    /**
     * This method sets the robot info and robot base created by the season's drive base. Call it in the season's robot
     * constructor before creating the components that need them.
     *
     * @param robotInfo specifies the robot info.
     * @param robotBase specifies the robot base, null if there is no drive base.
     */
    protected void setRobotBase(FrcRobotBase.RobotInfo robotInfo, FrcRobotBase robotBase)
    {
        this.robotInfo = robotInfo;
        this.robotBase = robotBase;
        setDriveBase(robotBase != null? robotBase.driveBase: null);
    }   //setRobotBase

    /**
     * This method is called when a robot mode is about to start. It limits how fast the drive power changes in TeleOp,
     * if the robot info has a limit.
     *
     * @param runMode specifies the robot mode that is about to start.
     * @param prevMode specifies the previous robot mode.
     */
    @Override
    public void robotStartMode(RunMode runMode, RunMode prevMode)
    {
        if (runMode == RunMode.TELEOP_MODE && robotBase != null && robotInfo.driveOpenLoopRampRate != null)
        {
            for (TrcMotor motor: robotBase.driveMotors)
            {
                motor.setOpenLoopRampRate(robotInfo.driveOpenLoopRampRate);
            }
        }
        super.robotStartMode(runMode, prevMode);
    }   //robotStartMode

    /**
     * This method is called by cancelAll to cancel the drive base, including PID drive and Pure Pursuit drive.
     */
    @Override
    protected void cancelDriveBase()
    {
        // Whoever owns the drive base.
        if (robotBase != null) robotBase.cancel(robotBase.driveBase.getCurrentOwner());
    }   //cancelDriveBase

    /**
     * This method is called to shut down the TRC framework and release the WPILib resources.
     */
    @Override
    public void close()
    {
        dashboard.terminateDashboardTask();
        super.close();
    }   //close

}   //class FrcRobot
