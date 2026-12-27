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

import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.opmode.OpMode;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;

import java.io.IOException;
import java.io.InputStream;

import frclib.driverio.FrcDashboard;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcBuildInfo;
import trclib.robotcore.TrcCANBus;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcLoopProfiler;
import trclib.robotcore.TrcPeriodicThread;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcRobot.RobotMode;
import trclib.robotcore.TrcRobot.RunMode;
import trclib.robotcore.TrcTaskMgr;
import trclib.robotcore.TrcWatchdogMgr;
import trclib.simulation.TrcSimulator;
import trclib.timer.TrcTimer;

/**
 * This class implements a cooperative multitasking robot on top of the WPILib opmode framework (OpModeRobot). WPILib
 * owns the main loop, which runs at a fixed period. This class runs the TRC framework inside it: the tasks registered
 * with TrcTaskMgr, the event callbacks and the robot mode objects (see setupRobotModes). Each robot mode object is
 * published to the Driver Station as an opmode.
 * <p>
 * The subclass creates and initializes the robot in its constructor, and calls setupRobotModes there. The constructor
 * runs on the main robot thread, the thread that also runs the loop.
 * <p>
 * Order of a loop: PRE_PERIODIC tasks, event callbacks, robotModePeriodic, the robot mode's periodic, POST_PERIODIC
 * tasks. On a mode change, before the loop: STOP tasks, stopMode, robotStopMode of the previous mode, then
 * robotStartMode, startMode, START tasks of the new mode.
 */
public abstract class FrcRobot extends OpModeRobot
{
    private static final String moduleName = FrcRobot.class.getSimpleName();
    private static final boolean debugLoopTimeEnabled = false;
    private static final boolean dashboardEnabled = true;
    private static final double DEF_LOOP_PERIOD = 0.01;     //in sec (100 Hz)
    /**
     * The default CAN bus of CAN devices created without a CAN bus name. Robot code can override it: call
     * TrcCANBus.setDefaultBusName at the beginning of its constructor, before creating any CAN device.
     */
    public static final String DEF_CANBUS_NAME = "can_s0";
    private static final double SLOW_LOOP_INTERVAL = 0.05;  //in sec (20 Hz)

    /**
     * This method is called to prepare the robot before a robot mode is about to start.
     *
     * @param runMode specifies the current run mode.
     * @param prevMode specifies the previous run mode.
     */
    public abstract void robotStartMode(RunMode runMode, RunMode prevMode);

    /**
     * This method is called to prepare the robot right after a robot mode has been stopped.
     *
     * @param runMode specifies the current run mode.
     * @param nextMode specifies the next run mode.
     */
    public abstract void robotStopMode(RunMode runMode, RunMode nextMode);

    /**
     * This method is called periodically in the specified run mode. This is typically used to execute periodic tasks
     * that's common to all run modes.
     *
     * @param runMode specifies the current run mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    public abstract void robotModePeriodic(RunMode runMode, boolean slowPeriodicLoop);

    /**
     * This class is the WPILib opmode that runs a robot mode object. WPILib creates a new one each time the opmode is
     * selected, but the robot mode object is created once and lives as long as the robot program.
     */
    private class ModeOpMode implements OpMode
    {
        private final RunMode runMode;
        private final RobotMode robotMode;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param runMode specifies the run mode of the opmode.
         * @param robotMode specifies the robot mode object to run.
         */
        private ModeOpMode(RunMode runMode, RobotMode robotMode)
        {
            this.runMode = runMode;
            this.robotMode = robotMode;
        }   //ModeOpMode

        /**
         * This method is called once when the robot is enabled with this opmode selected. There is no end method: the
         * mode is stopped by the change to the next mode, which happens in the same loop.
         */
        @Override
        public void start()
        {
            try
            {
                changeMode(runMode);
            }
            catch (Exception e)
            {
                handleException(e);
                throw e;
            }
        }   //start

        /**
         * This method is called periodically while the opmode is running, after enabledPeriodic.
         */
        @Override
        public void periodic()
        {
            try
            {
                runModePeriodic(robotMode);
            }
            catch (Exception e)
            {
                handleException(e);
                throw e;
            }
        }   //periodic

    }   //class ModeOpMode

    private final TrcDbgTrace globalTracer;
    private final FrcDashboard dashboard;
    private final String robotName;
    private static FrcRobot instance;
    private final Thread robotThread;
    private final long robotInitStartNanoTime;
    private TrcWatchdogMgr.Watchdog robotThreadWatchdog;
    private boolean robotInitCompleted = false;

    private final TrcLoopProfiler robotMainLoopProfiler = new TrcLoopProfiler(moduleName);
    private static long loopCounter = 0;
    private static long slowLoopCounter = 0;
    private double nextSlowLoopTime = 0.0;
    private double modeElapsedTime = 0.0;
    private boolean slowPeriodicLoop = false;
    private boolean loopBegun = false;
    private RunMode currMode = RunMode.INVALID_MODE;

    private RobotMode teleOpMode = null;
    private RobotMode autoMode = null;
    private RobotMode testMode = null;
    private RobotMode disabledMode = null;
    private boolean robotModesSet = false;
    private TrcEvent commStatusEvent = null;
    private TrcEvent.Callback commStatusEventCallback = null;
    private boolean prevCommStatus = false;

    /**
     * Constructor: Creates an instance of the object with the default loop period of 10 msec (100 Hz).
     *
     * @param robotName specifies the robot name.
     */
    public FrcRobot(String robotName)
    {
        this(robotName, DEF_LOOP_PERIOD);
    }   //FrcRobot

    /**
     * Constructor: Creates an instance of the object. WPILib runs the loop at a fixed period that cannot be changed
     * afterwards. Call getPeriod to get it.
     *
     * @param robotName specifies the robot name.
     * @param loopPeriod specifies the main loop period in seconds, must be greater than 0. It should be longer than
     *        the time a loop normally takes, or WPILib reports loop overruns.
     */
    public FrcRobot(String robotName, double loopPeriod)
    {
        super(validateLoopPeriod(loopPeriod));

        if (instance != null)
        {
            throw new RuntimeException("FrcRobot has already been instantiated.");
        }
        // All trclib times (TrcTimer, trace and data logs, timestamps) run on the WPILib monotonic clock, which is in
        // nanoseconds. Set it before any timer is set: changing it moves all times.
        TrcTimer.setPlatformTimeSource(RobotController::getMonotonicTime);
        this.robotInitStartNanoTime = TrcTimer.getNanoTime();
        TrcRobot.setBatteryVoltageSupplier(RobotController::getBatteryVoltage);
        TrcCANBus.setDefaultBusName(DEF_CANBUS_NAME);
        if (isSimulation())
        {
            // Simulated motors only run while the robot is enabled, and the battery voltage drops with their current.
            TrcSimulator.setPlatformHooks(RobotState::isEnabled, SystemcoreSim::setVInVoltage);
        }
        //
        // Must be done before instantiating TrcDbgTrace.
        //
        this.globalTracer = new TrcDbgTrace(moduleName, new FrcDbgLog());
        this.dashboard = FrcDashboard.getInstance();
        this.robotName = robotName;
        instance = this;
        dashboard.clearDisplay();
        printBanner();

        this.robotThread = Thread.currentThread();
        this.robotThreadWatchdog = TrcWatchdogMgr.registerWatchdog(robotThread.getName() + ".watchdog");
        TrcEvent.registerEventCallback();
        // The robot code normally closes the logs at a mode change. This closes a log still open when the program
        // exits normally (e.g. closing the simulator), so its last buffered data is written.
        Runtime.getRuntime().addShutdownHook(new Thread(this::closeLogs, moduleName + ".shutdown"));
    }   //FrcRobot

    /**
     * This method checks the loop period before it is passed to WPILib.
     *
     * @param loopPeriod specifies the main loop period in seconds.
     * @return the same loop period.
     * @throws IllegalArgumentException if the loop period is not greater than 0.
     */
    private static double validateLoopPeriod(double loopPeriod)
    {
        if (!(loopPeriod > 0.0))
        {
            throw new IllegalArgumentException(
                moduleName + ": loopPeriod must be greater than 0 (" + loopPeriod + "), WPILib cannot run a free " +
                "running loop.");
        }

        return loopPeriod;
    }   //validateLoopPeriod

    /**
     * This method returns the saved instance. This is a static method. So other class can get to this class instance
     * by calling getInstance(). This is very useful for other classes that need to access the public fields and
     * methods.
     *
     * @return save instance of this class.
     */
    public static FrcRobot getInstance()
    {
        return instance;
    }   //getInstance

    /**
     * This method returns the robot name.
     *
     * @return robot name.
     */
    @Override
    public String toString()
    {
        return robotName;
    }   //toString

    /**
     * This method delays the specified time and crash the program with a given message.
     *
     * @param delay specifies delay in seconds.
     * @param msg specifies the RuntimeException message.
     */
    public static void delayCrash(double delay, String msg)
    {
        TrcTimer timer = new TrcTimer("DelayCrash");
        timer.set(
            delay,
            (ctxt, canceled) ->
            {
                DataLogManager.getLog().flush();
                throw new RuntimeException(msg);
            }, null);
    }   //delayCrash

    /**
     * This method returns the dashboard object.
     *
     * @return dashboard object.
     */
    public FrcDashboard getDashboard()
    {
        return dashboard;
    }   //getDashboard

    /**
     * This method returns the loop counter. This is very useful for code to determine if it is called
     * multiple times in the same loop. For example, it can be used to optimize sensor access so that if
     * the sensor is accessed in the same loop, there is no reason to create a new bus transaction to get "fresh"
     * data from the sensor.
     *
     * @return loop counter value.
     */
    public static long getLoopCounter()
    {
        return loopCounter;
    }   //getLoopCounter

    /**
     * This method returns the slow loop counter. This is very useful for code to determine if it is called
     * multiple times in the same slow loop. For example, it can be used to optimize sensor access so that if
     * the sensor is accessed in the same loop, there is no reason to create a new bus transaction to get "fresh"
     * data from the sensor.
     *
     * @return slow loop counter value.
     */
    public static long getSlowLoopCounter()
    {
        return slowLoopCounter;
    }   //getSlowLoopCounter

    /**
     * This method returns the current run mode.
     *
     * @return current run mode.
     */
    public RunMode getCurrentRunMode()
    {
        return currMode;
    }   //getCurrentRunMode

    /**
     * This method is called by the subclass once, in its constructor, to set up various robot mode objects. It
     * publishes the TeleOp, Autonomous and Test mode objects to the Driver Station as the opmodes "TeleOp", "Auto" and
     * "Test". Test is a Utility opmode in WPILib. The Disabled mode object runs whenever no opmode is running.
     *
     * @param teleOpMode specifies the TeleOp mode object, null if none.
     * @param autoMode specifies the Autonomous mode object, null if none.
     * @param testMode specifies the Test mode object, null if none.
     * @param disabledMode specifies the Disabled mode object, null if none.
     */
    public void setupRobotModes(RobotMode teleOpMode, RobotMode autoMode, RobotMode testMode, RobotMode disabledMode)
    {
        if (robotModesSet)
        {
            throw new IllegalStateException("Robot modes have already been set up.");
        }

        this.teleOpMode = teleOpMode;
        this.autoMode = autoMode;
        this.testMode = testMode;
        this.disabledMode = disabledMode;
        robotModesSet = true;

        addModeOpMode(org.wpilib.hardware.hal.RobotMode.TELEOPERATED, "TeleOp", RunMode.TELEOP_MODE, teleOpMode);
        addModeOpMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS, "Auto", RunMode.AUTO_MODE, autoMode);
        addModeOpMode(org.wpilib.hardware.hal.RobotMode.UTILITY, "Test", RunMode.TEST_MODE, testMode);
        publishOpModes();
    }   //setupRobotModes

    /**
     * This method adds the opmode that runs the specified robot mode object. It does nothing if there is none.
     *
     * @param wpilibMode specifies the WPILib robot mode the opmode is selected in.
     * @param name specifies the opmode name on the Driver Station.
     * @param runMode specifies the run mode of the opmode.
     * @param robotMode specifies the robot mode object to run, null if none.
     */
    private void addModeOpMode(
        org.wpilib.hardware.hal.RobotMode wpilibMode, String name, RunMode runMode, RobotMode robotMode)
    {
        if (robotMode != null)
        {
            addOpMode(wpilibMode, name, () -> new ModeOpMode(runMode, robotMode));
        }
    }   //addModeOpMode

    /**
     * This method returns the TeleOp robot mode object.
     *
     * @return TeleOp robot mode object or null if not yet set.
     */
    public RobotMode getTeleOpMode()
    {
        return teleOpMode;
    }   //getTeleOpMode

    /**
     * This method returns the Autonomous robot mode object.
     *
     * @return Autonomous robot mode object or null if not yet set.
     */
    public RobotMode getAutoMode()
    {
        return autoMode;
    }   //getAutoMode

    /**
     * This method returns the Test robot mode object.
     *
     * @return Test robot mode object or null if not yet set.
     */
    public RobotMode getTestMode()
    {
        return testMode;
    }   //getTestMode

    /**
     * This method returns the Disabled robot mode object.
     *
     * @return Disabled robot mode object or null if not yet set.
     */
    public RobotMode getDisabledMode()
    {
        return disabledMode;
    }   //getDisabledMode

    /**
     * This method sends a heart beat to the main robot thread watchdog. This is important if during robot init time
     * that the user code decided to synchronously busy wait for something, it must periodically call this method to
     * prevent the watchdog from complaining.
     */
    public void sendWatchdogHeartBeat()
    {
        if (Thread.currentThread() == robotThread)
        {
            if (robotThreadWatchdog != null)
            {
                TrcEvent.performEventCallback();
                robotThreadWatchdog.sendHeartBeat();
            }
            else
            {
                globalTracer.traceWarn(moduleName, "Robot thread watchdog has not been created yet.");
                TrcDbgTrace.printThreadStack();
            }
        }
        else
        {
            globalTracer.traceWarn(moduleName, "Caller must be on the main robot thread to call this.");
            TrcDbgTrace.printThreadStack();
        }
    }   //sendWatchdogHeartBeat

    /**
     * This method returns the Comm Status.
     *
     * @return true if comm is still active, false if we lost comm.
     */
    public boolean getCommStatus()
    {
        // If there is a brownout, isSysActive also returns false but it doesn't mean we lost comm.
        // We lost comm only if both isSysActive and isBrownedOut are false.
        return RobotController.isSysActive() || RobotController.isBrownedOut();
    }   //getCommStatus

    /**
     * This method enables/disables Comm Status monitoring. This is very useful for detecting comm lost or comm
     * reconnect.
     *
     * @param callback specifies the callback handler to enable Comm Status monitoring, null to disable.
     */
    public void setCommStatusMonitorEnabled(TrcEvent.Callback callback)
    {
        if (callback != null)
        {
            commStatusEvent = new TrcEvent("CommStatus");
            prevCommStatus = getCommStatus();
        }
        else
        {
            commStatusEvent = null;
        }
        this.commStatusEventCallback = callback;
    }   //setCommStatusMonitorEnabled

    /**
     * This method returns the commStatusEvent object if Comm Status Monitor is enabled.
     *
     * @return commStatusEvent object, null if Comm Status Monitor is not enabled.
     */
    public TrcEvent getCommStatusEvent()
    {
        return commStatusEvent;
    }   //getCommStatusEvent

    //
    // Overrides OpModeRobot methods. They are final because the TRC framework runs in them: the season code goes in
    // robotStartMode, robotStopMode, robotModePeriodic and the robot mode objects.
    //

    /**
     * This method is called by WPILib when the robot becomes disabled, including once when the program starts.
     */
    @Override
    public final void disabledStart()
    {
        try
        {
            // Already in Disabled mode if the robot was enabled without a running opmode.
            if (currMode != RunMode.DISABLED_MODE)
            {
                changeMode(RunMode.DISABLED_MODE);
            }
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //disabledStart

    /**
     * This method is called by WPILib periodically while the robot is disabled.
     */
    @Override
    public final void disabledPeriodic()
    {
        try
        {
            beginLoop();
            runModePeriodic(disabledMode);
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //disabledPeriodic

    /**
     * This method is called by WPILib periodically while an opmode is running, before the periodic method of the
     * opmode.
     */
    @Override
    public final void enabledPeriodic()
    {
        try
        {
            beginLoop();
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //enabledPeriodic

    /**
     * This method is called by WPILib at the end of every loop.
     */
    @Override
    public final void robotPeriodic()
    {
        try
        {
            if (!loopBegun)
            {
                // Neither disabledPeriodic nor enabledPeriodic was called: the robot is enabled but no opmode is
                // running (none selected, or an unknown one). WPILib doesn't call disabledStart in this case, so stop
                // the previous mode here, or it would keep the robot moving.
                if (currMode != RunMode.DISABLED_MODE)
                {
                    globalTracer.traceWarn(moduleName, "Robot is enabled without an opmode, running Disabled mode.");
                    changeMode(RunMode.DISABLED_MODE);
                }
                beginLoop();
                runModePeriodic(disabledMode);
            }
            endLoop();
        }
        catch (Exception e)
        {
            handleException(e);
            throw e;
        }
    }   //robotPeriodic

    /**
     * This method is called by WPILib at the end of every loop when the program runs in simulation. It advances the
     * simulated motors. Override it to simulate more (e.g. sensors), and call super.simulationPeriodic first.
     */
    @Override
    public void simulationPeriodic()
    {
        TrcSimulator.update();
    }   //simulationPeriodic

    /**
     * This method is called to shut down the TRC framework and release the WPILib resources. WPILib doesn't call it
     * when the robot program ends because the process exits. It must be called on the thread that created the object.
     */
    @Override
    public void close()
    {
        TrcEvent.unregisterEventCallback();
        if (robotThreadWatchdog != null)
        {
            robotThreadWatchdog.unregister();
            robotThreadWatchdog = null;
        }
        TrcPeriodicThread.setRobotInitialized(false);
        TrcMotor.clearOdometryMotorsList(true);
        dashboard.terminateDashboardTask();
        TrcTaskMgr.shutdown();
        TrcSimulator.shutdown();
        closeLogs();
        instance = null;
        super.close();
    }   //close

    /**
     * This method returns the robot mode object of the specified run mode.
     *
     * @param runMode specifies the run mode.
     * @return robot mode object, null if none.
     */
    private RobotMode getRobotModeObject(RunMode runMode)
    {
        return switch (runMode)
        {
            case DISABLED_MODE -> disabledMode;
            case AUTO_MODE -> autoMode;
            case TELEOP_MODE -> teleOpMode;
            case TEST_MODE -> testMode;
            default -> null;
        };
    }   //getRobotModeObject

    /**
     * This method stops the current mode and starts the specified mode. It also restarts the mode if it is the same as
     * the current mode. The first mode change marks the end of the robot initialization.
     *
     * @param newMode specifies the mode to start.
     */
    private void changeMode(RunMode newMode)
    {
        final RunMode prevMode = currMode;
        long startNanoTime;
        RobotMode robotMode;

        if (!robotInitCompleted)
        {
            // The subclass constructor has finished, tell all periodic threads to start running.
            robotMainLoopProfiler.recordProfilePointElapsedTime("RobotInit", robotInitStartNanoTime, false);
            TrcPeriodicThread.setRobotInitialized(true);
            robotInitCompleted = true;
        }

        currMode = newMode;
        globalTracer.traceInfo(moduleName, "*** Transitioning from " + prevMode + " to " + currMode + " ***");

        if (prevMode != RunMode.INVALID_MODE)
        {
            //
            // Execute all stop tasks for previous mode.
            //
            globalTracer.traceDebug(moduleName, "Running %s.stopTask.", prevMode);
            startNanoTime = TrcTimer.getNanoTime();
            TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.STOP_TASK, prevMode, false);
            robotMainLoopProfiler.recordProfilePointElapsedTime("StopTask", startNanoTime, true);
            //
            // Stop previous mode.
            //
            globalTracer.traceDebug(moduleName, "Running %s.stopMode.", prevMode);
            startNanoTime = TrcTimer.getNanoTime();
            robotMode = getRobotModeObject(prevMode);
            if (robotMode != null)
            {
                robotMode.stopMode(prevMode, currMode);
            }
            robotMainLoopProfiler.recordProfilePointElapsedTime("StopMode", startNanoTime, true);
            //
            // Run robotStopMode for the previous mode.
            //
            globalTracer.traceDebug(moduleName, "Running %s.robotStopMode.", prevMode);
            startNanoTime = TrcTimer.getNanoTime();
            robotStopMode(prevMode, currMode);
            robotMainLoopProfiler.recordProfilePointElapsedTime("RobotStopMode", startNanoTime, true);

            if (debugLoopTimeEnabled)
            {
                TrcTaskMgr.printAllRegisteredTasks();
            }
        }

        TrcRobot.setRunMode(currMode);
        TrcTimer.recordModeStartTime();
        if (currMode != RunMode.DISABLED_MODE)
        {
            // Mark the mode start (e.g. the match start in Autonomous) for the trace log and data log names. The logs
            // are usually opened earlier, in Disabled mode.
            TrcDbgTrace.markModeStart();
            TrcDataLog.markModeStart();
        }
        //
        // Run robotStartMode for the current mode.
        //
        globalTracer.traceDebug(moduleName, "Running %s.robotStartMode.", currMode);
        startNanoTime = TrcTimer.getNanoTime();
        robotStartMode(currMode, prevMode);
        robotMainLoopProfiler.recordProfilePointElapsedTime("RobotStartMode", startNanoTime, true);
        //
        // Start current mode.
        //
        globalTracer.traceDebug(moduleName, "Running %s.startMode.", currMode);
        startNanoTime = TrcTimer.getNanoTime();
        robotMode = getRobotModeObject(currMode);
        if (robotMode != null)
        {
            robotMode.startMode(prevMode, currMode);
        }
        robotMainLoopProfiler.recordProfilePointElapsedTime("StartMode", startNanoTime, true);
        //
        // Execute all start tasks for current mode.
        //
        globalTracer.traceDebug(moduleName, "Running %s.startTask.", currMode);
        startNanoTime = TrcTimer.getNanoTime();
        TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.START_TASK, currMode, false);
        robotMainLoopProfiler.recordProfilePointElapsedTime("StartTask", startNanoTime, true);
        //
        // Reset all performance counters for the mode. The first loop of the mode is a slow loop.
        //
        loopCounter = 0;
        slowLoopCounter = 0;
        nextSlowLoopTime = 0.0;
    }   //changeMode

    /**
     * This method runs the part of the loop before the periodic method of the robot mode: loop timing, Comm Status
     * Monitor, PRE_PERIODIC tasks, event callbacks and robotModePeriodic.
     */
    private void beginLoop()
    {
        loopBegun = true;
        TrcTaskMgr.beginMainLoop(getPeriod());
        robotMainLoopProfiler.recordLoopStartTime();
        modeElapsedTime = TrcTimer.getModeElapsedTime();
        double currTime = robotMainLoopProfiler.getLoopStartTime();
        slowPeriodicLoop = currTime >= nextSlowLoopTime;

        loopCounter++;
        if (slowPeriodicLoop)
        {
            // Schedule from the previous due time, so the average rate is right even if the slow loop interval is not
            // a multiple of the loop period. Start over from the current time if it is late by an interval or more.
            nextSlowLoopTime += SLOW_LOOP_INTERVAL;
            if (nextSlowLoopTime <= currTime)
            {
                nextSlowLoopTime = currTime + SLOW_LOOP_INTERVAL;
            }
            slowLoopCounter++;
        }
        // Comm Status Monitor is enabled.
        if (commStatusEventCallback != null)
        {
            boolean commStatus = getCommStatus();

            if (prevCommStatus ^ commStatus)
            {
                globalTracer.traceInfo(
                    moduleName,
                    "***** CommStatus: Comm is " + (commStatus? "connected": "disconnected") + ". *****");
                commStatusEvent.setCallback(commStatusEventCallback, commStatus);
                commStatusEvent.signal();
                prevCommStatus = commStatus;
            }
        }
        //
        // PrePeriodic.
        //
        globalTracer.traceDebug(moduleName, "Running prePeriodicTask.");
        long startNanoTime = TrcTimer.getNanoTime();
        TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK, currMode, slowPeriodicLoop);
        robotMainLoopProfiler.recordProfilePointElapsedTime("PrePeriodicTask", startNanoTime, true);
        //
        // Perform event callback here because pre-periodic tasks have finished processing sensor inputs and
        // may have signaled events. We will do all the callbacks before running periodic code.
        //
        TrcEvent.performEventCallback();

        startNanoTime = TrcTimer.getNanoTime();
        robotModePeriodic(currMode, slowPeriodicLoop);
        robotMainLoopProfiler.recordProfilePointElapsedTime("RobotModePeriodic", startNanoTime, true);
    }   //beginLoop

    /**
     * This method runs the periodic method of the specified robot mode object.
     *
     * @param robotMode specifies the robot mode object, null if none.
     */
    private void runModePeriodic(RobotMode robotMode)
    {
        globalTracer.traceDebug(moduleName, "Running periodic.");
        long startNanoTime = TrcTimer.getNanoTime();
        if (robotMode != null)
        {
            robotMode.periodic(modeElapsedTime, slowPeriodicLoop);
        }
        robotMainLoopProfiler.recordProfilePointElapsedTime("Periodic", startNanoTime, true);
    }   //runModePeriodic

    /**
     * This method runs the part of the loop after the periodic method of the robot mode: POST_PERIODIC tasks, the
     * dashboard running time and the watchdog heart beat. WPILib also checks for loop overruns, but it cannot tell
     * which task is slow.
     */
    private void endLoop()
    {
        loopBegun = false;
        //
        // PostPeriodic.
        //
        globalTracer.traceDebug(moduleName, "Running postPeriodicTask.");
        long startNanoTime = TrcTimer.getNanoTime();
        TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.POST_PERIODIC_TASK, currMode, slowPeriodicLoop);
        robotMainLoopProfiler.recordProfilePointElapsedTime("PostPeriodicTask", startNanoTime, true);

        startNanoTime = TrcTimer.getNanoTime();
        if (dashboardEnabled && slowPeriodicLoop)
        {
            //
            // Only update dashboard running time at periodic rate.
            //
            dashboard.displayPrintf(
                0, "[%3d:%06.3f] %s", (int)(modeElapsedTime/60), modeElapsedTime%60, currMode);
        }
        robotMainLoopProfiler.recordProfilePointElapsedTime("UpdateTask", startNanoTime, true);

        TrcTaskMgr.endMainLoop();
        robotThreadWatchdog.sendHeartBeat();
    }   //endLoop

    /**
     * This method is called when the loop throws an exception, before it is thrown on to WPILib, which ends the robot
     * program. It records the exception in the trace log and closes the logs.
     *
     * @param e specifies the exception.
     */
    private void handleException(Exception e)
    {
        globalTracer.traceFatal(moduleName, "Caught unexpected exception:\n" + e);
        TrcDbgTrace.printExceptionStack(e);
        closeLogs();
    }   //handleException

    /**
     * This method closes the trace log and the data log if they are still open, so their last buffered data is written.
     */
    private void closeLogs()
    {
        if (TrcDbgTrace.isTraceLogOpened())
        {
            globalTracer.traceWarn(moduleName, "Trace log still open at exit, closing it.");
            TrcDbgTrace.closeTraceLog(null);
        }

        if (TrcDataLog.isOpen())
        {
            globalTracer.traceWarn(moduleName, "Data log still open at exit, closing it.");
            TrcDataLog.close(null);
        }
    }   //closeLogs

    /**
     * This method prints the robot name and the build info to the trace log.
     */
    private void printBanner()
    {
        TrcBuildInfo buildInfo = TrcBuildInfo.getBuildInfo();
        StringBuilder banner = new StringBuilder(
            "\n****************************************\n" +
            "*** Host Name:\t" + getHostName() + "\n" +
            "*** Robot Name:\t" + robotName + "\n");

        if (buildInfo != null)
        {
            banner.append(
                "*** Build Host:\t" + buildInfo.buildHost + "\n" +
                "*** Build User:\t" + buildInfo.buildUser + "\n" +
                "*** Build Time:\t" + buildInfo.buildTimestamp + "\n" +
                "*** Build Branch:\t" + buildInfo.buildBranch);
        }
        banner.append("\n****************************************\n");
        globalTracer.traceInfo(moduleName, banner.toString());
    }   //printBanner

    /**
     * This method prints the performance metrics of all loops and taska.
     *
     * @param tracer specifies the tracer to be used for printing the performance metrics.
     */
    public void printPerformanceMetrics(TrcDbgTrace tracer)
    {
        robotMainLoopProfiler.printPerformanceMetrics(tracer);
        TrcTaskMgr.printTaskPerformanceMetrics();
    }   //printPerformanceMetrics

    /**
     * This method returns the host name of the robot controller.
     *
     * @return host name.
     */
    private String getHostName()
    {
        String hostName = null;

        try
        {
            byte[] buff = new byte[256];
            Process proc = Runtime.getRuntime().exec(new String[] {"hostname"});
            InputStream inStream = proc.getInputStream();
            int length = inStream.read(buff, 0, buff.length);
            if (length > 0)
            {
                hostName = new String(buff, 0, length).trim();
            }
        }
        catch(IOException e)
        {
            e.printStackTrace();
        }

        return hostName;
    }   //getHostName

}   //class FrcRobot
