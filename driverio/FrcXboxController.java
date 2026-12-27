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

package frclib.driverio;

import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.XboxController;

import java.util.HashMap;

import trclib.dataprocessor.TrcUtil;
import trclib.driverio.TrcGameController;
import trclib.robotcore.TrcDbgTrace;
import trclib.timer.TrcTimer;

public class FrcXboxController extends TrcGameController
{
    private static final int GAMEPAD_A                  = (1);
    private static final int GAMEPAD_B                  = (1 << 1);
    private static final int GAMEPAD_X                  = (1 << 2);
    private static final int GAMEPAD_Y                  = (1 << 3);
    private static final int GAMEPAD_LBUMPER            = (1 << 4);
    private static final int GAMEPAD_RBUMPER            = (1 << 5);
    private static final int GAMEPAD_DPAD_UP            = (1 << 6);
    private static final int GAMEPAD_DPAD_DOWN          = (1 << 7);
    private static final int GAMEPAD_DPAD_LEFT          = (1 << 8);
    private static final int GAMEPAD_DPAD_RIGHT         = (1 << 9);
    private static final int GAMEPAD_DPAD_UPLEFT        = (1 << 10);
    private static final int GAMEPAD_DPAD_DOWNLEFT      = (1 << 11);
    private static final int GAMEPAD_DPAD_UPRIGHT       = (1 << 12);
    private static final int GAMEPAD_DPAD_DOWNRIGHT     = (1 << 13);
    private static final int GAMEPAD_BACK               = (1 << 14);
    private static final int GAMEPAD_START              = (1 << 15);
    private static final int GAMEPAD_LSTICK_BTN         = (1 << 16);
    private static final int GAMEPAD_RSTICK_BTN         = (1 << 17);

    public enum ButtonType
    {
        A,
        B,
        X,
        Y,
        LeftBumper,
        RightBumper,
        DpadUp,
        DpadDown,
        DpadLeft,
        DpadRight,
        DpadUpLeft,
        DpadDownLeft,
        DpadUpRight,
        DpadDownRight,
        Back,
        Start,
        LeftStickButton,
        RightStickButton
    }   //enum ButtonType

    /**
     * This interface, if provided, will allow this class to do a notification callback when there are button
     * activities.
     */
    public interface ButtonEventHandler
    {
        /**
         * This method is called when button event is detected.
         *
         * @param buttonType specifies the button type that generates the event.
         * @param pressed specifies true if the button is pressed, false otherwise.
         */
        void buttonEvent(ButtonType buttonType, boolean pressed);

    }   //interface ButtonEventHandler

    private static final double DEF_DEADBAND_THRESHOLD = 0.15;
    private static HashMap<Integer, ButtonType> buttonTypeMap = null;
    public final XboxController gamepad;
    // Each rumble motor has its own timer, so they can run at the same time.
    private final TrcTimer[] rumbleTimers = new TrcTimer[RumbleType.values().length];
    private ButtonEventHandler buttonEventHandler = null;
    private int leftXSign = 1, leftYSign = 1;
    private int rightXSign = 1, rightYSign = 1;
    private int triggerSign = 1;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param port specifies the USB port the gamepad is plugged into.
     * @param deadbandThreshold specifies the deadband of the gamepad analog sticks.
     */
    public FrcXboxController(String instanceName, int port, double deadbandThreshold)
    {
        super(instanceName, deadbandThreshold);
        this.gamepad = new XboxController(port);
        // TrcGameController applies the deadband. Turn off the WPILib deadbands, which also rescale the axis values.
        gamepad.setLeftXDeadband(0.0);
        gamepad.setLeftYDeadband(0.0);
        gamepad.setRightXDeadband(0.0);
        gamepad.setRightYDeadband(0.0);
        gamepad.setLeftTriggerDeadband(0.0);
        gamepad.setRightTriggerDeadband(0.0);
        for (RumbleType type: RumbleType.values())
        {
            rumbleTimers[type.ordinal()] = new TrcTimer(instanceName + ".rumbleTimer." + type);
        }
        if (buttonTypeMap == null)
        {
            buttonTypeMap = new HashMap<>();
            buttonTypeMap.put(GAMEPAD_A, ButtonType.A);
            buttonTypeMap.put(GAMEPAD_B, ButtonType.B);
            buttonTypeMap.put(GAMEPAD_X, ButtonType.X);
            buttonTypeMap.put(GAMEPAD_Y, ButtonType.Y);
            buttonTypeMap.put(GAMEPAD_LBUMPER, ButtonType.LeftBumper);
            buttonTypeMap.put(GAMEPAD_RBUMPER, ButtonType.RightBumper);
            buttonTypeMap.put(GAMEPAD_DPAD_UP, ButtonType.DpadUp);
            buttonTypeMap.put(GAMEPAD_DPAD_DOWN, ButtonType.DpadDown);
            buttonTypeMap.put(GAMEPAD_DPAD_LEFT, ButtonType.DpadLeft);
            buttonTypeMap.put(GAMEPAD_DPAD_RIGHT, ButtonType.DpadRight);
            buttonTypeMap.put(GAMEPAD_DPAD_UPLEFT, ButtonType.DpadUpLeft);
            buttonTypeMap.put(GAMEPAD_DPAD_DOWNLEFT, ButtonType.DpadDownLeft);
            buttonTypeMap.put(GAMEPAD_DPAD_UPRIGHT, ButtonType.DpadUpRight);
            buttonTypeMap.put(GAMEPAD_DPAD_DOWNRIGHT, ButtonType.DpadDownRight);
            buttonTypeMap.put(GAMEPAD_BACK, ButtonType.Back);
            buttonTypeMap.put(GAMEPAD_START, ButtonType.Start);
            buttonTypeMap.put(GAMEPAD_LSTICK_BTN, ButtonType.LeftStickButton);
            buttonTypeMap.put(GAMEPAD_RSTICK_BTN, ButtonType.RightStickButton);
        }
        super.init();
    }   //FrcXboxController

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param port specifies the USB port the gamepad is plugged into.
     */
    public FrcXboxController(String instanceName, int port)
    {
        this(instanceName, port, DEF_DEADBAND_THRESHOLD);
    }   //FrcXboxController

    /**
     * This method sets the button event handler.
     *
     * @param buttonEventHandler specifies button event notification handler, null to disable event notification.
     */
    public void setButtonEventHandler(ButtonEventHandler buttonEventHandler)
    {
        this.buttonEventHandler = buttonEventHandler;
        setButtonEventEnabled(buttonEventHandler != null);
    }   //setButtonEventHandler

    /**
     * This method inverts the left analog stick axes.
     *
     * @param xInverted specifies true if inverting the x-axis, false otherwise.
     * @param yInverted specifies true if inverting the y-axis, false otherwise.
     */
    public void setLeftStickInverted(boolean xInverted, boolean yInverted)
    {
        leftXSign = xInverted? -1: 1;
        leftYSign = yInverted? -1: 1;
    }   //setLeftStickInverted

    /**
     * This method inverts the right analog stick axes.
     *
     * @param xInverted specifies true if inverting the x-axis, false otherwise.
     * @param yInverted specifies true if inverting the y-axis, false otherwise.
     */
    public void setRightStickInverted(boolean xInverted, boolean yInverted)
    {
        rightXSign = xInverted? -1: 1;
        rightYSign = yInverted? -1: 1;
    }   //setRightStickInverted

    /**
     * This method inverts the combined trigger value (right trigger minus left trigger).
     *
     * @param inverted specifies true if inverting the trigger value, false otherwise.
     */
    public void setTriggerInverted(boolean inverted)
    {
        triggerSign = inverted? -1: 1;
    }   //setTriggerInverted

    /**
     * This method returns the x-axis value of the left stick using the cubic polynomial curve.
     *
     * @param cubicCoefficient specifies the cubic coefficient.
     * @return x-axis value of the left stick.
     */
    public double getLeftStickX(double cubicCoefficient)
    {
        return leftXSign * adjustAnalogControl(gamepad.getLeftX(), cubicCoefficient);
    }   //getLeftStickX

    /**
     * This method returns the x-axis value of the left stick.
     *
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * @return x-axis value of the left stick.
     */
    public double getLeftStickX(boolean doExp)
    {
        return leftXSign * adjustAnalogControl(gamepad.getLeftX(), doExp);
    }   //getLeftStickX

    /**
     * This method returns the x-axis value of the left stick.
     *
     * @return x-axis value of the left stick.
     */
    public double getLeftStickX()
    {
        return getLeftStickX(false);
    }   //getLeftStickX

    /**
     * This method returns the y-axis value of the left stick using the cubic polynomial curve.
     *
     * @param cubicCoefficient specifies the cubic coefficient.
     * @return y-axis value of the left stick.
     */
    public double getLeftStickY(double cubicCoefficient)
    {
        return leftYSign * adjustAnalogControl(gamepad.getLeftY(), cubicCoefficient);
    }   //getLeftStickY

    /**
     * This method returns the y-axis value of the left stick.
     *
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * @return y-axis value of the left stick.
     */
    public double getLeftStickY(boolean doExp)
    {
        return leftYSign * adjustAnalogControl(gamepad.getLeftY(), doExp);
    }   //getLeftStickY

    /**
     * This method returns the y-axis value of the left stick.
     *
     * @return y-axis value of the left stick.
     */
    public double getLeftStickY()
    {
        return getLeftStickY(false);
    }   //getLeftStickY

    /**
     * This method returns the x-axis value of the right stick using the cubic polynomial curve.
     *
     * @param cubicCoefficient specifies the cubic coefficient.
     * @return x-axis value of the right stick.
     */
    public double getRightStickX(double cubicCoefficient)
    {
        return rightXSign * adjustAnalogControl(gamepad.getRightX(), cubicCoefficient);
    }   //getRightStickX

    /**
     * This method returns the x-axis value of the right stick.
     *
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * @return x-axis value of the right stick.
     */
    public double getRightStickX(boolean doExp)
    {
        return rightXSign * adjustAnalogControl(gamepad.getRightX(), doExp);
    }   //getRightStickX

    /**
     * This method returns the x-axis value of the right stick.
     *
     * @return x-axis value of the right stick.
     */
    public double getRightStickX()
    {
        return getRightStickX(false);
    }   //getRightStickX

    /**
     * This method returns the y-axis value of the right stick using the cubic polynomial curve.
     *
     * @param cubicCoefficient specifies the cubic coefficient.
     * @return y-axis value of the right stick.
     */
    public double getRightStickY(double cubicCoefficient)
    {
        return rightYSign * adjustAnalogControl(gamepad.getRightY(), cubicCoefficient);
    }   //getRightStickY

    /**
     * This method returns the y-axis value of the right stick.
     *
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * @return y-axis value of the right stick.
     */
    public double getRightStickY(boolean doExp)
    {
        return rightYSign * adjustAnalogControl(gamepad.getRightY(), doExp);
    }   //getRightStickY

    /**
     * This method returns the y-axis value of the right stick.
     *
     * @return y-axis value of the right stick.
     */
    public double getRightStickY()
    {
        return getRightStickY(false);
    }   //getRightStickY

    /**
     * This method returns the left trigger value using the cubic polynomial curve.
     *
     * @param cubicCoefficient specifies the cubic coefficient.
     * @return left trigger value.
     */
    public double getLeftTrigger(double cubicCoefficient)
    {
        return adjustAnalogControl(gamepad.getLeftTrigger(), cubicCoefficient);
    }   //getLeftTrigger

    /**
     * This method returns the left trigger value.
     *
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * @return left trigger value.
     */
    public double getLeftTrigger(boolean doExp)
    {
        return adjustAnalogControl(gamepad.getLeftTrigger(), doExp);
    }   //getLeftTrigger

    /**
     * This method returns the left trigger value.
     *
     * @return left trigger value.
     */
    public double getLeftTrigger()
    {
        return getLeftTrigger(false);
    }   //getLeftTrigger

    /**
     * This method returns the right trigger value using the cubic polynomial curve.
     *
     * @param cubicCoefficient specifies the cubic coefficient.
     * @return right trigger value.
     */
    public double getRightTrigger(double cubicCoefficient)
    {
        return adjustAnalogControl(gamepad.getRightTrigger(), cubicCoefficient);
    }   //getRightTrigger

    /**
     * This method returns the right trigger value.
     *
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * @return right trigger value.
     */
    public double getRightTrigger(boolean doExp)
    {
        return adjustAnalogControl(gamepad.getRightTrigger(), doExp);
    }   //getRightTrigger

    /**
     * This method returns the right trigger value.
     *
     * @return right trigger value.
     */
    public double getRightTrigger()
    {
        return getRightTrigger(false);
    }   //getRightTrigger

    /**
     * This method combines the left trigger and right trigger values to a value with a range of -1.0 to 1.0 using
     * the cubic polynomial curve.
     *
     * @param cubicCoefficient specifies the cubic coefficient.
     * @return combined left and right trigger value.
     */
    public double getTrigger(double cubicCoefficient)
    {
        return adjustAnalogControl(
            triggerSign*(gamepad.getRightTrigger() - gamepad.getLeftTrigger()), cubicCoefficient);
    }   //getTrigger

    /**
     * This method combines the left trigger and right trigger values to a value with a range of -1.0 to 1.0.
     *
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * @return combined left and right trigger value.
     */
    public double getTrigger(boolean doExp)
    {
        return adjustAnalogControl(triggerSign*(gamepad.getRightTrigger() - gamepad.getLeftTrigger()), doExp);
    }   //getTrigger

    /**
     * This method combines the left trigger and right trigger values to a value with a range of -1.0 to 1.0.
     * @return combined left and right trigger value.
     */
    public double getTrigger()
    {
        return getTrigger(false);
    }   //getTrigger

    /**
     * This method sets the rumble output for the HID. It sets one rumble motor. Call it once for each motor to rumble
     * more than one at the same time.
     *
     * @param type specifies which rumble motor to set.
     * @param strength specifies the rumble strength (normalized value 0 to 1).
     * @param duration specifies the rumble duration in seconds.
     */
    public void setRumble(RumbleType type, double strength, double duration)
    {
        gamepad.setRumble(type, strength);
        if (duration > 0.0)
        {
            rumbleTimers[type.ordinal()].set(duration, this::rumbleExpired, type);
        }
    }   //setRumble

    /**
     * This method is called when the rumble timer triggers. It will turn off rumble.
     *
     * @param context specifies the rumble type.
     * @param canceled not used.
     */
    private void rumbleExpired(Object context, boolean canceled)
    {
        RumbleType type = (RumbleType) context;
        gamepad.setRumble(type, 0.0);
    }   //rumbleExpired

    /**
     * This method reads various joystick/gamepad control values and returns the drive powers for all three degrees
     * of robot movement.
     *
     * @param driveMode specifies the drive mode which determines the control mappings.
     * @param doExp specifies true if the value should be raised exponentially, false otherwise. If the value is
     *        raised exponentially, it gives you more precise control on the low end values.
     * <p>The controls are used as they read, with no sign changes: the caller sets up the controller (axis inversion)
     * so that they read in the robot frame. The Xbox sticks read right and down positive, so:
     * setLeftStickInverted(true, true), setRightStickInverted(true, true) and setTriggerInverted(true). Then stick up
     * drives forward, stick left drives left, and the left trigger (or the rotation stick to the left) turns left.</p>
     *
     * @return an array of 3 values for x (forward), y (left) and rotation (counter-clockwise) power in the robot
     *         frame, unscaled (the caller applies any power scaling, e.g. slow drive).
     */
    public double[] getDriveInputs(DriveMode driveMode, boolean doExp)
    {
        double x = 0.0, y = 0.0, rot = 0.0;

        switch (driveMode)
        {
            case Holonomic:
                x = getLeftStickY(doExp);
                y = getRightStickX(doExp);
                rot = getTrigger(doExp);
                if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
                {
                    tracer.traceMsg(instanceName, driveMode + ":x=" + x + ",y=" + y + ",rot=" + rot);
                }
                break;

            case Arcade:
                x = getLeftStickY(doExp);
                y = getLeftStickX(doExp);
                rot = getRightStickX(doExp);
                if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
                {
                    tracer.traceMsg(instanceName, driveMode + ":x=" + x + ",y=" + y + ",rot=" + rot);
                }
                break;

            case Tank:
                double leftPower = getLeftStickY(doExp);
                double rightPower = getRightStickY(doExp);
                x = (leftPower + rightPower)/2.0;
                y = 0.0;
                rot = (rightPower - leftPower)/2.0;
                if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
                {
                    tracer.traceMsg(instanceName, driveMode + ":left=" + leftPower + ",right=" + rightPower);
                }
                break;
        }

        double mag = TrcUtil.magnitude(x, y);
        if (mag > 1.0)
        {
            x /= mag;
            y /= mag;
        }

        return new double[] { x, y, rot };
    }   //getDriveInputs

    //
    // Implements TrcGameController abstract methods.
    //

    /**
     * This method returns the button states in an integer by combining all the button states.
     *
     * @return button states.
     */
    @Override
    public int getButtons()
    {
        int buttons = 0;
        boolean dpadUp = gamepad.getDpadUpButton();
        boolean dpadDown = gamepad.getDpadDownButton();
        boolean dpadLeft = gamepad.getDpadLeftButton();
        boolean dpadRight = gamepad.getDpadRightButton();

        buttons |= gamepad.getAButton()? GAMEPAD_A: 0;
        buttons |= gamepad.getBButton()? GAMEPAD_B: 0;
        buttons |= gamepad.getXButton()? GAMEPAD_X: 0;
        buttons |= gamepad.getYButton()? GAMEPAD_Y: 0;
        buttons |= gamepad.getLeftBumperButton()? GAMEPAD_LBUMPER: 0;
        buttons |= gamepad.getRightBumperButton()? GAMEPAD_RBUMPER: 0;
        buttons |= gamepad.getViewButton()? GAMEPAD_BACK: 0;
        buttons |= gamepad.getMenuButton()? GAMEPAD_START: 0;
        buttons |= gamepad.getLeftStickButton()? GAMEPAD_LSTICK_BTN: 0;
        buttons |= gamepad.getRightStickButton()? GAMEPAD_RSTICK_BTN: 0;

        if (dpadUp)
        {
            buttons |= dpadLeft? GAMEPAD_DPAD_UPLEFT: dpadRight? GAMEPAD_DPAD_UPRIGHT: GAMEPAD_DPAD_UP;
        }
        else if (dpadDown)
        {
            buttons |= dpadLeft? GAMEPAD_DPAD_DOWNLEFT: dpadRight? GAMEPAD_DPAD_DOWNRIGHT: GAMEPAD_DPAD_DOWN;
        }
        else if (dpadLeft)
        {
            buttons |= GAMEPAD_DPAD_LEFT;
        }
        else if (dpadRight)
        {
            buttons |= GAMEPAD_DPAD_RIGHT;
        }

        if (tracer.isMsgLevelEnabled(TrcDbgTrace.MsgLevel.DEBUG))
        {
            tracer.traceMsg(instanceName, "buttons=0x" + Integer.toHexString(buttons));
        }

        return buttons;
    }   //getButtons

    /**
     * This method is called when a button event is detected. It translates the button value into button type and
     * calls the button event handler.
     *
     * @param buttonValue specifies the button value that generated the event.
     * @param pressed specifies true if the button is pressed, false if it is released.
     */
    @Override
    protected void notifyButtonEvent(int buttonValue, boolean pressed)
    {
        if (buttonEventHandler != null)
        {
            ButtonType buttonType = buttonTypeMap.get(buttonValue);
            buttonEventHandler.buttonEvent(buttonType, pressed);
        }
    }   //notifyButtonEvent

}   //class FrcXboxController
