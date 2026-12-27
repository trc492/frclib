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

import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;

import trclib.dataprocessor.TrcColor;
import trclib.driverio.TrcAddressableLED;

/**
 * This class implements a platform dependent Addressable LED device. It uses the WPILib AddressableLED class
 * and provides methods to update the color pattern of the LED strip.
 */
public class FrcAddressableLED extends TrcAddressableLED
{
    private final AddressableLED led;
    private final AddressableLEDBuffer ledBuffer;
    private boolean enabled = false;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param channel specifies the Smart I/O channel the device is on.
     * @param numLEDs specifies the number of LEDs on the strip.
     */
    public FrcAddressableLED(String instanceName, int channel, int numLEDs)
    {
        super(instanceName, numLEDs);

        led = new AddressableLED(channel);
        led.setLength(numLEDs);
        ledBuffer = new AddressableLEDBuffer(numLEDs);
    }   //FrcAddressableLED

    /**
     * This method resets the LED strip by turning all LEDs off.
     */
    public void reset()
    {
        for (int i = 0; i < ledBuffer.getLength(); i++)
        {
            ledBuffer.setRGB(i, 0, 0, 0);
        }
        led.setData(ledBuffer);
    }   //reset

    /**
     * This method enables/disables the AddressableLED device. The LEDs are off when it is disabled.
     *
     * @param enabled specifies true to enable the device, false to disable.
     */
    public void setEnabled(boolean enabled)
    {
        this.enabled = enabled;
        reset();
    }   //setEnabled

    //
    // Implements TrcAddressableLED abstract methods.
    //

    /**
     * This method update the LED strip to the current pattern.
     */
    @Override
    public void updateLED(TrcColor[] colorPattern)
    {
        if (colorPattern == null)
        {
            reset();
        }
        else if (enabled)
        {
            for (int i = 0; i < ledBuffer.getLength(); i++)
            {
                if (i < colorPattern.length)
                {
                    ledBuffer.setRGB(
                        i,
                        (int) Math.round(colorPattern[i].getRed()*255.0),
                        (int) Math.round(colorPattern[i].getGreen()*255.0),
                        (int) Math.round(colorPattern[i].getBlue()*255.0));
                }
                else
                {
                    ledBuffer.setRGB(i, 0, 0, 0);
                }
            }
            led.setData(ledBuffer);
        }
    }   //updateLED

}   //class FrcAddressableLED
