# Vibemelt quick start

Melty brain robot firmware for the **XIAO ESP32-C3**. This guide uses the single-accelerometer sketch in [src/main](src/main/main.ino).

For another robot with the same electronics, start by changing the radio layout, sensor position, motor directions, LED counts, and battery cell count below.

**Test safely:** Lift the wheels for the first motor checks. Do spinning and driving tests inside a closed robot test enclosure. Calibration can run the motors, and moving the drive stick can start tank drive even with spin throttle down.

## 1. Set up a six-channel remote

In [main.ino](src/main/main.ino), find `#define VIBEMELT_RADIO_CHANNELS 8` near the top and change it to:

```cpp
#define VIBEMELT_RADIO_CHANNELS 6
```

On a FlySky FS-i6, use an airplane/acro model. In **Aux. channels**, assign CH5 to one switch and CH6 to another, then save the radio settings. Two-position switches work.

| Channel | What it does |
| --- | --- |
| CH1 | Right stick left/right: steer or move sideways |
| CH2 | Right stick forward/back: drive forward/back |
| CH3 | Left stick up/down: spin speed; fully down stops spin |
| CH4 | Left stick left/right: turn the driving heading |
| CH5 | Calibration switch: ON enters, OFF saves and exits |
| CH6 | WiFi switch normally; capture switch during calibration |

Check the radio's channel monitor: sticks should center near 1500 microseconds, and their ends and switch positions should reach about 1000 and 2000. In this guide, **OFF/low = about 1000** and **ON/high = about 2000**. Reverse a channel in the radio menu if its direction is wrong. Set receiver failsafe to throttle down, centered drive sticks, and switches OFF; check it with the wheels lifted.

The receiver must send serial **iBUS** from its iBUS output. Changing the channel count does not add SBUS, CRSF, or individual PWM support.

For a different channel order, change the `CH_...` numbers in [Radio_Layout.h](src/main/Radio_Layout.h), or change the radio's channel assignments to match the table. Code channel numbers start at **1** and must fit within your selected channel count. In six-channel mode, keep `CH_WIFI_MODE` and `CH_CONFIG_SAVE` on the same channel: CH6 by default.

For eight channels, leave the define at `8`: CH5 selects spin direction, CH6 is WiFi, CH7 is calibration, and CH8 is capture/tank boost. For the calibration steps below, use **CH7 instead of CH5** and **CH8 instead of CH6**. Six-channel mode has one spin direction and no tank boost.

If you use both spin directions in eight-channel mode, select the direction with CH5 before entering calibration, and calibrate each direction separately.

## 2. Change the settings for your robot

These settings are near the top of [main.ino](src/main/main.ino).

### Accelerometer position

Keep the sensor flat, with its X/Y directions parallel to the floor. Measure from the robot's **spin center to the center of the sensor chip**, in millimeters, using the sensor's printed +X and +Y arrows as directions. Use a negative number if the chip is on the opposite side of an arrow.

Replace these values with your measurements:

```cpp
const float ACCEL_X_OFFSET_MM = 8.55f;
const float ACCEL_Y_OFFSET_MM = 12.30f;
```

For example, a chip 20 mm along +X and 5 mm opposite +Y uses `20.0f` and `-5.0f`. Measure to the chip, not the board edge. Do not put the chip exactly at the spin center. The code calculates the radius automatically; leave `ACCEL_RADIUS_MM` alone. If you rotate the sensor, measure again using its new X/Y directions.

### Other small changes

| Setting | What to change |
| --- | --- |
| `reverse_right_motor`, `reverse_left_motor` | Switch the relevant `true`/`false` if a wheel turns the wrong way. Check tank drive with the wheels lifted. |
| `NUMPIXELST`, `NUMPIXELSB` | Set the number of LEDs in the top and bottom strips. Both currently use `8`. |
| `BATTERY_CELL_COUNT` | Use `3` for a 3S pack or `4` for 4S. The current setting is `3`. |

After moving the sensor or changing the robot, run both calibrations below again. After changing code, upload it again.

## 3. Upload the code

1. Install Arduino IDE. In **Preferences → Additional boards manager URLs**, add [Espressif's board package URL](https://espressif.github.io/arduino-esp32/package_esp32_index.json).
2. In **Boards Manager**, install **esp32 by Espressif Systems**. Select the **XIAO_ESP32C3** board.
3. Find your sketchbook location in Preferences. Copy the three folders inside this project's `libraries` folder into the sketchbook's `libraries` folder. Restart Arduino IDE.
4. Open `src/main/main.ino`. The other files in that folder load as tabs.
5. Connect the XIAO by USB, choose its port, and click **Upload**.

## 4. Run both calibrations

These steps use the **six-channel layout**. Keep CH4 centered throughout. A **press** means flipping CH6 **OFF → ON → OFF** once; always return it fully OFF between presses.

### Enter calibration and zero the sensor

1. Put the robot still and level inside the test enclosure.
2. Put CH3 fully down, center CH1/CH2/CH4, and put CH5 and CH6 OFF.
3. Turn CH5 ON and hold it there for at least **one second**. Leave it ON through both calibrations.
4. Keep the robot still while the LEDs pulse blue, then turn teal/green. This automatically measures the sensor's zero reading. Amber with throttle down means the RPM stage is ready.

### Calibration 1: stop the heading light from drifting

This teaches the robot its spin timing at different speeds. RPM means revolutions per minute.

1. Slowly raise CH3 to a steady spin **above 400 RPM**. Give it time to settle.
2. Gently move CH1 left or right until the heading light appears to stay pointed in one direction instead of slowly drifting around the room. Center CH1 again.
3. Wait for steady speed for at least **one second**, then press CH6 once to capture the point. Green LEDs show the number of captured points. An orange pulse means the speed was not stable enough; let it settle and try again.
4. Repeat at a few different speeds you plan to use. There are up to **eight points**. Leave **more than three seconds between individual captures** so the code does not treat them as a multi-press command.
5. Wait more than three seconds after the last capture. To move to calibration 2, press CH6 **three times within three seconds**, then wait until three seconds have passed since the first press. With CH3 down, cyan LEDs confirm the heading stage.

To start the RPM table over after changing the robot, wait more than three seconds after any capture, then press CH6 **five times within three seconds** while in the RPM stage. Purple feedback confirms the clear. Then collect new points. This keeps the old heading offset until you adjust it below.

### Calibration 2: make the heading light match travel

1. Raise CH3 to a steady spin again.
2. Keep CH1 centered and briefly push CH2 forward. Watch which direction the robot actually moves, then center CH2.
3. Move CH1 left/right to rotate the heading light toward that travel direction, then center CH1. In this stage, CH1 adjusts the light without changing the driving direction.
4. Repeat the short forward test and adjustment until pushing forward moves the robot toward the heading light. Keep CH1 centered during each test.
5. Put CH3 fully down, center CH1/CH2/CH4, and let the robot stop. Turn CH5 **OFF** to save both calibrations and the sensor zero. Leave CH6 OFF too.

**Do not turn the power off before lowering CH5.** Captures stay in temporary memory until you exit calibration. You do not need a computer connected to run these calibrations.

## WiFi settings and a first drive

With CH5 OFF, CH3 down, sticks centered, and the robot stopped, hold CH6 ON for one second. Connect your phone/computer to **`vibemelt.ai`**, password **`vibemelt`**, then open [the settings page](http://192.168.4.1/). Motors stay off in WiFi mode. Turn CH6 OFF to leave it.

For different motors, use **Full-output throttle (%)** on that page to set the spin output limit; the current default is about **64.7%**. It also sets the CH3 position that requests full spin: about 65% stick at the default. Saved WiFi settings survive uploads, so use the page's Save/Reset controls to change them. Compare the displayed battery voltage with a multimeter and adjust **Battery voltage multiplier** if needed.

For a first drive in the enclosure, start with CH3 down and switches OFF. The right stick drives in tank mode. Center it, slowly raise CH3 to spin, then use the right stick to move while spinning. To stop, lower CH3 and center the drive sticks.

More detail: [full README](README.md), [dual-sensor version](src/main_dual_acc/README.md), [simulator](tools/sim/README.md), and [optional traction control](docs/traction-control.md).

Thanks to [AriM224's Beyblade Melty Brain Kit](https://github.com/AriM224/Beyblade-Melty-Brain-Kit) and [skysdottir's PotatoMelt ESP32](https://github.com/skysdottir/potatomelt-esp32).
