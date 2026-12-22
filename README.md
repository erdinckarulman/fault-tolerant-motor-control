# Fault-tolerant motor control on two Raspberry Pi

Speed control of a DC motor that keeps running when its speed sensor fails.
Two Raspberry Pi 1 B+ talk over a direct Wi-Fi link: one drives the motor, the other one
is the touch panel and watches the sensor. If the optical sensor gives wrong values, the
system notices it within about 0.6 s and goes on controlling the speed from the motor's Back-EMF.

![Test rig from above](media/setup_top.jpg)

Case study in the module MSS-11 (Edge Device Architecture), Technische Hochschule Deggendorf,
winter semester 2026/27.

## Demo

| Changing the speed | Sensor fault, Back-EMF takes over | Shutdown |
| --- | --- | --- |
| ![Speed change](media/demo_speed_change.gif) | ![Sensor fault](media/demo_sensor_fault.gif) | ![Shutdown](media/demo_shutdown.gif) |

In the second clip the optical sensor is switched off with the test button. The speed reading
drops, the header turns to "SENSOR FAULT: Back-EMF active" and the motor keeps its speed.
(The display looks more blue on camera than it is.)

## Results

![Speed steps in Back-EMF mode](media/plot_backemf_steps.svg)

The important question is how well the motor runs without its speed sensor. For this test the
controller used only the Back-EMF, while the optical sensor kept measuring as an independent
reference. In three runs from 300 to 2100 rpm the mean speed of every step stayed within 3 % of the
target. The spike at 700 rpm is a short load on the shaft, not a measurement error.

- In one of these runs the optical sensor read 0 for 13 seconds. The motor did not care: it held
  700 rpm and followed the next step to 800 rpm in that time.
- A handheld oscilloscope on the sensor output agrees with the Back-EMF speed within 2 % at
  1000 and 2000 rpm.
- A switched-off sensor is detected after about 0.6 s (tested at 1000 and 1600 rpm).

Limits we know about: above 2100 to 2300 rpm the optical sensor loses pulses, and at 2200 rpm the
speed starts to swing in Back-EMF mode. The panel allows targets up to 4300 rpm, the no-load speed
of the motor, but 300 to 2100 rpm is the range that works well. Slow the motor down before pressing
FAULT RESET, at 1600 rpm and above the fault can come straight back.

## How it works

```mermaid
flowchart LR
    subgraph D1["Device 1 (10.0.8.1)"]
        HMI["Touch screen 3.5 inch"]
        DET["Motor model + fault detection"]
    end
    subgraph D2["Device 2 (10.0.8.2)"]
        PI["PI speed controller"]
        OPT["Optical sensor LM393"]
        ADC["ADS1115 Back-EMF"]
    end
    D1 -- "target, Kp, Ki, fault signal (UDP, 50 ms)" --> D2
    D2 -- "speed, duty, state (UDP, 50 ms)" --> D1
    PI --> DRV["L298N"] --> M(("DC motor"))
    M --> OPT
    M --> ADC
```

- **Device 2** runs the control loop every 50 ms: read the speed, send it to Device 1, run the PI
  controller, set the PWM duty.
- **Device 1** has a simple model of the motor: from the duty it knows which speed to expect.
  The difference between this model and the optical speed is the residual. If the residual stays
  above 400 rpm for 0.5 s, Device 1 sets the fault signal.
- Device 2 also checks the optical speed itself. If the pulses stop while the motor turns, it keeps
  the duty where it is and reports this. After 0.5 s of that, Device 1 sets the fault signal too.
- With the fault signal set, Device 2 stops trusting the optical sensor. Once per cycle it switches
  the PWM off for a few milliseconds, measures the voltage the spinning motor generates (Back-EMF)
  and calculates the speed from it.
- The link is supervised on both sides. No data for 0.5 s means a safe stop of the motor, and it
  only starts again after a new START.
- At start-up Device 1 waits for Device 2 as long as it takes and shows the seconds on the screen.
  After 30 s it writes one entry to the error log and keeps waiting.

### Software flowchart

Both programs side by side (Device 1 left, Device 2 right), from start-up through the 50 ms main
loop to shutdown. Click to open it in full size. The target ramp, the lowest duty and the Back-EMF
check for a lost sensor described further down were added later and are not drawn in it.

[![Software flowchart of Device 1 and Device 2](docs/software_flowchart_v3.4.svg)](docs/software_flowchart_v3.4.svg)

## Hardware

| Part | Job | Connection |
| --- | --- | --- |
| 2 x Raspberry Pi 1 B+ | Device 1 (panel) and Device 2 (motor) | direct Wi-Fi link, Device 1 is the access point |
| 3.5" SPI touch screen, 480 x 320 | user interface on Device 1 | `dtoverlay=piscreen` |
| L298N | motor driver | ENA = GPIO18 (PWM 1 kHz), IN1 / IN2 = GPIO23 / GPIO24 |
| LM393 slot sensor + disk with 20 slots | optical speed | supply 3.3 V, D0 straight to GPIO17 |
| ADS1115 | Back-EMF voltage | I2C address 0x48, AIN0 / AIN1 over 10k / 2.2k dividers |
| 12 V DC motor with worm shaft | the load | |

Circuit diagram: [docs/circuit_diagram_v04.pdf](docs/circuit_diagram_v04.pdf).
It still shows the sensor at 5 V behind a TXS0108E level shifter. The photos show the version after
that, with a 10k / 22k divider. In the final setup the sensor runs at 3.3 V and needs neither.

| Motor and sensor | Encoder disk |
| --- | --- |
| ![Motor, worm shaft and slot sensor](media/motor_sensor.jpg) | ![Encoder disk in the slot sensor](media/encoder_disk.jpg) |

## Touch panel

Four pages: MOTOR (speed, target, start / stop, fault reset), GRAPH (target, optical, Back-EMF and
model speed over 30 s or 5 min), SETTINGS (Kp, Ki, fault threshold, test fault, CSV logging,
shutdown) and STATUS (CPU, RAM, temperature, uptime, packet errors and latency of both devices).
The screen is drawn with pygame straight into the framebuffer, so no desktop is needed.

<img src="media/hmi_graph.jpg" width="480" alt="Graph page">

## Things that went wrong on the way

**The optical sensor goes blind at high speed.** At first the speed reading fell apart above about
1000 rpm. It turned out to be three separate problems: the level shifter oscillated and produced
thousands of false edges per second, a 100 µs glitch filter removed real edges, and the disk sat too
high in the slot. Now the sensor runs at 3.3 V without a level shifter. What is left is the sensor
itself: its pulse shrinks faster than the speed grows, from 1.1 ms at 1018 rpm (left) to 0.3 ms at
1984 rpm (right). A little above that, pulses go missing.

![Sensor signal at 1018 rpm and 1984 rpm](media/scope_pulses.jpg)

**The motor stutters at low speed.** It needs about 33 % duty to break away but keeps turning down
to 22.5 %. After the break-away the controller cut the duty so far that the motor stalled again,
over and over. The fix: the duty never falls below 22.5 % while running, the target moves in a ramp,
and targets between 0 and 300 rpm are not offered.

**The Back-EMF speed is noisy.** One ADC reading takes 1.2 ms and is off by up to ±80 rpm from one
cycle to the next, and the controller passed this on to the motor. Averaging the last three readings
halves the error without making the loop slow.

**A sensor loss made the motor run away.** With no pulses the controller sees "speed 0" and goes to
full duty. The first fix was to hold the duty when the reading drops faster than a motor can slow
down. The lab showed the gap in it: the last part of the drop was slow enough to end the hold, and the
motor went up to about 3300 rpm before the fault was detected.

![Runaway after a sensor loss](media/plot_runaway.svg)

Now the hold compares with the last good speed instead of the previous reading, so it only ends when
the reading really comes back. The recorded values from this run are part of the self-test.

**At low speed a lost sensor looked like a stalled motor.** The hold only worked above 30 % duty, where
the motor turns for sure. Below that, no pulses can also mean that the motor has stopped, and then the
controller has to push. So at 300 rpm a lost sensor still let the duty climb from 22.5 % to 40.4 % and
the motor went to 1576 rpm. Device 1 could not catch it either, because its model is not checked at
low speed. Now Device 2 takes one Back-EMF sample in this case. If the motor turns, the sensor is the
problem: the duty stays where it is, Device 2 reports it, and Device 1 sets the fault after 0.5 s.

**The motor did not turn at all, at 100 % duty.** The wiring was fine. Two copies of the program were
running, and when one was stopped it switched the motor driver off for the other one. A second copy now
refuses to start, and the direction pins are written again with every new duty.

**A model from one motor did not fit the next.** We have two identical kits. With the numbers of the
first one, the model on the second was up to 626 rpm off in Back-EMF mode, more than the 400 rpm fault
threshold. A table of six measured points replaced the straight line, and the mean error in steady
running is now about 130 rpm at most.

## Software

```
software/
  a08_common.py         UDP + JSON link, packet counter, status data (used by both devices)
  d1/d1_main.py         Device 1: control loop, motor model, fault detection, touch pages, CSV log
  d1/d1_display_io.py   framebuffer output, touch input, touch calibration
  d2/d2_main.py         Device 2: main loop, PI controller, switch to Back-EMF
  d2/d2_hw.py           L298N, optical sensor (pigpio), ADS1115, Back-EMF sample
  d2/d2_settings.json   divider factor and motor constant k_e
  d1/a08-d1.service, d2/a08-d2.service    start at boot
```

Python 3 on Raspberry Pi OS Lite (32-bit). Each program has a self-test that needs no hardware:

```
python3 software/a08_common.py
python3 software/d2/d2_main.py --selftest
```

### Install

Copy `a08_common.py` and `d1/` to `~/a08_software/` on Device 1, `a08_common.py` and `d2/` on Device 2.

```
sudo apt install python3-pygame python3-evdev              # Device 1
sudo apt install pigpio python3-pigpio python3-smbus2      # Device 2
sudo systemctl enable --now pigpiod                        # Device 2
cp ~/a08_software/d2/d2_settings.json ~/a08_d2.json        # Device 2

sudo cp ~/a08_software/d1/a08-d1.service /etc/systemd/system/    # d2/a08-d2.service on Device 2
sudo systemctl daemon-reload && sudo systemctl enable --now a08-d1
```

The shutdown button powers both Pis off. Allow that once on each of them:

```
echo 'a08 ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff' | sudo tee /etc/sudoers.d/a08-poweroff
```

The two Pis expect each other at 10.0.8.1 and 10.0.8.2 (set in `a08_common.py`).

## Team

| | |
| --- | --- |
| Erdinc Karulman | software architecture, Python code |
| Harun Dolcan | technical requirements, hardware architecture |
| Jack | electrical circuit diagram |
| Bashar Sweidan | state of the art |
