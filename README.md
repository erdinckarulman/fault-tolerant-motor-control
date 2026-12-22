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

One chart per device, from start-up through the 50 ms main loop to shutdown. Click a chart to open it
in full size. Three later additions are not drawn: a ramp on the target speed, a lowest duty of 22.5 %
while the motor runs, and the Back-EMF check for a lost sensor.

**Device 1 (touch panel, fault detection)**

[![Software flowchart of Device 1](docs/software_flowchart_v3.4_device1.svg)](docs/software_flowchart_v3.4_device1.svg)

**Device 2 (motor, sensors)**

[![Software flowchart of Device 2](docs/software_flowchart_v3.4_device2.svg)](docs/software_flowchart_v3.4_device2.svg)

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
