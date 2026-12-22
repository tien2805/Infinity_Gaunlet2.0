# Smart Gauntlet

A motion-sensing glove with an AI dashboard. An Arduino Nano 33 BLE reads five motion sensors and four touch pads and streams them over Bluetooth LE. A web page shows the data live and lets you train a small neural network on your own hand gestures, entirely in the browser.

**[Open the dashboard](https://infinity-gaunlet2-0.vercel.app)** (needs Chrome or Edge for Web Bluetooth, and the glove for live data)

![Dashboard collecting samples for three gestures, training the model, then predicting](docs/dashboard-demo.gif)

*Recorded with simulated glove data, not a real glove. The training and prediction are real and run in the browser.*

## How it works

```mermaid
flowchart LR
    subgraph glove [Glove]
        imu["5 x MPU6050"] --> mux[TCA9548A multiplexer]
        touch["4 x TTP223 touch pads"] --> mcu
        mux -- I2C --> mcu["Arduino Nano 33 BLE<br>calibration, Madgwick filter"]
        mcu --> motor[vibration motor]
    end
    mcu -- "Bluetooth LE<br>5 quaternions + 4 touch states" --> parse
    subgraph web [Browser dashboard]
        parse[Web Bluetooth receiver] --> live[Live telemetry]
        parse --> nn["Gesture classifier<br>(TensorFlow.js)"]
        parse --> dtw["Movement comparison<br>(dynamic time warping)"]
    end
```

## Features

- **Gesture classifier:** record samples for each label, train, then predict live. The model is a small TensorFlow.js network with 24 inputs (five quaternions and four touch pads) and two hidden layers of 64 and 32 units. You can save it in the browser.
- **Movement comparison:** record a reference movement and an attempt, then score how similar they are with dynamic time warping.
- **Live telemetry:** orientation of each finger, touch pad state and the raw data stream, with automatic reconnection.

## Hardware

| Part | Connection |
|---|---|
| Arduino Nano 33 BLE | Runs the firmware |
| 5 × MPU6050 motion sensor | I2C, through a TCA9548A multiplexer (address `0x70`, channels 0 to 4) |
| 4 × TTP223 touch pad | Pins 2, 3, 4 and 6 |
| Coin vibration motor | Pin 5 |

## Firmware

`NANO33_SMART_GLOVE_FSM.ino` is a state machine: initialise, calibrate the gyroscopes, advertise, stream, or stop on an error. While streaming, it filters each sensor with a Madgwick filter and sends all orientations and touch states at a target rate of 50 Hz.

1. In the Arduino IDE, install the **Arduino Mbed OS Nano Boards** package.
2. Install these libraries: ArduinoBLE, Adafruit MPU6050, Adafruit Unified Sensor and Madgwick.
3. Open the sketch, select **Arduino Nano 33 BLE**, and upload it.
4. Keep the glove still until the motor buzzes. Calibration is then finished.
5. Open the dashboard, press **Initiate link**, and choose **Smart Health Gauntlet**.

## Dashboard

The dashboard is a single file, `index.html`. To run it locally:

```bash
git clone https://github.com/tien2805/Infinity_Gaunlet2.0.git
cd Infinity_Gaunlet2.0
python -m http.server 8000
```

Then open `http://localhost:8000`.

## Limitations

- This repository has no recorded hardware results or accuracy measurements. Accuracy depends on the samples you record.
- If a motion sensor is not detected, the firmware sends small random values for that finger instead of real data. Check the serial log for `MPU6050 FAIL` before recording samples.
- The movement score is an experiment, not a medical assessment.
