# Smart Tunnel Explorer Bot

A low-cost robot that explores tunnels and pipes so a person doesn't have to. It scans ahead with a sweeping ultrasonic sensor, turns towards the clearest path, watches for gas and streams everything live to a phone.

**1st Prize, Tech Hunt project expo, IIT Mandi (2025)**

## How it works
1. **Scan.** A servo sweeps an ultrasonic sensor from 0° to 180° in 10° steps, like a small radar.
2. **Decide.** The bot picks the angle with the most clearance and turns towards it. If nothing has more than 20 cm of space, it backs out and turns around.
3. **Move.** It drives forward and re-checks the distance ahead about every 200 ms. An obstacle within 25 cm triggers a new scan.
4. **Watch for gas.** The gas sensor is read every 0.8 seconds. A high reading stops the motors and switches autonomous mode off.

A phone dashboard (Blynk) shows the live angle-distance chart, gas level and a log, and can take over with manual driving at four speeds.

## Hardware
| Part | Job | Pins |
|---|---|---|
| NodeMCU ESP8266 | Controller and WiFi | |
| HC-SR04 ultrasonic | Distance | Trig D4, Echo D8 |
| SG90 servo | Sweeps the sensor | D2 |
| MQ-2 gas sensor | Gas level | A0 |
| L298N driver + DC motors | Movement | IN1-4: D0, D1, D5, D7; ENA D3; ENB D6 |

## Blynk pins
| Pin | Use | Pin | Use |
|---|---|---|---|
| V0-V3 | Forward, back, left, right | V8 | LCD widget |
| V4 | Stop | V9 | Gas level |
| V5 | Auto / manual | V11, V12 | Distance, angle |
| V6 | Speed (1-4) | V13 | Terminal log |

## Run it
1. Install the ESP8266 board package and the **Blynk** library in the Arduino IDE.
2. In `Smart_Tunnel_Explorer_Bot/`, copy `secrets.example.h` to `secrets.h` and add your WiFi and Blynk details.
3. Open the sketch, select *NodeMCU 1.0* and upload.

## What I learned
The first plan was full SLAM mapping, but that needed a LiDAR and a Raspberry Pi we could not afford. A servo, a cheap ultrasonic sensor and a live chart gave enough of a picture to navigate by.

**Known limits:** turns are timed rather than measured, so they drift on different floors. The gas threshold is a raw sensor value, not a calibrated concentration.

## About
Mini Project-I, B.Tech CSE, Shri Mata Vaishno Devi University, 2025-26, guided by Dr. Sudesh Kumar. Submitted as a team of three.
