# Line Following Robot (LFR)

Disclamer- Ai usage-
So i used AI to decide which parts should i use for lfr. I also used Ai to make BOM.csv, the pdfs in docs, the wiring diagram, the gerber files and to help with the Readme file but other things like hardware, imges obvously, 3d cad designing for imaging , soldering, wiring connections, debugging and much more designing for imaging is done by me.

A small robot that follows a black line on a white track. I am 15 and I am building it for a competition called Technoxian, so I want it to be really fast.

It uses an ESP32, an 8 sensor analog IR array, two N20 500rpm motors, a TB6612FNG motor driver and a 2S lipo. The whole thing is built on a perfboard which is also the chassis.

![LFR](images/LFR.jpg)

**Test videos:** see the [videos](videos/) folder

## How it works
1. The 8 IR sensors at the front look at the floor. Black and white give different readings.
2. The ESP32 uses the readings to find out how far the line is from the middle.
3. PID code changes the speed of the left and right motor to bring the robot back on the line.
4. If the line goes missing, it turns to search for it, and stops if it still can't find it.

## Photos
| Top | Bottom | On the track |
|---|---|---|
| ![top](images/LFR-1.jpg) | ![bottom](images/LFR%20upside%20down.jpg) | ![track](images/LFR%20on%20track-1.jpg) |

## Parts
Total cost was around Rs 3205. Links are in [BOM.csv](BOM.csv).

| Part | Qty | Price (Rs) |
|---|---|---|
| ESP32 30 pin board | 1 | 425 |
| 8 sensor analog IR array (QTR-8A style) | 1 | 250 |
| N20 motor 6V 500rpm | 2 | 450 |
| N20 brackets | 2 | 80 |
| N20 wheels | 2 | 150 |
| TB6612FNG motor driver | 1 | 200 |
| Mini-360 buck converter | 1 | 100 |
| 2S 7.4V 850mAh 30C lipo (Pro-Range) | 1 | 1000 |
| Ball caster | 1 | 50 |
| Perfboard (about 9 x 15 cm) | 1 | 300 |
| Switch, screws, wires, headers | 1 set | 200 |

## Wiring
![wiring diagram](Wiring%20diagram.png)

| From | ESP32 pin |
|---|---|
| Sensor D1 to D8 | D13, D14, D27, D26, D25, D33, D32, D34 |
| Sensor IR | D22 |
| AIN1, AIN2, PWMA (left motor) | D18, D19, D5 |
| BIN1, BIN2, PWMB (right motor) | RX2, TX2, D4 |
| STBY | D23 |

- The battery goes through the switch, then to VM on the motor driver and to the Mini-360.
- Set the Mini-360 to 5V **before** connecting it to VIN on the ESP32.
- The sensor and the driver VCC run on 3V3. All the GNDs are joined together.

## How to build it
1. Solder female headers on the perfboard for the ESP32 and motor driver.
2. Fix the motors, wheels and ball caster under the board.
3. Fix the sensor array in front, close to the floor and not tilted.
4. Do the wiring from the table above and check for shorts before connecting the battery.

The parts and connections are also in a pdf in [docs/](docs/).

## How to run it
1. Install the Arduino IDE and add the ESP32 board package. No extra libraries are needed.
2. Open `code/lfr_pid_v2/lfr_pid_v2.ino`, select "ESP32 Dev Module" and upload.
3. Turn it on. The LED blinks for 5 sec, move the sensor over the black line and the white part in this time.
4. Hold the robot up. If calibration worked, both wheels spin for 2 sec and the LED stays on.
5. Put it on the line and press BOOT to start. Press BOOT again to stop.

To tune it from a phone, connect to "LFR-PID" in a bluetooth serial app and send `kp 65`, `kd 0.3`, `base 90`, `go`, `stop` or `cal`.

## Whats in here
- `code/` - `lfr_pid_v2` is the newest one, the others are older versions and tests
- `docs/` - parts and connections pdf, parts list
- `pcb/` - gerber files for a square pcb and a robot shaped one (not ordered yet)
- `3d/` - stl file
- `images/` and `videos/` - photos, motor tests, first track test and a timelapse

## Problems I had
- One sensor (D1) cracked, so I made a 7 sensor code and later got a new IR array.
- The ball caster is too tall and it tilts the sensor, so I need a shorter one.

## Progress
- [x] Parts bought
- [x] Perfboard soldered
- [x] Motors working
- [x] First test on track
- [x] New IR sensor
- [ ] Shorter ball caster
- [ ] Following the full line properly (still tuning PID)
- [ ] Maybe a real PCB
- [ ] Make it faster
