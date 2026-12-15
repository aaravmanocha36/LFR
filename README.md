# LFR (Help of ai is used in order to do the boring part!!!)
Disclamer- Ai usage-
So i used AI to decide which parts should i use for lfr and then for connections diagram and fie. I also used Ai to make BOM.csv but other things like hardware, code, imges obv, 3d cad designing for imaging , soldering, wiring connections, debugging, Readme file and much more designing for imaging is done by me.
I am trying to make an Line Following Robot for a Compition (Technoxian). I want it to be really fast. I am gonna use the best components.

It uses an ESP32, a QTR-8RC 8 sensor IR array, two N20 500rpm motors, a TB6612FNG motor driver and a 2S lipo. The whole thing is built on a perfboard which is also the chassis.

![LFR](images/LFR.jpg)

 Whats in here

- `code/` - all the arduino codes
  - `lfr_pid` - main PID line following code
  - `lfr_pid_v2` - new PID code for the analog IR array, spins both wheels for 2 sec after calibrating
  - `lfr_phone` - same thing but i can change kp, kd and speed from my phone over bluetooth
  - `lfr_check` - phone version + motor check, to test if everything is working
  - `lfr_phone_7sensor` - 7 sensor version because one of my sensors (D1) cracked (update I got a new IR sensor)
- `BOM.csv` - parts list with prices
- `docs/` - build guide, parts and connections pdf and wiring diagram
- `pcb/` - my kicad project and gerber files for a pcb (a square one and one in robot shape). Havent ordered it yet, right now its on perfboard
- `3d/` - stl file
- `images/` - photos of the build
- `videos/` - motor tests, first track test and a timelapse

 Parts (BOM)
Full parts list with prices is in [BOM.csv](BOM.csv). Total cost was around Rs 3205.

> Note: The BOM table, including the component purchase links, was put together with help from Claude (an AI assistant). Prices and links are indicative for the Indian market - please check current price, specs and availability before ordering.

Connections
[wiring diagram](docs/wiring_diagram.svg)

You can refer to the connections and details of the components in the build guide and parts and connections pdf in `docs/`.

Main ones:
- Motor driver: AIN1 D18, AIN2 D19, PWMA D5, BIN1 RX2, BIN2 TX2, PWMB D4, STBY D23
- Sensor IR (led on) pin goes to D22
- Battery goes through a switch, then to the motor driver VM and a mini 360 buck set to 5V for the ESP32

## How to use
1. Upload the code with arduino ide (ESP32 board).
2. When it turns on the led blinks for 5 sec, move the sensor over the black line and white during this so it calibrates.
3. Press the BOOT button to start.
4. For the phone codes connect to "LFR-PID" in a bluetooth serial app and send stuff like `kp 60`, `kd 0.3`, `base 50`, `go`, `stop`, `cal`.

## Progress
-  Parts bought
-  Perfboard soldered
-  Motors working
-  First test on track
-  Soldering new IR sensor
-  PID tuning (still doing)
- Will see later if I wanna do it PCB
- Speed is never enough will definitely make it faster.
