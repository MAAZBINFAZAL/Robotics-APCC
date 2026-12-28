# ASTRA | Autonomous Path-Finding Cargo Cart

**Grand Valley State University · EGR 604 · Fall 2026**  
Team Victory Kings · Maaz Bin Fazal and Tania Martinez Rodriguez

ASTRA is a cargo cart built around an Arduino Mega 2560. Five sensors track a tape path, RFID tags tell the cart which way to turn, and wheel encoders measure how far it travels during a maneuver. Separate sketches let the team test obstacle avoidance and drive the cart over Bluetooth.

<p align="center">
  <img src="03-Images/APCC-Cover.jpeg" width="680" alt="ASTRA cargo cart prototype">
</p>

**[Project poster](06-Research-Poster/APCC-Team-B-Research-Poster.pdf) · [Circuit diagram](05-Circuit-Diagrams/APCC-Circuit-Diagram.png) · [SolidWorks assembly](02-CAD-and-3D-Design/APCC_CAD%20V2/APCC_assemblyV4.SLDASM) · [STEP model](02-CAD-and-3D-Design/APCC_CAD%20V2/APCC_assemblyV4.STEP)**

## Demonstrations and firmware

Each row pairs a demonstration with the Arduino sketch for that behavior. Upload one sketch at a time.

| Video | What to look for | Firmware |
| --- | --- | --- |
| [Line following with RFID](04-Demonstration-Videos/APCC%20Team%20B%20Line%20Following%20with%20RFID.mp4) | Steering corrections and a tag-directed turn | [LineFollowingCW-CCW-V2](01-Source-Code/APCC_Arduino/LineFollowingCW-CCW-V2/LineFollowingCW-CCW-V2.ino) |
| [Obstacle avoidance](04-Demonstration-Videos/APCC%20Team%20B%20Obstacle%20Avoidance.mp4) | Leaving the original path, passing the obstacle and returning | [ObstacleAvoidance](01-Source-Code/APCC_Arduino/ObstacleAvoidance/ObstacleAvoidance.ino) |
| [Bluetooth manual mode](04-Demonstration-Videos/APCC%20Team%20B%20Manual%20Mode.mp4) | Forward, reverse and differential steering | [Mnual](01-Source-Code/APCC_Arduino/Mnual/Mnual.ino) |

The MP4s use [Git LFS](https://git-lfs.com/). If GitHub does not preview a video, use the download button or run `git lfs pull` in your clone.

## How the cart handles an RFID turn

The line follower reads the sensors from left to right on A0–A4. Black tape reads LOW. The steering controller starts with gains of **Kp = 55, Ki = 0, Kd = 20**. With the integral gain at zero, the initial response uses proportional and derivative feedback.

1. **Follow tape.** Use the sensor pattern to estimate lateral error and adjust the left and right wheel speeds.
2. **Identify a route marker.** Match the four-byte tag ID against the configured clockwise and counterclockwise tags.
3. **Reverse 20 cm.** Track each wheel independently using encoder counts, then pivot in the selected direction.
4. **Advance 10 cm and hold.** The controller also holds if the front sensors detect an obstruction during this last step.

The standalone obstacle sketch uses a 30 cm ultrasonic trigger and a 12 cm immediate-stop threshold. The manual sketch stops the motors if it goes 500 ms without a valid movement command.

## Wiring and setup

[![APCC electrical connections](05-Circuit-Diagrams/APCC-Circuit-Diagram.png)](05-Circuit-Diagrams/APCC-Circuit-Diagram.png)

| Interface | Connection or setting |
| --- | --- |
| Five-channel line sensor | A0–A4, left to right |
| MFRC522 RFID reader | SPI · SS 53 · RST 49 |
| Front obstacle sensors in the route sketch | IR A5 and A8 · ultrasonic TRIG 46 and ECHO 47 |
| Battery display | 16×2 LCD on pins 22–27 · voltage-divider input A9 |
| Bluetooth manual control | Serial1 at 9,600 baud · F, B, L and R |
| USB diagnostics | Serial Monitor at 115,200 baud |

1. Open the selected sketch in the Arduino IDE and select **Arduino Mega or Mega 2560**. Install **LiquidCrystal** and, for the route sketch, **MFRC522**. SPI comes with the board package.
2. With the wheels raised, check motor direction and encoder polarity. Run the [line sensor test](01-Source-Code/APCC_Arduino/LineSensorsTest/LineSensorsTest.ino) and [RFID test](01-Source-Code/RFID_test/RFID_test.ino) before combining the subsystems.
3. Set the tag IDs for your course and calibrate `COUNTS_PER_METER` against a measured distance. The route sketch starts at 1,844.665 counts per meter.
4. Send `show` in the route sketch's Serial Monitor to inspect the settings. Compare the reported wheel counts and tape error during a short test run.

## Mechanical design and test targets

The [poster](06-Research-Poster/APCC-Team-B-Research-Poster.pdf) lists a **16.5 × 13 × 17 in** prototype and a **13 × 6 × 13 in** cargo bay. The team used a wood chassis, laser-cut plastic panels and tapped aluminum profiles. The [CAD folder](02-CAD-and-3D-Design/APCC_CAD%20V2/) includes assembly revisions, drawings, DXF profiles and printable parts.

The [project handout](07-Project-Handout/APCC-Project-Handout.pdf) and poster define the engineering targets. The team poster leaves competition results pending.

| Design target | Requirement |
| --- | --- |
| Loaded speed | 0.8–1.2 m/s |
| Payload | Two water-filled one-gallon jugs, with a 25 lb proof load |
| Obstacle size | At least 15 × 15 × 15 cm |
| Endurance | 20 minutes moving and 30 minutes idle |

Additional test programs include [straight-line travel](01-Source-Code/APCC_Arduino/StraightLine6m/StraightLine6m.ino) and [motor calibration](01-Source-Code/APCC_Arduino/APCC_Motor_Calibration_10_Experiments/APCC_Motor_Calibration_10_Experiments.ino).
