# Parabola Lab

A 3D-printed spring launcher that predicts where a ball will land and points a laser at that spot before the shot.

Dynamics course project (ME 3421), Islamic University of Madinah, Fall 2026.
Team: Mouayad Alzori, Yousef Aljundabi, Khaled Bahamdan. Supervisor: Dr. Asad Ali.

**[Open the control page](https://mouayad-alzori.github.io/parabola-lab/)** · [Report (PDF)](report/Parabola_Lab_IEEE_Report.pdf) · [Poster (PDF)](report/Parabola_Lab_Poster.pdf)

![Parabola Lab launcher, rendered from the CAD model](images/launcher.jpg)

The simulation on the control page runs in any browser, without the launcher.

## How one shot works

1. Choose the ball, the spring notch and the angle on the control page.
2. The page predicts the launch speed, the flight time and the landing distance.
3. Press *Prepare launch*. Over Bluetooth, the ESP32 turns the barrel to the angle and aims the laser at the predicted landing point.
4. A beep and a green light show that the launcher is ready. Release the spring by hand.
5. Read the landing point on the ruler and type it in. The page stores the trial and shows the difference from the prediction.

## My part (Mouayad)

- Came up with the concept and how it works: a spring-fired barrel aimed by a servo, infrared gates for launch speed, a laser beam for flight time, and a laser that marks the predicted landing point
- Formed the team, assigned the tasks and followed the work to the end
- Wired all the electronics: ESP32, two servos, IR gates, lasers and receiver
- Uploaded the firmware and tested it on the launcher
- Found and fixed bugs in the firmware and control page, including errors in AI-assisted code

## Design

| | |
|---|---|
| Structure | PETG, 3D-printed; 210 × 210 mm body with a ball drawer |
| Barrel | 20.8 mm bore for 20 mm balls; MG996R servo, 0° to 50° |
| Spring | Quick-change unit, four notches (17.9 to 29.9 mm), no tools needed |
| Track | Three printed pieces with a printed ruler, 60 cm |
| Pointing laser | On an SG90 servo, calibrated at 14 points from 10.5 to 59 cm |
| Electronics | ESP32 DevKit V1, buzzer, green ready light, 5 V USB-C supply |
| Link | Bluetooth Low Energy, short JSON messages |

![Section through the barrel and the quick-change spring unit](images/section.jpg)

![Angle scale, laser servo and name plate, rendered from the CAD model](images/angle-scale.jpg)

## Physics model

- **Launch speed:** energy balance of the spring, with the moving masses of ball, piston and spring, the work against gravity along the barrel, and one fitted efficiency.
- **Launch point:** moves with the angle, because the pivot sits 23 mm behind the muzzle. Ignoring this under-predicts the range by about 6 %.
- **Flight:** quadratic air drag, integrated numerically with a 0.2 ms step.

The same model is in [model/launch_model.py](model/launch_model.py), which needs only Python:

```
python model/launch_model.py --mass 1.8 --notch 2 --angle 30
```

![Control page with the predicted path](images/control-page.jpg)

## Results and limits

| | Status |
|---|---|
| Bluetooth control, barrel angle, laser pointer, quick-change spring unit | Working on the launcher |
| Spring stiffness | 350 ± 28 N/m measured on an uncut 70 mm spring; about 500 N/m worked out for the mounted 50 mm spring |
| Ball masses | White 1.8 g and black 2.7 g weighed; yellow, red and green are estimates |
| Efficiency | 0.124, fitted to one approximate landing distance (40 cm), so the predictions are provisional |
| Infrared speed gates | Built and tested on the bench, not reliable inside the barrel, not used in the final version |
| Timing laser for the flight time | Tested on the bench, not mounted |
| Accuracy of the prediction | Not tested yet; repeated shots at one setting still scatter widely |

The report and the poster describe the full design: an 80 cm track, five balls, the infrared gates and the timing laser. The launcher as built has a 60 cm track and is measured with the ruler.

**Next steps:** make the shots more repeatable, fire the planned test shots, and refine the efficiency.

![The launcher with its 60 cm track, rendered from the CAD model](images/track.jpg)

## What is in this repository

| Folder | Content |
|---|---|
| [index.html](index.html) | The control page: one file, no server and no libraries |
| [firmware](firmware) | ESP32 code, pin list, upload steps and Bluetooth commands |
| [hardware](hardware) | Spring unit (Fusion file and STL), ruler, angle scale and drawer label to print |
| [model](model) | The physics model in Python |
| [data](data) | Spring load test and servo calibration tables |
| [report](report) | Report and poster |

To control a launcher, open the page in Chrome or Edge on a laptop or an Android phone. Browsers on the iPhone show the page but cannot connect.

## Notes

- The firmware, the control page, the CAD model of the spring unit, the calculations and the documents were developed with AI assistance (Claude) and tested on the launcher by the team.
- The launcher pictures are rendered from the CAD model. They are not photos.
