# Parabola Lab

A 3D-printed spring launcher that predicts where a ball will land, points a laser at that spot before the shot, then measures the real shot.

Dynamics course project (ME 3421), Islamic University of Madinah, Fall 2026.
Team: Mouayad Alzori, Yousef Aljundabi, Khaled Bahamdan. Supervisor: Dr. Asad Ali.

**[Open the control page](https://mouayad-alzori.github.io/parabola-lab/)** · [Report (PDF)](report/Parabola_Lab_IEEE_Report.pdf) · [Poster (PDF)](report/Parabola_Lab_Poster.pdf)

![Parabola Lab launcher with its 80 cm track](images/launcher.jpg)

## My part (Mouayad)

- Came up with the concept and how it works: a spring-fired barrel aimed by a servo, infrared gates for launch speed, a laser beam for flight time, and a laser that marks the predicted landing point
- Formed the team, assigned the tasks and followed the work to the end
- Wired all the electronics: ESP32, two servos, IR gates, lasers and receiver
- Uploaded the firmware and tested it on the launcher
- Found and fixed bugs in the firmware and control page, including errors in AI-assisted code

## How one shot works

1. Choose the ball, the spring notch and the angle on the control page.
2. The page predicts the launch speed, flight time and landing distance.
3. Over Bluetooth, the ESP32 turns the barrel to the angle and aims a laser at the predicted landing point.
4. Fire. Two infrared gates measure the launch speed, and a laser beam along the track measures the flight time.
5. Read the landing point on the ruler. The page shows the error of each prediction.

## Design

| | |
|---|---|
| Structure | PETG, 3D-printed; 210 × 210 mm body with a ball drawer |
| Barrel | 20.8 mm bore for 20 mm balls; MG996R servo, 0° to 50° |
| Spring | Quick-change unit, four notches (17.9 to 29.9 mm), no tools needed |
| Balls | Five colours, 1.8 g to 6.9 g |
| Track | Printed, 80 cm ruler |
| Electronics | ESP32 DevKit V1, SG90 laser servo, 2 IR gates, timing laser and receiver, 5 V USB-C |

![Section through the barrel and the quick-change spring unit](images/section.jpg)

## Physics model

- **Launch speed:** energy balance of the spring, with the moving masses of ball, piston and spring, the work against gravity along the barrel, and one fitted efficiency.
- **Launch point:** moves with the angle, because the pivot sits 23 mm behind the muzzle. Ignoring this under-predicts the range by about 6 %.
- **Flight:** quadratic air drag, integrated numerically with a 0.2 ms step.

Predicted ranges cover 16 to 66 cm over all balls, notches and angles.

![Control page showing the predicted trajectory](images/control-page.jpg)

## Status

Designed, printed, wired and calibrated. The spring stiffness comes from a load test and the coil count (about 500 N/m). The efficiency is still fitted to one approximate reading, so predictions are provisional until the planned test shots are recorded.

Images above are CAD renders.
