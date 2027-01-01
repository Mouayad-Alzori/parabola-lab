# Hardware

## Main parts

| Part | Use |
|---|---|
| ESP32 DevKit V1 on an HW-777 expansion board | Controller |
| MG996R servo with a 25-tooth adapter | Barrel angle |
| SG90 servo and a small red laser | Shows the predicted landing point |
| Compression spring, 20 mm outer diameter, cut to 50 mm | Launch |
| Buzzer, green LED, 2N2222 transistors, 1 kΩ resistors | Signals and switching |
| USB-C panel socket and a switch | 5 V supply |
| PETG filament | All printed parts |

## Spring unit

The folder [spring-unit](spring-unit) has the quick-change unit at the rear of the barrel. A ring turns onto the barrel and a cap turns into the ring, each with a quarter turn, so the spring is changed without tools.

- `Parabola Lab - spring unit.f3d`: Fusion file with the full history and named sizes.
- `stl/`: the parts to print. Print `0-test-barrel-end.stl` first to check the fit.

![Section through the barrel and the spring unit](../images/section.jpg)

The CAD files of the main body are not included.

## Paper parts

Print the files in [print](print) at 100 % (actual size).

- `ruler-and-angle-scale-A4.pdf`: ruler strips from 0 to 80 cm and four designs of the angle scale. Our track uses 0 to 60 cm.
- `drawer-labels-A4.pdf`: labels for the drawer. The QR code opens our control page.
