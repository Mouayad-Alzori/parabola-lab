"""Parabola Lab: launch speed, flight time and landing distance of one shot.

    python launch_model.py --mass 1.8 --notch 2 --angle 30
    python launch_model.py --table
"""
import argparse
import math

G = 9.81              # m/s^2
K_SPRING = 500.0      # N/m, load test and coil count
EFFICIENCY = 0.124    # fitted to one approximate shot
M_PISTON = 0.012      # kg, piston, rod and knob (estimate)
M_SPRING = 0.0015     # kg (estimate)
PRELOAD = 0.0061      # m, compression of the spring at rest
FREE_LENGTH = 0.0546  # m, path of the ball in the barrel after it leaves the piston
L_MUZZLE = 0.023      # m, from the pivot to the muzzle
H_PIVOT = 0.227       # m, pivot above the table
H_LANDING = 0.013     # m, ball centre when it touches the track
DIAMETER = 0.020      # m
RHO, CD = 1.2, 0.47   # air density, drag coefficient of a sphere
RULER_ZERO = 3.9      # cm, from the pivot to the 0 of the ruler

NOTCHES = (17.9, 21.9, 25.9, 29.9)  # mm of spring compression
BALLS = {"white": 1.8, "yellow": 2.4, "black": 2.7, "red": 3.6, "green": 6.9}  # g; white and black were weighed


def launch(mass_g, compression_mm, angle_deg, dt=0.0002):
    """Return the prediction as a dict, or None if the ball does not leave the barrel."""
    m, x = mass_g / 1000, compression_mm / 1000
    s, c = math.sin(math.radians(angle_deg)), math.cos(math.radians(angle_deg))

    # energy balance up to the point where the piston stops, then the free path in the barrel
    work = EFFICIENCY * K_SPRING * (x * x + 2 * x * PRELOAD) - 2 * (m + M_PISTON) * G * s * x
    v2 = work / (m + M_PISTON + M_SPRING / 3) - 2 * G * s * FREE_LENGTH
    if v2 <= 0:
        return None
    v0 = math.sqrt(v2)

    # flight with quadratic air drag
    drag = 0.5 * RHO * CD * math.pi * DIAMETER ** 2 / 4 / m
    px, py, vx, vy, t = L_MUZZLE * c, H_PIVOT + L_MUZZLE * s, v0 * c, v0 * s, 0.0
    top = py
    while py > H_LANDING:
        x0, y0 = px, py
        v = math.hypot(vx, vy)
        vx -= drag * v * vx * dt
        vy -= (G + drag * v * vy) * dt
        px, py, t = px + vx * dt, py + vy * dt, t + dt
        top = max(top, py)
    f = (H_LANDING - py) / (y0 - py)  # part of the last step below the landing height
    distance = (px - (px - x0) * f) * 100
    return {"speed_m_s": v0, "time_ms": (t - dt * f) * 1000, "range_cm": distance,
            "ruler_cm": distance - RULER_ZERO, "peak_cm": top * 100}


def main():
    p = argparse.ArgumentParser(description="Parabola Lab launch model")
    p.add_argument("--mass", type=float, default=1.8, help="ball mass in grams")
    p.add_argument("--notch", type=int, choices=(1, 2, 3, 4), default=2, help="spring notch")
    p.add_argument("--angle", type=float, default=30, help="barrel angle in degrees, 0 to 50")
    p.add_argument("--table", action="store_true", help="range of every ball and notch at the chosen angle")
    a = p.parse_args()
    if a.table:
        print(f"Range from the pivot in cm at {a.angle:g} degrees")
        print("ball    mass  " + "  ".join(f"notch {i}" for i in range(1, 5)))
        for name, mass in BALLS.items():
            shots = [launch(mass, x, a.angle) for x in NOTCHES]
            print(f"{name:7} {mass:3.1f} g " + "  ".join(f"{s['range_cm']:7.1f}" if s else "      -" for s in shots))
        return
    r = launch(a.mass, NOTCHES[a.notch - 1], a.angle)
    if r is None:
        print("The ball does not leave the barrel at this setting.")
        return
    print(f"Launch speed   {r['speed_m_s']:.2f} m/s")
    print(f"Flight time    {r['time_ms']:.0f} ms")
    print(f"Range          {r['range_cm']:.1f} cm from the pivot")
    print(f"On the ruler   {r['ruler_cm']:.1f} cm")
    print(f"Highest point  {r['peak_cm']:.1f} cm above the table")


if __name__ == "__main__":
    main()
