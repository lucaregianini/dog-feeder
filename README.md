# Dog feeder

A wall-mounted, Home Assistant controlled dog feeder: a 3D-printed hopper with a gate that swings open under a €3 servo. The whole thing is modelled in Python, checked in Python and printed without supports.

<p align="center">
  <img src="docs/images/closed.png" width="49%" alt="Feeder with the gate closed under the hopper">
  <img src="docs/images/open_from_below.png" width="49%" alt="Seen from below with the gate swung open">
</p>
<p align="center"><sub>Closed (left) and open, from below (right). The see-through column is the drop path that must stay clear.</sub></p>

## How it works

| Part | Details |
|---|---|
| **Hopper** | 400 mL, 66 mm outlet, 20° cone, one printed piece |
| **Gate** | Disc on an SG90 servo, swings 89° out of the way |
| **Controller** | ESP32-C3 SuperMini running ESPHome |
| **Control** | Dispense, Open and Close buttons in Home Assistant |

Pressing **Dispense** opens the gate, waits 10 seconds, closes it, then closes it again 4 seconds later in case a piece of kibble stopped the first attempt. The gate also closes itself every time the board boots.

## Version 1 jammed

The first version had a 29 mm outlet. With 13 mm kibble, the pieces wedged into an arch and nothing came out.

| | v1 | v2 |
|---|---|---|
| Outlet | 29 mm (about 2× the kibble) | **66 mm (5× the kibble)** |
| Cone, from vertical | 30° | **20°** |
| Capacity | 312 mL | **400 mL** |

A bigger outlet needs a bigger gate, so v2 has a wider disc with ribs underneath and the servo moved further out. A later gate (v3) has its own parametric spline socket, because the v2 one printed too tight on the servo shaft.

<p align="center"><img src="docs/images/v1_closed.png" width="45%" alt="Version 1, with a narrow outlet"> <img src="docs/images/section_outlet.png" width="50%" alt="Section through the v2 outlet and gate"></p>

## Checked before printing

`verify.py` tests the geometry, so mistakes show up before plastic is used. The full report is in [docs/verification.txt](docs/verification.txt).

| Check | Result |
|---|---|
| Gate against body, servo and stop pin, every 5° of swing | 0 mm³ overlap |
| Servo can be slid into place | No collision |
| Closed gate still covers the outlet with ±2° of error | 4.0 mm overlap at worst |
| Open gate clears the outlet | By 12 mm |
| Drop path, 100 mm below the outlet | Empty |
| Meshes | All watertight |

## Design decisions

- **The servo hangs shaft-down.** Everything on the body ends on one flat plane, so it prints upright with no supports and the outlet rim is the flattest surface on the part.
- **The limit is in firmware as well as plastic.** A stop pin blocks over-travel, and the servo's maximum duty cycle is capped so no command can push it into the pin.
- **Every dimension is a parameter.** They're all in the `Params` block at the top of `feeder.py`.

## Build it

**Print:** open `print/feeder_A2L_PETG.3mf` and `print/gate_v3_A2L_PETG.3mf` in Bambu Studio, or use the STL files. Print one `stop_pin`, and `servo_shim` only if the gate gap is over about 1.2 mm. PETG, 3 walls, 10% gyroid, no supports.

**Flash:** copy `firmware/secrets.example.yaml` to `firmware/secrets.yaml`, fill it in, then:

```sh
esphome run firmware/dog-feeder.yaml
```

The servo signal is on GPIO4. The open and closed positions are calibrated for my servo, so check yours with the **Gate Test Position** slider before you add food.

**Change the design:**

```sh
pip install -r requirements.txt
python feeder.py    # STL and STEP files, written to out/
python verify.py    # the checks above
python render.py    # images (needs OpenSCAD)
python bambu.py     # print project (needs Bambu Studio on macOS)
```

## Limits

This is a home project, not a certified product. It has no camera or food-level sensor, so it can't tell you whether food actually came out. Don't rely on it alone while you're away.

## Credits

The spline dimensions were measured from the CC0 "SingleArm V2" hub ([MakerWorld 2358490](https://makerworld.com/en/models/2358490)). I set the requirements, measured the servo, printed it and tested it; the CAD and code were written with AI coding assistants.

[MIT licence](LICENSE)
