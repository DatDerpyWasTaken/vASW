# Sea Radar and IR Camera

Both work from the ship models the simulator draws. vASW finds a ship's model by its title in the Community and Official folders, or beside vASW, and reads the same triangles. If a model is not on this computer, or is locked, a plain built-in ship of about the right size is used instead.

## Sea Radar

Press **SEA RADAR** on the MAP or RADAR page.

- **Echoes** come from each ship's shape, the way it faces and its range. Side-on ships are brightest. Nothing is drawn from the contact list.
- **Shadows** fall behind ships, turbines and hills. Low down, a big ship hides a small one behind it.
- **Clutter** comes from waves, rain, land and wind farms. **SEA FILTER** takes most of the sea away.
- **Submarines** show if surfaced. At periscope depth only the masts show, which are easy to miss in a rough sea.
- **Click an echo** for a close look, with the ship's own shadow and a length measured from the picture.
- **SEA STATE** follows the simulator's wind (MSFS) or waves (X-Plane). Click it to set your own.

## IR Camera

Press **IR CAMERA**, or **POINT IR HERE** in a close look. It opens in its own window and needs a graphics card with OpenGL 3.3.

| Do this | To |
| --- | --- |
| Drag, or arrow keys | Steer |
| Wheel, or + and - | Zoom |
| Click, or Space | Track a ship or a place. Again to let go |
| B | White hot or black hot |
| G | Hold the gain |

Funnels, engine rooms and sunlit sides are warm. The sea looks colder where waves mirror the sky.

## What Is Made Up

- How strongly ships reflect is scaled to published averages for their size. Temperatures are typical values.
- Hills have the right coast but invented heights.
- MSFS does not share its wave height, so the waves are worked out from its wind. They will not match the simulator's wave for wave.
- German turbines are at their registered positions. Other wind farms are in the right place, to within a few miles, but in made-up rows.

## Sources

- Sea return: NRL sea clutter model, Gregers-Hansen and Mital, 2012.
- Coast: Natural Earth 1:10m, public domain.
- UK wind farms: Renewable Energy Planning Database, UK government, Open Government Licence v3.0. A few positions corrected.
- Other wind farms: PyPSA powerplantmatching, CC BY 4.0.
