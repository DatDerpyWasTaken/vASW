# Ships in X-Plane

vASW puts its ships into X-Plane 12 through a small plugin, and reads the aircraft's position from it.
The SHIP INJECTOR, the SHIPS button and SIM OBJECT work as they do with MSFS.

## Install

1. Close X-Plane.
2. Copy the `vASW` folder into `X-Plane 12\Resources\plugins`. It is in `X-Plane Plugins` beside
   `vASW.exe`, or in `xplane_plugin` in the source.
3. Start X-Plane, and set the simulator to X-Plane in vASW.

Nothing else is needed: no Python plugin and no settings. The top bar shows `X-PLANE LINKED`.
Windows only, with vASW and X-Plane on the same computer.

The old `PI_AircraftPosition.py` is not needed any more. An `aircraft_position.json` that another
program keeps up to date is still read when the plugin isn't answering.

## Which ships

vASW lists every ship installed in X-Plane: those that come with it, and those in the libraries and
packages in `Custom Scenery`. It uses the X-Plane folder of the running X-Plane, or else the one used last.
Ships added while vASW is open appear when SIM OBJECT is opened again. A library that X-Plane has not
loaded yet needs an X-Plane restart, as always.

Each ship gets a model that suits its class: a carrier the Ford, a frigate or destroyer the Perry, a
tanker an oil tanker. The same ship always gets the same model. X-Plane has no submarine, cruise ship or
destroyer of its own, so without add-ons those classes get the nearest there is.

To change a ship's model, use SIM OBJECT on the ship, CHANGE MODEL in the ship injector, or SELECT MODEL
in the menu. Picks are saved in `ship_model_overrides.json`, apart from the picks for MSFS.

Add-on models are not all built facing the same way. vASW measures each one to find its bow and its
middle. It can be wrong for a model that is much the same shape at both ends, or a small boat with an
outboard motor: such a model may face backwards.

The sea radar and the IR camera use the shapes of the same models.

## Status of a ship

| Status | Meaning |
|---|---|
| In X-Plane | It is drawn |
| Adding... | X-Plane is loading the model |
| Waiting for X-Plane | The plugin is not answering |
| Plugin not in X-Plane | `Resources\plugins\vASW` is missing |
| Failed: click to retry | The model is not installed, or X-Plane could not load it |

The plugin writes what it does to X-Plane's `Log.txt`, in lines that start with `vASW:`.

## Not the same as MSFS

- You can't land on the ships: X-Plane has no solid decks on objects drawn by a plugin.
- The ships have no wakes.
- Sonobuoys falling under a parachute are only for MSFS.

## Files

- `xplane_ships.py`: finds, measures and chooses the ships
- `xplane_link.py`: vASW's side of the connection
- `xplane_plugin/vASW.cpp`: the plugin; `build_plugin.bat` builds it (Visual Studio with C++)

## Messages

UDP on 127.0.0.1, port 49755. Text, fields separated by tabs, at most 8,000 bytes, starting with `vASW1`.

From vASW:

| Message | |
|---|---|
| `HELLO` | Every second. Asks for the position |
| `SHIPS seq total`, then a line per ship | Five times a second. The full list; ships not in it are removed. A long list is split over messages with the same `seq` |
| `S id lat lon heading course knots bow middle_x middle_z files` | One ship. `course` and `knots` are over the ground. `bow` is where the model's bow points, `middle_x` and `middle_z` its middle in metres, `files` the .obj files, separated by a vertical bar. A new id loads the model afresh |
| `MOVE lat lon height_m heading knots` | Moves the aircraft (SHIP AFT) |
| `BYE` | Removes the ships |

From the plugin, to each vASW heard in the last 30 seconds:

| Message | |
|---|---|
| `POS version lat lon height_m above_ground_m indicated_ft heading speed_ms folder` | 25 times a second |
| `STATE` and a word per ship | `L`, `D` or `F` (loading, drawn, failed) and the id |

Between lists the plugin moves the ships along at their speed. If vASW goes silent they are removed after 30 seconds.
