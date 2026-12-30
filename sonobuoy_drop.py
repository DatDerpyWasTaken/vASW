"""Sonobuoys falling to the sea under a parachute, shown in MSFS.

Fall works out the way down. main() is a small program of its own (vASW starts it
with --sonobuoy-drops), so the buoys move with every frame the simulator draws,
however busy vASW is. The models are in sonobuoy_model/.
"""
import json
import math
import os
import random
import socket
import time
from ctypes import POINTER, byref, c_char_p, c_double, c_float, c_void_p, cast, sizeof
from ctypes.wintypes import DWORD, HANDLE

G = 9.81
FALL_SPEED = 30.0  # m/s under the parachute: Ultra's SSQ-53D(3) and SSQ-553G datasheets
TUBE_SPEED = 95.0  # what the bare tube would reach
OPENS, OPEN = 0.5, 1.2  # seconds after release: the canopy streams out, and is full
STEP = 0.02
METRES_PER_DEGREE = 111195.0

TUBE, OPENING, PARACHUTE, CANOPY, FLOAT, SPOUT, SPRAY = (f"vASW Sonobuoy{end}" for end in ("", " Opening", " Parachute", " Canopy", " Float", " Spout", " Spray"))
FOAM = tuple(f"vASW Sonobuoy Foam {n}" for n in (1, 2, 3))
MODELS = (TUBE, OPENING, PARACHUTE, SPOUT, SPRAY, *FOAM, CANOPY, FLOAT)
HIDDEN_M = -60.0  # models wait their turn this far under the sea
SPOUT_UP, SPRAY_UP = 6.5, 4.2  # m/s
CANOPY_SINKS = 12.0  # seconds after the splash
OVER = CANOPY_SINKS + 8.0


class Fall:
    """One buoy's way down. Speeds in m/s; wind_from in degrees; height above the sea in metres."""

    def __init__(self, lat, lon, height, east=0.0, north=0.0, wind=0.0, wind_from=0.0, up=0.0, heading=0.0):
        self.lat, self.lon, self.height = lat, lon, max(0.0, height)
        blow = math.radians(wind_from + 180)
        wind_east, wind_north = wind * math.sin(blow), wind * math.cos(blow)
        x = y = lean = 0.0
        z, t, turn = self.height, 0.0, math.radians(heading)
        self.steps = [(x, y, z, turn, lean)]
        while z > 0 and t < 1200:
            limit = 1 / TUBE_SPEED ** 2 + (1 / FALL_SPEED ** 2 - 1 / TUBE_SPEED ** 2) * min(1.0, max(0.0, (t - OPENS) / (OPEN - OPENS))) ** 2
            air_east, air_north = east - wind_east, north - wind_north
            speed = math.sqrt(air_east ** 2 + air_north ** 2 + up ** 2)
            drag = 1 / (1 + G * limit * speed * STEP)  # implicit, so a hard opening cannot overshoot
            air_east, air_north, up = air_east * drag, air_north * drag, (up - G * STEP) * drag
            east, north = air_east + wind_east, air_north + wind_north
            x, y, z, t = x + east * STEP, y + north * STEP, z + up * STEP, t + STEP
            level = math.hypot(air_east, air_north)
            if level > 0.5:
                turn = math.atan2(air_east, air_north)
            # The tube comes out of its launcher upright and swings round to trail its canopy.
            wanted = min(1.35, math.atan2(level, max(0.1, -up)))
            lean += (wanted - lean) * min(1.0, STEP * (1.5 if t < OPENS else 6.0))
            self.steps.append((x, y, z, turn, lean))
        self.seconds = t

    def at(self, t):
        """(metres east, metres north, height, heading, lean back) at t seconds."""
        place = min(max(0.0, t / STEP), len(self.steps) - 1)
        i = min(int(place), len(self.steps) - 2)
        if i < 0:
            return self.steps[0]
        part, a, b = place - i, self.steps[i], self.steps[i + 1]
        turn = (b[3] - a[3] + math.pi) % (2 * math.pi) - math.pi
        return tuple(p + (q - p) * part for p, q in zip(a[:3], b[:3])) + (a[3] + turn * part, a[4] + (b[4] - a[4]) * part)

    def latlon(self, t):
        east, north = self.at(t)[:2]
        return self.lat + north / METRES_PER_DEGREE, self.lon + east / (METRES_PER_DEGREE * math.cos(math.radians(self.lat)))


class Drop:
    """What each of a buoy's models does, moment by moment."""

    def __init__(self, fall, started, sea):
        self.fall, self.started, self.sea = fall, started, sea
        self.ids = {}  # model: its object in MSFS
        self.shown = {}  # model: where it was last put
        self.swing, self.spin = random.uniform(0, 6.28), random.uniform(0, 6.28)
        self.splash = fall.latlon(fall.seconds)
        self.finished = False  # the splash is over and only the float is left

    def places(self, now):
        """{model: (lat, lon, height, pitch, bank, heading)} for the models to be seen now, angles as MSFS wants them."""
        t = now - self.started
        after = t - self.fall.seconds
        if after < 0:
            lat, lon = self.fall.latlon(t)
            _, _, height, turn, lean = self.fall.at(t)
            model = TUBE if t < OPENS else OPENING if t < OPEN else PARACHUTE
            swing = min(1.0, max(0.0, t - OPENS)) * (0.05 + 0.20 * math.exp(-t / 5))
            # MSFS counts nose down as positive; leaning back is nose up.
            return {model: (lat, lon, height, -lean + swing * math.sin(2.6 * t + self.swing), swing * math.cos(2.1 * t + self.swing), turn)}
        lat, lon = self.splash
        flat = lambda height, turn=0.0: (lat, lon, height, 0.0, 0.0, self.spin + turn)
        out = {}
        # Models of the water rise out of the sea and fall back into it, like the water does.
        height = SPRAY_UP * after - G / 2 * after ** 2 - 0.15
        if height > -1.2 and after < 1.2:
            out[SPRAY] = flat(min(0.0, height))
        late = after - 0.12
        height = -3.5 + (SPOUT_UP + 2.0) * late - G / 2 * late ** 2 if late > 0 else -9
        if height > -3.6:
            out[SPOUT] = flat(min(0.2, height))
        if after < 9.0:
            out[FOAM[0 if after < 0.35 else 1 if after < 1.1 else 2]] = flat(0.02 if after < 6 else 0.02 - (after - 6) * 0.03)
        if after < CANOPY_SINKS + 3:
            sunk = max(0.0, after - CANOPY_SINKS)
            settle = max(0.0, 0.8 - 1.1 * after)
            out[CANOPY] = (lat + 0.9 / METRES_PER_DEGREE, lon, 0.02 + settle - 0.3 * sunk + 0.02 * math.sin(1.7 * after), 0.04 * math.sin(1.3 * after), 0.04 * math.cos(1.1 * after), self.spin)
        if after > 2.0:
            rise = min(0.0, -1.2 + 1.0 * (after - 2.0))  # the float bobs up a moment later
            out[FLOAT] = (lat, lon, rise + 0.05 * math.sin(1.5 * after + self.swing), 0.10 * math.sin(1.1 * after), 0.10 * math.sin(1.4 * after + 1), self.spin)
        self.finished = after > OVER
        return out


class Simulator:
    """A link to MSFS of our own: our aircraft every frame, and objects to put down and move."""

    OWN = ((b"PLANE LATITUDE", b"degrees"), (b"PLANE LONGITUDE", b"degrees"), (b"PLANE ALTITUDE", b"meters"), (b"PLANE HEADING DEGREES TRUE", b"radians"),
           (b"VELOCITY WORLD X", b"meters per second"), (b"VELOCITY WORLD Z", b"meters per second"), (b"VELOCITY WORLD Y", b"meters per second"),
           (b"GROUND ALTITUDE", b"meters"), (b"AMBIENT WIND VELOCITY", b"meters per second"), (b"AMBIENT WIND DIRECTION", b"degrees"))
    PLACE = ((b"PLANE LATITUDE", b"degrees"), (b"PLANE LONGITUDE", b"degrees"), (b"PLANE ALTITUDE", b"meters"),
             (b"PLANE PITCH DEGREES", b"radians"), (b"PLANE BANK DEGREES", b"radians"), (b"PLANE HEADING DEGREES TRUE", b"radians"))

    def __init__(self):
        from SimConnect import Attributes, Enum as kinds
        self.kinds, self.link = kinds, HANDLE()
        self.dll = dll = Attributes.SimConnectDll(os.path.join(os.path.dirname(os.path.abspath(Attributes.__file__)), "SimConnect.dll"))
        dll.Open(byref(self.link), b"vASW sonobuoys", None, 0, None, 0)
        dll.AddToDataDefinition.argtypes = [HANDLE, DWORD, c_char_p, c_char_p, DWORD, c_float, DWORD]
        dll.RequestDataOnSimObject.argtypes = [HANDLE] + [DWORD] * 8
        dll.SetDataOnSimObject.argtypes = [HANDLE, DWORD, DWORD, DWORD, DWORD, DWORD, c_void_p]
        dll.AICreateSimulatedObject.argtypes = [HANDLE, c_char_p, kinds.SIMCONNECT_DATA_INITPOSITION, DWORD]
        dll.AIRemoveObject.argtypes = [HANDLE, DWORD, DWORD]
        number = int(kinds.SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_FLOAT64)
        for definition, values in ((1, self.OWN), (2, self.PLACE)):
            for name, unit in values:
                dll.AddToDataDefinition(self.link, definition, name, unit, number, 0, 0xFFFFFFFF)
        dll.RequestDataOnSimObject(self.link, 1, 1, 0, int(kinds.SIMCONNECT_PERIOD.SIMCONNECT_PERIOD_VISUAL_FRAME), 0, 0, 0, 0)
        self.own, self.frames, self.closed = None, 0, False
        self.made, self.asked, self.refused = {}, 100, 0  # request: object
        self.handler = dll.DispatchProc(self._heard)

    def _heard(self, message, size, context):
        kind, ids = message.contents.dwID, self.kinds.SIMCONNECT_RECV_ID
        if kind == ids.SIMCONNECT_RECV_ID_SIMOBJECT_DATA:
            body = cast(message, POINTER(self.kinds.SIMCONNECT_RECV_SIMOBJECT_DATA)).contents
            self.own = tuple(cast(body.dwData, POINTER(c_double * len(self.OWN))).contents)
            self.frames += 1
        elif kind == ids.SIMCONNECT_RECV_ID_ASSIGNED_OBJECT_ID:
            body = cast(message, POINTER(self.kinds.SIMCONNECT_RECV_ASSIGNED_OBJECT_ID)).contents
            self.made[int(body.dwRequestID)] = int(body.dwObjectID)
        elif kind == ids.SIMCONNECT_RECV_ID_EXCEPTION:
            self.refused += 1
        elif kind == ids.SIMCONNECT_RECV_ID_QUIT:
            self.closed = True

    def listen(self):
        self.dll.CallDispatch(self.link, self.handler, None)

    def make(self, model, place):
        """Ask for an object. Its number turns up in self.made under the returned request."""
        at = self.kinds.SIMCONNECT_DATA_INITPOSITION()
        at.Latitude, at.Longitude, at.Altitude = place[0], place[1], place[2] / 0.3048
        at.Pitch, at.Bank, at.Heading = (math.degrees(angle) for angle in place[3:6])
        at.OnGround, at.Airspeed = 0, 0
        self.asked += 1
        self.dll.AICreateSimulatedObject(self.link, model.encode(), at, self.asked)
        return self.asked

    def move(self, number, place):
        data = (c_double * 6)(*place)
        self.dll.SetDataOnSimObject(self.link, 2, number, 0, 0, sizeof(data), data)

    def remove(self, number):
        self.asked += 1
        self.dll.AIRemoveObject(self.link, number, self.asked)

    def close(self):
        self.dll.Close(self.link)


class Show:
    """All the buoys in the air and afloat."""

    def __init__(self, sim):
        self.sim, self.drops, self.waiting = sim, {}, {}

    def release(self, name, order):
        """Let a buoy go, from our aircraft unless the order says where. Returns its fall."""
        own = self.sim.own
        if "lat" in order:
            sea = 0.0
            fall = Fall(order["lat"], order["lon"], order["height"], order.get("east", 0), order.get("north", 0), order.get("wind", 0), order.get("wind_from", 0), heading=order.get("heading", 0))
        elif own:
            sea = own[7]
            fall = Fall(own[0], own[1], own[2] - sea - 1.5, own[4], own[5], own[8], own[9], own[6], math.degrees(own[3]))
        else:
            return None
        drop = self.drops[name] = Drop(fall, time.time(), sea)
        now = drop.places(drop.started)
        for model in MODELS:
            place = now.get(model) or (*drop.splash, HIDDEN_M, 0.0, 0.0, 0.0)
            self.waiting[self.sim.make(model, (*place[:2], place[2] + sea, *place[3:]))] = (name, model)
        return fall

    def update(self, now):
        for request, number in list(self.sim.made.items()):
            del self.sim.made[request]
            name, model = self.waiting.pop(request, (None, None))
            if name in self.drops:
                self.drops[name].ids[model] = number
            else:  # its buoy went while MSFS was making it
                self.sim.remove(number)
        for drop in self.drops.values():
            if drop.finished and len(drop.ids) > 1:
                for model in [m for m in drop.ids if m != FLOAT]:
                    self.sim.remove(drop.ids.pop(model))
            wanted = drop.places(now)
            for model, number in drop.ids.items():
                place = wanted.get(model)
                if place:
                    self.sim.move(number, (*place[:2], place[2] + drop.sea, *place[3:]))
                    drop.shown[model] = True
                elif drop.shown.pop(model, False):
                    self.sim.move(number, (*drop.splash, HIDDEN_M + drop.sea, 0.0, 0.0, 0.0))

    def missing(self, now):
        """Has MSFS given us none of a buoy's models, seconds after we asked?"""
        return any(not drop.ids and now - drop.started > 3 for drop in self.drops.values())

    def forget(self, name):
        for number in self.drops.pop(name).ids.values():
            self.sim.remove(number)

    def clear(self):
        for name in list(self.drops):
            self.forget(name)


def main(port):
    """vASW says {"drop": name, ...} and, twice a second, {"keep": [names]}. We answer with when and where each will splash."""
    link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    link.bind(("127.0.0.1", 0))
    link.setblocking(False)
    host, heard, said, next_try = ("127.0.0.1", port), time.time(), 0.0, 0.0
    sim = show = None
    done = {}  # drops already answered, since vASW asks again until it hears
    drawn = -1

    def say(**words):
        try:
            link.sendto(json.dumps({"buoys": 1, **words}).encode(), host)
        except OSError:
            pass

    try:
        while time.time() - heard < 15:
            now = time.time()
            if sim is None and now > next_try:
                next_try = now + 5
                try:
                    sim = Simulator()
                    show, drawn = Show(sim), -1
                except Exception as exc:
                    sim = None
                    print(f"Sonobuoys: no link to MSFS ({exc})")
            if sim:
                sim.listen()
                if sim.closed:
                    sim = show = None
                    continue
            if now - said > 0.5:
                said = now
                say(ready=bool(sim and sim.own), missing=bool(show and show.missing(now)))
            while True:
                try:
                    data, sender = link.recvfrom(65535)
                except OSError:
                    break
                if sender != host:
                    continue
                heard = now
                order = json.loads(data)
                if order.get("quit"):
                    return
                name = order.get("drop")
                if name is not None and show:
                    if name not in done:
                        fall = show.release(name, order)
                        if fall:
                            done[name] = dict(name=name, seconds=fall.seconds, at=now + fall.seconds, place=fall.latlon(fall.seconds))
                    if name in done:
                        say(**done[name])
                if "keep" in order and show:
                    for name in [n for n in show.drops if n not in order["keep"]]:
                        show.forget(name)
            if show and sim.frames != drawn:  # once for each frame MSFS draws
                drawn = sim.frames
                show.update(now)
            time.sleep(0.002)
    finally:
        if sim:
            show.clear()
            sim.listen()
            sim.close()
