"""The ships installed in X-Plane, and which one suits each kind of ship.

X-Plane has no ship titles like MSFS. A ship is one or more .obj files, reached
through the library.txt files or lying in a scenery or plugin folder. This module
turns them into named models. Many add-on ships are stored sideways, backwards or
off-centre, so it also measures which way each one points.
"""

import math
import os
import random
import re
from collections import namedtuple
from queue import Queue
from threading import Lock, Thread

import numpy as np

# title: unique name shown and saved. package: where it comes from.
# parts: .obj paths from the X-Plane folder, drawn together.
# straight: made by X-Plane to be moved, so its bow and middle are known to be right.
Model = namedtuple("Model", "title package parts straight")
# bow: which way the bow points in the file, clockwise from its front (-Z).
# x, z: the middle of the hull. one_ship: False for a harbour full of them.
Shape = namedtuple("Shape", "bow x z length beam one_ship")
STRAIGHT = Shape(0.0, 0.0, 0.0, 0.0, 0.0, True)
PREFIX = "X-Plane: "  # marks an X-Plane title where MSFS titles are kept too
MOST_POINTS = 150000
MOST_MESH_BYTES = 60_000_000  # of one ship, for the radar and the camera

# Names that mean a ship wherever the file is.
SHIP_WORDS = re.compile(
    r"\b(\w*(?<!steam)(ships?|boats?)|vessels?|frigates?|destroyers?|corvettes?|submarines?|ferry|ferries|yachts?|yatchs?|"
    r"trawlers?|barges?|catamarans?|trimarans?|dingh(y|ies)|rhibs?|zodiacs?|kayaks?|canoes?|hovercrafts?|dhows?|"
    r"freighters?|nimitz|minesweepers?|minehunters?|icebreakers?|sailing|aircraft carrier|(oil|lng|gas|chemical) tanker|"
    r"(bulk|container|lng) carrier|whalers?|schooners?|galleons?)\b"
)
# Names that never mean a ship, even in a folder of ships.
NOT_SHIPS = re.compile(
    r"\b(airships?|space ?ships?|star ?ships?|town ?ships?|friendships?|dealerships?|long ?ships|light ?houses?|ship ?yards?|boat ?yards?|"
    r"(boat|ship) ?(house|shed|lift|ramp|trailer|hoist|rack|stand|crane|sign|hangar|dock|slip|cont|containers?)s?|"
    r"trailers?|trucks?|lorry|train|wagon|cars?|van|bus|cranes?|bridges?|docks?|piers?|jetty|quay|wharf|pontoons?|terminal|"
    r"offices?|buildings?|house|hangar|shed|signs?|shadow|ao|lods?|wakes?|crew|flags?|people|person|man|woman|buoys?|bunkers?|containers|"
    r"anchors?|rope|ladder|smoke|spray|splash|station|harbou?r|marina|fence|wall|lights?|blank|cart|pallet|"
    r"accessory|accessories|circling|helicopters?|helos?|seahawk|planes?|jets?|f ?35|harrier|aircraft(?! carrier)|oars?|paddles?|propeller|engine|debris)\b"
)
SHIP_FOLDER = re.compile(r"\b(boats?|ships?|vessels?|marine|warships?|navy|royal navy|ferries|yachts?|cruises|watercraft)\b")
GENERIC_NAME = re.compile(r"^(object|obj|model|main|base|static|low|high|default)?[ \d]*$")
EXPORTS = {  # words between the command and the library path
    "EXPORT": 0, "EXPORT_EXTEND": 0, "EXPORT_BACKUP": 0, "EXPORT_EXCLUDE": 0,
    "EXPORT_RATIO": 1, "EXPORT_SEASON": 1, "EXPORT_EXTEND_SEASON": 1, "EXPORT_EXCLUDE_SEASON": 1, "EXPORT_BACKUP_SEASON": 1,
}


def plain_words(text):
    """'Royal_Iris-MerseyFerry2' -> 'royal iris mersey ferry 2'"""
    text = re.sub(r"(?<=[a-z])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])|(?<=[A-Za-z])(?=\d)|(?<=\d)(?=[A-Za-z])", " ", text)
    return " ".join(re.sub(r"[^A-Za-z0-9/]+", " ", text).lower().split())


def is_ship(path):
    """Does this path (from inside its pack) name a ship?"""
    folder, _, name = path.replace("\\", "/").rpartition("/")
    folder, name = plain_words(folder), plain_words(os.path.splitext(name)[0])
    last = folder.rpartition("/")[2]
    if NOT_SHIPS.search(name) or NOT_SHIPS.search(last):
        return False
    return bool(SHIP_WORDS.search(name) or SHIP_FOLDER.search(folder))


def installs():
    """X-Plane folders on this computer, the most recently used first."""
    folders = []
    homes = [os.environ.get("LOCALAPPDATA", ""), os.path.expanduser("~/Library/Preferences"), os.path.expanduser("~/.x-plane")]
    for home in homes:
        for version in (12, 11):
            try:
                with open(os.path.join(home, f"x-plane_install_{version}.txt"), encoding="utf-8", errors="ignore") as f:
                    folders.extend(line.strip() for line in f if line.strip())
            except OSError:
                pass

    def last_used(folder):
        try:
            return os.path.getmtime(os.path.join(folder, "Log.txt"))
        except OSError:
            return 0.0

    found = []
    for folder in folders:
        folder = os.path.normpath(folder)
        programs = ("X-Plane.exe", "X-Plane.app", "X-Plane-x86_64")
        if folder not in found and any(os.path.exists(os.path.join(folder, name)) for name in programs):
            found.append(folder)
    return sorted(found, key=last_used, reverse=True)


def _walk(folder, depth=10, seen=None):
    """Every file under a folder, following links without going round in circles."""
    seen = set() if seen is None else seen
    real = os.path.normcase(os.path.realpath(folder))
    if depth < 0 or real in seen:
        return
    seen.add(real)
    try:
        entries = sorted(os.scandir(folder), key=lambda entry: entry.name.casefold())
    except OSError:
        return
    for entry in entries:
        try:
            if entry.is_dir():
                if entry.name.lower() not in ("earth nav data", "terrain", "textures", "parts"):
                    yield from _walk(entry.path, depth - 1, seen)
            else:
                yield entry.path
        except OSError:
            continue


def _packs(root):
    """Scenery folders in the order X-Plane reads them; switched off ones are left out."""
    custom = os.path.join(root, "Custom Scenery")
    order, off = [], set()
    try:
        with open(os.path.join(custom, "scenery_packs.ini"), encoding="utf-8", errors="ignore") as f:
            for line in f:
                command, _, path = line.strip().partition(" ")
                name = os.path.basename(path.strip().rstrip("/\\"))
                if command == "SCENERY_PACK_DISABLED":
                    off.add(name.casefold())
                elif command == "SCENERY_PACK" and not name.startswith("*"):
                    order.append(name)
    except OSError:
        pass
    try:
        for name in sorted(os.listdir(custom), key=str.casefold):
            if name not in order:
                order.append(name)
    except OSError:
        pass
    packs = [os.path.join(custom, name) for name in order if name.casefold() not in off]
    default = os.path.join(root, "Resources", "default scenery")
    try:
        packs += [os.path.join(default, name) for name in sorted(os.listdir(default), key=str.casefold)]
    except OSError:
        pass
    return [pack for pack in packs if os.path.isdir(pack)]


def _read_library(pack):
    """{library path: [real files]} in one library.txt."""
    found = {}
    try:
        with open(os.path.join(pack, "library.txt"), encoding="utf-8", errors="ignore") as f:
            lines = f.read().splitlines()
    except OSError:
        return found
    for line in lines:
        words = line.split(None, 1)
        if len(words) != 2 or words[0] not in EXPORTS:
            continue
        words = words[1].split(None, 1 + EXPORTS[words[0]])[EXPORTS[words[0]]:]
        if len(words) != 2:
            continue
        real = os.path.normpath(os.path.join(pack, words[1].strip().replace("\\", "/")))
        files = found.setdefault(words[0].replace("\\", "/"), [])
        if real not in files:
            files.append(real)
    return found


def _agp_parts(path, library):
    """The objects in an .agp when they all stand on its centre, else none."""
    objects, used, anchor = [], [], None
    try:
        with open(path, encoding="utf-8", errors="ignore") as f:
            for line in f:
                words = line.split()
                if len(words) < 2:
                    continue
                if words[0] == "OBJECT":
                    objects.append(line.split(None, 1)[1].strip().replace("\\", "/"))
                elif words[0] == "ANCHOR_PT" and len(words) >= 3:
                    anchor = (float(words[1]), float(words[2]))
                elif words[0] in ("OBJ_DRAPED", "OBJ_GRADED") and len(words) >= 5:
                    used.append((float(words[1]), float(words[2]), float(words[3]) % 360.0, int(words[4])))
    except (OSError, ValueError):
        return ()
    if not used or anchor is None or any((x, y) != anchor or turn for x, y, turn, _ in used):
        return ()
    parts = []
    for _, _, _, index in used:
        if index >= len(objects):
            return ()
        real = os.path.normpath(os.path.join(os.path.dirname(path), objects[index]))
        if not os.path.isfile(real):
            real = next(iter(library.get(objects[index], [])), "")
        if not real.lower().endswith(".obj") or not os.path.isfile(real):
            return ()
        if real not in parts:
            parts.append(real)
    return tuple(parts)


def _title(path):
    """A readable name; '.../container/1/object.obj' -> 'container 1'."""
    pieces = os.path.splitext(path.replace("\\", "/"))[0].split("/")
    name = pieces.pop()
    kept = [] if GENERIC_NAME.match(plain_words(name)) and not name.isdigit() else [name]
    while pieces and all(GENERIC_NAME.match(plain_words(piece)) for piece in kept):
        kept.insert(0, pieces.pop())
    return " ".join(kept).replace("|", " ").replace("\t", " ")


def scan(root):
    """Every ship installed in this X-Plane folder, sorted by title."""
    root = os.path.normpath(root)
    packs = _packs(root)
    library = {}  # library path -> (pack, files); the first pack to export a path wins
    for pack in packs:
        for virtual, files in _read_library(pack).items():
            library.setdefault(virtual, (pack, files))
    lookup = {virtual: files for virtual, (_, files) in library.items()}

    found = []  # (name path, package, files, straight)
    exported = set()

    def package_name(pack):
        inside = os.path.relpath(pack, root).replace("\\", "/")
        return "X-Plane" if inside.startswith("Resources/default scenery") else os.path.basename(pack)

    def add(name_path, pack, files, straight=False):
        files = tuple(path for path in files if os.path.basename(path).lower() != "blank.obj" and os.path.isfile(path))
        if files:
            found.append((name_path, pack, files, straight))

    for virtual, (pack, files) in library.items():
        exported.update(os.path.normcase(path) for path in files)
        if not is_ship(virtual):
            continue
        ours = package_name(pack) == "X-Plane"
        if virtual.lower().endswith(".obj"):
            if ours and "_any." in virtual:
                continue  # a random pick from ships that are already listed
            if len(files) == 1 or (ours and virtual.startswith("lib/ships/")):
                add(virtual, package_name(pack), files, ours)  # X-Plane draws all of these together
            else:
                for path in files:  # one name for several different ships
                    add(path, package_name(pack), (path,))
        elif virtual.lower().endswith(".agp") and "_any." not in virtual:
            for path in files:
                parts = _agp_parts(path, lookup)
                exported.update(os.path.normcase(part) for part in parts)
                add(virtual if len(files) == 1 else path, package_name(pack), parts, ours)

    # Ships that are only files: in scenery that isn't a library, and in plugins.
    loose = [(pack, package_name(pack)) for pack in packs if package_name(pack) != "X-Plane"]
    loose.append((os.path.join(root, "Resources", "default scenery", "sim objects", "dynamic"), "X-Plane"))
    plugins = os.path.join(root, "Resources", "plugins")
    try:
        loose += [(os.path.join(plugins, name), name) for name in sorted(os.listdir(plugins)) if os.path.isdir(os.path.join(plugins, name))]
    except OSError:
        pass
    for folder, package in loose:
        for path in _walk(folder):
            if path.lower().endswith(".obj") and os.path.normcase(os.path.normpath(path)) not in exported:
                if "ford_carrier" not in path and is_ship(os.path.relpath(path, folder)):
                    add(path, package, (os.path.normpath(path),))

    # The same files under two names are one ship; a moving version beats the moored one.
    models, seen, hulls = [], set(), set()
    found.sort(key=lambda item: (item[0].lower().endswith(".agp"), item[0] == "lib/ships/Frigate.obj"))
    for name_path, package, files, straight in found:
        key = frozenset(os.path.normcase(path) for path in files)
        if key in seen:
            continue
        stem = os.path.splitext(name_path)[0].casefold()
        if name_path.lower().endswith(".agp") and stem in hulls:
            continue
        seen.add(key)
        hulls.add(stem)
        models.append((name_path, package, tuple(os.path.relpath(path, root).replace("\\", "/") for path in files), straight))

    # Give each one a name of its own.
    names = {}
    for model in models:
        names.setdefault(_title(model[0]).casefold(), []).append(model)
    result, taken = [], set()
    for same in names.values():
        for name_path, package, parts, straight in same:
            title = _title(name_path)
            if len(same) > 1:
                title = f"{title} ({package})"
            if title.casefold() in taken:
                folder = os.path.basename(os.path.dirname(name_path.replace("\\", "/")))
                title = f"{_title(name_path)} ({package}, {folder})"
            number, base = 2, title
            while title.casefold() in taken:
                title, number = f"{base} {number}", number + 1
            taken.add(title.casefold())
            result.append(Model(title, package, parts, straight))
    return sorted(result, key=lambda model: model.title.casefold())


# --- shapes ----------------------------------------------------------------

def read_points(paths, most=MOST_POINTS):
    """Some of the points of these .obj files, as (right, up, back) in metres."""
    rows = []
    for path in paths:
        with open(path, encoding="utf-8", errors="ignore") as f:
            lines = [line for line in f if line.lstrip()[:3] in ("VT ", "VT\t")]
        for line in lines[::max(1, len(lines) * len(paths) // most)]:
            words = line.split(None, 4)
            try:
                rows.append((float(words[1]), float(words[2]), float(words[3])))
            except (IndexError, ValueError):
                continue
    points = np.array(rows, np.float64).reshape(-1, 3)
    return points[np.isfinite(points).all(axis=1)]


def measure(points):
    """The Shape of a ship: the tightest box round it from above, and which end is the bow."""
    if len(points) < 4:
        return STRAIGHT._replace(one_ship=False)
    # Fit the box to the hull alone: a sail or a crane may be swung out over the side.
    low, high = points[:, 1].min(), points[:, 1].max()
    hull = points[points[:, 1] <= low + 0.3 * (high - low)]
    if len(hull) < max(12, 0.15 * len(points)):
        hull = points
    plan = hull[:, (0, 2)]
    # The outermost points in every direction are enough to fit a box.
    around = np.radians(np.arange(0, 360, 1.0))
    edge = plan[np.unique(np.argmax(plan @ np.array([np.cos(around), np.sin(around)]), axis=0))]

    def box(angle):
        c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
        across, along = edge[:, 0] * c + edge[:, 1] * s, -edge[:, 0] * s + edge[:, 1] * c
        return np.ptp(across) * np.ptp(along)

    best = min(np.arange(-45.0, 45.0, 1.0), key=box)
    best = min(np.arange(best - 1.0, best + 1.0, 0.1), key=box)
    if box(0.0) <= box(best) * 1.03 or np.ptp(edge, axis=0).max() < 40.0:
        best = 0.0  # already square; only big ships are stored at an angle, to fit an aerial photo
    c, s = math.cos(math.radians(best)), math.sin(math.radians(best))
    across, along = plan[:, 0] * c + plan[:, 1] * s, -plan[:, 0] * s + plan[:, 1] * c
    turn = best
    sideways = np.ptp(across) > np.ptp(along)
    if sideways:
        across, along, turn = along, -across, turn + 90.0
    beam, length = float(np.ptp(across)), float(np.ptp(along))
    middle_across, middle_along = (across.max() + across.min()) / 2, (along.max() + along.min()) / 2
    # The bow is the narrower end. -along is forward here.
    across, along = points[:, 0] * c + points[:, 2] * s, -points[:, 0] * s + points[:, 2] * c
    if sideways:
        across, along = along, -across
    where = (along - along.min()) / max(np.ptp(along), 1e-6)
    lean = 0.0
    for part in (0.02, 0.05, 0.1, 0.15):
        front, back = across[where <= part], across[where >= 1.0 - part]
        lean += (np.ptp(back) - np.ptp(front)) / max(beam, 1e-6)
    if abs(lean) < 0.25:  # square at both ends: a big ship's bridge is aft, and most of a boat's fittings
        most = points[:, 1] > high * 0.6 if length > 90.0 else np.ones(len(points), bool)
        lean = float(where[most].mean() - 0.5) if most.any() else lean
    turn += 180.0 if lean < 0 else 0.0
    # Put the middle back into the file's own axes.
    if sideways:
        middle_across, middle_along = -middle_along, middle_across
    x = middle_across * c - middle_along * s
    z = middle_across * s + middle_along * c
    one_ship = 1.5 <= length <= 480.0 and beam <= (0.6 if length > 30.0 else 0.95) * length
    return Shape(turn % 360.0, float(x), float(z), length, beam, one_ship)


def read_triangles(path):
    """(points, triangles) of the nearest level of detail in one .obj, moving parts at rest."""
    points, order, runs, stack = [], [], [], []
    level, offset, waiting = 0, (0.0, 0.0, 0.0), False
    with open(path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            words = line.split()
            if not words:
                continue
            word = words[0]
            if word == "VT":
                points.append((float(words[1]), float(words[2]), float(words[3])))
            elif word in ("IDX", "IDX10"):
                order.extend(map(int, words[1:]))
            elif word == "ATTR_LOD":
                level += float(words[1]) > 0  # a further level, not another part of this one
            elif word == "ANIM_begin":
                stack.append(offset)
            elif word == "ANIM_end":
                offset = stack.pop() if stack else offset
            elif word == "ANIM_trans" and len(words) >= 4:
                offset = tuple(a + float(b) for a, b in zip(offset, words[1:4]))
            elif word == "ANIM_trans_begin":
                waiting = True
            elif word == "ANIM_trans_key" and waiting and len(words) >= 5:
                offset, waiting = tuple(a + float(b) for a, b in zip(offset, words[2:5])), False
            elif word == "TRIS" and level == 0:
                runs.append((int(words[1]), int(words[2]), offset))
    points, order = np.array(points, np.float64).reshape(-1, 3), np.array(order, np.int64)
    all_points, all_triangles, total = [], [], 0
    for start, count, shift in runs:
        used = order[start:start + count // 3 * 3]
        if not len(used) or used.max() >= len(points):
            continue
        used, faces = np.unique(used, return_inverse=True)
        all_points.append(points[used] + shift)
        all_triangles.append(faces.reshape(-1, 3) + total)
        total += len(used)
    if not total:
        raise ValueError("no triangles")
    return np.concatenate(all_points), np.concatenate(all_triangles)


# --- which model for which ship ----------------------------------------------

_DRY_CARGO = r"(bulk|container) carrier|cargo|container ?ship|freighter"
_CARGO = _DRY_CARGO + r"|(oil|lng|gas|chemical) ?(tanker|carrier)|ship tanker"
_FRIGATE = r"frigate|perry|type 23|fremm|corvette"
_DESTROYER = r"destroyer|t 45|type 45|arleigh|burke"
_CARRIER = r"ford carrier|aircraft carrier|nimitz|queen elizabeth|ark royal|\bcvn"
_LINER = r"cruise ?ship|cruises|queen mary|qm 2|ocean liner"
_YACHT = r"luxury yacht|yacht big|yacht"
# The first line that something installed matches is used.
RULES = {
    "Destroyer": (_DESTROYER, _FRIGATE), "Frigate": (_FRIGATE, _DESTROYER),
    "Arleigh Burke": (r"arleigh|burke", _DESTROYER, _FRIGATE), "Ticonderoga": (r"ticonderoga", _DESTROYER, _FRIGATE),
    "Independence": (r"independence|littoral", _FRIGATE, _DESTROYER),
    "Triton": (r"triton|patrol", _FRIGATE, _DESTROYER), "Surveillance": (r"patrol|research ?ship", _FRIGATE, _DESTROYER),
    "Cutter": (r"cutter|coast ?guard ship|patrol", _FRIGATE, _DESTROYER),
    "Carrier": (_CARRIER,), "Adelaide": (r"adelaide|\blhd\b|\blpd\b", _CARRIER), "Juan Carlos": (r"juan carlos|\blhd\b|\blpd\b", _CARRIER),
    "Cruise": (_LINER, r"luxury yacht"), "Hospital": (r"hospital", _LINER, r"container carrier", _CARGO),
    "Tanker": (r"(oil|gas|chemical|ship) ?tanker", r"lng carrier", _CARGO), "Cargo": (_DRY_CARGO, _CARGO), "Civilian": (_CARGO,), "Unknown": (_CARGO,),
    "Fishing": (r"trawler|fishing", r"cruiser 1200|motor medium", r"whaler"), "Yacht": (_YACHT, r"cruiser", r"sail"),
    "Tug": (r"tug ?boat|tow ?boat|\btug\b", r"cruiser 1900|motor", r"whaler"), "Ferry": (r"ferry|citycat", _LINER, r"luxury yacht"),
    "Sinking Container Ship": (r"container carrier|container ?ship", _CARGO), "Sinking Sail Ship": (r"sail",),
    "USV": (r"\busv\b|drone", r"speedboat|rhib", r"whaler|runabout"),
}
ANYTHING = r"(bulk|container|lng) carrier|oil tanker|\w*ship|\w*boat|yacht"


def category(title):
    """(group, category) for the filters in the model browser."""
    name = plain_words(title.removeprefix(PREFIX))
    for pattern, result in (
        (_CARRIER + r"|\blhd\b|\blpd\b", ("Military", "Carrier & Amphibious")), (_FRIGATE + "|" + _DESTROYER, ("Military", "Destroyer & Frigate")),
        (r"patrol|coast ?guard|cutter", ("Military", "Corvette & Patrol")), (r"submarine|astute|\bhms\b|\buss\b|navy|warship", ("Military", "Submarines & Other")),
        (r"trawler|fishing|whaler", ("Civilian", "Fishing & Trawlers")), (_CARGO + r"|barge|tanker", ("Civilian", "Cargo & Tankers")),
        (_LINER + r"|ferry|yacht|yatch|sail|cruiser|citycat|speedboat|runabout|dinghy", ("Civilian", "Passenger & Leisure")),
    ):
        if re.search(pattern, name):
            return result
    return "Civilian", "Workboats & Other"


class Fleet:
    """The ships of one X-Plane folder. Reading and measuring happen in their own threads."""

    def __init__(self):
        self.root = ""  # the X-Plane folder the ships came from
        self.wanted = ""  # the one asked for; "" for the one used last
        self.models = []  # a new list after every scan
        self.titles = []  # [(title, package)]
        self.scanning = False
        self.scanned = False
        self.problem = ""
        self._titles = {}
        self._shapes = {}  # parts -> Shape
        self._asked = set()
        self._queue = Queue()
        self._lock = Lock()
        self._measurer = None
        self._choices = {}
        self._names = {}

    def scan(self, root=""):
        """Read the ships again, from this X-Plane folder or the one used last."""
        with self._lock:
            if self.scanning:
                return
            self.scanning = True
        Thread(target=self.read, args=(root,), daemon=True).start()

    def read(self, root=""):
        """The same, but wait for it."""
        self.wanted = root
        try:
            root = root or next(iter(installs()), "")
            models = scan(root) if root else []
            titles = {model.title.casefold(): model for model in models}
            names = {model.title: plain_words(model.title) for model in models}
            with self._lock:
                self.root, self.models, self._titles, self._names, self._choices = root, models, titles, names, {}
                self.titles = [(model.title, model.package) for model in models]
                self.problem = "" if root else "X-Plane not found"
        except Exception as exc:
            self.problem = f"{type(exc).__name__}: {exc}"
            print(f"[X-Plane] could not read the ships: {exc}")
        finally:
            self.scanned, self.scanning = True, False

    def find(self, title):
        """The Model with this title, or None if it isn't installed."""
        return self._titles.get(str(title or "").casefold().removeprefix(PREFIX.casefold()))

    def options(self, kind):
        """Every title, those that suit this kind of ship first."""
        first = self._suited(kind)
        return first + [model.title for model in self.models if model.title not in first]

    def _suited(self, kind):
        names = self._names
        for pattern in RULES.get(kind, RULES["Unknown"]) + (() if kind in RULES else (ANYTHING,)):
            found = sorted(title for title, name in names.items() if re.search(pattern, name))
            if found:
                return found
        return []

    def choose(self, kind, seed):
        """A title for this kind of ship; always the same one for the same ship."""
        key = (kind, seed)
        with self._lock:
            order = self._choices.get(key)
        if order is None:
            order = self._suited(kind)
            moored = [title for title in order if re.search(r"static|docked|anchored|\bdown\b", self._names.get(title, ""))]
            random.Random(f"{kind}{seed}").shuffle(order)
            order.sort(key=lambda title: title in moored)
            with self._lock:
                if len(self._choices) > 5000:
                    self._choices.clear()
                self._choices[key] = order
        for title in order:
            model = self.find(title)
            shape = STRAIGHT if model is None or model.straight else self._shapes.get(model.parts)
            if model is not None and (shape is None or shape.one_ship):
                return title
        return ""

    def shape(self, model):
        """Its Shape, or None while it is being measured."""
        if model.straight:
            return STRAIGHT
        shape = self._shapes.get(model.parts)
        if shape is None and model.parts not in self._asked:
            self._asked.add(model.parts)
            self._queue.put((self.root, model.parts))
            if self._measurer is None:
                self._measurer = Thread(target=self._measure, daemon=True)
                self._measurer.start()
        return shape

    def _measure(self):
        while True:
            root, parts = self._queue.get()
            try:
                shape = measure(read_points([os.path.join(root, part) for part in parts]))
            except Exception as exc:
                print(f"[X-Plane] could not measure {parts[0]}: {exc}")
                shape = STRAIGHT
            self._shapes[parts] = shape

    def triangles(self, title):
        """(points as right, up, forward; triangles) for the radar and the camera, or None."""
        model = self.find(title)
        if model is None:
            return None
        paths = [os.path.join(self.root, part) for part in model.parts]
        all_points, all_triangles, total, room = [], [], 0, MOST_MESH_BYTES
        for path in sorted(paths, key=os.path.getsize):
            room -= os.path.getsize(path)
            if room < 0:
                break  # the Ford's small details are 100 MB: do without them
            try:
                points, triangles = read_triangles(path)
            except (ValueError, IndexError):
                continue  # a part with nothing solid in it
            all_points.append(points)
            all_triangles.append(triangles + total)
            total += len(points)
        if not total:
            return None
        points = np.concatenate(all_points)
        shape = STRAIGHT if model.straight else measure(points)
        turn = math.radians(-shape.bow)
        x, z = points[:, 0] - shape.x, points[:, 2] - shape.z
        across = x * math.cos(turn) - z * math.sin(turn)
        back = x * math.sin(turn) + z * math.cos(turn)
        # Flipping the last axis turns the triangles inside out, so they are reversed too.
        return np.column_stack([across, points[:, 1], -back]), np.concatenate(all_triangles)[:, ::-1]
