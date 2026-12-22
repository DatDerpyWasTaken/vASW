
import os
import sys
import html

DEDICATED_HOST_MODE = any(arg.lower() in ("--dedicated-host", "--host-server", "--server") for arg in sys.argv[1:])
if DEDICATED_HOST_MODE:
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

import pygame
import math 
import random
import numpy as np
from scipy.signal import spectrogram
from scipy.signal import butter, filtfilt
import matplotlib.cm as cm
import matplotlib.pyplot as plt
from threading import Timer, Thread, Lock
import time
import pygame_gui
from SimConnect import *
import pyscroll
import pyscroll.data
from pyscroll.group import PyscrollGroup
from pytmx.util_pygame import load_pygame
import functools
import json
import traceback
import datetime
import zlib
import hf_comms
import hf_audio
import hf_orders
import vlf_comms
import sea_route
import secret_store
import danger_areas
import possub
import web_relay
import pyaudio
from queue import Queue
import re
import ctypes
import socket
import struct
import uuid
import ssl
import email.utils
import urllib.request
import urllib.parse
import tempfile
import shutil
import zipfile
import subprocess

from SimConnect.Constants import SIMCONNECT_UNUSED
from SimConnect.Enum import (
    SIMCONNECT_DATA_INITPOSITION,
    SIMCONNECT_DATA_WAYPOINT,
    SIMCONNECT_DATATYPE,
    SIMCONNECT_WAYPOINT_FLAGS
)


audio_queue = Queue()
lat = None
long = None
alt = None
plane_altitude_ft = None
aircraft_groundspeed_kt = 0.0
xplane = 0 if os.name == "nt" and not DEDICATED_HOST_MODE else 1  # start on MSFS; it only runs on Windows
sm = None  # MSFS link
aq = None
hdg = 120

# ---------------------------------------------------------------------------
# Crash logging
# ---------------------------------------------------------------------------
# pygame apps can otherwise disappear with very little context. Keep a simple
# append-only crash log so runtime exceptions can be inspected after exit.
LOG_FILE = "crash.log"
CRASH_RECOVERY_FILE = "crash_recovery.json"
CRASH_RECOVERY_INTERVAL_SECONDS = 10.0
COASTLINE_FILE = os.path.join("assets", "coastline.geojson")
LAND_FILE = os.path.join("assets", "land.geojson")
GAIST_MODEL_FILE = "gaist_models.json"
GAIST_BOATS_DIR = os.path.join("gaist-ultra-V7_1", "SimObjects", "Boats")
MODEL_LIBRARY_AUTO = "Auto"
MODEL_LIBRARY_MILTECH = "Miltech Mission Hub"
MODEL_LIBRARY_GAIST = "GAIST Ultra"
MODEL_LIBRARY_SEAFRONT = "Seafront Sightseeing"
MODEL_LIBRARY_ALL = "All Libraries"
MODEL_LIBRARY_OPTIONS = [
    MODEL_LIBRARY_AUTO,
    MODEL_LIBRARY_MILTECH,
    MODEL_LIBRARY_GAIST,
    MODEL_LIBRARY_SEAFRONT,
    MODEL_LIBRARY_ALL
]
MODEL_LIBRARY_DIRS = {
    MODEL_LIBRARY_MILTECH: ["Boats"],
    MODEL_LIBRARY_GAIST: [GAIST_BOATS_DIR],
    MODEL_LIBRARY_SEAFRONT: [
        "seafront-sightseeing-vessels-uksw",
        "seafront-sightseeing-vessels-uk-southeast-v2-6-0",
        "seafront-sightseeing-vessels-core"
    ]
}
TERRAIN_INDEX_CELL_DEG = 2
LAND_RASTER_SIZE = (720, 360)
coastline_polylines = []
land_polygons = []
coastline_index = {}
land_index = {}
land_raster_surface = None
radar_terrain_cache = {
    "key": None,
    "surface": None
}
ship_injection_enabled = False
ship_injection_last_update = 0
ship_injection_update_interval = 0.25
ship_waypoint_update_interval = 0.0
ship_injection_resync_interval = 20.0
ship_motion_resend_interval = 5.0
ship_motion_heading_epsilon_deg = 0.25
ship_motion_speed_epsilon_kts = 0.1
ship_injections = {}
ship_visual_speed_multiplier = 1
ship_visual_lead_seconds = 0.0
ship_deck_hold_radius_nm = 0.04
ship_deck_hold_max_alt_ft = 120.0
ship_deck_speed_tolerance_kt = 3.0
ship_deck_altitude_stable_tolerance_ft = 2.5
ship_deck_lock_settle_seconds = 0.35
ship_deck_release_climb_ft = 4.0
ship_deck_release_climb_rate_fps = 1.5
ship_deck_hard_snap_interval_sec = 5.0
manual_deck_snap_interval_sec = 0.5
manual_deck_snap_deadband_m = 0.75
ship_spawn_aft_forward_nm = -0.06
ship_spawn_aft_right_nm = 0.0
ship_route_arrival_radius_nm = 0.05
ship_deck_carry_enabled = False
manual_deck_lock_track = None
ship_command_accel_kts_s = 0.35
ship_command_decel_kts_s = 0.55
ship_command_turn_rate_dps = 1.5
ship_default_underway_speed_kts = 8.0
shadow_catchup_speed_margin_kts = 8.0
AISHUB_API_URL = "https://data.aishub.net/ws.php"
AISHUB_MIN_REFRESH_SECONDS = 60.0
AISHUB_DEFAULT_MAX_CONTACTS = 1000
CIVILIAN_TRAFFIC_MIN_OFFSHORE_NM = 10.0
CIVILIAN_TRAFFIC_MIN_RANGE_NM = 8.0
CIVILIAN_TRAFFIC_MAX_RANGE_NM = 45.0
CIVILIAN_TRAFFIC_GLOBAL_LAT_LIMIT = 72.0
HOST_CIVILIAN_TRAFFIC_RADIUS_NM = 100.0
HOST_CIVILIAN_TRAFFIC_TARGET_PER_PLAYER = 8
HOST_CIVILIAN_TRAFFIC_REFRESH_SECONDS = 45.0
MULTIPLAYER_CIVILIAN_CONTACT_RETENTION_SECONDS = 300.0
host_civilian_traffic_last_update = 0.0
host_civilian_traffic_generated_origins = set()
aishub_last_fetch_at = 0.0
aishub_last_error = ""
aishub_disabled_notice_shown = False
XPLANE_SHIP_EXPORT_FILE = "xplane_ships.json"
XPLANE_UDP_HOST = "127.0.0.1"
XPLANE_UDP_PORT = 49000
XPLANE_MULTIPLAYER_SHIP_SLOTS = 19
xplane_ship_last_export = 0.0
xplane_ship_export_interval = 0.0
xplane_ship_udp_socket = None
xplane_ship_warning_shown = False
ship_position_definition = None
ship_waypoint_definition = None
ship_motion_definition = None
msfs_splash_effects = []
msfs_splash_warning_shown = False
msfs_connection_error_logged = False
gaist_model_config = {}
gaist_civilian_model_titles = None
model_library_title_cache = {}
DIFAR_REFERENCE_RANGE_NM = 1.8
DIFAR_MIN_SNR_DB = 6.0
DIFAR_CLEAR_SNR_DB = 35.0
DIFAR_BEARING_RESOLUTION_DEG = 8.0
DIFAR_BEARING_DISPLAY_LENGTH_NM = 8.0
DIFAR_LOCALIZATION_MAX_UNCERT_DEG = 75.0
DIFAR_MAX_DETECTIONS_PER_BUOY = 6
DIFAR_DETECTION_UPDATE_INTERVAL_SEC = 0.20
DIFAR_HIDDEN_DETECTION_UPDATE_INTERVAL_SEC = 1.50
DIFAR_DETECTION_UPDATE_JITTER_SEC = 0.45
SOUND_SPEED_MPS = 1500.0
APP_VERSION = "0.3.14"
GITHUB_OWNER = "DatDerpyWasTaken"
GITHUB_REPO = "vASW"
GITHUB_RELEASE_API = f"https://api.github.com/repos/{GITHUB_OWNER}/{GITHUB_REPO}/releases/latest"
UPDATE_ASSET_KEYWORDS = ("windows", "win", "vASW")

MULTIPLAYER_PORT = 51423
MULTIPLAYER_SERVER_HOST = ''
for index, arg in enumerate(sys.argv[1:]):
    if arg.lower() in ("--server-host", "--host-ip", "--connect") and index + 2 <= len(sys.argv[1:]):
        MULTIPLAYER_SERVER_HOST = sys.argv[index + 2].strip()
        break
MULTIPLAYER_SERVER_HOST = os.environ.get("VASW_SERVER_HOST", MULTIPLAYER_SERVER_HOST).strip()
MULTIPLAYER_BROADCAST_INTERVAL = 0.25
MULTIPLAYER_STATE_BROADCAST_INTERVAL = 1.0
MULTIPLAYER_STALE_SECONDS = 8.0
# Set on the host/server only. With no value, a listen host uses the password
# typed into its multiplayer menu.
MULTIPLAYER_CONTACT_PASSWORD = os.environ.get("VASW_CONTACT_PASSWORD", "").strip()
MULTIPLAYER_CONTACT_CONTRIBUTION_INTERVAL = 1.5
SERVER_CONTACT_AUTOSAVE_SECONDS = 300.0
MULTIPLAYER_ID = str(uuid.uuid4())
MULTIPLAYER_CALLSIGN = os.environ.get("COMPUTERNAME", "AIRCRAFT")[:12]
MULTIPLAYER_AIRCRAFT_TYPE = "P8"
MULTIPLAYER_AIRCRAFT_TYPES = ["P8", "P3", "C130", "C30J", "A400", "B350", "EH10", "H60", "SH60", "NH90", "AW139", "SK HAS5", "SK HAS6"]
MULTIPLAYER_PLAYER_TYPES = ["Aircraft", "Ship", "Submarine"]
MULTIPLAYER_TEAMS = ["BLUFOR", "REDFOR", "Neutral"]
CONTACT_TEAM_OPTIONS = ["BLUFOR", "REDFOR", "Neutral"]
MULTIPLAYER_PLAYER_TYPE = "Aircraft"
MULTIPLAYER_TEAM = "BLUFOR"
ownship_commanded_heading = 120.0
ownship_current_heading = 120.0
ownship_last_heading = 120.0
ownship_heading_rate_dps = 0.0
ownship_commanded_speed = 0.0
ownship_current_speed = 0.0
ownship_commanded_depth = 0.0
ownship_current_depth = 0.0
ownship_depth_limit = None
ownship_route_waypoints = []
ownship_route_index = 0
ownship_route_active = False
ownship_route_status = "No route"
ownship_control_contact_key = "Auto"
ownship_control_contact_track = None
ownship_control_contact_options = ["Auto"]
ownship_control_initialized_track = None
multiplayer_role = "OFF"
multiplayer_enabled = False
multiplayer_socket = None
multiplayer_last_broadcast = 0.0
multiplayer_last_host_broadcast = 0.0
multiplayer_last_state_broadcast = 0.0
multiplayer_last_contact_contribution = 0.0
multiplayer_host_seen = None
multiplayer_peers = {}
multiplayer_recently_lost_peers = {}
multiplayer_channel_assignments = {}
multiplayer_contact_password = ""
server_contact_autosave_last = 0.0
server_command_queue = Queue()
server_command_thread = None
duplicate_contact_pending_row = None
player_channel_range = (1, 99)

if not os.path.exists(LOG_FILE):
    with open(LOG_FILE, "w") as f:
        f.write("=== Crash Log Initialized ===\n")

def log_crash(exc_type, exc_value, exc_traceback):
    recovery_writer = globals().get("write_crash_recovery_snapshot")
    if recovery_writer is not None:
        try:
            recovery_writer("unhandled exception")
        except Exception:
            pass
    # Skip Ctrl+C interruptions
    if issubclass(exc_type, KeyboardInterrupt):
        sys.__excepthook__(exc_type, exc_value, exc_traceback)
        return

    # Write the crash details
    with open(LOG_FILE, "a") as f:
        f.write("\n=== Crash Detected ===\n")
        f.write(f"Time: {datetime.datetime.now()}\n")
        f.write("".join(traceback.format_exception(exc_type, exc_value, exc_traceback)))
        f.write("\n")

    print("Crash logged to crash.log")

sys.excepthook = log_crash


_https_context = None


def https_context():
    """TLS context for web requests.

    On Windows, Python trusts the intermediate "CA" store as well as the root
    store. Many PCs still hold an expired Let's Encrypt cross-certificate there
    (ISRG Root X2 signed by X1, expired 2025), and OpenSSL then builds the chain
    through it and reports "certificate has expired" for sites like
    modvirtual.net. Trusting only the root store lets the server's own valid
    chain be used, the way browsers do.
    """
    global _https_context
    if _https_context is not None:
        return _https_context
    context = ssl.create_default_context()
    if sys.platform == "win32":
        try:
            roots = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
            loaded = 0
            for cert, encoding, trust in ssl.enum_certificates("ROOT"):
                if encoding != "x509_asn":
                    continue
                if trust is not True and "1.3.6.1.5.5.7.3.1" not in trust:
                    continue  # not trusted for server authentication
                try:
                    roots.load_verify_locations(cadata=cert)
                    loaded += 1
                except ssl.SSLError:
                    pass
            if loaded:
                context = roots
        except Exception:
            pass
    _https_context = context
    return context


def load_gaist_model_config(path=GAIST_MODEL_FILE):
    if not os.path.exists(path):
        return {"default": ""}

    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def normalize_model_library(library):
    library = str(library or MODEL_LIBRARY_AUTO).strip()
    return library if library in MODEL_LIBRARY_OPTIONS else MODEL_LIBRARY_AUTO


def model_library_search_roots():
    # Model folders are given relative to the app. Look next to the script/exe
    # as well as the current working directory, so the menu still fills when the
    # program is launched from an IDE, a shortcut, or the built exe in dist/.
    roots = []
    candidates = [os.getcwd()]
    try:
        candidates.append(os.path.dirname(os.path.abspath(__file__)))
    except NameError:
        pass
    if getattr(sys, "frozen", False):
        exe_dir = os.path.dirname(os.path.abspath(sys.executable))
        candidates.extend([exe_dir, os.path.dirname(exe_dir)])
    for candidate in candidates:
        candidate = os.path.normcase(os.path.realpath(candidate))
        if candidate not in roots:
            roots.append(candidate)
    return roots


def msfs_community_dirs():
    """Find MSFS 2020/2024 Community folders (Steam, MS Store, or custom install path)."""
    appdata = os.environ.get("APPDATA", "")
    localappdata = os.environ.get("LOCALAPPDATA", "")
    sim_roots = []
    if appdata:
        sim_roots += [
            os.path.join(appdata, "Microsoft Flight Simulator 2024"),
            os.path.join(appdata, "Microsoft Flight Simulator"),
        ]
    if localappdata:
        sim_roots += [
            os.path.join(localappdata, "Packages", "Microsoft.Limitless_8wekyb3d8bbwe", "LocalCache"),
            os.path.join(localappdata, "Packages", "Microsoft.FlightSimulator_8wekyb3d8bbwe", "LocalCache"),
        ]
    found = []

    def add(path):
        if os.path.isdir(path) and path not in found:
            found.append(path)

    for sim_root in sim_roots:
        add(os.path.join(sim_root, "Packages", "Community"))
        add(os.path.join(sim_root, "Packages", "Community2024"))
        # A custom package location is recorded in UserCfg.opt as
        # InstalledPackagesPath "D:\\MSFS\\Packages" (Community sits inside it).
        user_cfg = os.path.join(sim_root, "UserCfg.opt")
        try:
            with open(user_cfg, "r", encoding="utf-8", errors="ignore") as cfg:
                for line in cfg:
                    if line.strip().lower().startswith("installedpackagespath"):
                        packages_path = line.split(None, 1)[1].strip().strip('"') if len(line.split(None, 1)) > 1 else ""
                        if packages_path:
                            add(os.path.join(packages_path, "Community"))
                            add(os.path.join(packages_path, "Community2024"))
        except OSError:
            pass
    return found


installed_sim_objects = []  # (title, package) for every boat installed in MSFS
installed_sim_objects_scanning = False
# Objects MSFS will not move itself, so vASW places them every frame.
static_sim_objects = {"ChinookRhib"}


def scan_installed_sim_objects():
    """Read the boats in the MSFS Community folders. Slow, so it runs in a thread."""
    global installed_sim_objects, installed_sim_objects_scanning
    title_re = re.compile(r'^\s*title\s*=\s*"?([^";\r\n]+)', re.IGNORECASE | re.MULTILINE)
    found = {}
    try:
        for community in msfs_community_dirs():
            for package in sorted(os.listdir(community)):
                # MSFS only loads packages that have a layout file.
                if not os.path.isfile(os.path.join(community, package, "layout.json")):
                    continue
                objects = os.path.join(community, package, "SimObjects")
                # Some packs keep a boat as a static object, such as the CH-47's RIB.
                for folder, _, files in (
                    *os.walk(os.path.join(objects, "Boats")), *os.walk(os.path.join(objects, "Landmarks"))
                ):
                    static = os.path.relpath(folder, objects).lower().startswith("landmarks")
                    for name in files:
                        if name.lower() not in ("sim.cfg", "aircraft.cfg"):
                            continue
                        try:
                            with open(os.path.join(folder, name), "r", encoding="utf-8", errors="ignore") as cfg:
                                titles = title_re.findall(cfg.read())
                        except OSError:
                            continue
                        for title in titles:
                            if title.strip() and (not static or re.search("rhib|boat", title, re.IGNORECASE)):
                                found.setdefault(title.strip(), package)
                                if static:
                                    static_sim_objects.add(title.strip())
        installed_sim_objects = sorted(found.items(), key=lambda item: item[0].casefold())
    except OSError as exc:
        print(f"Could not read the MSFS Community folder: {exc}")
    finally:
        installed_sim_objects_scanning = False


def start_sim_object_scan():
    global installed_sim_objects_scanning
    if not installed_sim_objects_scanning:
        installed_sim_objects_scanning = True
        Thread(target=scan_installed_sim_objects, daemon=True).start()


def resolve_model_library_dirs(paths, library=None):
    resolved = []

    def add(path):
        real = os.path.normcase(os.path.realpath(path))
        if os.path.isdir(real) and real not in resolved:
            resolved.append(real)

    roots = model_library_search_roots()
    for base_dir in paths:
        if os.path.isabs(base_dir):
            add(base_dir)
            continue
        for root in roots:
            add(os.path.join(root, base_dir))
    if library == MODEL_LIBRARY_SEAFRONT:
        # Pick up any other Seafront pack dropped beside the app (for example a
        # newly downloaded "seafront-sightseeing-vessels-...-vX-Y-Z" folder), and
        # any Seafront packs installed in the MSFS Community folder.
        for root in roots + msfs_community_dirs():
            try:
                names = os.listdir(root)
            except OSError:
                continue
            for name in names:
                if name.lower().startswith("seafront-"):
                    add(os.path.join(root, name))
    # Drop folders nested inside another folder already being scanned.
    return [
        path for path in resolved
        if not any(other != path and path.startswith(other + os.sep) for other in resolved)
    ]


def discover_model_titles_from_dirs(paths, library=None):
    titles = []
    title_re = re.compile(r"^\s*title\s*=\s*(.+?)\s*$", re.IGNORECASE)
    for base_dir in resolve_model_library_dirs(paths, library):
        for root, _, files in os.walk(base_dir):
            cfg_name = next((name for name in files if name.lower() == "sim.cfg"), None)
            if cfg_name is None:
                continue
            cfg_path = os.path.join(root, cfg_name)
            try:
                with open(cfg_path, "r", encoding="utf-8", errors="ignore") as cfg:
                    text = cfg.read()
            except OSError:
                continue
            for line in text.splitlines():
                match = title_re.match(line)
                if match:
                    titles.append(match.group(1).strip())
    return sorted(set(title for title in titles if title))


def discovered_model_titles_for_library(library):
    library = normalize_model_library(library)
    if library == MODEL_LIBRARY_AUTO:
        library = MODEL_LIBRARY_MILTECH
    if library == MODEL_LIBRARY_ALL:
        titles = []
        for option in (MODEL_LIBRARY_MILTECH, MODEL_LIBRARY_GAIST, MODEL_LIBRARY_SEAFRONT):
            for title in discovered_model_titles_for_library(option):
                if title not in titles:
                    titles.append(title)
        return sorted(titles)
    if library in model_library_title_cache:
        return model_library_title_cache[library]
    titles = discover_model_titles_from_dirs(MODEL_LIBRARY_DIRS.get(library, []), library)
    model_library_title_cache[library] = titles
    return titles


def discover_gaist_civilian_model_titles():
    """Find locally installed GAIST boat titles that look civilian."""
    titles = []
    if not os.path.isdir(GAIST_BOATS_DIR):
        return titles

    excluded_keywords = (
        "carrier", "cvn", "destroyer", "frigate", "navy", "naval", "warship",
        "military", "coast guard", "uscg", "hms", "uss", "fns", "ins", "rfa",
        "patrol", "missile", "submarine", "replenishment", "auxiliary",
        "corvette", "landing ship", "lhd", "lpd", "mistral"
    )

    title_re = re.compile(r"^\s*title\s*=\s*(.+?)\s*$", re.IGNORECASE)
    for root, _, files in os.walk(GAIST_BOATS_DIR):
        if "sim.cfg" not in files:
            continue
        cfg_path = os.path.join(root, "sim.cfg")
        try:
            with open(cfg_path, "r", encoding="utf-8", errors="ignore") as cfg:
                text = cfg.read()
        except OSError:
            continue

        haystack = f"{root}\n{text}".lower()
        if any(keyword in haystack for keyword in excluded_keywords):
            continue

        for line in text.splitlines():
            match = title_re.match(line)
            if match:
                titles.append(match.group(1).strip())

    return sorted(set(titles))


# Seafront Sightseeing boats grouped into the existing contact type/class
# categories. Titles are matched case-insensitively with any "seafront-" prefix
# removed, so the static/ghost variants (e.g. "cg05GL145") follow their base boat.
# First matching rule wins; anything unmatched is treated as a civilian vessel.
SEAFRONT_MODEL_CATEGORY_RULES = [
    (r"virginiaclass", "Sub-surface", "Unknown"),
    (r"astute", "Sub-surface", "Astute"),
    (r"arleighburke", "Surface-Ship", "Arleigh Burke"),
    (r"ticonderoga", "Surface-Ship", "Ticonderoga"),
    (r"type45|mil01|hobartclass", "Surface-Ship", "Destroyer"),
    (r"type23|anzacclass|oliverhazardperry|niteroiclass", "Surface-Ship", "Frigate"),
    (r"tarawa", "Surface-Ship", "Carrier"),
    (r"legendclass|amazonasclass|^patrol\d|^lifeboat", "Surface-Ship", "Cutter"),
    (r"harpersferry|bayclass", "Surface-Ship", "Unknown"),
    (r"^cr\d|emeraldclass", "Surface-Ship", "Cruise"),
    (r"^trawler|^fishingboat|^dhow|^cg21(?!\d)", "Surface-Ship", "Fishing"),
    (r"^tanker|^cg0?(5|9)(?!\d)|^cg(12|14|20)(?!\d)", "Surface-Ship", "Tanker"),
]
SEAFRONT_DEFAULT_CATEGORY = ("Surface-Ship", "Civilian")
_seafront_category_patterns = [
    (re.compile(pattern, re.IGNORECASE), contact_type, contact_class)
    for pattern, contact_type, contact_class in SEAFRONT_MODEL_CATEGORY_RULES
]


def seafront_model_category(title):
    name = str(title or "").strip().lower()
    if name.startswith("seafront-"):
        name = name[len("seafront-"):]
    for pattern, contact_type, contact_class in _seafront_category_patterns:
        if pattern.search(name):
            return contact_type, contact_class
    return SEAFRONT_DEFAULT_CATEGORY


def seafront_titles_for_category(internal_type, internal_class):
    """Seafront titles for a type/class, falling back to the whole type, then everything."""
    titles = discovered_model_titles_for_library(MODEL_LIBRARY_SEAFRONT)
    categories = {title: seafront_model_category(title) for title in titles}
    exact = [title for title in titles if categories[title] == (internal_type, internal_class)]
    if exact:
        return exact
    same_type = [title for title in titles if categories[title][0] == internal_type]
    return same_type or list(titles)


def random_gaist_civilian_model_title(model_library=MODEL_LIBRARY_AUTO, seed=None):
    """A civilian model. With a seed (the track number) every player gets the same one."""
    global gaist_civilian_model_titles

    rng = random.Random(seed) if seed is not None else random
    model_library = normalize_model_library(model_library)
    if model_library == MODEL_LIBRARY_SEAFRONT:
        library_titles = sorted(seafront_titles_for_category("Surface-Ship", "Civilian"))
        return rng.choice(library_titles) if library_titles else ""
    if model_library not in (MODEL_LIBRARY_AUTO, MODEL_LIBRARY_ALL):
        library_titles = sorted(discovered_model_titles_for_library(model_library))
        return rng.choice(library_titles) if library_titles else ""

    configured_titles = gaist_model_config.get("civilian_models", [])
    if isinstance(configured_titles, str):
        configured_titles = [configured_titles]
    configured_titles = [
        title for title in configured_titles
        if title and not title.startswith("REPLACE_WITH_")
    ]
    if configured_titles:
        return rng.choice(configured_titles)

    if gaist_civilian_model_titles is None:
        gaist_civilian_model_titles = discover_gaist_civilian_model_titles()

    if gaist_civilian_model_titles:
        return rng.choice(sorted(gaist_civilian_model_titles))

    return gaist_model_config.get("default", "")


def configured_model_title_for_type(contact_type, contact_class):
    model_map = gaist_model_config.get(contact_type, {})
    if isinstance(model_map, str):
        return model_map
    if not isinstance(model_map, dict):
        return ""
    if contact_type == "Sub-surface" and contact_class in BRITISH_SUBMARINE_CLASS_OPTIONS and not model_map.get(contact_class):
        # No dedicated British model configured: use the Western (American) sub model.
        return model_map.get("American") or model_map.get("Unknown") or ""
    return model_map.get(contact_class) or model_map.get("Unknown") or ""



def all_configured_model_titles():
    titles = []
    for key, value in gaist_model_config.items():
        if key == "splash":
            continue
        if isinstance(value, str):
            titles.append(value)
        elif isinstance(value, list):
            titles.extend(value)
        elif isinstance(value, dict):
            for item in value.values():
                if isinstance(item, (list, tuple)):
                    titles.extend(item)
                else:
                    titles.append(item)
    titles.extend(discover_gaist_civilian_model_titles())
    titles.extend(discovered_model_titles_for_library(MODEL_LIBRARY_MILTECH))
    titles.extend(discovered_model_titles_for_library(MODEL_LIBRARY_GAIST))
    cleaned = []
    for title in titles:
        title = str(title or "").strip()
        if title and not title.startswith("REPLACE_WITH_") and title not in cleaned:
            cleaned.append(title)
    return sorted(cleaned)


def model_titles_for_library(model_library):
    model_library = normalize_model_library(model_library)
    if model_library == MODEL_LIBRARY_AUTO:
        return all_configured_model_titles()
    if model_library == MODEL_LIBRARY_ALL:
        titles = all_configured_model_titles()
        for title in discovered_model_titles_for_library(MODEL_LIBRARY_SEAFRONT):
            if title not in titles:
                titles.append(title)
        return sorted(titles)
    if model_library == MODEL_LIBRARY_MILTECH:
        return discovered_model_titles_for_library(MODEL_LIBRARY_MILTECH)
    return discovered_model_titles_for_library(model_library)


def compact_model_options(selected_model="Auto"):
    selected_model = str(selected_model or "Auto")
    options = ["Auto"]
    if selected_model != "Auto" and selected_model not in options:
        options.append(selected_model)
    return options


def model_options_for_contact(internal_type, internal_class, model_library=MODEL_LIBRARY_AUTO):
    model_library = normalize_model_library(model_library)
    options = ["Auto"]
    if model_library != MODEL_LIBRARY_SEAFRONT:
        preferred = configured_model_title_for_type(internal_type, internal_class)
        if preferred and preferred not in options:
            options.append(preferred)
        if internal_type == "Surface-Ship" and internal_class == "Civilian":
            civilian_titles = gaist_model_config.get("civilian_models", [])
            if isinstance(civilian_titles, str):
                civilian_titles = [civilian_titles]
            for title in civilian_titles:
                if title and title not in options:
                    options.append(title)
    if model_library == MODEL_LIBRARY_SEAFRONT:
        # Boats matching the contact's type/class come first, but every Seafront
        # title stays selectable (the browser has its own category filters).
        library_titles = seafront_titles_for_category(internal_type, internal_class)
        library_titles = list(library_titles) + [
            title for title in discovered_model_titles_for_library(MODEL_LIBRARY_SEAFRONT)
            if title not in library_titles
        ]
    else:
        library_titles = model_titles_for_library(model_library)
    for title in library_titles:
        if title not in options:
            options.append(title)
    return options

def resolve_gaist_model_title(model_title):
    model_title = str(model_title or "").strip()
    if not model_title or model_title == "Auto" or model_title.startswith("REPLACE_WITH_"):
        return ""
    missionhub_map = gaist_model_config.get("miltech_missionhub_models", {})
    if isinstance(missionhub_map, dict):
        return missionhub_map.get(model_title, model_title)
    return model_title

# Models picked by hand in the ship injector. Kept in their own file so a pick
# survives restarts and is never overwritten by the next website update.
SHIP_MODEL_OVERRIDES_FILE = "ship_model_overrides.json"
ship_model_overrides = {}
try:
    with open(SHIP_MODEL_OVERRIDES_FILE, "r", encoding="utf-8") as _override_file:
        _loaded_overrides = json.load(_override_file)
    if isinstance(_loaded_overrides, dict):
        ship_model_overrides = {str(k): str(v) for k, v in _loaded_overrides.items() if v}
except (OSError, ValueError):
    pass


def ship_model_override_key(contact):
    ship_id = getattr(contact, "website_ship_id", "")
    return f"web:{ship_id}" if ship_id else f"name:{getattr(contact, 'name', '')}"


# Picks for ships that share a name (or have none), so one pick can't change
# them all. These last until vASW closes.
ship_model_session_picks = {}


def ship_model_pick(contact):
    """The model this player picked for the ship, or ""."""
    if ship_model_session_picks:
        pick = ship_model_session_picks.get((contact.track_number, getattr(contact, "name", "")))
        if pick is not None:
            return "" if pick == "Auto" else pick
    return ship_model_overrides.get(ship_model_override_key(contact), "")


def set_ship_model_override(contact, title):
    """Use this model for the ship ("" or "Auto" goes back to automatic)."""
    key = ship_model_override_key(contact)
    session_key = (contact.track_number, getattr(contact, "name", ""))
    if key == "name:" or any(other is not contact and ship_model_override_key(other) == key for other in contacts):
        ship_model_session_picks[session_key] = title or "Auto"
        remove_injected_ship(contact.track_number)
        return
    ship_model_session_picks.pop(session_key, None)
    if title and title != "Auto":
        ship_model_overrides[key] = title
    else:
        ship_model_overrides.pop(key, None)
    # Drop the old object so the next update respawns it with the new model.
    remove_injected_ship(contact.track_number)
    temp_path = SHIP_MODEL_OVERRIDES_FILE + ".tmp"
    with open(temp_path, "w", encoding="utf-8") as f:
        json.dump(ship_model_overrides, f, indent=2)
    os.replace(temp_path, SHIP_MODEL_OVERRIDES_FILE)


# In the ship injector this limits injection to the chosen source.
injector_source = None


def injector_allows(contact):
    if injector_source is None:
        return True
    return (getattr(contact, "source", "") == "Website") == (injector_source == "WEBSITE")


USV_MODEL_TITLE = "vASW USV Drone Boat"
USV_PACKAGE = "vasw-usv-drone-boat"
USV_BUNDLED_FOLDER = os.path.join("MSFS Community", USV_PACKAGE)  # shipped beside vASW.exe
usv_package_check = {"time": -1e9, "installed": False, "told": False}


def usv_package_installed():
    """Is the drone boat package in an MSFS Community folder? Checked at most every 30 s."""
    now = time.time()
    if now - usv_package_check["time"] > 30.0:
        usv_package_check["time"] = now
        usv_package_check["installed"] = any(
            os.path.isfile(os.path.join(community, USV_PACKAGE, "layout.json")) for community in msfs_community_dirs()
        )
    return usv_package_check["installed"]


def usv_model_fallback(model_title):
    """Use the normal surface ship model when the drone boat isn't installed in MSFS."""
    if model_title != USV_MODEL_TITLE or usv_package_installed():
        return model_title
    if not usv_package_check["told"]:
        usv_package_check["told"] = True
        notify(f"USV drone boat model not installed in MSFS, showing a normal ship. "
               f"Copy the \"{USV_BUNDLED_FOLDER}\" folder from the vASW folder into your MSFS Community folder, then restart MSFS.", "warn")
    return configured_model_title_for_type("Surface-Ship", "Unknown") or gaist_model_config.get("default", "")


def gaist_model_title_for_contact(contact):
    override = resolve_gaist_model_title(ship_model_pick(contact))
    if override:
        return override
    explicit_model = resolve_gaist_model_title(getattr(contact, "gaist_model_title", ""))
    if explicit_model:
        return explicit_model
    contact_type = getattr(contact, "internal_type", "")
    contact_class = getattr(contact, "internal_class", "Unknown")
    model_library = normalize_model_library(getattr(contact, "model_library", MODEL_LIBRARY_AUTO))
    if contact_type == "Surface-Ship" and contact_class == "Civilian":
        if not getattr(contact, "gaist_model_title", ""):
            contact.gaist_model_title = random_gaist_civilian_model_title(
                model_library, seed=int(getattr(contact, "track_number", 0) or 0)
            )
        model_title = contact.gaist_model_title
    else:
        model_title = ""
        if model_library not in (MODEL_LIBRARY_SEAFRONT,):
            model_title = usv_model_fallback(configured_model_title_for_type(contact_type, contact_class))
            if not model_title and contact_type == "Surface-Ship":
                model_title = configured_model_title_for_type("Surface-Ship", "Unknown")
            if not model_title and contact_type == "Surface-Ship":
                model_title = gaist_model_config.get("default", "")
        if not model_title and contact_type == "Surface-Ship":
            if model_library == MODEL_LIBRARY_SEAFRONT:
                library_titles = seafront_titles_for_category(contact_type, contact_class)
            else:
                library_titles = model_titles_for_library(model_library)
            model_title = random.choice(library_titles) if library_titles else ""

    return resolve_gaist_model_title(model_title)


def is_dicass_ping_contact(contact):
    return (
        getattr(contact, "name", "") == "DICASS" or
        any(tone.label == "FMCW" for tone in getattr(contact, "tones", []))
    )


def msfs_splash_config():
    splash_config = gaist_model_config.get("splash", {})
    if isinstance(splash_config, str):
        return {"model": splash_config, "duration": 2.5}
    return splash_config


def msfs_splash_model_title():
    model_title = msfs_splash_config().get("model", "")
    if model_title.startswith("REPLACE_WITH_"):
        return ""
    return model_title


def ensure_msfs_connection():
    global sm, aq, msfs_connection_error_logged

    if "sm" in globals() and sm is not None:
        return True

    if DEDICATED_HOST_MODE or os.name != "nt":
        if not msfs_connection_error_logged:
            print("MSFS SimConnect unavailable on this host; skipping MSFS object injection.")
            msfs_connection_error_logged = True
        sm = None
        aq = None
        return False

    try:
        sm = SimConnect()
        aq = AircraftRequests(sm, _time=2000)
        return True
    except (ConnectionError, OSError, AttributeError, NameError) as exc:
        if not msfs_connection_error_logged:
            print(f"MSFS SimConnect unavailable: {exc}")
            msfs_connection_error_logged = True
        sm = None
        aq = None
        return False

def ship_sim_speed_kts(contact):
    return max(0.0, float(getattr(contact, "speed", 0) or 0) * ship_visual_speed_multiplier)

def ship_approach_value(current, target, max_delta):
    current = float(current or 0.0)
    target = float(target or 0.0)
    max_delta = max(0.0, float(max_delta or 0.0))
    if current < target:
        return min(target, current + max_delta)
    return max(target, current - max_delta)


def ship_approach_bearing(current, target, max_delta):
    current = float(current or 0.0) % 360.0
    target = float(target or 0.0) % 360.0
    error = (target - current + 180.0) % 360.0 - 180.0
    return (current + max(-max_delta, min(max_delta, error))) % 360.0


def ensure_ship_command_state(contact):
    current_speed = max(0.0, float(getattr(contact, "speed", 0.0) or 0.0))
    current_heading = float(getattr(contact, "bearing", 0.0) or 0.0) % 360.0
    if not hasattr(contact, "commanded_speed"):
        contact.commanded_speed = current_speed
    if not hasattr(contact, "commanded_heading"):
        contact.commanded_heading = current_heading
    if not hasattr(contact, "ship_underway_speed"):
        contact.ship_underway_speed = max(current_speed, float(getattr(contact, "original_speed", 0.0) or 0.0), ship_default_underway_speed_kts)
    return contact


def ship_commanded_stopped(contact):
    ensure_ship_command_state(contact)
    return float(getattr(contact, "commanded_speed", 0.0) or 0.0) <= 0.2


def apply_ship_command_dynamics(contact, dt_seconds):
    if getattr(contact, "internal_type", "") != "Surface-Ship":
        return
    ensure_ship_command_state(contact)
    dt_seconds = max(0.0, float(dt_seconds or 0.0))
    current_speed = max(0.0, float(getattr(contact, "speed", 0.0) or 0.0))
    target_speed = max(0.0, float(getattr(contact, "commanded_speed", current_speed) or 0.0))
    speed_rate = ship_command_accel_kts_s if target_speed > current_speed else ship_command_decel_kts_s
    turn_rate = ship_command_turn_rate_dps
    if contact_is_usv(contact):
        speed_rate, turn_rate = USV_ACCEL_KTS_S, USV_TURN_RATE_DPS
    contact.speed = ship_approach_value(current_speed, target_speed, speed_rate * dt_seconds)
    contact.bearing = ship_approach_bearing(
        float(getattr(contact, "bearing", 0.0) or 0.0),
        float(getattr(contact, "commanded_heading", getattr(contact, "bearing", 0.0)) or 0.0),
        turn_rate * dt_seconds
    )

def ship_visual_latlon(contact, lead_seconds=0.0):
    start_lat = float(contact.contact_lat)
    start_lon = float(contact.contact_long)
    try:
        lead_seconds = max(0.0, float(lead_seconds or 0.0))
    except (TypeError, ValueError):
        lead_seconds = 0.0
    if lead_seconds <= 0:
        return start_lat, start_lon
    bearing_deg = float(getattr(contact, "bearing", 0) or 0) % 360
    distance_nm = ship_sim_speed_kts(contact) * lead_seconds / 3600.0
    return destination_from_bearing(start_lat, start_lon, bearing_deg, distance_nm)


def ship_init_position(contact, lead_seconds=0.0, visual_state=None):
    init_pos = SIMCONNECT_DATA_INITPOSITION()
    if visual_state is None:
        visual_lat, visual_lon = ship_visual_latlon(contact, lead_seconds)
        visual_speed = ship_sim_speed_kts(contact)
        visual_bearing = float(getattr(contact, "bearing", 0))
    else:
        visual_lat = float(visual_state.get("lat", contact.contact_lat))
        visual_lon = float(visual_state.get("lon", contact.contact_long))
        visual_speed = float(visual_state.get("speed", ship_sim_speed_kts(contact)))
        visual_bearing = float(visual_state.get("bearing", getattr(contact, "bearing", 0)))
    init_pos.Altitude = 0
    init_pos.Latitude = visual_lat
    init_pos.Longitude = visual_lon
    init_pos.Pitch = 0
    init_pos.Bank = 0
    init_pos.Heading = visual_bearing
    init_pos.OnGround = 1
    init_pos.Airspeed = 0
    return init_pos


def current_aircraft_deck_altitude_ft():
    try:
        return float(plane_altitude_ft if plane_altitude_ft is not None else alt)
    except (TypeError, ValueError):
        return None


def ship_deck_relative_offset_nm(ship_lat, ship_lon, ship_heading_deg, own_lat, own_lon):
    distance_nm = haversine(ship_lat, ship_lon, own_lat, own_lon)
    bearing_to_aircraft = haversine_bearing(ship_lat, ship_lon, own_lat, own_lon)
    rel_rad = math.radians((bearing_to_aircraft - ship_heading_deg + 180.0) % 360.0 - 180.0)
    return math.cos(rel_rad) * distance_nm, math.sin(rel_rad) * distance_nm


def ship_deck_target_latlon(ship_lat, ship_lon, ship_heading_deg, forward_nm, right_nm):
    distance_nm = math.hypot(forward_nm, right_nm)
    if distance_nm <= 1e-7:
        return ship_lat, ship_lon
    rel_bearing_deg = math.degrees(math.atan2(right_nm, forward_nm))
    return destination_from_bearing(ship_lat, ship_lon, (ship_heading_deg + rel_bearing_deg) % 360.0, distance_nm)


def ship_deck_lock_is_active_for_contact(contact):
    if not ship_deck_carry_enabled:
        return False
    injection = ship_injections.get(getattr(contact, "track_number", None))
    return bool(getattr(contact, "manual_deck_lock_active", False) or (injection and injection.get("deck_lock_active")))


def release_ship_deck_lock(injection, reason="released"):
    if injection.get("deck_lock_active"):
        print(f"MSFS deck carry {reason} for track {injection.get('track_number', '?')}")
    injection["deck_lock_active"] = False
    injection["deck_candidate_since"] = None
    injection.pop("deck_lock_forward_nm", None)
    injection.pop("deck_lock_right_nm", None)
    injection.pop("deck_lock_alt_ft", None)
    injection.pop("deck_next_hard_snap_at", None)

def find_contact_by_track_number(track_number):
    for contact in contacts:
        if getattr(contact, "track_number", None) == track_number:
            return contact
    return None


def ship_deck_reference_state(contact):
    injection = ship_injections.get(getattr(contact, "track_number", None))
    if injection is not None:
        ship_lat = float(injection.get("visual_lat", getattr(contact, "contact_lat", 0.0)))
        ship_lon = float(injection.get("visual_lon", getattr(contact, "contact_long", 0.0)))
        ship_heading = float(injection.get("visual_bearing", getattr(contact, "bearing", 0.0)) or 0.0) % 360.0
        ship_speed = float(injection.get("visual_speed", getattr(contact, "speed", 0.0)) or 0.0)
    else:
        ship_lat = float(getattr(contact, "contact_lat", 0.0))
        ship_lon = float(getattr(contact, "contact_long", 0.0))
        ship_heading = float(getattr(contact, "bearing", 0.0) or 0.0) % 360.0
        ship_speed = float(getattr(contact, "speed", 0.0) or 0.0)
    return ship_lat, ship_lon, ship_heading, ship_speed


def clear_contact_deck_lock(contact):
    global manual_deck_lock_track
    contact.manual_deck_lock_active = False
    for attr in ("deck_lock_forward_nm", "deck_lock_right_nm", "deck_lock_alt_ft", "deck_next_hard_snap_at", "deck_last_alt_ft", "deck_last_alt_time"):
        if hasattr(contact, attr):
            delattr(contact, attr)
    injection = ship_injections.get(getattr(contact, "track_number", None))
    if injection is not None:
        release_ship_deck_lock(injection, "manually unlocked")
    if manual_deck_lock_track == getattr(contact, "track_number", None):
        manual_deck_lock_track = None


def set_aircraft_deck_position(altitude_ft, target_lat, target_lon, speed_kts, heading_deg, track_number="?"):
    attempts = (
        (1, "ground"),
        (0, "airborne"),
    )
    last_error = None
    for on_ground, mode_label in attempts:
        try:
            carried = sm.set_pos(
                altitude_ft,
                target_lat,
                target_lon,
                int(round(max(0.0, float(speed_kts or 0.0)))),
                _Heading=float(heading_deg or 0.0),
                _OnGround=on_ground
            )
        except Exception as exc:
            last_error = exc
            carried = False
        if carried:
            return True, mode_label
    if last_error is not None:
        print(f"MSFS deck hard snap failed for track {track_number}: {last_error}")
    else:
        print(
            f"MSFS deck hard snap rejected for track {track_number}: "
            f"{target_lat:.6f}, {target_lon:.6f}, alt {altitude_ft:.1f} ft"
        )
    return False, None


def snap_aircraft_to_contact_deck(contact, force=False):
    global lat, long, manual_deck_lock_track
    if xplane != 0:
        print("Deck lock is only available in MSFS mode")
        return False
    if not ensure_msfs_connection():
        print("Deck lock unavailable: simulator connection unavailable")
        return False
    altitude_ft = current_aircraft_deck_altitude_ft()
    if altitude_ft is None or not math.isfinite(altitude_ft):
        print(f"Deck lock unavailable for track {getattr(contact, 'track_number', '?')}: invalid altitude")
        return False

    now = time.time()
    last_alt = getattr(contact, "deck_last_alt_ft", None)
    last_time = getattr(contact, "deck_last_alt_time", now)
    altitude_delta = 0.0 if last_alt is None else altitude_ft - float(last_alt)
    elapsed = max(0.001, now - float(last_time or now))
    altitude_rate_fps = altitude_delta / elapsed if last_alt is not None else 0.0
    contact.deck_last_alt_ft = altitude_ft
    contact.deck_last_alt_time = now

    lock_alt = float(getattr(contact, "deck_lock_alt_ft", altitude_ft))
    if not force and (altitude_ft > lock_alt + ship_deck_release_climb_ft or altitude_rate_fps > ship_deck_release_climb_rate_fps):
        clear_contact_deck_lock(contact)
        print(f"MSFS deck lock released: climb detected for track {getattr(contact, 'track_number', '?')}")
        return False

    if not force and now < float(getattr(contact, "deck_next_hard_snap_at", 0.0) or 0.0):
        return False

    ship_lat, ship_lon, ship_heading, ship_speed = ship_deck_reference_state(contact)
    target_lat, target_lon = ship_deck_target_latlon(
        ship_lat,
        ship_lon,
        ship_heading,
        float(getattr(contact, "deck_lock_forward_nm", 0.0)),
        float(getattr(contact, "deck_lock_right_nm", 0.0))
    )
    manual_lock_active = getattr(contact, "manual_deck_lock_active", False)
    snap_interval = manual_deck_snap_interval_sec if manual_lock_active else ship_deck_hard_snap_interval_sec
    if manual_lock_active and not force:
        try:
            drift_m = haversine(float(lat), float(long), target_lat, target_lon) * 1852.0
        except (TypeError, ValueError):
            drift_m = manual_deck_snap_deadband_m + 1.0
        if drift_m < manual_deck_snap_deadband_m:
            contact.deck_next_hard_snap_at = now + snap_interval
            return False

    carried, snap_mode = set_aircraft_deck_position(
        altitude_ft,
        target_lat,
        target_lon,
        ship_speed,
        float(hdg or ship_heading or 0.0),
        getattr(contact, "track_number", "?")
    )
    if carried:
        lat = target_lat
        long = target_lon
        snap_interval = manual_deck_snap_interval_sec if getattr(contact, "manual_deck_lock_active", False) else ship_deck_hard_snap_interval_sec
        contact.deck_next_hard_snap_at = now + snap_interval
        manual_deck_lock_track = getattr(contact, "track_number", None)
        if force:
            print(f"MSFS deck hard snap for track {getattr(contact, 'track_number', '?')} ({snap_mode})")
    else:
        contact.deck_next_hard_snap_at = now + 1.0
    return bool(carried)


def force_ship_deck_lock(contact):
    global manual_deck_lock_track
    if not ship_deck_carry_enabled:
        print("Deck lock is disabled")
        return False
    if xplane != 0:
        print("Deck lock is only available in MSFS mode")
        return False
    try:
        own_lat = float(lat)
        own_lon = float(long)
        ship_lat, ship_lon, ship_heading, _ = ship_deck_reference_state(contact)
    except (TypeError, ValueError):
        print(f"Deck lock unavailable for track {getattr(contact, 'track_number', '?')}: invalid position data")
        return False
    altitude_ft = current_aircraft_deck_altitude_ft()
    if altitude_ft is None or not math.isfinite(altitude_ft):
        print(f"Deck lock unavailable for track {getattr(contact, 'track_number', '?')}: invalid altitude")
        return False
    forward_nm, right_nm = ship_deck_relative_offset_nm(ship_lat, ship_lon, ship_heading, own_lat, own_lon)
    contact.manual_deck_lock_active = True
    contact.deck_lock_forward_nm = forward_nm
    contact.deck_lock_right_nm = right_nm
    contact.deck_lock_alt_ft = altitude_ft
    contact.deck_last_alt_ft = altitude_ft
    contact.deck_last_alt_time = time.time()
    contact.deck_next_hard_snap_at = 0.0
    manual_deck_lock_track = getattr(contact, "track_number", None)

    injection = ship_injections.get(getattr(contact, "track_number", None))
    if injection is not None:
        release_ship_deck_lock(injection, "manual deck lock moved to contact snap")

    print(
        f"MSFS deck carry manually locked for track {getattr(contact, 'track_number', '?')} "
        f"offset FWD {forward_nm * 6076.12:.0f} ft RIGHT {right_nm * 6076.12:.0f} ft"
    )
    snap_aircraft_to_contact_deck(contact, force=True)
    return True



def spawn_aircraft_aft_of_ship(contact):
    global lat, long, hdg
    if xplane != 0:
        print("Ship aft spawn is only available in MSFS mode")
        return False
    if not ensure_msfs_connection():
        print("Ship aft spawn unavailable: simulator connection unavailable")
        return False
    if contact is None:
        print("Ship aft spawn ignored: select a surface ship contact first")
        return False

    try:
        ship_lat, ship_lon, ship_heading, ship_speed = ship_deck_reference_state(contact)
        target_lat, target_lon = ship_deck_target_latlon(
            ship_lat,
            ship_lon,
            ship_heading,
            ship_spawn_aft_forward_nm,
            ship_spawn_aft_right_nm
        )
    except (TypeError, ValueError):
        print(f"Ship aft spawn unavailable for track {getattr(contact, 'track_number', '?')}: invalid ship position")
        return False

    altitude_ft = current_aircraft_deck_altitude_ft()
    if altitude_ft is None or not math.isfinite(altitude_ft):
        print(f"Ship aft spawn unavailable for track {getattr(contact, 'track_number', '?')}: invalid aircraft altitude")
        return False

    carried, snap_mode = set_aircraft_deck_position(
        altitude_ft,
        target_lat,
        target_lon,
        ship_speed,
        ship_heading,
        getattr(contact, "track_number", "?")
    )
    if carried:
        lat = target_lat
        long = target_lon
        hdg = ship_heading
        print(
            f"MSFS spawned aircraft aft of ship track {getattr(contact, 'track_number', '?')} "
            f"({snap_mode}, {abs(ship_spawn_aft_forward_nm) * 6076.12:.0f} ft aft)"
        )
        return True
    return False
def toggle_ship_deck_lock(contact):
    if ship_deck_lock_is_active_for_contact(contact):
        clear_contact_deck_lock(contact)
        print(f"MSFS deck lock manually unlocked for track {getattr(contact, 'track_number', '?')}")
        return False
    return force_ship_deck_lock(contact)


def update_manual_deck_lock():
    if not ship_deck_carry_enabled:
        return
    if manual_deck_lock_track is None:
        return
    contact = find_contact_by_track_number(manual_deck_lock_track)
    if contact is None or not getattr(contact, "manual_deck_lock_active", False):
        return
    snap_aircraft_to_contact_deck(contact, force=False)


def carry_aircraft_with_ship_delta(injection, old_lat, old_lon, new_lat, new_lon, visual_speed, bearing_deg):
    global lat, long, plane_altitude_ft, aircraft_groundspeed_kt
    if not ship_deck_carry_enabled or xplane != 0:
        return False

    now = time.time()
    try:
        own_lat = float(lat)
        own_lon = float(long)
        ship_lat = float(new_lat)
        ship_lon = float(new_lon)
        visual_speed = max(0.0, float(visual_speed or 0.0))
        bearing_deg = float(bearing_deg or 0.0) % 360.0
        aircraft_speed = max(0.0, float(aircraft_groundspeed_kt or 0.0))
    except (TypeError, ValueError):
        release_ship_deck_lock(injection, "released: invalid aircraft/ship data")
        return False

    altitude_ft = current_aircraft_deck_altitude_ft()
    if altitude_ft is None or not math.isfinite(altitude_ft):
        release_ship_deck_lock(injection, "released: invalid altitude")
        return False

    last_alt = injection.get("deck_last_alt_ft")
    last_time = injection.get("deck_last_alt_time")
    altitude_delta = 0.0 if last_alt is None else altitude_ft - float(last_alt)
    elapsed = max(0.001, now - float(last_time or now))
    altitude_rate_fps = altitude_delta / elapsed if last_alt is not None else 0.0
    injection["deck_last_alt_ft"] = altitude_ft
    injection["deck_last_alt_time"] = now

    if injection.get("deck_lock_active"):
        lock_alt = float(injection.get("deck_lock_alt_ft", altitude_ft))
        if altitude_ft > lock_alt + ship_deck_release_climb_ft or altitude_rate_fps > ship_deck_release_climb_rate_fps:
            release_ship_deck_lock(injection, "released: climb detected")
            return False

        forward_nm = float(injection.get("deck_lock_forward_nm", 0.0))
        right_nm = float(injection.get("deck_lock_right_nm", 0.0))
        target_lat, target_lon = ship_deck_target_latlon(ship_lat, ship_lon, bearing_deg, forward_nm, right_nm)
        hard_snap_due = now >= float(injection.get("deck_next_hard_snap_at", 0.0) or 0.0)
        if not hard_snap_due:
            return False
        carried, snap_mode = set_aircraft_deck_position(
            altitude_ft,
            target_lat,
            target_lon,
            visual_speed,
            float(hdg or bearing_deg or 0.0),
            injection.get("track_number", "?")
        )
        injection["deck_next_hard_snap_at"] = now + (ship_deck_hard_snap_interval_sec if carried else 1.0)
        if carried:
            print(f"MSFS deck hard snap for track {injection.get('track_number', '?')} ({snap_mode})")
            lat = target_lat
            long = target_lon
        return bool(carried)

    distance_nm = haversine(own_lat, own_lon, ship_lat, ship_lon)
    speed_matches = abs(aircraft_speed - visual_speed) <= ship_deck_speed_tolerance_kt
    altitude_stable = last_alt is not None and abs(altitude_delta) <= ship_deck_altitude_stable_tolerance_ft
    in_capture_zone = distance_nm <= ship_deck_hold_radius_nm and altitude_ft <= ship_deck_hold_max_alt_ft

    if not (in_capture_zone and speed_matches and altitude_stable):
        injection["deck_candidate_since"] = None
        return False

    candidate_since = injection.get("deck_candidate_since")
    if candidate_since is None:
        injection["deck_candidate_since"] = now
        return False
    if now - float(candidate_since) < ship_deck_lock_settle_seconds:
        return False

    forward_nm, right_nm = ship_deck_relative_offset_nm(ship_lat, ship_lon, bearing_deg, own_lat, own_lon)
    injection["deck_lock_active"] = True
    injection["deck_lock_forward_nm"] = forward_nm
    injection["deck_lock_right_nm"] = right_nm
    injection["deck_lock_alt_ft"] = altitude_ft
    injection["deck_next_hard_snap_at"] = now + ship_deck_hard_snap_interval_sec
    print(
        f"MSFS deck carry active for track {injection.get('track_number', '?')} "
        f"offset FWD {forward_nm * 6076.12:.0f} ft RIGHT {right_nm * 6076.12:.0f} ft"
    )
    return True


def advance_ship_visual_state(injection, contact, now):
    last_update = float(injection.get("visual_update_at", now) or now)
    elapsed = max(0.0, min(0.25, now - last_update))
    speed_kts = ship_sim_speed_kts(contact)
    bearing_deg = float(getattr(contact, "bearing", 0) or 0) % 360
    lat = float(injection.get("visual_lat", contact.contact_lat))
    lon = float(injection.get("visual_lon", contact.contact_long))

    old_lat, old_lon = lat, lon
    if elapsed > 0:
        lat, lon = destination_from_bearing(lat, lon, bearing_deg, speed_kts * elapsed / 3600.0)
    carry_aircraft_with_ship_delta(injection, old_lat, old_lon, lat, lon, speed_kts, bearing_deg)
    target_lat, target_lon = ship_visual_latlon(contact, ship_visual_lead_seconds)
    injection["visual_drift_nm"] = haversine(lat, lon, target_lat, target_lon)

    injection["visual_lat"] = lat
    injection["visual_lon"] = lon
    injection["visual_speed"] = speed_kts
    injection["visual_bearing"] = bearing_deg
    injection["visual_update_at"] = now
    return {"lat": lat, "lon": lon, "speed": speed_kts, "bearing": bearing_deg}

def ensure_ship_position_definition():
    global ship_position_definition

    if ship_position_definition is not None:
        return ship_position_definition

    ship_position_definition = sm.new_def_id()
    sm.dll.AddToDataDefinition(
        sm.hSimConnect,
        ship_position_definition.value,
        b"Initial Position",
        b"",
        SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_INITPOSITION,
        0,
        SIMCONNECT_UNUSED
    )
    return ship_position_definition


def ensure_ship_waypoint_definition():
    global ship_waypoint_definition

    if ship_waypoint_definition is not None:
        return ship_waypoint_definition

    ship_waypoint_definition = sm.new_def_id()
    sm.dll.AddToDataDefinition(
        sm.hSimConnect,
        ship_waypoint_definition.value,
        b"AI WAYPOINT LIST",
        b"number",
        SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_WAYPOINT,
        0,
        SIMCONNECT_UNUSED
    )
    return ship_waypoint_definition


def destination_from_bearing(lat_deg, lon_deg, bearing_deg, distance_nm):
    """Return the lat/lon reached by travelling a distance on a true bearing."""
    earth_radius_nm = 3440.065
    lat1 = math.radians(float(lat_deg))
    lon1 = math.radians(float(lon_deg))
    bearing = math.radians(float(bearing_deg))
    angular_distance = float(distance_nm) / earth_radius_nm

    lat2 = math.asin(
        math.sin(lat1) * math.cos(angular_distance) +
        math.cos(lat1) * math.sin(angular_distance) * math.cos(bearing)
    )
    lon2 = lon1 + math.atan2(
        math.sin(bearing) * math.sin(angular_distance) * math.cos(lat1),
        math.cos(angular_distance) - math.sin(lat1) * math.sin(lat2)
    )

    return math.degrees(lat2), ((math.degrees(lon2) + 540) % 360) - 180


def random_point_within_range_nm(lat_deg, lon_deg, range_nm):
    """Random point inside a circle around the requested lat/lon."""
    try:
        radius_nm = max(0.0, float(range_nm or 0.0))
    except (TypeError, ValueError):
        radius_nm = 0.0
    if radius_nm <= 0:
        return float(lat_deg), float(lon_deg)

    # sqrt gives an even distribution across the circle area, not just radius.
    random_distance_nm = radius_nm * math.sqrt(random.random())
    random_bearing_deg = random.uniform(0, 360)
    return destination_from_bearing(lat_deg, lon_deg, random_bearing_deg, random_distance_nm)


def make_ship_waypoint(lat_deg, lon_deg, speed_kts, flags):
    waypoint = SIMCONNECT_DATA_WAYPOINT()
    waypoint.Latitude = float(lat_deg)
    waypoint.Longitude = float(lon_deg)
    waypoint.Altitude = 0
    waypoint.Flags = int(flags)
    waypoint.ktsSpeed = float(max(0.0, speed_kts))
    waypoint.percentThrottle = 0 if waypoint.ktsSpeed <= 0.1 else 60
    return waypoint


def set_injected_ship_waypoints(object_id, contact, visual_state=None):
    if not ensure_msfs_connection():
        return False

    if visual_state is None:
        speed_kts = ship_sim_speed_kts(contact)
        bearing_deg = float(getattr(contact, "bearing", 0)) % 360
        start_lat, start_lon = ship_visual_latlon(contact, ship_visual_lead_seconds)
    else:
        speed_kts = float(visual_state.get("speed", ship_sim_speed_kts(contact)))
        bearing_deg = float(visual_state.get("bearing", getattr(contact, "bearing", 0))) % 360
        start_lat = float(visual_state.get("lat", contact.contact_lat))
        start_lon = float(visual_state.get("lon", contact.contact_long))
    near_lat, near_lon = destination_from_bearing(start_lat, start_lon, bearing_deg, max(0.20, speed_kts / 360.0))
    far_lat, far_lon = destination_from_bearing(start_lat, start_lon, bearing_deg, max(1.20, speed_kts / 45.0))

    flags = (
        SIMCONNECT_WAYPOINT_FLAGS.SIMCONNECT_WAYPOINT_ON_GROUND |
        SIMCONNECT_WAYPOINT_FLAGS.SIMCONNECT_WAYPOINT_SPEED_REQUESTED |
        SIMCONNECT_WAYPOINT_FLAGS.SIMCONNECT_WAYPOINT_THROTTLE_REQUESTED
    )
    waypoint_array_type = SIMCONNECT_DATA_WAYPOINT * 2
    waypoint_array = waypoint_array_type(
        make_ship_waypoint(near_lat, near_lon, speed_kts, flags),
        make_ship_waypoint(far_lat, far_lon, speed_kts, flags)
    )

    definition = ensure_ship_waypoint_definition()
    try:
        result = sm.dll.SetDataOnSimObject(
            sm.hSimConnect,
            definition.value,
            DWORD(int(object_id)),
            0,
            len(waypoint_array),
            ctypes.sizeof(SIMCONNECT_DATA_WAYPOINT),
            ctypes.cast(waypoint_array, ctypes.c_void_p)
        )
        return sm.IsHR(result, 0)
    except Exception as exc:
        print(f"MSFS ship waypoint update failed: {exc}")
        return False



def ensure_ship_motion_definition():
    global ship_motion_definition

    if ship_motion_definition is not None:
        return ship_motion_definition

    ship_motion_definition = sm.new_def_id()
    sm.dll.AddToDataDefinition(
        sm.hSimConnect,
        ship_motion_definition.value,
        b"AI DESIRED SPEED",
        b"Knots",
        SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_FLOAT64,
        0,
        SIMCONNECT_UNUSED
    )
    sm.dll.AddToDataDefinition(
        sm.hSimConnect,
        ship_motion_definition.value,
        b"AI DESIRED HEADING",
        b"Degrees",
        SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_FLOAT64,
        0,
        SIMCONNECT_UNUSED
    )
    return ship_motion_definition


STATIC_SHIP_HEIGHT_FT = -1.0  # sits the hull in the water
static_ship_definition = (None, None)  # (connection, definition): a new connection needs a new one


def set_static_ship_position(object_id, contact):
    global static_ship_definition
    if static_ship_definition[0] is not sm:
        definition = sm.new_def_id()
        for name, unit in (
            (b"PLANE LATITUDE", b"degrees"), (b"PLANE LONGITUDE", b"degrees"),
            (b"PLANE ALTITUDE", b"feet"), (b"PLANE HEADING DEGREES TRUE", b"degrees")
        ):
            sm.dll.AddToDataDefinition(
                sm.hSimConnect, definition.value, name, unit,
                SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_FLOAT64, 0, SIMCONNECT_UNUSED
            )
        static_ship_definition = (sm, definition)
    data_array = (ctypes.c_double * 4)(
        float(contact.contact_lat), float(contact.contact_long), STATIC_SHIP_HEIGHT_FT,
        float(getattr(contact, "bearing", 0) or 0) % 360.0
    )
    try:
        result = sm.dll.SetDataOnSimObject(
            sm.hSimConnect, static_ship_definition[1].value, DWORD(int(object_id)), 0, 0,
            ctypes.sizeof(data_array), ctypes.cast(data_array, ctypes.c_void_p)
        )
        return sm.IsHR(result, 0)
    except Exception as exc:
        print(f"MSFS static ship update failed: {exc}")
        return False


def update_static_ships():
    if sm is None:
        return
    placed = {
        track: injection["object_id"] for track, injection in ship_injections.items()
        if injection.get("object_id") is not None and injection.get("model_title") in static_sim_objects
    }
    if placed:
        for contact in contacts:
            if contact.track_number in placed:
                set_static_ship_position(placed[contact.track_number], contact)


def set_injected_ship_motion(object_id, contact, visual_state=None):
    if not ensure_msfs_connection():
        return False
    if ship_injections.get(contact.track_number, {}).get("model_title") in static_sim_objects:
        return set_static_ship_position(object_id, contact)

    if visual_state is None:
        speed_kts = ship_sim_speed_kts(contact)
        heading_deg = float(getattr(contact, "bearing", 0) or 0) % 360.0
    else:
        speed_kts = float(visual_state.get("speed", ship_sim_speed_kts(contact)) or 0.0)
        heading_deg = float(visual_state.get("bearing", getattr(contact, "bearing", 0)) or 0.0) % 360.0

    data_array = (ctypes.c_double * 2)(float(max(0.0, speed_kts)), float(heading_deg))
    definition = ensure_ship_motion_definition()
    try:
        result = sm.dll.SetDataOnSimObject(
            sm.hSimConnect,
            definition.value,
            DWORD(int(object_id)),
            0,
            0,
            ctypes.sizeof(data_array),
            ctypes.cast(data_array, ctypes.c_void_p)
        )
        return sm.IsHR(result, 0)
    except Exception as exc:
        print(f"MSFS ship motion update failed: {exc}")
        return False


def heading_delta_deg(a, b):
    return abs((float(a or 0.0) - float(b or 0.0) + 180.0) % 360.0 - 180.0)


def should_send_injected_ship_motion(injection, visual_state, now):
    last_motion_update = float(injection.get("last_motion_update", 0.0) or 0.0)
    if last_motion_update <= 0.0:
        return True
    if now - last_motion_update >= ship_motion_resend_interval:
        return True

    speed = float(visual_state.get("speed", 0.0) or 0.0)
    heading = float(visual_state.get("bearing", 0.0) or 0.0) % 360.0
    last_speed = float(injection.get("last_speed", speed) or 0.0)
    last_heading = float(injection.get("last_heading", heading) or 0.0) % 360.0

    return (
        abs(speed - last_speed) >= ship_motion_speed_epsilon_kts or
        heading_delta_deg(heading, last_heading) >= ship_motion_heading_epsilon_deg
    )


def set_injected_ship_position(object_id, contact, visual_state=None):
    if not ensure_msfs_connection():
        return False

    definition = ensure_ship_position_definition()
    init_pos = ship_init_position(contact, ship_visual_lead_seconds, visual_state)
    try:
        result = sm.dll.SetDataOnSimObject(
            sm.hSimConnect,
            definition.value,
            DWORD(int(object_id)),
            0,
            0,
            ctypes.sizeof(init_pos),
            ctypes.pointer(init_pos)
        )
        return sm.IsHR(result, 0)
    except Exception as exc:
        print(f"MSFS ship position update failed: {exc}")
        return False


def spawn_gaist_ship_for_contact(contact):
    if not ensure_msfs_connection():
        print("MSFS ship injection skipped: simulator connection unavailable")
        return False

    model_title = gaist_model_title_for_contact(contact)
    if not model_title:
        print(
            "MSFS ship injection skipped: no GAIST model for "
            f"{getattr(contact, 'internal_type', 'Unknown')} / {getattr(contact, 'internal_class', 'Unknown')}"
        )
        return False

    request_id = sm.new_request_id()
    os.environ["SIMCONNECT_OBJECT_ID"] = ""
    pending_injection = {
        "request_id": request_id.value,
        "object_id": None,
        "track_number": contact.track_number,
        "model_title": model_title,
        "spawn_requested_at": time.time(),
        "last_lat": contact.contact_lat,
        "last_lon": contact.contact_long,
        "last_heading": getattr(contact, "bearing", 0),
        "last_speed": getattr(contact, "speed", 0),
        "last_position_update": 0,
        "last_waypoint_update": 0,
        "failed": False
    }
    ship_injections[contact.track_number] = pending_injection
    try:
        sm.createSimulatedObject(
            model_title,
            float(contact.contact_lat),
            float(contact.contact_long),
            request_id,
            hdg=float(getattr(contact, "bearing", 0)),
            gnd=1,
            alt=0,
            speed=int(round(ship_sim_speed_kts(contact)))
        )
    except Exception as exc:
        pending_injection["failed"] = True
        pending_injection["failure_reason"] = str(exc)
        print(
            "MSFS ship injection disabled for "
            f"track {contact.track_number} ({getattr(contact, 'internal_type', 'Unknown')} / "
            f"{getattr(contact, 'internal_class', 'Unknown')}) using model '{model_title}': {exc}"
        )
        return False

    assigned_object_id = ""
    for _ in range(40):
        assigned_object_id = os.environ.get("SIMCONNECT_OBJECT_ID", "")
        if assigned_object_id:
            break
        time.sleep(0.025)

    if assigned_object_id:
        object_id = int(assigned_object_id)
        pending_injection["object_id"] = object_id
        now = time.time()
        visual_state = advance_ship_visual_state(pending_injection, contact, now)
        if set_injected_ship_motion(object_id, contact, visual_state):
            pending_injection["last_heading"] = visual_state["bearing"]
            pending_injection["last_speed"] = visual_state["speed"]
            pending_injection["last_motion_update"] = now
        return True

    pending_injection["failed"] = True
    pending_injection["failure_reason"] = "no object id returned"
    print(
        "MSFS ship injection disabled for "
        f"track {contact.track_number} ({getattr(contact, 'internal_type', 'Unknown')} / "
        f"{getattr(contact, 'internal_class', 'Unknown')}) using model '{model_title}': "
        "MSFS did not return an object ID. Check that this exact SimObject title is installed."
    )
    return False


def spawn_msfs_splash(lat_deg, lon_deg):
    global msfs_splash_warning_shown

    model_title = msfs_splash_model_title()
    if not model_title:
        if not msfs_splash_warning_shown:
            print("MSFS splash skipped: set gaist_models.json splash.model to a splash-capable SimObject title")
            msfs_splash_warning_shown = True
        return False

    if not ensure_msfs_connection():
        return False

    request_id = sm.new_request_id()
    os.environ["SIMCONNECT_OBJECT_ID"] = ""
    try:
        sm.createSimulatedObject(
            model_title,
            float(lat_deg),
            float(lon_deg),
            request_id,
            hdg=float(hdg or 0),
            gnd=1,
            alt=0,
            speed=0
        )
    except Exception as exc:
        print(f"MSFS splash injection failed for {model_title}: {exc}")
        return False

    assigned_object_id = ""
    for _ in range(20):
        assigned_object_id = os.environ.get("SIMCONNECT_OBJECT_ID", "")
        if assigned_object_id:
            break
        time.sleep(0.025)

    if assigned_object_id:
        duration = float(msfs_splash_config().get("duration", 2.5))
        msfs_splash_effects.append({
            "object_id": int(assigned_object_id),
            "remove_at": time.time() + max(0.5, duration)
        })
        return True

    print(f"MSFS splash injection pending/no object ID for {model_title}")
    return False


def update_msfs_splashes():
    if not msfs_splash_effects:
        return
    if not ensure_msfs_connection():
        return

    now = time.time()
    remaining = []
    for splash in msfs_splash_effects:
        if now < splash["remove_at"]:
            remaining.append(splash)
            continue

        request_id = sm.new_request_id()
        try:
            sm.dll.AIRemoveObject(sm.hSimConnect, DWORD(int(splash["object_id"])), request_id.value)
        except Exception as exc:
            print(f"MSFS splash removal failed for object {splash.get('object_id')}: {exc}")

    msfs_splash_effects[:] = remaining


def remove_injected_ship(track_number):
    if track_number not in ship_injections:
        return  # nothing in the sim, so no need to connect to it
    if not ensure_msfs_connection():
        return

    injection = ship_injections.pop(track_number, None)
    if not injection or injection.get("object_id") is None:
        return

    request_id = sm.new_request_id()
    try:
        sm.dll.AIRemoveObject(sm.hSimConnect, DWORD(int(injection["object_id"])), request_id.value)
    except Exception as exc:
        print(f"MSFS ship removal failed for track {track_number}: {exc}")


def remove_all_injected_ships():
    for track_number in list(ship_injections.keys()):
        remove_injected_ship(track_number)


def contact_is_msfs_ship_candidate(contact):
    return (
        getattr(contact, "internal_type", "") == "Surface-Ship" and
        injector_allows(contact) and
        bool(gaist_model_title_for_contact(contact)) and
        not is_dicass_ping_contact(contact)
    )


def update_msfs_ship_injections():
    global ship_injection_last_update

    if not ship_injection_enabled:
        return
    update_static_ships()
    now = time.time()
    if ship_injection_update_interval > 0 and now - ship_injection_last_update < ship_injection_update_interval:
        return
    ship_injection_last_update = now

    if not ensure_msfs_connection():
        return

    active_track_numbers = set()
    for contact in contacts:
        if not contact_is_msfs_ship_candidate(contact):
            continue

        active_track_numbers.add(contact.track_number)
        injection = ship_injections.get(contact.track_number)
        if injection is None:
            spawn_gaist_ship_for_contact(contact)
            continue

        current_model_title = gaist_model_title_for_contact(contact)
        if injection.get("failed"):
            if current_model_title != injection.get("model_title"):
                ship_injections.pop(contact.track_number, None)
                spawn_gaist_ship_for_contact(contact)
            continue

        object_id = injection.get("object_id")
        now = time.time()
        if object_id is None:
            assigned_object_id = os.environ.get("SIMCONNECT_OBJECT_ID", "")
            if assigned_object_id:
                object_id = int(assigned_object_id)
                injection["object_id"] = object_id
                visual_state = advance_ship_visual_state(injection, contact, now)
                if set_injected_ship_motion(object_id, contact, visual_state):
                    injection["last_heading"] = visual_state["bearing"]
                    injection["last_speed"] = visual_state["speed"]
                    injection["last_motion_update"] = now
            elif now - injection.get("spawn_requested_at", now) >= 5.0:
                injection["failed"] = True
                injection["failure_reason"] = "no object id returned"
                print(
                    "MSFS ship injection disabled for "
                    f"track {contact.track_number} ({getattr(contact, 'internal_type', 'Unknown')} / "
                    f"{getattr(contact, 'internal_class', 'Unknown')}) using model '{injection.get('model_title', current_model_title)}': "
                    "MSFS did not return an object ID. Check that this exact SimObject title is installed."
                )
                continue

        if object_id is not None:
            visual_state = advance_ship_visual_state(injection, contact, now)
            if should_send_injected_ship_motion(injection, visual_state, now):
                if set_injected_ship_motion(object_id, contact, visual_state):
                    injection["last_heading"] = visual_state["bearing"]
                    injection["last_speed"] = visual_state["speed"]
                    injection["last_motion_update"] = now


    for track_number in list(ship_injections.keys()):
        if track_number not in active_track_numbers:
            remove_injected_ship(track_number)


def contact_is_xplane_ship_candidate(contact):
    return (
        getattr(contact, "internal_type", "") == "Surface-Ship" and
        injector_allows(contact) and
        bool(gaist_model_title_for_contact(contact)) and
        not is_dicass_ping_contact(contact)
    )


def xplane_ship_payload_for_contact(contact):
    return {
        "track": int(getattr(contact, "track_number", 0) or 0),
        "name": str(getattr(contact, "name", "SHIP")),
        "type": str(getattr(contact, "internal_type", "Surface-Ship")),
        "class": str(getattr(contact, "internal_class", "Unknown")),
        "model": gaist_model_title_for_contact(contact),
        "lat": float(getattr(contact, "contact_lat", 0.0) or 0.0),
        "lon": float(getattr(contact, "contact_long", 0.0) or 0.0),
        "alt_m": 0.0,
        "heading": float(getattr(contact, "bearing", 0.0) or 0.0) % 360,
        "speed_kt": float(getattr(contact, "speed", 0.0) or 0.0),
        "broadcasting": bool(getattr(contact, "broadcasting", False))
    }


def xplane_ship_payloads():
    return [
        xplane_ship_payload_for_contact(contact)
        for contact in contacts
        if contact_is_xplane_ship_candidate(contact)
    ]


def write_xplane_ship_export(payloads):
    data = {
        "enabled": bool(ship_injection_enabled and xplane == 1),
        "updated_utc": datetime.datetime.utcnow().isoformat(timespec="milliseconds") + "Z",
        "source": "vASW",
        "ships": payloads
    }
    temp_path = XPLANE_SHIP_EXPORT_FILE + ".tmp"
    with open(temp_path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    os.replace(temp_path, XPLANE_SHIP_EXPORT_FILE)


def ensure_xplane_ship_udp_socket():
    global xplane_ship_udp_socket
    if xplane_ship_udp_socket is None:
        xplane_ship_udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    return xplane_ship_udp_socket


def send_xplane_dref(dataref, value):
    sock = ensure_xplane_ship_udp_socket()
    encoded_name = dataref.encode("utf-8")[:499]
    packet = b"DREF\0" + struct.pack("<f", float(value)) + encoded_name + (b"\0" * (500 - len(encoded_name)))
    sock.sendto(packet, (XPLANE_UDP_HOST, XPLANE_UDP_PORT))


def update_xplane_multiplayer_ship_slots(payloads):
    # Uses X-Plane's writable multiplayer-position datarefs as a lightweight
    # visual bridge. A proper X-Plane plugin can read xplane_ships.json for
    # actual ship OBJ placement; these slots at least make targets visible.
    for slot in range(1, XPLANE_MULTIPLAYER_SHIP_SLOTS + 1):
        if slot <= len(payloads):
            ship = payloads[slot - 1]
            send_xplane_dref(f"sim/multiplayer/position/plane{slot}_lat", ship["lat"])
            send_xplane_dref(f"sim/multiplayer/position/plane{slot}_lon", ship["lon"])
            send_xplane_dref(f"sim/multiplayer/position/plane{slot}_el", max(0.0, ship.get("alt_m", 0.0)))
            send_xplane_dref(f"sim/multiplayer/position/plane{slot}_psi", ship["heading"])
            send_xplane_dref(f"sim/multiplayer/position/plane{slot}_the", 0.0)
            send_xplane_dref(f"sim/multiplayer/position/plane{slot}_phi", 0.0)
        else:
            # Move unused slots far below sea level so stale targets vanish.
            send_xplane_dref(f"sim/multiplayer/position/plane{slot}_el", -10000.0)


def clear_xplane_ship_export():
    global xplane_ship_last_export
    xplane_ship_last_export = 0.0
    try:
        write_xplane_ship_export([])
        update_xplane_multiplayer_ship_slots([])
    except OSError as exc:
        print(f"X-Plane ship bridge clear failed: {exc}")
    except Exception as exc:
        print(f"X-Plane ship UDP clear failed: {exc}")


def update_xplane_ship_injections():
    global xplane_ship_last_export, xplane_ship_warning_shown
    if not ship_injection_enabled or xplane != 1:
        return
    now = time.time()
    if xplane_ship_export_interval > 0 and now - xplane_ship_last_export < xplane_ship_export_interval:
        return
    xplane_ship_last_export = now

    payloads = xplane_ship_payloads()
    try:
        write_xplane_ship_export(payloads)
    except OSError as exc:
        print(f"X-Plane ship export failed: {exc}")
        return

    try:
        update_xplane_multiplayer_ship_slots(payloads[:XPLANE_MULTIPLAYER_SHIP_SLOTS])
    except Exception as exc:
        if not xplane_ship_warning_shown:
            print(f"X-Plane multiplayer ship UDP failed: {exc}")
            xplane_ship_warning_shown = True


def update_ship_injections():
    if xplane == 1:
        update_xplane_ship_injections()
    else:
        update_msfs_ship_injections()


gaist_model_config = load_gaist_model_config()


# ---------------------------------------------------------------------------
# pygame/audio setup
# ---------------------------------------------------------------------------
pygame.init()
try:
    pygame.scrap.init()
except Exception:
    pass
try:
    pygame.mixer.init()
except Exception:
    if not DEDICATED_HOST_MODE:
        raise


submarine_longitude = None
submarine_latitude = None
submarine_depth = 1040
submarine_speed = random.randint(0,20)
submarine_bearing = random.randint(0,360)
submarine_class = None

fs = 7000
CHUNK = 1024
SPECTROGRAM_UPDATE_INTERVAL_SEC = 0.08
SPECTROGRAM_CHUNK_SECONDS = 0.36
LISTEN_AUDIO_CHUNK_SECONDS = 0.08
current_channel = None
running_audio = not DEDICATED_HOST_MODE
if DEDICATED_HOST_MODE:
    p = None
    stream = None
else:
    p = pyaudio.PyAudio()
    stream = p.open(format=pyaudio.paFloat32,
                channels=1,
                rate=fs,
                output=True,
                frames_per_buffer=CHUNK)
listening_spectrogram_slot = None
manual_azigram_bearing_lines = []
last_listen_audio_time = 0.0
listen_audio_lock = Lock()
listen_audio_thread = None

INTERNAL_WIDTH = 1920
INTERNAL_HEIGHT = 1080
# Left panels stay 960 wide; the map display takes the rest of the canvas.
LEFT_PANEL_WIDTH = INTERNAL_WIDTH // 2
canvas_width, canvas_height = INTERNAL_WIDTH, INTERNAL_HEIGHT
canvas_resize_pending = True
internal_surface = pygame.Surface((INTERNAL_WIDTH, INTERNAL_HEIGHT))
font = pygame.font.SysFont("consolas,couriernew,mono", 13, bold=False)
info = pygame.display.Info()
def smallest_monitor_work_area():
    """Return the smallest Windows monitor work area, if it is available."""
    if sys.platform != "win32":
        return None

    class Rect(ctypes.Structure):
        _fields_ = [("left", ctypes.c_long), ("top", ctypes.c_long),
                    ("right", ctypes.c_long), ("bottom", ctypes.c_long)]

    class MonitorInfo(ctypes.Structure):
        _fields_ = [("cbSize", ctypes.c_ulong), ("rcMonitor", Rect),
                    ("rcWork", Rect), ("dwFlags", ctypes.c_ulong)]

    areas = []
    callback_type = ctypes.WINFUNCTYPE(
        ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(Rect), ctypes.c_void_p
    )

    def collect_monitor(monitor, _device_context, _monitor_rect, _user_data):
        monitor_info = MonitorInfo()
        monitor_info.cbSize = ctypes.sizeof(MonitorInfo)
        if ctypes.windll.user32.GetMonitorInfoW(monitor, ctypes.byref(monitor_info)):
            work = monitor_info.rcWork
            areas.append((
                (work.left, work.top, work.right - work.left, work.bottom - work.top),
                bool(monitor_info.dwFlags & 1),  # MONITORINFOF_PRIMARY
            ))
        return 1

    try:
        ctypes.windll.user32.EnumDisplayMonitors(None, None, callback_type(collect_monitor), None)
    except Exception:
        return None
    return areas or None


def startup_window_geometry():
    """Open on the primary monitor at the largest 16:9 size that fits its work
    area (never above 1920x1080, which draws the canvas 1:1), centred.

    Returns (x, y, width, height); x/y are None when the monitors are unknown.
    """
    monitors = smallest_monitor_work_area() or []
    primary = next((area for area, is_primary in monitors if is_primary), None)
    if primary is None and monitors:
        primary = monitors[0][0]
    if primary is None:
        return None, None, INTERNAL_WIDTH, INTERNAL_HEIGHT
    left, top, work_width, work_height = primary
    # Leave room for the title bar and window borders inside the work area.
    max_width = max(320, work_width - 32)
    max_height = max(240, work_height - 72)
    width = min(INTERNAL_WIDTH, max_width, int(max_height * INTERNAL_WIDTH / INTERNAL_HEIGHT))
    height = int(round(width * INTERNAL_HEIGHT / INTERNAL_WIDTH))
    x = left + (work_width - width) // 2
    y = top + max(32, (work_height - height) // 2)
    return x, y, width, height


# Launch geometry only: once open, the user can move, resize, maximise, or
# fullscreen the window on any monitor.
window_x, window_y, screen_width, screen_height = startup_window_geometry()
MIN_WINDOW_WIDTH = min(960, screen_width)
MIN_WINDOW_HEIGHT = min(540, screen_height)
if window_x is not None:
    os.environ["SDL_VIDEO_WINDOW_POS"] = f"{window_x},{window_y}"
screen = pygame.display.set_mode((screen_width, screen_height), pygame.RESIZABLE)
pygame.display.set_caption("vASW")
try:
    pygame.display.set_icon(pygame.image.load("assets/vasw_icon.png"))
except pygame.error:
    pass
display_scale = 1.0
display_scale_x = 1.0
display_scale_y = 1.0
display_viewport_rect = pygame.Rect(0, 0, INTERNAL_WIDTH, INTERNAL_HEIGHT)


def update_display_viewport():
    global display_scale, display_scale_x, display_scale_y, display_viewport_rect
    global canvas_width, canvas_height, canvas_resize_pending
    # Scale uniformly so the UI and map never stretch, and grow the logical
    # canvas along whichever axis has spare room so the window is always filled:
    # the menu re-lays itself out across it and the map takes the extra space.
    display_scale = min(screen_width / INTERNAL_WIDTH, screen_height / INTERNAL_HEIGHT)
    new_canvas = (
        max(INTERNAL_WIDTH, int(round(screen_width / display_scale))),
        max(INTERNAL_HEIGHT, int(round(screen_height / display_scale))),
    )
    if new_canvas != (canvas_width, canvas_height):
        canvas_width, canvas_height = new_canvas
        canvas_resize_pending = True
    display_viewport_rect = pygame.Rect(0, 0, screen_width, screen_height)
    display_scale_x = screen_width / canvas_width
    display_scale_y = screen_height / canvas_height


def apply_pending_canvas_resize():
    """Rebuild canvas-sized surfaces once per frame, however many resize events arrived."""
    global canvas_resize_pending, internal_surface, menu_surface
    global map_surf, map_overlay_surface, map_surface
    if not canvas_resize_pending:
        return
    canvas_resize_pending = False
    map_size = (canvas_width - LEFT_PANEL_WIDTH, canvas_height)
    internal_surface = pygame.Surface((canvas_width, canvas_height)).convert()
    menu_surface = pygame.Surface((canvas_width, canvas_height), pygame.SRCALPHA)
    map_surf = pygame.Surface(map_size).convert()
    map_surface = pygame.Surface(map_size).convert()
    map_overlay_surface = pygame.Surface(map_size, pygame.SRCALPHA)
    map_layer.set_size(map_size)
    map_group.center((map_centre_x, map_centre_y))
    manager.set_window_resolution((canvas_width, canvas_height))
    layout_menu_widgets()
    layout_game_bars()
    radar_terrain_cache["key"] = None


update_display_viewport()
try:
    pygame.scrap.init()
except Exception:
    pass
in_menu = True
clock = pygame.time.Clock()
running = True
dt = 0
sonoD_surfacea = pygame.image.load('assets/sonoD.png')
sonoS_surfacea = pygame.image.load('assets/sonoS.png')
sonoB_surface = pygame.image.load('assets/sonoB.png')
sonoT_surfacea = pygame.image.load('assets/aircraft.png')
unknown_contact_surfacea = pygame.image.load('assets/unknown.png')
sub_surfacea = pygame.image.load('assets/submarine.png')
scale_factor = 2
width, height = sonoD_surfacea.get_size()
new_size = (width * scale_factor, height * scale_factor)
sonoT_surface = pygame.transform.scale(sonoT_surfacea, new_size)
sonoS_surface = pygame.transform.scale(sonoS_surfacea, new_size)
sonoD_surface = pygame.transform.scale(sonoD_surfacea, new_size)
unknown_contact_surface = pygame.transform.scale(unknown_contact_surfacea, new_size)
sub_surface = pygame.transform.scale(sub_surfacea, new_size)
menu_surface = pygame.Surface((INTERNAL_WIDTH, INTERNAL_HEIGHT), pygame.SRCALPHA)




manager = pygame_gui.UIManager((1920, 1080))
_mono_path = os.path.join(os.path.dirname(pygame_gui.__file__), "data", "FiraCode-Regular.ttf")
if os.path.isfile(_mono_path):
    # The in-game widgets' font (see menu_theme); no bold file is bundled.
    manager.add_font_paths("tac_mono", _mono_path, _mono_path, _mono_path, _mono_path)
manager.get_theme().load_theme('menu_theme')
ui_elements = []
BASE_UI_THEME_PATH = "menu_theme"


# In-game "tactical" look: charcoal, thin lines, square corners, fixed-width text.
TAC_BG = (24, 27, 31)
TAC_SEA = (8, 18, 46)  # navy: map and radar background
TAC_PANEL = (17, 19, 22)
TAC_BAR = (32, 36, 41)
TAC_LINE = (62, 69, 77)
TAC_COAST = (92, 101, 110)
TAC_LAND = (31, 35, 39)
TAC_TEXT = (186, 194, 202)
TAC_DIM = (118, 127, 136)
TAC_BLUE = (92, 150, 220)
TAC_GREEN = (112, 196, 118)
TAC_RED = (216, 86, 78)
TAC_AMBER = (222, 176, 92)
TAC_FONT = "consolas,couriernew,mono"
TAC_BAR_H = 36
TAC_STATUS_H = 26


def apply_state_colour(button, colour):
    """Show a button's state with a coloured outline and text on a dark tint."""
    colour = pygame.Color(colour)
    shown = {"#99c979": TAC_GREEN, "#b13b3b": TAC_RED, "#4d6fa8": TAC_BLUE}.get(
        f"#{colour.r:02x}{colour.g:02x}{colour.b:02x}", (colour.r, colour.g, colour.b)
    )
    for state, strength in (("normal", 0.16), ("hovered", 0.28), ("active", 0.34)):
        button.colours[f"{state}_bg"] = pygame.Color(*(
            int(base + (channel - base) * strength) for base, channel in zip(TAC_PANEL, shown)
        ))
        button.colours[f"{state}_border"] = pygame.Color(*shown)
        button.colours[f"{state}_text"] = pygame.Color(*shown)


@functools.lru_cache(maxsize=64)
def cached_sys_font(name, size, bold=False):
    """SysFont is slow (it searches the font table), so never build one per frame."""
    return pygame.font.SysFont(name, size, bold=bold)


def scaled_font_size(base_size):
    return max(1, int(round(float(base_size) * max(0.55, display_scale))))


def scaled_sys_font(size, bold=False):
    return cached_sys_font(TAC_FONT, scaled_font_size(size), bold)


def internal_canvas_font(size, bold=False):
    """Font for content rendered before the full 1920x1080 canvas is scaled."""
    return cached_sys_font(TAC_FONT, max(1, int(size)), bold)


def apply_scaled_ui_theme():
    try:
        with open(BASE_UI_THEME_PATH, "r", encoding="utf-8") as theme_file:
            theme_data = json.load(theme_file)
        for block in theme_data.values():
            font_block = block.get("font") if isinstance(block, dict) else None
            if isinstance(font_block, dict) and "size" in font_block:
                font_block["size"] = scaled_font_size(font_block["size"])
        theme = manager.create_new_theme(theme_data)
        manager.set_ui_theme(theme, update_all_sprites=True)
        manager.rebuild_all_from_changed_theme_data(theme)
    except Exception as exc:
        print(f"UI font scale skipped: {exc}")


def refresh_runtime_fonts():
    global font, contact_menu_font
    font = scaled_sys_font(12)
    if "contact_menu_font" in globals():
        contact_menu_font = scaled_sys_font(17)
    if hasattr(draw_azigram_colour_key, "font"):
        draw_azigram_colour_key.font = scaled_sys_font(9, bold=True)
    if "spectrogram_slot_array" in globals():
        for slot in spectrogram_slot_array:
            slot.marker_font = scaled_sys_font(10, bold=True)
    if "spectro_array" in globals():
        for spectro in spectro_array:
            spectro.tick_font = scaled_sys_font(12)
            spectro.tooltip_font = scaled_sys_font(14)


def refresh_resolution_dependent_fonts():
    apply_scaled_ui_theme()
    refresh_runtime_fonts()
def register_ui_element(element, base_rect):
    ui_elements.append((element, base_rect))


def point_over_visible_ui(screen_pos):
    # pygame_gui now lives on the fixed-size internal canvas. Convert the
    # physical mouse position before comparing it with its logical rects.
    ui_pos = internal_mouse_pos(screen_pos) if "internal_mouse_pos" in globals() else screen_pos
    if "point_over_game_bars" in globals() and point_over_game_bars(ui_pos):
        return True
    if "map_options_hit" in globals() and map_options_hit(ui_pos):
        return True
    for element, _ in list(ui_elements):
        try:
            if hasattr(element, "alive") and not element.alive():
                continue
            if hasattr(element, "visible") and not element.visible:
                continue
            if hasattr(element, "rect") and element.rect.collidepoint(ui_pos):
                return True
        except Exception:
            continue
    return False


STATE_MENU = "menu"
STATE_GAME = "game"
state = STATE_MENU

REAL_SUBMARINE_CLASS_OPTIONS = ["Kilo", "Akula", "Delta", "Borei", "Yasen"]
BRITISH_SUBMARINE_CLASS_OPTIONS = ["Astute", "Vanguard", "Trafalgar"]
# Older saves used generic "American"/"Russian" classes; map them to a real boat.
LEGACY_SUBMARINE_CLASS_ALIASES = {"American": "Astute", "Russian": "Akula"}

internal_contact_type_list = {
    "Sub-surface": ["Random"] + REAL_SUBMARINE_CLASS_OPTIONS + BRITISH_SUBMARINE_CLASS_OPTIONS + ["Illegal", "Submerged", "Unknown"],
    "Surface-Ship": [
        "Destroyer", "Frigate", "Carrier", "Civilian", "Cruise", "Fishing", "Hospital", "Cutter",
        "Tanker", "Triton", "Adelaide", "Juan Carlos", "Arleigh Burke", "Independence",
        "Ticonderoga", "Sinking Container Ship", "Sinking Sail Ship", "USV", "Unknown"
    ],
    "Air": ["Aircraft", "Helicopter", "Unknown"],
    "Land": ["Fixed Site", "Vehicle", "Unknown"],
    "Biological": ["Whale", "Dolphin", "Krill"]
}

# ---------------------------------------------------------------------------
# Start menu layout (logical 1920x1080 canvas)
# ---------------------------------------------------------------------------
# Header across the top, the contact cards, then three titled panels. The
# panel frames and titles are drawn by draw_menu(); widgets sit inside them.
MENU_MARGIN = 24
MENU_HEADER_H = 72
CONTACT_CARD_SIZE = (642, 380)
MENU_PANEL_H = 316  # three rows of fields; the panels end where their content does


def compute_menu_layout(width, height):
    """Lay the menu out for a canvas of this size: full width, panels share the
    spare width in proportion, so a wide window gets wider panels, not bars."""
    global MENU_CONTACTS_RECT, MENU_PANEL_Y, MENU_SCENARIO_RECT, MENU_TRAFFIC_RECT, MENU_MULTIPLAYER_RECT
    # A tall window gets extra rows of contact cards instead of empty space.
    card_row_h = CONTACT_CARD_SIZE[1] + 10
    spare_height = height - (120 + 424 + 24 + MENU_PANEL_H + MENU_MARGIN)
    extra_rows = max(0, spare_height // card_row_h)
    MENU_CONTACTS_RECT = pygame.Rect((MENU_MARGIN, 120), (width - 2 * MENU_MARGIN, 424 + extra_rows * card_row_h))
    MENU_PANEL_Y = MENU_CONTACTS_RECT.bottom + 24
    gap = 24
    available = width - 2 * MENU_MARGIN - 2 * gap
    side = int(round(available * 560 / 1824))
    MENU_SCENARIO_RECT = pygame.Rect((MENU_MARGIN, MENU_PANEL_Y), (side, MENU_PANEL_H))
    MENU_TRAFFIC_RECT = pygame.Rect((MENU_SCENARIO_RECT.right + gap, MENU_PANEL_Y), (side, MENU_PANEL_H))
    MENU_MULTIPLAYER_RECT = pygame.Rect(
        (MENU_TRAFFIC_RECT.right + gap, MENU_PANEL_Y),
        (width - MENU_MARGIN - MENU_TRAFFIC_RECT.right - gap, MENU_PANEL_H)
    )


compute_menu_layout(INTERNAL_WIDTH, INTERNAL_HEIGHT)
MENU_FIELD_H = 34


def menu_slot(panel, column, row, columns=2, span=1, height=MENU_FIELD_H):
    """Rect for a widget in a panel's grid: rows are 72px apart, under the title."""
    inner = panel.inflate(-48, 0)
    gap = 16
    col_w = (inner.width - gap * (columns - 1)) / columns
    x = inner.x + column * (col_w + gap)
    y = panel.y + 84 + row * 72
    return pygame.Rect((round(x), y), (round(col_w * span + gap * (span - 1)), height))


def menu_label_pos(panel, column, row, columns=2):
    slot = menu_slot(panel, column, row, columns)
    return (slot.x, slot.y - 22)


contact_panel = pygame_gui.elements.UIPanel(
    relative_rect=MENU_CONTACTS_RECT,
    manager=manager
)

# Cards sit side by side and scroll horizontally.
contact_define_container = pygame_gui.elements.UIScrollingContainer(
    relative_rect=pygame.Rect((0, 0), MENU_CONTACTS_RECT.size),
    manager=manager,
    container=contact_panel
)


CONTACT_CARD_STEP = (CONTACT_CARD_SIZE[0] + 10, CONTACT_CARD_SIZE[1] + 10)


def place_contact_cards():
    """One sideways-scrolling row of cards, or a wrapping grid when the contacts
    area is tall enough for more than one row."""
    rows_fit = max(1, (MENU_CONTACTS_RECT.height - 34) // CONTACT_CARD_STEP[1])
    if rows_fit > 1:
        columns = max(1, (MENU_CONTACTS_RECT.width - 25) // CONTACT_CARD_STEP[0])
    else:
        columns = max(1, len(contact_define_row_array))
    for index, row in enumerate(contact_define_row_array):
        position = (
            5 + (index % columns) * CONTACT_CARD_STEP[0],
            10 + (index // columns) * CONTACT_CARD_STEP[1],
        )
        if row.row_panel.relative_rect.topleft != position:
            row.row_panel.set_relative_position(position)


def update_contact_define_scroll_area():
    view_w = MENU_CONTACTS_RECT.width - 20
    view_h = MENU_CONTACTS_RECT.height - 20
    if not contact_define_row_array:
        contact_define_container.set_scrollable_area_dimensions((view_w, view_h))
        return
    place_contact_cards()

    max_right = 0
    max_bottom = 0
    for row in contact_define_row_array:
        max_right = max(max_right, row.row_panel.relative_rect.right)
        max_bottom = max(max_bottom, row.row_panel.relative_rect.bottom)

    contact_define_container.set_scrollable_area_dimensions((
        max(view_w, max_right + 10),
        max(view_h, max_bottom + 10)
    ))


def scroll_contact_define_container(wheel_steps, mouse_pos=None):
    if not getattr(contact_panel, "visible", True):
        return False

    mouse_pos = internal_mouse_pos(mouse_pos or pygame.mouse.get_pos())
    if not contact_panel.rect.collidepoint(mouse_pos):
        return False

    update_contact_define_scroll_area()
    # Match standard desktop behavior: the wheel scrolls vertically, while
    # Shift+wheel moves through additional contact columns horizontally.
    use_horizontal = bool(pygame.key.get_mods() & pygame.KMOD_SHIFT)
    primary_bar = contact_define_container.horiz_scroll_bar if use_horizontal else contact_define_container.vert_scroll_bar
    fallback_bar = contact_define_container.vert_scroll_bar if use_horizontal else contact_define_container.horiz_scroll_bar
    scroll_bar = primary_bar if getattr(primary_bar, "is_enabled", False) else fallback_bar
    if not getattr(scroll_bar, "is_enabled", False):
        return True

    new_start = max(0.0, min(1.0, scroll_bar.start_percentage - (wheel_steps * 0.08)))
    scroll_bar.set_scroll_from_start_percentage(new_start)
    return True


def is_valid_lat(text):
    # Format: optional -, digits, optional decimal
    if not re.fullmatch(r"-?\d+(\.\d+)?", text):
        return False
    
    value = float(text)
    return -90 <= value <= 90


def is_valid_lon(text):
    if not re.fullmatch(r"-?\d+(\.\d+)?", text):
        return False
    
    value = float(text)
    return -180 <= value <= 180


def force_dropdown_down(dropdown, height_limit=220):
    """Keep pygame_gui dropdowns expanding downward after rebuild/recreation."""
    dropdown.expand_direction = "down"
    dropdown.expansion_height_limit = height_limit
    for state in getattr(dropdown, "menu_states", {}).values():
        if hasattr(state, "expand_direction"):
            state.expand_direction = "down"
    return dropdown


def force_dropdown_up(dropdown, height_limit=220):
    """Keep bottom control dropdowns expanding upward and outside compact panels."""
    dropdown.expand_direction = "up"
    dropdown.expansion_height_limit = height_limit
    for state in getattr(dropdown, "menu_states", {}).values():
        if hasattr(state, "expand_direction"):
            state.expand_direction = "up"
    return dropdown


def make_contact_row_dropdown(options, selected, position, container):
    return force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
        options_list=options,
        starting_option=selected,
        relative_rect=pygame.Rect(position, (200, 30)),
        manager=manager,
        container=container,
        expansion_height_limit=220
    ))


MODEL_BROWSER_PAGE_SIZE = 16
model_browser_target_row = None
model_browser_matches = []
model_browser_selection_index = 0

# A single browser is shared by every contact card. Unlike UIDropDownMenu it
# only creates the visible search results, so a large GAIST install remains
# responsive.
model_browser_panel = pygame_gui.elements.UIPanel(
    relative_rect=pygame.Rect((710, 155), (500, 660)),
    manager=manager
)
model_browser_title = pygame_gui.elements.UITextBox(
    html_text="<b>MODEL BROWSER</b>",
    relative_rect=pygame.Rect((16, 12), (330, 30)),
    manager=manager,
    container=model_browser_panel
)
model_browser_close_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((390, 10), (94, 34)),
    text="CLOSE",
    manager=manager,
    container=model_browser_panel
)
model_browser_search = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((16, 56), (468, 32)),
    manager=manager,
    container=model_browser_panel
)
model_browser_results = pygame_gui.elements.UIScrollingContainer(
    relative_rect=pygame.Rect((16, 130), (468, 442)),
    manager=manager,
    container=model_browser_panel
)
model_browser_result_text = pygame_gui.elements.UITextBox(
    html_text="",
    relative_rect=pygame.Rect((0, 0), (448, 430)),
    manager=manager,
    container=model_browser_results
)
model_browser_previous_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((16, 588), (110, 36)),
    text="PREVIOUS",
    manager=manager,
    container=model_browser_panel
)
model_browser_next_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((136, 588), (110, 36)),
    text="NEXT",
    manager=manager,
    container=model_browser_panel
)
model_browser_select_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((356, 588), (128, 36)),
    text="SELECT",
    manager=manager,
    container=model_browser_panel
)
model_browser_status = pygame_gui.elements.UITextBox(
    html_text="Select a model",
    relative_rect=pygame.Rect((16, 94), (468, 28)),
    manager=manager,
    container=model_browser_panel
)
model_browser_panel.hide()


def close_model_browser():
    global model_browser_target_row
    model_browser_target_row = None
    model_browser_panel.hide()


def refresh_model_browser_results(reset_selection=True):
    """Render a lightweight page of results instead of rebuilding many buttons."""
    global model_browser_matches, model_browser_selection_index
    row = model_browser_target_row
    if row is None:
        model_browser_status.set_text("No contact selected")
        model_browser_result_text.set_text("")
        return

    query = model_browser_search.get_text().strip().casefold()
    options = model_options_for_contact(
        row.internal_type_entered, row.internal_class_entered, row.selected_model_library
    )
    model_browser_matches = [title for title in options if not query or query in title.casefold()]
    if reset_selection:
        model_browser_selection_index = 0
    elif model_browser_matches:
        model_browser_selection_index = max(0, min(model_browser_selection_index, len(model_browser_matches) - 1))
    else:
        model_browser_selection_index = 0

    page_start = (model_browser_selection_index // MODEL_BROWSER_PAGE_SIZE) * MODEL_BROWSER_PAGE_SIZE
    visible = model_browser_matches[page_start:page_start + MODEL_BROWSER_PAGE_SIZE]
    library_name = row.selected_model_library
    model_browser_status.set_text(
        f"{library_name}: {len(model_browser_matches)} match(es)  |  ↑/↓ select, Enter confirm"
    )
    lines = []
    for index, title in enumerate(visible, start=page_start):
        marker = "▶" if index == model_browser_selection_index else "&nbsp;&nbsp;"
        escaped_title = html.escape(title)
        if index == model_browser_selection_index:
            lines.append(f'<font color="#99C979">{marker} {escaped_title}</font>')
        else:
            lines.append(f"{marker} {escaped_title}")
    model_browser_result_text.set_text("<br>".join(lines) if lines else "No matching models")
    model_browser_previous_button.disable() if page_start == 0 else model_browser_previous_button.enable()
    model_browser_next_button.disable() if page_start + MODEL_BROWSER_PAGE_SIZE >= len(model_browser_matches) else model_browser_next_button.enable()
    model_browser_select_button.disable() if not model_browser_matches else model_browser_select_button.enable()


def select_model_browser_result():
    if model_browser_target_row is not None and model_browser_matches:
        model_browser_target_row.set_model(model_browser_matches[model_browser_selection_index])
    close_model_browser()


def open_model_browser(row):
    global model_browser_target_row
    model_browser_target_row = row
    model_browser_search.set_text("")
    model_browser_title.set_text(f"<b>MODEL BROWSER — {row.selected_model_library}</b>")
    for layer_offset, element in enumerate((
        model_browser_panel, model_browser_title, model_browser_close_button,
        model_browser_search, model_browser_status, model_browser_results,
        model_browser_result_text, model_browser_previous_button,
        model_browser_next_button, model_browser_select_button
    )):
        element.change_layer(1000 + layer_offset)
    model_browser_panel.show()
    refresh_model_browser_results()
    focus = getattr(model_browser_search, "focus", None)
    if focus is not None:
        focus()


# Native pygame model browser -------------------------------------------------
# pygame_gui is still used for the rest of the menu, but rendering a large,
# frequently filtered asset list through it causes expensive widget rebuilds.
# This overlay draws only the current page and handles its own input.
MODEL_BROWSER_RECT = pygame.Rect((540, 130), (840, 760))
MODEL_BROWSER_RESULT_ROWS = 16
model_browser_visible = False
model_browser_query = ""
model_browser_library = MODEL_LIBRARY_AUTO
model_browser_group = "All"
model_browser_category = "All"
model_browser_page = 0
model_browser_hit_rects = []
model_browser_library_rects = []
model_browser_group_rects = []
model_browser_category_rects = []
model_browser_close_rect = pygame.Rect((0, 0), (0, 0))
model_browser_previous_rect = pygame.Rect((0, 0), (0, 0))
model_browser_next_rect = pygame.Rect((0, 0), (0, 0))
model_browser_font_cache = {}
model_browser_text_cache = {}
model_browser_title_category_cache = {}


def model_browser_font(size, bold=False):
    key = (size, bold)
    if key not in model_browser_font_cache:
        model_browser_font_cache[key] = internal_canvas_font(size, bold=bold)
    return model_browser_font_cache[key]


def model_browser_text(text, size, colour, bold=False):
    key = (text, size, colour, bold)
    if key not in model_browser_text_cache:
        model_browser_text_cache[key] = model_browser_font(size, bold).render(text, True, colour)
    return model_browser_text_cache[key]


def model_browser_title_category(title):
    """Classify asset titles for quick browsing when add-ons provide no metadata."""
    if title in model_browser_title_category_cache:
        return model_browser_title_category_cache[title]
    value = title.casefold()
    military_terms = ("carrier", "destroyer", "frigate", "corvette", "navy", "naval", "warship", "patrol", "uscg", "coastguard", "coast guard", "submarine", "lhd", "lpd", "amphib", "hms", "uss", "fns", "rfa")
    if any(term in value for term in military_terms):
        if any(term in value for term in ("carrier", "lhd", "lpd", "amphib")):
            result = ("Military", "Carrier & Amphibious")
        elif any(term in value for term in ("destroyer", "frigate")):
            result = ("Military", "Destroyer & Frigate")
        elif "corvette" in value or "patrol" in value or "coast" in value:
            result = ("Military", "Corvette & Patrol")
        else:
            result = ("Military", "Submarines & Other")
    elif any(term in value for term in ("fish", "trawl", "trawler")):
        result = ("Civilian", "Fishing & Trawlers")
    elif any(term in value for term in ("tanker", "cargo", "container", "freight", "bulk", "merchant")):
        result = ("Civilian", "Cargo & Tankers")
    elif any(term in value for term in ("cruise", "ferry", "passenger", "yacht", "sail")):
        result = ("Civilian", "Passenger & Leisure")
    else:
        result = ("Civilian", "Workboats & Other")
    model_browser_title_category_cache[title] = result
    return result


def model_browser_categories_for_group(group):
    if group == "Military":
        return ["All", "Carrier & Amphibious", "Destroyer & Frigate", "Corvette & Patrol", "Submarines & Other"]
    if group == "Civilian":
        return ["All", "Fishing & Trawlers", "Cargo & Tankers", "Passenger & Leisure", "Workboats & Other"]
    return ["All"]


def refresh_native_model_browser(reset_page=True):
    global model_browser_matches, model_browser_page
    if model_browser_target_row is None:
        model_browser_matches = []
        return
    options = model_options_for_contact(
        model_browser_target_row.internal_type_entered,
        model_browser_target_row.internal_class_entered,
        model_browser_library
    )
    query = model_browser_query.casefold()
    model_browser_matches = []
    for title in options:
        group, category = model_browser_title_category(title)
        if model_browser_group != "All" and group != model_browser_group:
            continue
        if model_browser_category != "All" and category != model_browser_category:
            continue
        if query not in title.casefold():
            continue
        model_browser_matches.append(title)
    max_page = max(0, (len(model_browser_matches) - 1) // MODEL_BROWSER_RESULT_ROWS)
    model_browser_page = 0 if reset_page else max(0, min(model_browser_page, max_page))


def close_model_browser():
    global model_browser_target_row, model_browser_visible
    model_browser_target_row = None
    model_browser_visible = False
    model_browser_panel.hide()


def open_model_browser(row):
    global model_browser_target_row, model_browser_visible, model_browser_query
    global model_browser_library, model_browser_group, model_browser_category
    model_browser_target_row = row
    model_browser_library = row.selected_model_library
    model_browser_query = ""
    model_browser_group = "All"
    model_browser_category = "All"
    model_browser_panel.hide()
    model_browser_visible = True
    refresh_native_model_browser()


def select_native_model_browser_result(title):
    if model_browser_target_row is not None:
        model_browser_target_row.set_model_library(model_browser_library, title)
    close_model_browser()


def draw_model_browser_overlay(surface):
    """Draw the responsive, native pygame asset browser on the internal canvas."""
    global model_browser_hit_rects, model_browser_library_rects
    global model_browser_group_rects, model_browser_category_rects
    global model_browser_close_rect, model_browser_previous_rect, model_browser_next_rect
    if not model_browser_visible:
        return

    panel = MODEL_BROWSER_RECT
    pygame.draw.rect(surface, (5, 5, 10), panel)
    pygame.draw.rect(surface, (20, 20, 40), panel, 1)
    surface.blit(model_browser_text("SELECT MODEL", 22, (236, 239, 244), bold=True), (panel.x + 20, panel.y + 16))

    model_browser_close_rect = pygame.Rect((panel.right - 108, panel.y + 12), (88, 34))
    pygame.draw.rect(surface, (10, 10, 20), model_browser_close_rect)
    pygame.draw.rect(surface, (20, 20, 40), model_browser_close_rect, 1)
    surface.blit(model_browser_text("CLOSE", 14, (245, 245, 245)), (model_browser_close_rect.x + 19, model_browser_close_rect.y + 9))

    # Library filter lives inside the browser, so users can switch sources
    # without returning to the contact card.
    model_browser_library_rects = []
    library_y = panel.y + 64
    library_width = 154
    for index, library in enumerate(MODEL_LIBRARY_OPTIONS):
        rect = pygame.Rect((panel.x + 20 + index * (library_width + 7), library_y), (library_width, 30))
        model_browser_library_rects.append((rect, library))
        selected = library == model_browser_library
        pygame.draw.rect(surface, (20, 20, 40) if selected else (10, 10, 20), rect)
        pygame.draw.rect(surface, (136, 192, 208) if selected else (20, 20, 40), rect, 1)
        label = library if len(library) <= 19 else f"{library[:16]}..."
        surface.blit(model_browser_text(label, 14, (255, 255, 255) if selected else (236, 239, 244)), (rect.x + 7, rect.y + 7))

    model_browser_group_rects = []
    group_y = panel.y + 101
    for index, group in enumerate(("All", "Civilian", "Military")):
        rect = pygame.Rect((panel.x + 20 + index * 132, group_y), (124, 28))
        model_browser_group_rects.append((rect, group))
        selected = group == model_browser_group
        pygame.draw.rect(surface, (20, 20, 40) if selected else (10, 10, 20), rect)
        pygame.draw.rect(surface, (136, 192, 208) if selected else (20, 20, 40), rect, 1)
        surface.blit(model_browser_text(group.upper(), 14, (235, 240, 246)), (rect.x + 9, rect.y + 6))

    model_browser_category_rects = []
    category_y = panel.y + 135
    categories = model_browser_categories_for_group(model_browser_group)
    category_width = max(120, (panel.width - 40 - (len(categories) - 1) * 6) // len(categories))
    for index, category in enumerate(categories):
        rect = pygame.Rect((panel.x + 20 + index * (category_width + 6), category_y), (category_width, 27))
        model_browser_category_rects.append((rect, category))
        selected = category == model_browser_category
        pygame.draw.rect(surface, (20, 20, 40) if selected else (10, 10, 20), rect)
        pygame.draw.rect(surface, (136, 192, 208) if selected else (20, 20, 40), rect, 1)
        label = category if len(category) <= 22 else f"{category[:19]}..."
        surface.blit(model_browser_text(label, 13, (225, 230, 238)), (rect.x + 7, rect.y + 6))

    search_rect = pygame.Rect((panel.x + 20, panel.y + 170), (panel.width - 40, 36))
    pygame.draw.rect(surface, (10, 10, 20), search_rect)
    pygame.draw.rect(surface, (20, 20, 40), search_rect, 1)
    search_label = model_browser_query or "Type to filter models..."
    search_colour = (240, 240, 245) if model_browser_query else (135, 145, 160)
    surface.blit(model_browser_text(search_label, 16, search_colour), (search_rect.x + 10, search_rect.y + 8))

    result_start_y = panel.y + 222
    page_start = model_browser_page * MODEL_BROWSER_RESULT_ROWS
    visible = model_browser_matches[page_start:page_start + MODEL_BROWSER_RESULT_ROWS]
    model_browser_hit_rects = []
    for index, title in enumerate(visible):
        rect = pygame.Rect((panel.x + 20, result_start_y + index * 28), (panel.width - 40, 25))
        model_browser_hit_rects.append((rect, title))
        pygame.draw.rect(surface, (10, 10, 20), rect)
        pygame.draw.rect(surface, (20, 20, 40), rect, 1)
        surface.blit(model_browser_text(title, 14, (225, 230, 238)), (rect.x + 9, rect.y + 5))

    if not visible:
        surface.blit(model_browser_text("No matching models", 16, (200, 145, 145)), (panel.x + 22, result_start_y + 8))

    page_count = max(1, math.ceil(len(model_browser_matches) / MODEL_BROWSER_RESULT_ROWS))
    footer_y = panel.bottom - 52
    model_browser_previous_rect = pygame.Rect((panel.x + 20, footer_y), (110, 32))
    model_browser_next_rect = pygame.Rect((panel.x + 150, footer_y), (110, 32))
    for rect, label, enabled in (
        (model_browser_previous_rect, "PREVIOUS", model_browser_page > 0),
        (model_browser_next_rect, "NEXT", model_browser_page + 1 < page_count)
    ):
        pygame.draw.rect(surface, (20, 20, 40) if enabled else (10, 10, 20), rect)
        colour = (240, 240, 245) if enabled else (110, 115, 125)
        surface.blit(model_browser_text(label, 14, colour), (rect.x + 13, rect.y + 8))
    summary = f"{len(model_browser_matches)} results  •  Page {model_browser_page + 1}/{page_count}"
    surface.blit(model_browser_text(summary, 14, (160, 175, 195)), (panel.right - 255, footer_y + 9))


def handle_native_model_browser_event(event):
    """Consume input while the native model browser is open."""
    global model_browser_query, model_browser_library, model_browser_page
    global model_browser_group, model_browser_category
    if not model_browser_visible:
        return False
    if event.type == pygame.KEYDOWN:
        if event.key == pygame.K_ESCAPE:
            close_model_browser()
        elif event.key == pygame.K_BACKSPACE:
            model_browser_query = model_browser_query[:-1]
            refresh_native_model_browser()
        elif event.key == pygame.K_PAGEDOWN:
            model_browser_page += 1
            refresh_native_model_browser(reset_page=False)
        elif event.key == pygame.K_PAGEUP:
            model_browser_page -= 1
            refresh_native_model_browser(reset_page=False)
        elif event.unicode and event.unicode.isprintable():
            model_browser_query += event.unicode
            refresh_native_model_browser()
        return True
    if event.type == pygame.MOUSEWHEEL:
        if MODEL_BROWSER_RECT.collidepoint(internal_mouse_pos(pygame.mouse.get_pos())):
            model_browser_page -= event.y
            refresh_native_model_browser(reset_page=False)
            return True
    if event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
        position = internal_mouse_pos(event.pos)
        if model_browser_close_rect.collidepoint(position):
            close_model_browser()
        elif model_browser_previous_rect.collidepoint(position):
            model_browser_page -= 1
            refresh_native_model_browser(reset_page=False)
        elif model_browser_next_rect.collidepoint(position):
            model_browser_page += 1
            refresh_native_model_browser(reset_page=False)
        else:
            for rect, library in model_browser_library_rects:
                if rect.collidepoint(position):
                    model_browser_library = library
                    refresh_native_model_browser()
                    return True
            for rect, group in model_browser_group_rects:
                if rect.collidepoint(position):
                    model_browser_group = group
                    model_browser_category = "All"
                    refresh_native_model_browser()
                    return True
            for rect, category in model_browser_category_rects:
                if rect.collidepoint(position):
                    model_browser_category = category
                    refresh_native_model_browser()
                    return True
            for rect, title in model_browser_hit_rects:
                if rect.collidepoint(position):
                    select_native_model_browser_result(title)
                    return True
        return True
    return True


class ContactDefineRow:
    def __init__(self, y, manager, container):
        self.y = y

        # State flags
        self.name_entered = False
        self.lat_entered = False
        self.long_entered = False
        self.range_entered = False
        self.internal_type_entered = "Sub-surface"
        self.internal_class_entered = "Akula"
        self.selected_model_library = MODEL_LIBRARY_AUTO
        self.selected_model = "Auto"
        self.class_entered = self.internal_class_entered
        self.speed_entered = False
        self.bearing_entered = False
        self.depth_entered = False
        self.broadcasting_entered = False
        self.team_entered = "Neutral"
        self.route_text_entered = ""
        self.shadow_target_entered = ""
        self.shadow_distance_nm_entered = 5.0
        self.saved = False

        # Layout constants
        LABEL_H = 32   # IMPORTANT: big enough for UITextBox
        INPUT_H = 30
        GAP = 4
        SECTION_GAP = 8
        WIDTH = 200
        # Three columns: position, motion, identity. Every field fits without
        # scrolling inside the card.
        X = 10
        XM = 220
        X2 = 430
        SECTION_H = LABEL_H + GAP + INPUT_H + SECTION_GAP

        column_y = {X: 5, XM: 5}
        field_x = X

        def add_section(label_text, x=X):
            nonlocal field_x
            field_x = x
            label = pygame_gui.elements.UITextBox(
                html_text=label_text,
                relative_rect=pygame.Rect((x, column_y[x]), (WIDTH, LABEL_H)),
                manager=manager,
                container=self.row_panel
            )
            input_rect_y = column_y[x] + LABEL_H + GAP
            column_y[x] += SECTION_H
            return label, input_rect_y

        self.row_panel = pygame_gui.elements.UIPanel(
            relative_rect=pygame.Rect((5, y), CONTACT_CARD_SIZE),
            manager=manager,
            container=container
        )

        # Contact Name
        self.contact_name_label, y_pos = add_section("Contact Name")
        self.contact_name_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        # Latitude
        self.sub_lat_label, y_pos = add_section("Latitude")
        self.sub_lat_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel

        )

        # Longitude
        self.sub_long_label, y_pos = add_section("Longitude")
        self.sub_long_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        # Range
        self.sub_range_label, y_pos = add_section("Range (NM)")
        self.sub_range_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        # Speed
        self.sub_speed_label, y_pos = add_section("Speed (knots)")
        self.sub_speed_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        # Bearing
        self.sub_bearing_label, y_pos = add_section("Bearing (°)", XM)
        self.sub_bearing_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        # Depth
        self.sub_depth_label, y_pos = add_section("Depth (m)", XM)
        self.sub_depth_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        # Route
        self.route_label, y_pos = add_section("Route", XM)
        self.route_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        # Shadow target by contact name. Blank means independent movement.
        # A USV runs at this target instead (a training hit; nothing is damaged).
        self.shadow_target_label, y_pos = add_section("Shadow / USV Target", XM)
        self.shadow_target_textbox = pygame_gui.elements.UITextEntryLine(
            relative_rect=pygame.Rect((field_x, y_pos), (WIDTH, INPUT_H)),
            manager=manager,
            container=self.row_panel
        )

        truth_y = 5
        self.internal_type_label = pygame_gui.elements.UITextBox(
            html_text="Type",
            relative_rect=pygame.Rect((X2, truth_y), (WIDTH, LABEL_H)),
            manager=manager,
            container=self.row_panel
        )
        self.type_dropdown_pos = (X2, truth_y + LABEL_H + GAP)
        self.internal_type_dropdown = make_contact_row_dropdown(
            list(internal_contact_type_list.keys()),
            "Sub-surface",
            self.type_dropdown_pos,
            self.row_panel
        )

        truth_y += LABEL_H + GAP + INPUT_H + SECTION_GAP
        self.internal_class_label = pygame_gui.elements.UITextBox(
            html_text="Class",
            relative_rect=pygame.Rect((X2, truth_y), (WIDTH, LABEL_H)),
            manager=manager,
            container=self.row_panel
        )
        self.class_dropdown_pos = (X2, truth_y + LABEL_H + GAP)
        self.internal_class_dropdown = make_contact_row_dropdown(
            internal_contact_type_list["Sub-surface"],
            "Akula",
            self.class_dropdown_pos,
            self.row_panel
        )


        truth_y += LABEL_H + GAP + INPUT_H + SECTION_GAP
        self.model_label = pygame_gui.elements.UITextBox(
            html_text="Model",
            relative_rect=pygame.Rect((X2, truth_y), (WIDTH, LABEL_H)),
            manager=manager,
            container=self.row_panel
        )
        self.model_picker_button = pygame_gui.elements.UIButton(
            relative_rect=pygame.Rect((X2, truth_y + LABEL_H + GAP), (WIDTH, INPUT_H)),
            text="SELECT MODEL",
            manager=manager,
            container=self.row_panel
        )

        truth_y += LABEL_H + GAP + INPUT_H + SECTION_GAP
        self.team_label = pygame_gui.elements.UITextBox(
            html_text="Team",
            relative_rect=pygame.Rect((X2, truth_y), (WIDTH, LABEL_H)),
            manager=manager,
            container=self.row_panel
        )
        self.team_dropdown_pos = (X2, truth_y + LABEL_H + GAP)
        self.team_dropdown = make_contact_row_dropdown(
            CONTACT_TEAM_OPTIONS,
            self.team_entered,
            self.team_dropdown_pos,
            self.row_panel
        )

        # Bottom row, level with the last field of the other columns.
        action_y = column_y[XM] + LABEL_H + GAP
        self.broadcasting_checkbox = pygame_gui.elements.UIButton(
            relative_rect=pygame.Rect((XM, action_y), (WIDTH, INPUT_H)),
            text="BCAST OFF",
            manager=manager,
            container=self.row_panel
        )
        self.sync_broadcasting_checkbox()

        self.define_contact_button = pygame_gui.elements.UIButton(
            relative_rect=pygame.Rect((X2, action_y), (96, INPUT_H)),
            text="+ ADD",
            manager=manager,
            container=self.row_panel,
            tool_tip_text="Create this contact and open a new card"
        )
        self.delete_contact_button = pygame_gui.elements.UIButton(
            relative_rect=pygame.Rect((X2 + 104, action_y), (96, INPUT_H)),
            text="DELETE",
            manager=manager,
            container=self.row_panel
        )

        self.sub_lat_textbox.set_allowed_characters(
            ['0','1','2','3','4','5','6','7','8','9','.','-']
        )
        self.sub_long_textbox.set_allowed_characters(
            ['0','1','2','3','4','5','6','7','8','9','.','-']
        )
        self.sub_range_textbox.set_allowed_characters(
            ['0','1','2','3','4','5','6','7','8','9']
        )
        self.sub_speed_textbox.set_allowed_characters(
            ['0','1','2','3','4','5','6','7','8','9']
        )
        self.sub_bearing_textbox.set_allowed_characters(
            ['0','1','2','3','4','5','6','7','8','9']
        )
        self.sub_depth_textbox.set_allowed_characters(
            ['0','1','2','3','4','5','6','7','8','9']
        )


    def is_route_enabled(self):
        return self.internal_type_entered == "Surface-Ship"


    def update_route_visibility(self):
        self.route_label.show()
        self.route_textbox.show()


    def sync_broadcasting_checkbox(self):
        new_colour = pygame.Color("#99C979") if self.broadcasting_entered else pygame.Color("#b13b3b")
        self.broadcasting_checkbox.set_text("BCAST ON" if self.broadcasting_entered else "BCAST OFF")
        apply_state_colour(self.broadcasting_checkbox, new_colour)
        self.broadcasting_checkbox.rebuild()


    def set_broadcasting(self, broadcasting):
        self.broadcasting_entered = bool(broadcasting)
        self.sync_broadcasting_checkbox()


    def set_team(self, team):
        if team not in CONTACT_TEAM_OPTIONS:
            team = "Neutral"
        self.team_entered = team
        self.team_label.set_text('<font color="#99C979">Team</font>')
        self.team_dropdown.kill()
        self.team_dropdown = make_contact_row_dropdown(
            CONTACT_TEAM_OPTIONS,
            team,
            self.team_dropdown_pos,
            self.row_panel
        )
        self.update_route_visibility()

    def set_model_library(self, model_library, selected_model=None, full_model_options=True):
        self.selected_model_library = normalize_model_library(model_library)
        self.refresh_model_dropdown(self.selected_model if selected_model is None else selected_model, full_options=full_model_options)

    def refresh_model_dropdown(self, selected_model=None, full_options=True):
        selected_model = selected_model if selected_model is not None else self.selected_model
        options = model_options_for_contact(
            self.internal_type_entered,
            self.internal_class_entered,
            self.selected_model_library
        )
        if selected_model not in options:
            selected_model = "Auto"
        self.selected_model = selected_model
        if selected_model == "Auto":
            self.model_label.set_text("Model")
        else:
            display_name = selected_model if len(selected_model) <= 24 else f"{selected_model[:21]}..."
            self.model_label.set_text(
                f'Model<br><font color="#99C979">{html.escape(display_name)}</font>'
            )
        self.model_picker_button.set_text("SELECT MODEL")


    def ensure_full_model_dropdown(self):
        # Retained for compatibility with existing callers. The model browser
        # performs filtering instead of building a huge dropdown menu.
        return


    def set_model(self, model_title):
        self.refresh_model_dropdown(model_title)


    def set_internal_type(self, internal_type, internal_class=None, selected_model=None, refresh_model=True):
        if selected_model is None:
            selected_model = "Auto"
        if internal_type not in internal_contact_type_list:
            internal_type = "Sub-surface"

        class_options = internal_contact_type_list[internal_type]
        if internal_type == "Sub-surface":
            internal_class = LEGACY_SUBMARINE_CLASS_ALIASES.get(internal_class, internal_class)
        if internal_class not in class_options:
            internal_class = class_options[0]

        self.internal_type_entered = internal_type
        self.internal_class_entered = internal_class
        self.internal_type_label.set_text('<font color="#99C979">Type</font>')
        self.internal_class_label.set_text('<font color="#99C979">Class</font>')

        self.internal_type_dropdown.kill()
        self.internal_type_dropdown = make_contact_row_dropdown(
            list(internal_contact_type_list.keys()),
            internal_type,
            self.type_dropdown_pos,
            self.row_panel
        )

        self.internal_class_dropdown.kill()
        self.internal_class_dropdown = make_contact_row_dropdown(
            class_options,
            internal_class,
            self.class_dropdown_pos,
            self.row_panel
        )

        self.class_entered = internal_class if internal_type == "Sub-surface" else ""
        if refresh_model:
            self.refresh_model_dropdown(selected_model, full_options=True)
        if internal_type == "Surface-Ship":
            self.set_broadcasting(True)
        elif internal_type != "Surface-Ship":
            self.set_broadcasting(False)
        self.update_route_visibility()


    def update_from_textboxes(self):
        # CONTACT NAME
        self.name_entered = self.contact_name_textbox.get_text().strip()

        # LATITUDE
        try:
            value = float(self.sub_lat_textbox.get_text())
            if -90 <= value <= 90:
                self.lat_entered = value
                self.sub_lat_textbox.set_text(f"{value:.5f}")
            else:
                self.sub_lat_textbox.set_text("")
        except:
            self.sub_lat_textbox.set_text("")

        # LONGITUDE
        try:
            value = float(self.sub_long_textbox.get_text())
            if -180 <= value <= 180:
                self.long_entered = value
                self.sub_long_textbox.set_text(f"{value:.5f}")
            else:
                self.sub_long_textbox.set_text("")
        except:
            self.sub_long_textbox.set_text("")

        # RANGE
        try:
            value = float(self.sub_range_textbox.get_text())
            if 0 <= value <= 250:
                self.range_entered = value
                self.sub_range_textbox.set_text(f"{value:.1f}")
            else:
                self.sub_range_textbox.set_text("")
        except:
            self.sub_range_textbox.set_text("")

        # SPEED
        try:
            value = float(self.sub_speed_textbox.get_text())
            if 0 <= value <= 50:
                self.speed_entered = value
                self.sub_speed_textbox.set_text(f"{int(value)}")
            else:
                self.sub_speed_textbox.set_text("")
        except:
            self.sub_speed_textbox.set_text("")

        # DEPTH
        try:
            value = float(self.sub_depth_textbox.get_text())
            if 0 <= value <= 10000:
                self.depth_entered = value
                self.sub_depth_textbox.set_text(f"{int(value)}")
            else:
                self.sub_depth_textbox.set_text("")
        except:
            self.sub_depth_textbox.set_text("")

        # BEARING
        try:
            value = float(self.sub_bearing_textbox.get_text())
            if 0 <= value <= 360:
                self.bearing_entered = value
                self.sub_bearing_textbox.set_text(f"{int(value):03d}")
            else:
                self.sub_bearing_textbox.set_text("")
        except:
            self.sub_bearing_textbox.set_text("")

        self.route_text_entered = self.route_textbox.get_text().strip()
        self.shadow_target_entered = self.shadow_target_textbox.get_text().strip()

    def card_field_specs(self):
        # (label, textbox, attribute, low, high, required)
        return [
            ("Latitude", self.sub_lat_textbox, "lat_entered", -90.0, 90.0, True),
            ("Longitude", self.sub_long_textbox, "long_entered", -180.0, 180.0, True),
            ("Range", self.sub_range_textbox, "range_entered", 0.0, 250.0, False),
            ("Speed", self.sub_speed_textbox, "speed_entered", 0.0, 50.0, False),
            ("Bearing", self.sub_bearing_textbox, "bearing_entered", 0.0, 360.0, False),
            ("Depth", self.sub_depth_textbox, "depth_entered", 0.0, 10000.0, False),
        ]

    def check_fields(self):
        """Outline missing or invalid fields in red and return their names.

        Name, latitude and longitude are required; the other numbers may be left
        blank and then count as 0. Runs before the boxes are reformatted, so a
        bad entry stays visible for the user to fix.
        """
        problems = []
        flagged = []
        if not self.contact_name_textbox.get_text().strip():
            problems.append("Name")
            flagged.append(self.contact_name_textbox)
        for label, box, _, low, high, required in self.card_field_specs():
            text = box.get_text().strip()
            if not text:
                if required:
                    problems.append(label)
                    flagged.append(box)
                continue
            try:
                value = float(text)
                valid = math.isfinite(value) and low <= value <= high
            except ValueError:
                valid = False
            if not valid:
                problems.append(f"{label} ({low:g} to {high:g})")
                flagged.append(box)
        self.set_invalid_fields(flagged)
        return problems

    def apply_blank_defaults(self):
        # Blank optional numbers mean 0, never a value left over from an earlier entry.
        for _, box, attribute, _, _, required in self.card_field_specs():
            if not required and not box.get_text().strip():
                setattr(self, attribute, 0.0)

    def field_label(self, box):
        labels = {
            self.contact_name_textbox: (self.contact_name_label, "Contact Name"),
            self.sub_lat_textbox: (self.sub_lat_label, "Latitude"),
            self.sub_long_textbox: (self.sub_long_label, "Longitude"),
            self.sub_range_textbox: (self.sub_range_label, "Range (NM)"),
            self.sub_speed_textbox: (self.sub_speed_label, "Speed (knots)"),
            self.sub_bearing_textbox: (self.sub_bearing_label, "Bearing (°)"),
            self.sub_depth_textbox: (self.sub_depth_label, "Depth (m)"),
        }
        return labels.get(box, (None, ""))

    def mark_field(self, box, invalid):
        box.change_object_id(pygame_gui.core.ObjectID(object_id="#invalid_input") if invalid else None)
        label, text = self.field_label(box)
        if label is not None:
            label.set_text(f'<font color="#e06c6c">{text} — required</font>' if invalid and not box.get_text().strip()
                           else f'<font color="#e06c6c">{text} — invalid</font>' if invalid else text)

    def set_invalid_fields(self, fields):
        for box in getattr(self, "invalid_fields", []):
            if box not in fields:
                self.mark_field(box, False)
        for box in fields:
            self.mark_field(box, True)
        self.invalid_fields = list(fields)

    def clear_invalid_field(self, box):
        if box in getattr(self, "invalid_fields", []):
            self.invalid_fields.remove(box)
            self.mark_field(box, False)


# Start menu widgets. Rects come from the layout constants above, so the frames
# draw_menu() paints and the widgets inside them always line up.
MENU_BUTTON_ID = pygame_gui.core.ObjectID(class_id="@menu_button")
MENU_LABEL_ID = pygame_gui.core.ObjectID(class_id="@menu_label")
menu_field_labels = []


menu_label_positions = []


def make_menu_label(text, pos, width=300):
    """`pos` is a function returning the label's top-left for the current layout."""
    label = pygame_gui.elements.UILabel(
        relative_rect=pygame.Rect(pos(), (width, 20)),
        text=text,
        manager=manager,
        object_id=MENU_LABEL_ID
    )
    menu_field_labels.append(label)
    menu_label_positions.append((label, pos))
    return label


start_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((INTERNAL_WIDTH - MENU_MARGIN - 200, 14), (200, 44)),
    text="START",
    manager=manager,
    object_id=pygame_gui.core.ObjectID(object_id="#start_button", class_id="@menu_button")
)
simulator_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((start_button.relative_rect.x - 16 - 200, 14), (200, 44)),
    text="X-Plane" if xplane == 1 else "MSFS",
    manager=manager,
    object_id=MENU_BUTTON_ID,
    tool_tip_text="Simulator to connect to. Click to switch."
)

menu_injector_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((simulator_button.relative_rect.x - 16 - 200, 14), (200, 44)),
    text="SHIP INJECTOR",
    manager=manager,
    object_id=MENU_BUTTON_ID,
    tool_tip_text="Small window that only puts ships into your simulator."
)
menu_field_labels.append(menu_injector_button)  # shown and hidden with the menu

# Scenario panel
save_button =pygame_gui.elements.UIButton(
    relative_rect=menu_slot(MENU_SCENARIO_RECT, 0, 0, height=40),
    text="SAVE SCENARIO",
    manager=manager,
    object_id=MENU_BUTTON_ID
)
load_button = pygame_gui.elements.UIButton(
    relative_rect=menu_slot(MENU_SCENARIO_RECT, 1, 0, height=40),
    text="LOAD SCENARIO",
    manager=manager,
    object_id=MENU_BUTTON_ID
)
crash_recovery_button = pygame_gui.elements.UIButton(
    relative_rect=menu_slot(MENU_SCENARIO_RECT, 0, 1, span=2, height=40),
    text="RECOVER LAST SESSION",
    manager=manager,
    object_id=MENU_BUTTON_ID,
    tool_tip_text="Restore the most recent automatic crash-recovery snapshot."
)

# Traffic panel
make_menu_label("SHIP SOURCE", lambda: menu_label_pos(MENU_TRAFFIC_RECT, 0, 0))
ship_source_website_button = pygame_gui.elements.UIButton(
    relative_rect=menu_slot(MENU_TRAFFIC_RECT, 0, 0),
    text="WEBSITE (SERVER)",
    manager=manager,
    object_id=MENU_BUTTON_ID,
    tool_tip_text="Surface ships come only from the modvirtual.net map. Local surface ships and civilian traffic are locked."
)
ship_source_local_button = pygame_gui.elements.UIButton(
    relative_rect=menu_slot(MENU_TRAFFIC_RECT, 1, 0),
    text="LOCAL (OWN SHIPS)",
    manager=manager,
    object_id=MENU_BUTTON_ID,
    tool_tip_text="Ignore the website. Add your own ships with the contact cards and civilian traffic."
)
civilian_lat_label = make_menu_label("CIV TRAFFIC LATITUDE", lambda: menu_label_pos(MENU_TRAFFIC_RECT, 0, 1))
civilian_lat_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=menu_slot(MENU_TRAFFIC_RECT, 0, 1),
    manager=manager
)
civilian_lon_label = make_menu_label("CIV TRAFFIC LONGITUDE", lambda: menu_label_pos(MENU_TRAFFIC_RECT, 1, 1))
civilian_lon_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=menu_slot(MENU_TRAFFIC_RECT, 1, 1),
    manager=manager
)
civilian_lat_entry.set_allowed_characters(['0','1','2','3','4','5','6','7','8','9','.','-'])
civilian_lon_entry.set_allowed_characters(['0','1','2','3','4','5','6','7','8','9','.','-'])
civilian_traffic_button = pygame_gui.elements.UIButton(
    relative_rect=menu_slot(MENU_TRAFFIC_RECT, 0, 2, height=40),
    text="ADD CIV TRAFFIC",
    manager=manager,
    object_id=MENU_BUTTON_ID
)
whale_traffic_button = pygame_gui.elements.UIButton(
    relative_rect=menu_slot(MENU_TRAFFIC_RECT, 1, 2, height=40),
    text="ADD WHALES",
    manager=manager,
    object_id=MENU_BUTTON_ID
)
register_ui_element(ship_source_website_button, ship_source_website_button.relative_rect)
register_ui_element(ship_source_local_button, ship_source_local_button.relative_rect)

# Multiplayer panel (three columns)
make_menu_label("MODE", lambda: menu_label_pos(MENU_MULTIPLAYER_RECT, 0, 0, 3))
multiplayer_role_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=["OFF", "SERVER", "HOST", "JOIN"],
    starting_option="OFF",
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 0, 0, 3),
    manager=manager
)
make_menu_label("CALLSIGN", lambda: menu_label_pos(MENU_MULTIPLAYER_RECT, 1, 0, 3))
multiplayer_callsign_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 1, 0, 3, span=2),
    manager=manager
)
multiplayer_callsign_entry.set_text(MULTIPLAYER_CALLSIGN)
make_menu_label("PLATFORM", lambda: menu_label_pos(MENU_MULTIPLAYER_RECT, 0, 1, 3))
multiplayer_player_type_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=MULTIPLAYER_PLAYER_TYPES,
    starting_option=MULTIPLAYER_PLAYER_TYPE,
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 0, 1, 3),
    manager=manager
)
make_menu_label("AIRCRAFT / VESSEL", lambda: menu_label_pos(MENU_MULTIPLAYER_RECT, 1, 1, 3))
multiplayer_aircraft_dropdown = force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
    options_list=MULTIPLAYER_AIRCRAFT_TYPES,
    starting_option=MULTIPLAYER_AIRCRAFT_TYPE,
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 1, 1, 3),
    manager=manager
))
make_menu_label("TEAM", lambda: menu_label_pos(MENU_MULTIPLAYER_RECT, 2, 1, 3))
multiplayer_team_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=MULTIPLAYER_TEAMS,
    starting_option=MULTIPLAYER_TEAM,
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 2, 1, 3),
    manager=manager
)
multiplayer_password_label = make_menu_label("CONTACT PASSWORD", lambda: menu_label_pos(MENU_MULTIPLAYER_RECT, 0, 2, 3))
multiplayer_password_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 0, 2, 3),
    manager=manager
)
try:
    multiplayer_password_entry.set_text_hidden(True)
except AttributeError:
    pass
multiplayer_contact_dropdown = force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
    options_list=ownship_control_contact_options,
    starting_option="Auto",
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 1, 1, 3),
    manager=manager
))
multiplayer_contact_dropdown.hide()
make_menu_label("STATUS", lambda: menu_label_pos(MENU_MULTIPLAYER_RECT, 1, 2, 3))
multiplayer_status_label = pygame_gui.elements.UILabel(
    relative_rect=menu_slot(MENU_MULTIPLAYER_RECT, 1, 2, 3, span=2),
    text="MP OFF",
    manager=manager,
    object_id=pygame_gui.core.ObjectID(object_id="#mp_status", class_id="@menu_label")
)
for _menu_label in menu_field_labels:
    register_ui_element(_menu_label, _menu_label.relative_rect)

# Updated register_ui_element calls
register_ui_element(save_button, save_button.relative_rect)
register_ui_element(load_button, load_button.relative_rect)
register_ui_element(simulator_button, simulator_button.relative_rect)
register_ui_element(start_button, start_button.relative_rect)
register_ui_element(civilian_traffic_button, civilian_traffic_button.relative_rect)
register_ui_element(whale_traffic_button, whale_traffic_button.relative_rect)
register_ui_element(crash_recovery_button, crash_recovery_button.relative_rect)
register_ui_element(civilian_lat_label, civilian_lat_label.relative_rect)
register_ui_element(civilian_lat_entry, civilian_lat_entry.relative_rect)
register_ui_element(civilian_lon_label, civilian_lon_label.relative_rect)
register_ui_element(civilian_lon_entry, civilian_lon_entry.relative_rect)
register_ui_element(multiplayer_role_dropdown, multiplayer_role_dropdown.relative_rect)
register_ui_element(multiplayer_callsign_entry, multiplayer_callsign_entry.relative_rect)
register_ui_element(multiplayer_aircraft_dropdown, multiplayer_aircraft_dropdown.relative_rect)
register_ui_element(multiplayer_player_type_dropdown, multiplayer_player_type_dropdown.relative_rect)
register_ui_element(multiplayer_team_dropdown, multiplayer_team_dropdown.relative_rect)
register_ui_element(multiplayer_password_label, multiplayer_password_label.relative_rect)
register_ui_element(multiplayer_password_entry, multiplayer_password_entry.relative_rect)
register_ui_element(multiplayer_contact_dropdown, multiplayer_contact_dropdown.relative_rect)
register_ui_element(multiplayer_status_label, multiplayer_status_label.relative_rect)

# Where each start-menu widget goes, as functions of the current layout.
MENU_PLACEMENTS = [
    (start_button, lambda: pygame.Rect((canvas_width - MENU_MARGIN - 200, 14), (200, 44))),
    (simulator_button, lambda: pygame.Rect((canvas_width - MENU_MARGIN - 416, 14), (200, 44))),
    (menu_injector_button, lambda: pygame.Rect((canvas_width - MENU_MARGIN - 632, 14), (200, 44))),
    (save_button, lambda: menu_slot(MENU_SCENARIO_RECT, 0, 0, height=40)),
    (load_button, lambda: menu_slot(MENU_SCENARIO_RECT, 1, 0, height=40)),
    (crash_recovery_button, lambda: menu_slot(MENU_SCENARIO_RECT, 0, 1, span=2, height=40)),
    (ship_source_website_button, lambda: menu_slot(MENU_TRAFFIC_RECT, 0, 0)),
    (ship_source_local_button, lambda: menu_slot(MENU_TRAFFIC_RECT, 1, 0)),
    (civilian_lat_entry, lambda: menu_slot(MENU_TRAFFIC_RECT, 0, 1)),
    (civilian_lon_entry, lambda: menu_slot(MENU_TRAFFIC_RECT, 1, 1)),
    (civilian_traffic_button, lambda: menu_slot(MENU_TRAFFIC_RECT, 0, 2, height=40)),
    (whale_traffic_button, lambda: menu_slot(MENU_TRAFFIC_RECT, 1, 2, height=40)),
    (multiplayer_role_dropdown, lambda: menu_slot(MENU_MULTIPLAYER_RECT, 0, 0, 3)),
    (multiplayer_callsign_entry, lambda: menu_slot(MENU_MULTIPLAYER_RECT, 1, 0, 3, span=2)),
    (multiplayer_player_type_dropdown, lambda: menu_slot(MENU_MULTIPLAYER_RECT, 0, 1, 3)),
    (multiplayer_team_dropdown, lambda: menu_slot(MENU_MULTIPLAYER_RECT, 2, 1, 3)),
    (multiplayer_password_entry, lambda: menu_slot(MENU_MULTIPLAYER_RECT, 0, 2, 3)),
    (multiplayer_status_label, lambda: menu_slot(MENU_MULTIPLAYER_RECT, 1, 2, 3, span=2)),
]


def layout_menu_widgets():
    """Fit the start menu to the current canvas (called whenever it changes size)."""
    compute_menu_layout(canvas_width, canvas_height)
    for element, rect_fn in MENU_PLACEMENTS:
        set_registered_ui_base_rect(element, rect_fn())
    for label, pos_fn in menu_label_positions:
        set_registered_ui_base_rect(label, pygame.Rect(pos_fn(), label.relative_rect.size))
    # The aircraft / controlled-contact selector follows multiplayer_platform_selector_rect().
    set_registered_ui_base_rect(multiplayer_aircraft_dropdown, multiplayer_platform_selector_rect())
    set_registered_ui_base_rect(multiplayer_contact_dropdown, multiplayer_platform_selector_rect())
    contact_panel.set_relative_position(MENU_CONTACTS_RECT.topleft)
    contact_panel.set_dimensions(MENU_CONTACTS_RECT.size)
    contact_define_container.set_dimensions(MENU_CONTACTS_RECT.size)
    if "contact_define_row_array" in globals():
        update_contact_define_scroll_area()
    MODEL_BROWSER_RECT.center = (canvas_width // 2, canvas_height // 2)

def internal_rect_to_screen_rect(base_rect):
    return pygame.Rect(
        display_viewport_rect.x + int(base_rect.x * display_scale),
        display_viewport_rect.y + int(base_rect.y * display_scale),
        max(1, int(base_rect.w * display_scale)),
        max(1, int(base_rect.h * display_scale))
    )


def resize_ui(new_width, new_height, base_width=1920, base_height=1080):
    """
    Rescales registered UI elements into the preserved-aspect viewport.
    """
    for element, base_rect in ui_elements:
        scaled_rect = internal_rect_to_screen_rect(base_rect)
        element.set_relative_position((scaled_rect.x, scaled_rect.y))
        element.set_dimensions((scaled_rect.w, scaled_rect.h))


def layout_top_mode_buttons(window_width, window_height):
    """Keep the map/radar controls aligned to the internal right-side display."""
    gap = 6
    button_height = 28
    mode_width = 76
    orientation_width = 108
    range_width = 90
    ships_width = 92
    lines_width = 94
    internal_x = int(INTERNAL_WIDTH * 0.505)
    internal_y = 10

    top_buttons = (
        (map_mode_button, mode_width),
        (radar_mode_button, mode_width),
        (radar_orientation_button, orientation_width),
        (radar_range_button, range_width),
        (bearing_lines_button, lines_width),
        (ship_inject_button, ships_width)
    )

    x = internal_x
    for button, width in top_buttons:
        rect = pygame.Rect(x, internal_y, width, button_height)
        button.set_relative_position((rect.x, rect.y))
        button.set_dimensions((rect.w, rect.h))
        x += width + gap



def sync_slot_range_circle_button_style(slot):
    if not hasattr(slot, "toggle_range_circle_button"):
        return
    range_circle = False
    if is_numeric_channel(getattr(slot, "selected", None)):
        selected_channel = int(slot.selected)
        for sono in globals().get("sono_array", []):
            if int(getattr(sono, "channel", -1)) == selected_channel:
                range_circle = getattr(sono, "range_circle", False)
                break
    new_colour = pygame.Color("#99C979") if range_circle else pygame.Color("#b13b3b")
    apply_state_colour(slot.toggle_range_circle_button, new_colour)
    slot.toggle_range_circle_button.rebuild()


def sync_stateful_button_styles():
    """Reapply runtime button colours after pygame_gui rebuilds on resize."""
    for function_name in (
        "sync_bearing_lines_button_style",
        "sync_arm_button_style",
        "sync_auto_buoy_button_style",
        "sync_ship_inject_button_style",
        "sync_torpedo_designate_button_style",
        "sync_contact_lines_button_style",
    ):
        sync_function = globals().get(function_name)
        if sync_function is not None:
            sync_function()

    if globals().get("selected_contact") is not None and "sync_ship_command_controls" in globals():
        sync_ship_command_controls()

    for row in globals().get("contact_define_row_array", []):
        if hasattr(row, "sync_broadcasting_checkbox"):
            row.sync_broadcasting_checkbox()

    for slot in globals().get("spectrogram_slot_array", []):
        sync_slot_range_circle_button_style(slot)
        for method_name in (
            "sync_difar_display_button_style",
            "sync_band_mode_button_style",
            "sync_bearing_lines_button_style",
            "sync_listen_button_style",
        ):
            sync_method = getattr(slot, method_name, None)
            if sync_method is not None:
                sync_method()


def sync_display_mode_control_visibility():
    if "in_menu" in globals() and in_menu:
        return
    radar_controls_visible = display_mode == "RADAR"
    for element in (radar_orientation_button, radar_range_button):
        if radar_controls_visible:
            element.show()
        else:
            element.hide()

def scale_rect(base_rect, screen, base_width=1920, base_height=1080):
    """
    Return a logical 1920x1080 UI rect. pygame_gui is composed onto the
    internal canvas and the complete frame is scaled only at presentation.
    """
    return pygame.Rect(base_rect)


SETTINGS_RESOLUTION_OPTIONS = [
    "1920x1080",
    "1600x900",
    "1280x720"
]
SETTINGS_RESOLUTION_SIZES = {
    "1920x1080": (1920, 1080),
    "1600x900": (1600, 900),
    "1280x720": (1280, 720)
}
SETTINGS_SOUND_OPTIONS = ["100%", "75%", "50%", "25%", "0%"]
SETTINGS_WINDOW_MODE_OPTIONS = ["Windowed", "Fullscreen"]
master_sound_level = 1.0
settings_panel_visible = False
settings_window_mode = "Windowed"
windowed_screen_size = (screen_width, screen_height)


settings_button = pygame_gui.elements.UIButton(
    relative_rect=scale_rect(pygame.Rect((1868, 8), (42, 30)), screen),
    text="⚙",
    manager=manager,
    tool_tip_text="Settings"
)
settings_panel = pygame_gui.elements.UIPanel(
    relative_rect=scale_rect(pygame.Rect((1510, 48), (400, 468)), screen),
    manager=manager
)
settings_title = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1524, 56), (260, 24)), screen),
    text="SETTINGS",
    manager=manager
)
settings_close_button = pygame_gui.elements.UIButton(
    relative_rect=scale_rect(pygame.Rect((1846, 56), (50, 24)), screen),
    text="CLOSE",
    manager=manager
)
settings_resolution_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1524, 92), (110, 24)), screen),
    text="RESOLUTION",
    manager=manager
)
settings_resolution_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=SETTINGS_RESOLUTION_OPTIONS,
    starting_option="1920x1080",
    relative_rect=scale_rect(pygame.Rect((1640, 90), (236, 28)), screen),
    manager=manager
)
settings_sound_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1524, 130), (110, 24)), screen),
    text="SOUND",
    manager=manager
)
settings_sound_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=SETTINGS_SOUND_OPTIONS,
    starting_option="100%",
    relative_rect=scale_rect(pygame.Rect((1640, 128), (120, 28)), screen),
    manager=manager
)
settings_simulator_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1524, 168), (110, 24)), screen),
    text="SIMULATOR",
    manager=manager
)
settings_simulator_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=["X-Plane", "MSFS"],
    starting_option="X-Plane" if xplane == 1 else "MSFS",
    relative_rect=scale_rect(pygame.Rect((1640, 166), (120, 28)), screen),
    manager=manager
)
settings_callsign_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1524, 206), (110, 24)), screen),
    text="CALLSIGN",
    manager=manager
)
settings_callsign_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=scale_rect(pygame.Rect((1640, 204), (120, 28)), screen),
    manager=manager
)
settings_callsign_entry.set_text(MULTIPLAYER_CALLSIGN)
settings_aircraft_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1524, 244), (110, 24)), screen),
    text="AIRCRAFT",
    manager=manager
)
settings_aircraft_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=MULTIPLAYER_AIRCRAFT_TYPES,
    starting_option=MULTIPLAYER_AIRCRAFT_TYPE,
    relative_rect=scale_rect(pygame.Rect((1640, 242), (120, 28)), screen),
    manager=manager
)
settings_version_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1770, 204), (126, 28)), screen),
    text=f"v{APP_VERSION}",
    manager=manager
)
settings_status_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1770, 242), (126, 28)), screen),
    text=f"{MULTIPLAYER_CALLSIGN} {MULTIPLAYER_AIRCRAFT_TYPE}",
    manager=manager
)
settings_update_button = pygame_gui.elements.UIButton(
    relative_rect=scale_rect(pygame.Rect((1524, 320), (116, 28)), screen),
    text="UPDATE",
    manager=manager,
    tool_tip_text="Check GitHub Releases and install the latest vASW build."
)
settings_update_status_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1650, 320), (246, 28)), screen),
    text="GitHub releases",
    manager=manager
)
settings_window_mode_label = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((1524, 282), (110, 24)), screen),
    text="DISPLAY",
    manager=manager
)
settings_window_mode_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=SETTINGS_WINDOW_MODE_OPTIONS,
    starting_option=settings_window_mode,
    relative_rect=scale_rect(pygame.Rect((1640, 280), (236, 28)), screen),
    manager=manager
)
settings_injector_button = pygame_gui.elements.UIButton(
    relative_rect=scale_rect(pygame.Rect((1524, 360), (372, 30)), screen),
    text="OPEN SHIP INJECTOR",
    manager=manager,
    tool_tip_text="Small window that only puts ships into your simulator."
)
register_ui_element(settings_injector_button, pygame.Rect((1524, 360), (372, 30)))
# Website tokens: typed here, hidden, and saved encrypted (see secret_store.py).
token_entries = {}
token_clear_buttons = {}
_token_widgets = []
for _token_name, _token_label, _token_y in (("hf", "HF (OPT.)", 436), ("subs", "SUB (OPT.)", 400)):
    _token_widgets.append(pygame_gui.elements.UILabel(
        relative_rect=pygame.Rect((1524, _token_y + 2), (110, 24)), text=_token_label, manager=manager
    ))
    token_entries[_token_name] = pygame_gui.elements.UITextEntryLine(
        relative_rect=pygame.Rect((1640, _token_y), (176, 28)), manager=manager
    )
    token_entries[_token_name].set_text_hidden(True)
    token_clear_buttons[_token_name] = pygame_gui.elements.UIButton(
        relative_rect=pygame.Rect((1822, _token_y), (74, 28)), text="CLEAR", manager=manager
    )
    _token_widgets += [token_entries[_token_name], token_clear_buttons[_token_name]]
token_save_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1524, 474), (126, 28)), text="SAVE TOKENS", manager=manager
)
token_status_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((1654, 474), (246, 28)), text="", manager=manager
)
_token_widgets += [token_save_button, token_status_label]
for _token_widget in _token_widgets:
    register_ui_element(_token_widget, _token_widget.relative_rect)
settings_elements = _token_widgets + [
    settings_injector_button,
    settings_panel,
    settings_title,
    settings_close_button,
    settings_resolution_label,
    settings_resolution_dropdown,
    settings_sound_label,
    settings_sound_dropdown,
    settings_simulator_label,
    settings_simulator_dropdown,
    settings_callsign_label,
    settings_callsign_entry,
    settings_aircraft_label,
    settings_aircraft_dropdown,
    settings_version_label,
    settings_status_label,
    settings_update_button,
    settings_update_status_label,
    settings_window_mode_label,
    settings_window_mode_dropdown
]

register_ui_element(settings_button, pygame.Rect((1868, 8), (42, 30)))
register_ui_element(settings_panel, pygame.Rect((1510, 48), (400, 468)))
register_ui_element(settings_title, pygame.Rect((1524, 56), (260, 24)))
register_ui_element(settings_close_button, pygame.Rect((1846, 56), (50, 24)))
register_ui_element(settings_resolution_label, pygame.Rect((1524, 92), (110, 24)))
register_ui_element(settings_resolution_dropdown, pygame.Rect((1640, 90), (236, 28)))
register_ui_element(settings_sound_label, pygame.Rect((1524, 130), (110, 24)))
register_ui_element(settings_sound_dropdown, pygame.Rect((1640, 128), (120, 28)))
register_ui_element(settings_simulator_label, pygame.Rect((1524, 168), (110, 24)))
register_ui_element(settings_simulator_dropdown, pygame.Rect((1640, 166), (120, 28)))
register_ui_element(settings_callsign_label, pygame.Rect((1524, 206), (110, 24)))
register_ui_element(settings_callsign_entry, pygame.Rect((1640, 204), (120, 28)))
register_ui_element(settings_aircraft_label, pygame.Rect((1524, 244), (110, 24)))
register_ui_element(settings_aircraft_dropdown, pygame.Rect((1640, 242), (120, 28)))
register_ui_element(settings_version_label, pygame.Rect((1770, 204), (126, 28)))
register_ui_element(settings_status_label, pygame.Rect((1770, 242), (126, 28)))
register_ui_element(settings_window_mode_label, pygame.Rect((1524, 282), (110, 24)))
register_ui_element(settings_window_mode_dropdown, pygame.Rect((1640, 280), (236, 28)))
register_ui_element(settings_update_button, pygame.Rect((1524, 320), (116, 28)))
register_ui_element(settings_update_status_label, pygame.Rect((1650, 320), (246, 28)))

update_popup_visible = False
update_popup_release = None
update_check_started = False
update_check_completed = False
update_check_result = None
update_check_error = None
update_check_popup_shown = False
update_check_start_time = time.time() + 2.5
update_check_lock = Lock()

update_popup_panel = pygame_gui.elements.UIPanel(
    relative_rect=scale_rect(pygame.Rect((660, 390), (600, 250)), screen),
    manager=manager
)
update_popup_title = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((690, 414), (540, 34)), screen),
    text="UPDATE AVAILABLE",
    manager=manager
)
update_popup_message = pygame_gui.elements.UILabel(
    relative_rect=scale_rect(pygame.Rect((700, 470), (520, 72)), screen),
    text="A newer vASW version is available.",
    manager=manager
)
update_popup_update_button = pygame_gui.elements.UIButton(
    relative_rect=scale_rect(pygame.Rect((790, 568), (150, 34)), screen),
    text="UPDATE",
    manager=manager
)
update_popup_later_button = pygame_gui.elements.UIButton(
    relative_rect=scale_rect(pygame.Rect((980, 568), (150, 34)), screen),
    text="LATER",
    manager=manager
)
update_popup_elements = [
    update_popup_panel,
    update_popup_title,
    update_popup_message,
    update_popup_update_button,
    update_popup_later_button
]

register_ui_element(update_popup_panel, pygame.Rect((660, 390), (600, 250)))
register_ui_element(update_popup_title, pygame.Rect((690, 414), (540, 34)))
register_ui_element(update_popup_message, pygame.Rect((700, 470), (520, 72)))
register_ui_element(update_popup_update_button, pygame.Rect((790, 568), (150, 34)))
register_ui_element(update_popup_later_button, pygame.Rect((980, 568), (150, 34)))

for element in update_popup_elements:
    element.hide()



duplicate_contact_popup_visible = False
duplicate_contact_popup_panel = pygame_gui.elements.UIPanel(
    relative_rect=pygame.Rect((690, 420), (540, 190)),
    manager=manager
)
duplicate_contact_popup_title = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((20, 18), (500, 30)),
    text="Duplicate contact name",
    manager=manager,
    container=duplicate_contact_popup_panel
)
duplicate_contact_popup_message = pygame_gui.elements.UITextBox(
    relative_rect=pygame.Rect((24, 58), (492, 64)),
    html_text="A contact with this name already exists. Override it?",
    manager=manager,
    container=duplicate_contact_popup_panel
)
duplicate_contact_override_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((118, 136), (130, 34)),
    text="OVERRIDE",
    manager=manager,
    container=duplicate_contact_popup_panel
)
duplicate_contact_cancel_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((292, 136), (130, 34)),
    text="CANCEL",
    manager=manager,
    container=duplicate_contact_popup_panel
)
duplicate_contact_popup_elements = [
    duplicate_contact_popup_panel,
    duplicate_contact_popup_title,
    duplicate_contact_popup_message,
    duplicate_contact_override_button,
    duplicate_contact_cancel_button
]
register_ui_element(duplicate_contact_popup_panel, pygame.Rect((690, 420), (540, 190)))
for element in duplicate_contact_popup_elements:
    element.hide()

def parse_version_tag(tag):
    nums = [int(part) for part in re.findall(r"\d+", str(tag or ""))[:3]]
    while len(nums) < 3:
        nums.append(0)
    return tuple(nums)


def latest_release_metadata():
    request = urllib.request.Request(
        GITHUB_RELEASE_API,
        headers={
            "Accept": "application/vnd.github+json",
            "User-Agent": f"vASW/{APP_VERSION}"
        }
    )
    with urllib.request.urlopen(request, timeout=20, context=https_context()) as response:
        return json.loads(response.read().decode("utf-8"))


def set_update_popup_visible(visible, release=None):
    global update_popup_visible, update_popup_release
    update_popup_visible = bool(visible)
    update_popup_release = release if visible else None
    if release:
        latest_tag = str(release.get("tag_name", "new version"))
        update_popup_message.set_text(f"{latest_tag} is available. Current version is v{APP_VERSION}.")
    for element in update_popup_elements:
        if update_popup_visible:
            element.show()
        else:
            element.hide()


def run_update_check_worker():
    global update_check_completed, update_check_result, update_check_error
    try:
        release = latest_release_metadata()
        latest_tag = str(release.get("tag_name", ""))
        if parse_version_tag(latest_tag) > parse_version_tag(APP_VERSION):
            result = release
        else:
            result = None
        with update_check_lock:
            update_check_result = result
            update_check_error = None
            update_check_completed = True
    except Exception as exc:
        with update_check_lock:
            update_check_result = None
            update_check_error = str(exc)
            update_check_completed = True
        print(f"Update check failed: {exc}")


def start_background_update_check():
    global update_check_started
    with update_check_lock:
        if update_check_started:
            return
        update_check_started = True
    Thread(target=run_update_check_worker, daemon=True).start()


def maybe_show_update_popup():
    global update_check_popup_shown
    with update_check_lock:
        release = update_check_result if update_check_completed else None
        already_shown = update_check_popup_shown
        if release is not None and not already_shown:
            update_check_popup_shown = True
    if release is not None and not already_shown:
        latest_tag = str(release.get("tag_name", "new"))
        settings_update_status_label.set_text(f"Update {latest_tag} available")
        set_update_popup_visible(True, release)


def select_release_asset(release):
    assets = release.get("assets", []) or []
    zip_assets = [asset for asset in assets if str(asset.get("name", "")).lower().endswith(".zip")]
    for asset in zip_assets:
        name = str(asset.get("name", "")).lower()
        if any(keyword.lower() in name for keyword in UPDATE_ASSET_KEYWORDS):
            return asset
    return zip_assets[0] if zip_assets else None


def find_extracted_app_dir(root_dir):
    direct = os.path.join(root_dir, "vASW.exe")
    if os.path.exists(direct):
        return root_dir
    for current_root, _, files in os.walk(root_dir):
        if "vASW.exe" in files:
            return current_root
    return None


def keep_player_config(source_dir, app_dir):
    """Leave the player's config.json alone: drop the release's copy before the files are copied over."""
    new_config = os.path.join(source_dir, "config.json")
    if os.path.isfile(os.path.join(app_dir, "config.json")) and os.path.isfile(new_config):
        os.remove(new_config)


def write_update_batch(source_dir, app_dir, temp_dir):
    """The script that copies the new files once this program has closed, and starts it again."""
    script_path = os.path.join(temp_dir, "apply_vasw_update.bat")
    source, app = (path.replace("%", "%%") for path in (source_dir, app_dir))
    pid = os.getpid()
    lines = [
        "@echo off",
        "chcp 65001 >nul",
        "setlocal",
        "echo Updating vASW. Please wait...",
        "set tries=0",
        ":wait",
        f'tasklist /FI "PID eq {pid}" 2>nul | find "{pid}" >nul',
        "if errorlevel 1 goto copy",
        "set /a tries+=1",
        f"if %tries% geq 20 taskkill /F /PID {pid} >nul 2>nul",
        "ping -n 2 127.0.0.1 >nul",
        "if %tries% lss 25 goto wait",
        ":copy",
        "ping -n 2 127.0.0.1 >nul",
        f'xcopy "{source}\\*" "{app}\\" /E /I /Y >nul',
        "if not errorlevel 1 goto start",
        "echo.",
        "echo The update could not be copied into the vASW folder:",
        f'echo "{app}"',
        "echo Close every vASW window, then copy the files from here by hand:",
        f'echo "{source}"',
        "pause",
        ":start",
        f'start "" /D "{app}" "{app}\\vASW.exe"',
        "endlocal"
    ]
    with open(script_path, "w", encoding="utf-8", newline="\r\n") as script_file:
        script_file.write("\n".join(lines) + "\n")
    return script_path


class UpdateStopped(Exception):
    """The update can't go on; the text is for the player."""


update_job = None  # {"text", "ready", "failed", "cancel"} while an update is being fetched


def download_release_asset(asset, zip_path, job):
    request = urllib.request.Request(
        asset["browser_download_url"],
        headers={"User-Agent": f"vASW/{APP_VERSION}"}
    )
    total = int(asset.get("size") or 0)
    done = 0
    with urllib.request.urlopen(request, timeout=60, context=https_context()) as response, open(zip_path, "wb") as out_file:
        while not job["cancel"]:
            chunk = response.read(1024 * 256)
            if not chunk:
                break
            out_file.write(chunk)
            done += len(chunk)
            size = f"{done / 1e6:.0f} of {total / 1e6:.0f} MB ({min(100, done * 100 // total)}%)" if total else f"{done / 1e6:.0f} MB"
            job["text"] = f"Downloading {size}"
    if total and done != total and not job["cancel"]:
        raise UpdateStopped("The download was cut short. Press UPDATE to try again.")


def run_update_job(job):
    """Fetch and unpack the new version, away from the main loop so the window keeps working."""
    try:
        release = latest_release_metadata()
        latest_tag = str(release.get("tag_name", ""))
        if parse_version_tag(latest_tag) <= parse_version_tag(APP_VERSION):
            raise UpdateStopped(f"You already have the newest version, v{APP_VERSION}.")
        asset = select_release_asset(release)
        if asset is None:
            raise UpdateStopped(f"{latest_tag} is still being built. Try again in 5 minutes.")
        if not getattr(sys, "frozen", False):
            raise UpdateStopped(f"Running from source: use git pull to get {latest_tag}.")
        temp_dir = tempfile.mkdtemp(prefix="vasw_update_")
        zip_path = os.path.join(temp_dir, "vASW-update.zip")
        download_release_asset(asset, zip_path, job)
        if job["cancel"]:
            shutil.rmtree(temp_dir, ignore_errors=True)
            return
        job["text"] = "Unpacking..."
        extract_dir = os.path.join(temp_dir, "extracted")
        with zipfile.ZipFile(zip_path, "r") as zip_file:
            zip_file.extractall(extract_dir)
        source_dir = find_extracted_app_dir(extract_dir)
        if source_dir is None:
            raise UpdateStopped("The download has no vASW.exe in it.")
        app_dir = os.path.dirname(sys.executable)
        keep_player_config(source_dir, app_dir)
        job["ready"] = write_update_batch(source_dir, app_dir, temp_dir)
    except UpdateStopped as exc:
        job["text"], job["failed"] = str(exc), True
    except Exception as exc:
        print(f"Update failed: {exc}")
        job["text"], job["failed"] = f"Update failed: {str(exc)[:60]}", True


def check_and_install_update():
    """UPDATE: start fetching the newest version, unless that is already going on."""
    global update_job
    if update_job is not None and not update_job["failed"]:
        return
    update_job = {"text": "Checking...", "ready": None, "failed": False, "cancel": False, "shown": None}
    Thread(target=run_update_job, args=(update_job,), daemon=True).start()


def cancel_update():
    global update_job
    if update_job is not None:
        update_job["cancel"] = True
        settings_update_status_label.set_text("Update cancelled" if not update_job["failed"] else "Update not installed")
        update_job = None


def show_update_progress():
    """Main loop: show how the update is going, and restart when it is ready."""
    job = update_job
    if job is None:
        return
    text = "Restarting..." if job["ready"] else job["text"]
    if text != job["shown"]:
        job["shown"] = text
        settings_update_status_label.set_text(text)
        update_popup_message.set_text(text)
    if job["ready"]:
        subprocess.Popen(["cmd", "/c", "start", "", job["ready"]], shell=False)
        stop_listen_audio()
        pygame.quit()
        sys.exit(0)


def set_settings_panel_visible(visible):
    global settings_panel_visible
    settings_panel_visible = bool(visible)
    for element in settings_elements:
        if settings_panel_visible:
            element.show()
        else:
            element.hide()


def sync_settings_fields():
    settings_simulator_dropdown.selected_option = "X-Plane" if xplane == 1 else "MSFS"
    settings_window_mode_dropdown.selected_option = settings_window_mode
    settings_callsign_entry.set_text(MULTIPLAYER_CALLSIGN)
    settings_version_label.set_text(f"v{APP_VERSION}")
    settings_status_label.set_text(f"{MULTIPLAYER_CALLSIGN} {multiplayer_platform_label()}")


def apply_sound_level(option):
    global master_sound_level
    try:
        master_sound_level = max(0.0, min(1.0, float(str(option).replace("%", "")) / 100.0))
    except ValueError:
        master_sound_level = 1.0
    if "launch_sound" in globals() and launch_sound is not None:
        launch_sound.set_volume(master_sound_level)


def apply_resolution_option(option):
    global screen_width, screen_height, screen, windowed_screen_size
    width, height = SETTINGS_RESOLUTION_SIZES.get(str(option), (screen_width, screen_height))
    windowed_screen_size = (width, height)
    screen_width, screen_height = width, height
    flags = pygame.FULLSCREEN if settings_window_mode == "Fullscreen" else pygame.RESIZABLE
    screen = pygame.display.set_mode((screen_width, screen_height), flags)
    pygame.display.set_caption("vASW")
    update_display_viewport()
    # The GUI is rendered onto internal_surface at 1920x1080, then scaled as
    # one image with the rest of the application. Keeping this resolution
    # fixed preserves every parent/child layout relationship.
    radar_terrain_cache["key"] = None


def apply_window_mode(option):
    """Switch display mode while preserving the user's windowed resolution."""
    global settings_window_mode, screen_width, screen_height, screen, windowed_screen_size
    settings_window_mode = "Fullscreen" if str(option) == "Fullscreen" else "Windowed"
    if settings_window_mode == "Fullscreen":
        windowed_screen_size = (screen_width, screen_height)
        desktop = pygame.display.Info()
        screen_width, screen_height = desktop.current_w, desktop.current_h
        screen = pygame.display.set_mode((screen_width, screen_height), pygame.FULLSCREEN)
    else:
        screen_width, screen_height = windowed_screen_size
        screen = pygame.display.set_mode((screen_width, screen_height), pygame.RESIZABLE)
    pygame.display.set_caption("vASW")
    update_display_viewport()
    radar_terrain_cache["key"] = None


def set_simulator_mode(mode):
    global xplane, lat, long, alt, sm, aq
    if mode == "MSFS":
        if xplane == 1:
            xplane = 0
            lat = None
            long = None
            alt = None
            simulator_button.set_text("MSFS")
            try:
                sm = SimConnect()
                aq = AircraftRequests(sm, _time=2000)
            except ConnectionError:
                sm = None
                aq = None
                print("Flight Simulator not detected")
            clear_xplane_ship_export()
    else:
        if xplane == 0:
            xplane = 1
            simulator_button.set_text("X-Plane")
            remove_all_injected_ships()
    settings_simulator_dropdown.selected_option = "X-Plane" if xplane == 1 else "MSFS"
    sync_ship_inject_button_style()


set_settings_panel_visible(False)
settings_button.hide()

# ---------------------------------------------------------------------------
# Menu/config state
# ---------------------------------------------------------------------------
json_path = r"aircraft_position.json"
last_xplane_read_time = 0
xplane_read_interval = 0.1
last_xplane_data = None

# Global list to hold all rows
contact_define_row_array = []


def reflow_contact_define_rows():
    x = 5
    for row in contact_define_row_array:
        row.row_panel.set_relative_position((x, 10))
        x = row.row_panel.rect.right + 10
    update_contact_define_scroll_area()


def ensure_contact_define_row_exists():
    if not contact_define_row_array:
        row = ContactDefineRow(10, manager, contact_define_container)
        contact_define_row_array.append(row)
        update_contact_define_scroll_area()


def row_contact_name(row):
    try:
        row.update_from_textboxes()
    except Exception:
        pass
    return str(getattr(row, "name_entered", "") or row.contact_name_textbox.get_text() or "").strip()


def delete_contact_define_row(row, delete_live=True):
    if row not in contact_define_row_array:
        return False
    contact_name = row_contact_name(row)
    if delete_live and contact_name:
        for contact in list(contacts):
            if str(getattr(contact, "name", "")) == contact_name:
                delete_contact(contact, delete_rows=False)
        parked_local_ships[:] = [ship for ship in parked_local_ships if str(getattr(ship, "name", "")) != contact_name]
    row.row_panel.kill()
    contact_define_row_array.remove(row)
    ensure_contact_define_row_exists()
    reflow_contact_define_rows()
    return True


def delete_matching_contact_rows(contact):
    contact_name = str(getattr(contact, "name", "") or "").strip()
    if not contact_name:
        return 0
    removed = 0
    for row in list(contact_define_row_array):
        if row_contact_name(row) == contact_name:
            row.row_panel.kill()
            contact_define_row_array.remove(row)
            removed += 1
    ensure_contact_define_row_exists()
    reflow_contact_define_rows()
    return removed


def hide_contact_context_controls():
    contact_context_panel.hide()
    torpedo_designate_button.hide()
    contact_lines_button.hide()
    hide_ship_command_controls()
    contact_delete_button.hide()
    contact_context_close_button.hide()
    contact_type_dropdown.hide()
    contact_class_dropdown.hide()
    contact_status_dropdown.hide()
    contact_country_dropdown.hide()


def delete_contact(contact, delete_rows=True):
    global selected_contact, torpedo_designated_contact, multiplayer_last_state_broadcast
    if contact is None:
        return False
    track_number = getattr(contact, "track_number", None)
    if track_number is not None:
        remove_injected_ship(track_number)
    if torpedo_designated_contact is contact:
        torpedo_designated_contact = None
    for torpedo in torp_array:
        if getattr(torpedo, "target", None) is contact:
            torpedo.target = None
    if contact in contacts:
        contacts.remove(contact)
    if delete_rows:
        delete_matching_contact_rows(contact)
    if selected_contact is contact:
        selected_contact = None
        hide_contact_context_controls()
    multiplayer_last_state_broadcast = 0.0
    if not contact_is_secret(contact):
        print(f"Deleted contact {getattr(contact, 'name', 'Contact')} track {track_number if track_number is not None else '?'}")
    return True



def contact_by_name(name):
    wanted = str(name or "").strip()
    if not wanted:
        return None
    for contact in contacts:
        if str(getattr(contact, "name", "") or "").strip() == wanted:
            return contact
    return None


def set_duplicate_contact_popup_visible(visible, row=None, name=""):
    global duplicate_contact_popup_visible, duplicate_contact_pending_row
    duplicate_contact_popup_visible = bool(visible)
    duplicate_contact_pending_row = row if visible else None
    if visible:
        duplicate_contact_popup_message.set_text(f"Contact {name} already exists. Override it?")
        for layer_offset, element in enumerate(duplicate_contact_popup_elements):
            change_layer = getattr(element, "change_layer", None)
            if change_layer is not None:
                try:
                    change_layer(1000 + layer_offset)
                except Exception:
                    pass
        focus = getattr(duplicate_contact_popup_panel, "focus", None)
        if focus is not None:
            try:
                focus()
            except Exception:
                pass
    for element in duplicate_contact_popup_elements:
        if duplicate_contact_popup_visible:
            element.show()
        else:
            element.hide()


def define_contact_from_row(row, override_duplicate=False, prompt_duplicate=True):
    problems = row.check_fields()
    if problems:
        notify("Contact not added. Fix: " + ", ".join(problems), "warn")
        return False
    try:
        row.update_from_textboxes()
    except Exception:
        pass
    row.apply_blank_defaults()
    if not (row.name_entered and row.lat_entered is not None and row.long_entered is not None
            and row.range_entered is not None and row.internal_type_entered and row.internal_class_entered
            and row.speed_entered is not None and row.depth_entered is not None and row.bearing_entered is not None):
        notify("Contact not added: the card is incomplete.", "warn")
        return False
    if row.internal_type_entered == "Sub-surface" and website_subs_active():
        notify("Submarines come from the website. Add them there, or switch Ship Source to LOCAL.", "warn")
        return False
    if row.internal_type_entered == "Surface-Ship" and website_ship_source_active():
        notify("Ship source is WEBSITE: add surface ships on the modvirtual.net map, or switch Ship Source to LOCAL.", "warn")
        return False

    existing_contact = contact_by_name(row.name_entered)
    if existing_contact is not None and not override_duplicate:
        if prompt_duplicate:
            set_duplicate_contact_popup_visible(True, row, row.name_entered)
        return False
    if existing_contact is not None and override_duplicate:
        delete_contact(existing_contact)

    spawn_lat, spawn_lon = random_point_within_range_nm(row.lat_entered, row.long_entered, row.range_entered)
    new_contact = Contact(
        name=row.name_entered,
        tones=[],
        contact_lat=spawn_lat,
        contact_long=spawn_lon,
        speed=row.speed_entered,
        depth=row.depth_entered,
        bearing=row.bearing_entered
    )
    resolved_internal_class = (
        resolve_submarine_class_selection(row.internal_class_entered)
        if row.internal_type_entered == "Sub-surface" else row.internal_class_entered
    )
    new_contact.internal_type = row.internal_type_entered
    new_contact.internal_class = resolved_internal_class
    new_contact.broadcasting = row.broadcasting_entered
    new_contact.team = row.team_entered
    new_contact.shadow_target_name = row.shadow_target_textbox.get_text().strip()
    new_contact.shadow_distance_nm = 5.0
    new_contact.model_library = row.selected_model_library
    if row.selected_model != "Auto":
        new_contact.gaist_model_title = row.selected_model

    acoustic_class = resolved_internal_class if row.internal_type_entered == "Sub-surface" else ""
    contact_class = sub_classes.get(acoustic_class)
    if contact_class is None and row.internal_type_entered == "Sub-surface":
        contact_class = AkulaSubmarine  # "Unknown" and the like still make noise; same choice as when loading
    if contact_class is not None:
        sub_instance = contact_class(
            name=new_contact.name,
            contact_lat=new_contact.contact_lat,
            contact_long=new_contact.contact_long,
            speed=new_contact.speed,
            depth=new_contact.depth,
            bearing=new_contact.bearing
        )
        new_contact.tones = sub_instance.tones
        new_contact.cav_speed = sub_instance.cav_speed
    elif row.internal_type_entered == "Surface-Ship":
        if row.internal_class_entered == "Civilian":
            new_contact.classification_type = "Surface-Ship"
            new_contact.classification_class = "Civilian"
            new_contact.identity_status = "N"
            new_contact.operator_classified = True
        else:
            reset_contact_classification(new_contact)
        new_contact.detected = row.internal_class_entered == "Civilian"
        gaist_model_title_for_contact(new_contact)
        apply_surface_ship_acoustic_profile(new_contact)
    elif row.internal_type_entered == "Biological":
        if row.internal_class_entered == "Whale":
            new_contact.tones = whale_acoustic_profile()
            new_contact.acoustic_profile = "Whale"
        new_contact.classification_type = "Biological"
        new_contact.classification_class = row.internal_class_entered
        new_contact.identity_status = "N"
        new_contact.operator_classified = True
        new_contact.detected = False

    row.route_text_entered = row.route_textbox.get_text().strip()
    row.shadow_target_entered = row.shadow_target_textbox.get_text().strip()
    new_contact.shadow_target_name = row.shadow_target_entered
    new_contact.shadow_distance_nm = 5.0
    apply_player_team_identity(new_contact)
    if row.is_route_enabled() and row.route_text_entered:
        assign_ship_route_from_text(new_contact, row.route_text_entered)

    contacts.append(new_contact)
    row.defined_contact_track = getattr(new_contact, "track_number", None)
    if multiplayer_role == "JOIN" and multiplayer_contact_password_ok():
        send_multiplayer_contact_contribution()
    update_all_contact_shadow_following()
    print(
        f"Added contact: {new_contact.name}, Track #{new_contact.track_number}, "
        f"Tones: {len(new_contact.tones)}, spawned {haversine(row.lat_entered, row.long_entered, spawn_lat, spawn_lon):.2f} NM from requested point"
    )
    notify(f"Added {new_contact.name} · track {new_contact.track_number:04d} · {row.internal_class_entered}", "ok",
           replaces="Contact not added")
    last_row = contact_define_row_array[-1]
    new_x = last_row.row_panel.rect.right + 10
    new_row = ContactDefineRow(y=0, manager=manager, container=contact_define_container)
    new_row.row_panel.set_relative_position((new_x, 10))
    contact_define_row_array.append(new_row)
    update_contact_define_scroll_area()
    return True


def first_duplicate_contact_row():
    for row in contact_define_row_array:
        try:
            row.update_from_textboxes()
        except Exception:
            pass
        name = str(getattr(row, "name_entered", "") or "").strip()
        if not name:
            continue
        existing_contact = contact_by_name(name)
        if existing_contact is None:
            continue
        row_track = getattr(row, "defined_contact_track", None)
        if row_track is not None and int(getattr(existing_contact, "track_number", -1) or -1) == int(row_track):
            continue
        return row, name
    return None, ""


MENU_BG = (7, 8, 14)
MENU_PANEL_BG = (12, 14, 24)
MENU_PANEL_BORDER = (34, 40, 62)
MENU_TITLE_TEXT = (236, 239, 244)
MENU_MUTED_TEXT = (138, 147, 168)
MENU_ACCENT = (136, 192, 208)
MENU_OK = (153, 201, 121)
MENU_WARN = (225, 170, 90)


@functools.lru_cache(maxsize=16)
def menu_font(size, bold=False):
    """The same Noto Sans the pygame_gui widgets use, so drawn text matches them."""
    name = "NotoSans-Bold.ttf" if bold else "NotoSans-Regular.ttf"
    try:
        return pygame.font.Font(os.path.join(os.path.dirname(pygame_gui.__file__), "data", name), size)
    except (OSError, FileNotFoundError, pygame.error):
        return cached_sys_font("segoeui,arial", size, bold)


def draw_menu_panel(surface, rect, title, subtitle=""):
    pygame.draw.rect(surface, MENU_PANEL_BG, rect, border_radius=6)
    pygame.draw.rect(surface, MENU_PANEL_BORDER, rect, width=1, border_radius=6)
    surface.blit(menu_font(15, bold=True).render(title, True, MENU_TITLE_TEXT), (rect.x + 24, rect.y + 14))
    if subtitle:
        surface.blit(menu_font(12).render(subtitle, True, MENU_MUTED_TEXT), (rect.x + 24, rect.y + 36))


def website_ship_feed_status():
    """(text, colour) for the Traffic panel's ship-source line."""
    if multiplayer_role == "JOIN":
        return "Ships come from the multiplayer host", MENU_MUTED_TEXT
    if not website_ships_settings()["enabled"]:
        return "Using your own ships: contact cards and civilian traffic", MENU_MUTED_TEXT
    if website_ships_feed_live():
        count = sum(1 for contact in contacts if getattr(contact, "source", "") == "Website")
        return f"LIVE · {count} ship{'s' if count != 1 else ''} from modvirtual.net", MENU_OK
    if website_ships_last_error:
        return f"Can't load website ships: {website_ships_last_error}", MENU_WARN
    return "Connecting to modvirtual.net...", MENU_MUTED_TEXT


ship_source_buttons_state = None


def sync_ship_source_controls():
    """Highlight the selected Ship Source and grey out what it locks."""
    global ship_source_buttons_state
    website = bool(website_ships_settings()["enabled"])
    joined = multiplayer_role == "JOIN"
    state = (website, joined)
    if state == ship_source_buttons_state:
        return
    ship_source_buttons_state = state
    selected = pygame_gui.core.ObjectID(object_id="#segment_on", class_id="@menu_button")
    ship_source_website_button.change_object_id(selected if website else MENU_BUTTON_ID)
    ship_source_local_button.change_object_id(MENU_BUTTON_ID if website else selected)
    for button in (ship_source_website_button, ship_source_local_button):
        button.disable() if joined else button.enable()
    locked = website and not joined
    for element in (civilian_traffic_button, civilian_lat_entry, civilian_lon_entry):
        element.disable() if locked else element.enable()


def draw_menu_chrome(surface):
    # Header
    surface.blit(menu_font(28, bold=True).render("vASW", True, MENU_TITLE_TEXT), (MENU_MARGIN, 8))
    surface.blit(
        menu_font(13).render(f"Anti-submarine warfare trainer  ·  v{APP_VERSION}", True, MENU_MUTED_TEXT),
        (MENU_MARGIN + 2, 46)
    )
    pygame.draw.line(surface, MENU_PANEL_BORDER, (MENU_MARGIN, MENU_HEADER_H), (canvas_width - MENU_MARGIN, MENU_HEADER_H))

    # Contacts heading and hint
    contacts_y = MENU_CONTACTS_RECT.y - 30
    surface.blit(menu_font(15, bold=True).render("CONTACTS", True, MENU_TITLE_TEXT), (MENU_MARGIN, contacts_y))
    surface.blit(
        menu_font(12).render(
            "Fill in a card and press + ADD to create the contact. Scroll the cards to see more.",
            True, MENU_MUTED_TEXT
        ),
        (MENU_MARGIN + 100, contacts_y + 3)
    )

    draw_menu_panel(surface, MENU_SCENARIO_RECT, "SCENARIO", "Save or load the contacts above")
    draw_menu_panel(surface, MENU_TRAFFIC_RECT, "TRAFFIC")
    draw_menu_panel(surface, MENU_MULTIPLAYER_RECT, "MULTIPLAYER", "Leave on OFF to play alone")

    # Ship-source status sits where the Traffic panel's subtitle would be.
    feed_text, feed_colour = website_ship_feed_status()
    feed_x, feed_y = MENU_TRAFFIC_RECT.x + 24, MENU_TRAFFIC_RECT.y + 36
    feed_font = menu_font(12)
    feed_line = (wrap_notify_text(feed_text, feed_font, MENU_TRAFFIC_RECT.width - 64) or [""])[0]
    pygame.draw.circle(surface, feed_colour, (feed_x + 4, feed_y + 9), 4)
    surface.blit(feed_font.render(feed_line, True, feed_colour), (feed_x + 14, feed_y))
    sync_ship_source_controls()


# ---------------------------------------------------------------------------
# On-screen messages
# ---------------------------------------------------------------------------
# Short messages in the top-right corner, in the menu and in game, for results
# the player needs to see (a contact refused, a save done, the ship feed lost).
# Everything is also printed to the console as before.
NOTIFY_SECONDS = {"info": 4.0, "ok": 4.0, "warn": 7.0, "error": 9.0}
NOTIFY_COLOURS = {
    "info": (MENU_ACCENT, (16, 24, 34)),
    "ok": (MENU_OK, (16, 30, 20)),
    "warn": (MENU_WARN, (36, 26, 12)),
    "error": ((225, 110, 110), (40, 14, 16)),
}
NOTIFY_MAX = 4
NOTIFY_WIDTH = 520
notifications = []


def notify(text, level="info", replaces=None):
    """Show a message. `replaces` drops older messages starting with that text."""
    text = str(text)
    print(text)
    now = time.time()
    # Repeating the same message refreshes it instead of stacking copies.
    notifications[:] = [
        item for item in notifications
        if item["text"] != text and not (replaces and item["text"].startswith(replaces))
    ]
    notifications.append({"text": text, "level": level, "until": now + NOTIFY_SECONDS.get(level, 4.0)})
    del notifications[:-NOTIFY_MAX]


def wrap_notify_text(text, font, width):
    lines, line = [], ""
    for word in text.split():
        candidate = f"{line} {word}".strip()
        if line and font.size(candidate)[0] > width:
            lines.append(line)
            line = word
        else:
            line = candidate
    if line:
        lines.append(line)
    return lines[:3]


def draw_notifications(surface):
    now = time.time()
    notifications[:] = [item for item in notifications if item["until"] > now]
    if not notifications:
        return
    font = menu_font(14)
    x = canvas_width - MENU_MARGIN - NOTIFY_WIDTH
    y = MENU_HEADER_H + 12
    if possub_open:  # below its panel, not over the text box
        y = max(y, possub_panel_bottom + 8)
    for item in reversed(notifications):
        accent, background = NOTIFY_COLOURS.get(item["level"], NOTIFY_COLOURS["info"])
        lines = wrap_notify_text(item["text"], font, NOTIFY_WIDTH - 40)
        height = 20 + 20 * len(lines)
        alpha = int(255 * max(0.0, min(1.0, (item["until"] - now) / 0.4)))
        card = pygame.Surface((NOTIFY_WIDTH, height), pygame.SRCALPHA)
        pygame.draw.rect(card, (*background, 240), card.get_rect())
        pygame.draw.rect(card, (*accent, 255), card.get_rect(), width=1)
        pygame.draw.rect(card, (*accent, 255), pygame.Rect(0, 0, 4, height))
        for index, line in enumerate(lines):
            card.blit(font.render(line, True, MENU_TITLE_TEXT), (18, 10 + 20 * index))
        card.set_alpha(alpha)
        surface.blit(card, (x, y))
        y += height + 8


def draw_menu():
    # Fill menu background
    menu_surface.fill(MENU_BG)
    draw_menu_chrome(menu_surface)

    global contact_define_row_array
    refresh_control_contact_dropdown()
    update_multiplayer_platform_selector_visibility()

    # If no rows exist, create the first one
    if not contact_define_row_array:
        first_row = ContactDefineRow(10, manager, contact_define_container)
        contact_define_row_array.append(first_row)
        update_contact_define_scroll_area()


def refresh_crash_recovery_button():
    if os.path.isfile(CRASH_RECOVERY_FILE):
        crash_recovery_button.enable()
    else:
        crash_recovery_button.disable()


def draw_start_loading_progress(progress, status_text="Loading simulation"):
    pygame.event.pump()
    progress = max(0.0, min(1.0, float(progress or 0.0)))
    pygame.mouse.set_visible(progress >= 1.0)

    screen.fill((4, 8, 12))

    panel_width = min(max(360, int(screen_width * 0.42)), screen_width - 80)
    panel_height = 126
    panel_rect = pygame.Rect(0, 0, panel_width, panel_height)
    panel_rect.center = (screen_width // 2, screen_height // 2)
    pygame.draw.rect(screen, (12, 18, 24), panel_rect)
    pygame.draw.rect(screen, (70, 92, 110), panel_rect, width=1)

    title_font = scaled_sys_font(22, bold=True)
    label_font = scaled_sys_font(13)
    title_surface = title_font.render("LOADING SIMULATION", True, (232, 242, 245))
    status_surface = label_font.render(str(status_text), True, (170, 190, 198))
    screen.blit(title_surface, (panel_rect.x + 24, panel_rect.y + 20))
    screen.blit(status_surface, (panel_rect.x + 24, panel_rect.y + 50))

    bar_rect = pygame.Rect(panel_rect.x + 24, panel_rect.y + 82, panel_rect.w - 48, 16)
    fill_rect = bar_rect.copy()
    fill_rect.width = max(4, int(bar_rect.width * progress))
    pygame.draw.rect(screen, (34, 44, 52), bar_rect)
    pygame.draw.rect(screen, (92, 205, 132), fill_rect)
    pygame.draw.rect(screen, (95, 118, 130), bar_rect, width=1)

    pygame.display.update()


def set_menu_visible(visible):
    """Show or hide every pygame_gui element that belongs to the start menu."""
    for menu_label in menu_field_labels:
        if visible:
            menu_label.show()
        else:
            menu_label.hide()
    if visible:
        contact_panel.show()
        contact_define_container.show()
        start_button.show()
        save_button.show()
        load_button.show()
        simulator_button.show()
        civilian_traffic_button.show()
        whale_traffic_button.show()
        ship_source_website_button.show()
        ship_source_local_button.show()
        refresh_crash_recovery_button()
        crash_recovery_button.show()
        civilian_lat_label.show()
        civilian_lat_entry.show()
        civilian_lon_label.show()
        civilian_lon_entry.show()
        multiplayer_role_dropdown.show()
        multiplayer_callsign_entry.show()
        multiplayer_player_type_dropdown.show()
        multiplayer_team_dropdown.show()
        multiplayer_password_label.show()
        multiplayer_password_entry.show()
        refresh_control_contact_dropdown()
        update_multiplayer_platform_selector_visibility()
        multiplayer_status_label.show()
        settings_button.hide()
        set_settings_panel_visible(False)
        map_mode_button.hide()
        radar_mode_button.hide()
        radar_orientation_button.hide()
        radar_range_button.hide()
        ship_inject_button.hide()
        if "xbt_tab_button" in globals():
            xbt_tab_button.hide()
        if "xbt_panel_close_button" in globals():
            xbt_panel_close_button.hide()
        if "xbt_raytrace_button" in globals():
            xbt_raytrace_button.hide()
        if "xbt_raytrace_clear_button" in globals():
            xbt_raytrace_clear_button.hide()
        if "xbt_panel_select_dropdown" in globals() and xbt_panel_select_dropdown is not None:
            xbt_panel_select_dropdown.hide()
        contact_context_panel.hide()
        if "nav_elements" in globals():
            for element in nav_elements:
                element.hide()
        if "torpedo_designate_button" in globals():
            torpedo_designate_button.hide()
        if "contact_context_close_button" in globals():
            contact_context_close_button.hide()
        if "contact_type_dropdown" in globals():
            contact_type_dropdown.hide()
        if "contact_class_dropdown" in globals():
            contact_class_dropdown.hide()
        if "contact_status_dropdown" in globals():
            contact_status_dropdown.hide()
        if "contact_country_dropdown" in globals():
            contact_country_dropdown.hide()
    else:
        close_model_browser()
        contact_panel.hide()
        contact_define_container.hide()
        start_button.hide()
        save_button.hide()
        load_button.hide()
        simulator_button.hide()
        civilian_traffic_button.hide()
        whale_traffic_button.hide()
        ship_source_website_button.hide()
        ship_source_local_button.hide()
        crash_recovery_button.hide()
        civilian_lat_label.hide()
        civilian_lat_entry.hide()
        civilian_lon_label.hide()
        civilian_lon_entry.hide()
        multiplayer_role_dropdown.hide()
        multiplayer_callsign_entry.hide()
        multiplayer_aircraft_dropdown.hide()
        multiplayer_player_type_dropdown.hide()
        multiplayer_team_dropdown.hide()
        multiplayer_password_label.hide()
        multiplayer_password_entry.hide()
        multiplayer_contact_dropdown.hide()
        multiplayer_status_label.hide()
        settings_button.show()
        map_mode_button.show()
        radar_mode_button.show()
        sync_display_mode_control_visibility()
        ship_inject_button.show()
        if "xbt_tab_button" in globals():
            xbt_tab_button.show()

    for row in contact_define_row_array:
        row.row_panel.show() if visible else row.row_panel.hide()


def start_game(progress_callback=None):
    global lat, long, alt, sub_x, sub_y, sm, aq, hdg

    if progress_callback is None:
        progress_callback = lambda _progress, _status: None

    submarine_latitude = 50
    submarine_longitude = 0

    progress_callback(0.46, "Positioning player")

    if player_is_ship_or_sub():
        controlled = selected_ownship_control_contact()
        if controlled is not None:
            lat = float(controlled.contact_lat)
            long = float(controlled.contact_long)
            hdg = float(getattr(controlled, "bearing", hdg) or hdg)
            alt = -float(getattr(controlled, "depth", 0.0) or 0.0) if player_is_submarine() else 0.0
        return

    if xplane == 1:
        progress_callback(0.62, "Reading aircraft position")
        json_path = r"aircraft_position.json"
        with open(json_path, "r") as f:
            data = json.load(f)

        lat = data["latitude"]
        long = data["longitude"]
        alt = data["altitude_ft"] 

    else:
        progress_callback(0.62, "Connecting to simulator")
        try:
            sm = SimConnect()
            aq = AircraftRequests(sm, _time=2000)
            sim_connected = True

        except ConnectionError:
            sm = None
            aq = None

            sim_connected = False

        if sm and aq is not None:
            lat = aq.get("PLANE_LATITUDE")
            long = aq.get("PLANE_LONGITUDE")
            alt = aq.get("INDICATED_ALTITUDE")
        else:
            lat = None
            long = None
            alt = None

    progress_callback(0.82, "Preparing traffic")
    ensure_random_whales()
    progress_callback(0.92, "Finalizing display")




# Function to count contacts within a radius
def contacts_within_radius(contacts, center_lat, center_lon, radius_nm):
    """
    contacts: list of Contact objects
    center_lat, center_lon: reference point in degrees
    radius_nm: radius in nautical miles
    """
    nearby = []
    for contact in contacts:
        dist = haversine(center_lat, center_lon, contact.latitude, contact.longitude)
        if dist <= radius_nm:
            nearby.append(contact)
    return nearby


active_sono_array = []
sono_array = []
xbt_array = []
xbt_profiles = {}
xbt_counter = 0
latest_xbt_profile = None

sonoDropped = False
# Somewhere sensible to draw from until the simulator gives the real position.
player_pos = pygame.Vector2(54.0, -5.0)
player_pos_known = False


sub_depth = submarine_depth 
global sonoArmed
sonoArmed = False 
detection_count = 0
indicated_angle_to_sub = 0
depth_uncorrected_range = 0
depth_corrected_range = 0
sub_speed = 0
target_coord = (random.randrange(100,500),random.randrange(100,400))
sub_speed_pixels_per_sec = sub_speed * 0.00277777777

# 1nm = 10px  
# 1kt = 1 nmi/hr = 10px/hr = 0.00277777777
# 
edge_margin = 50
target_reached_threshold = 50  # Pixels distance to consider target reached
last_capture_time = 0  # Track the last time saved a position
capture_interval = 1  # in seconds
biblically_accurate_prop_db_level = 0
duration = 60
selected_sonobuoy = 0
spec_width, spec_height = 480, 128



spectro_array = []
last_save_time = 0
submarine_code = None

# ---------------------------------------------------------------------------
# Coordinate helpers
# ---------------------------------------------------------------------------
# The map art is treated as a flat 8000x4000 world. These helpers convert
# between geographic coordinates and that map coordinate system.
lat_center, lon_center = 0, 0
scale = 50   # pixels per degree at zoom=1
zoom = 1.0
panning = False
last_mouse = (0, 0)




launch_sound = None
if not DEDICATED_HOST_MODE and pygame.mixer.get_init():
    try:
        launch_sound = pygame.mixer.Sound("assets/launch_sound.wav")
        launch_sound.set_volume(master_sound_level)
    except pygame.error as exc:
        print(f"[AUDIO] Launch sound disabled: {exc}")


def make_alert_sound(samples):
    """Build a playable sound, or None when there is no audio device."""
    if DEDICATED_HOST_MODE or not pygame.mixer.get_init():
        return None
    try:
        return pygame.sndarray.make_sound(audio_to_mixer(samples))
    except Exception as exc:
        print(f"[AUDIO] Alert sound unavailable: {exc}")
        return None


def audio_to_mixer(samples):
    """Mono -1..1 audio in the mixer's own 16-bit format."""
    data = (np.clip(samples, -1, 1) * 32767).astype(np.int16)
    channels = pygame.mixer.get_init()[2]
    return np.ascontiguousarray(np.repeat(data[:, None], channels, axis=1)) if channels > 1 else data


ALERT_RATE = (pygame.mixer.get_init() or (44100, -16, 2))[0]
hf_alert_sound = make_alert_sound(hf_audio.alert_tone(ALERT_RATE, ((880, 0.09), (0, 0.04), (1320, 0.09), (0, 0.04), (880, 0.09))))
buoy_alert_sound = make_alert_sound(hf_audio.fading_ping(ALERT_RATE, 640, 0.6))


def play_alert(sound):
    if sound is None or in_menu:
        return
    sound.set_volume(master_sound_level)
    sound.play()


# A buoy that loses a contact for less than this does not sound again for it.
BUOY_CONTACT_MEMORY_SECONDS = 60.0
BUOY_ALERT_GAP_SECONDS = 1.5
buoy_alert_last = 0.0


def alert_new_buoy_contacts(buoy):
    """Sound once when a buoy picks up a contact it was not already hearing."""
    global buoy_alert_last
    now = time.time()
    heard = buoy.__dict__.setdefault("heard_contacts", {})
    for detection in buoy.detections:
        if not detection.get("contact_like", True) or detection.get("contact") is None:
            continue
        key = getattr(detection["contact"], "track_number", id(detection["contact"]))
        new = now - heard.get(key, -1e12) > BUOY_CONTACT_MEMORY_SECONDS
        heard[key] = now
        if new and not in_menu and now - buoy_alert_last >= BUOY_ALERT_GAP_SECONDS:
            buoy_alert_last = now
            play_alert(buoy_alert_sound)
            kind = "Buoy" if any(buoy is item for item in sono_array) else "Dipping sonar"
            notify(f"{kind} {buoy.channel}: new contact, bearing {float(detection['bearing']) % 360:03.0f}", "info")


def play_launch_sound():
    if launch_sound is None:
        return
    try:
        launch_sound.play()
    except pygame.error as exc:
        print(f"[AUDIO] Launch sound failed: {exc}")

seabed_depth = 2600


max_bt_depth = 2600
temp_step = 130

depth_step = np.arange(0, max_bt_depth + temp_step, temp_step)  # 0, 20, 40, ..., 1000

temp_step = []
temp_profile = []


def pix_to_latlong(x,y):
    long_offset = (x / 8000) * 360
    lat_offset = (y / 4000) * 180

    long = long_offset - 180
    lat = 90 - lat_offset
    
    return (lat, long)


def append_fading_trail(obj, pos, max_points=90):
    if not hasattr(obj, "trail"):
        obj.trail = []

    point = pygame.Vector2(pos)
    if not obj.trail or obj.trail[-1].distance_to(point) > 0.2:
        obj.trail.append(point)
        obj.trail = obj.trail[-max_points:]


def draw_fading_trail(surface, points, translate_func, colour, width=2):
    if len(points) < 2:
        return

    point_count = len(points)
    for i in range(1, point_count):
        start = pygame.Vector2(translate_func(points[i - 1]))
        end = pygame.Vector2(translate_func(points[i]))
        if start.distance_to(end) > 250:
            continue

        alpha_scale = 0.25 + 0.75 * (i / point_count)
        faded_colour = (
            int(colour[0] * alpha_scale),
            int(colour[1] * alpha_scale),
            int(colour[2] * alpha_scale)
        )
        pygame.draw.line(
            surface,
            faded_colour,
            start,
            end,
            width
        )


def contact_display_colour(contact):
    status = getattr(contact, "identity_status", "P")
    return contact_identity_colours.get(status, contact_identity_colours["P"])


def draw_contact_direction_line(surface, center_pos, bearing_deg, rotation_deg=0, length=68, colour=(255, 90, 80), width=2):
    display_bearing = (float(bearing_deg) - rotation_deg) % 360
    start = pygame.Vector2(center_pos)
    end = pygame.Vector2(
        start.x + math.sin(math.radians(display_bearing)) * length,
        start.y - math.cos(math.radians(display_bearing)) * length
    )
    pygame.draw.line(surface, colour, start, end, width)


def map_overlay_symbol_scale(zoom=None):
    zoom = max(1.0, float(map_layer.zoom if zoom is None else zoom))
    return max(0.85, min(2.6, zoom ** 0.22))


def draw_map_contact_marker(surface, contact, screen_pos, zoom=1.0):
    contact_colour = contact_display_colour(contact)
    marker_pos = pygame.Vector2(screen_pos)
    marker_scale = map_overlay_symbol_scale(zoom)
    icon_size = int(24 * marker_scale)
    line_len = int(30 * marker_scale)
    line_width = 1
    draw_contact_direction_line(
        surface,
        marker_pos,
        getattr(contact, "bearing", 0),
        0,
        line_len,
        contact_colour,
        line_width
    )
    if torpedo_designated_contact is contact:
        pygame.draw.circle(surface, (255, 230, 90), marker_pos, int(18 * marker_scale), line_width)
        target_label = font.render("TGT", False, (255, 230, 90))
        surface.blit(target_label, (marker_pos.x + int(10 * marker_scale), marker_pos.y + int(8 * marker_scale)))
    return blit_contact_icon(surface, contact, marker_pos, icon_size)


splash_effects = []


def spawn_splash(world_pos):
    spray = []
    for index in range(10):
        angle = (index * 36) + random.uniform(-12, 12)
        length = random.uniform(12, 24)
        spray.append((angle, length))

    splash_effects.append({
        "pos": pygame.Vector2(world_pos),
        "start": time.time(),
        "duration": 0.9,
        "spray": spray
    })


def draw_splash_effects(surface):
    now = time.time()
    active_splashes = []

    for splash in splash_effects:
        age = now - splash["start"]
        duration = splash["duration"]
        if age >= duration:
            continue

        active_splashes.append(splash)
        progress = age / duration
        screen_pos = pygame.Vector2(map_layer.translate_point(splash["pos"]))
        alpha = max(0, int(220 * (1 - progress)))
        ring_colour = (210, 235, 255, alpha)
        spray_colour = (235, 245, 255, alpha)
        ring_radius = max(3, int((10 + 28 * progress) * map_layer.zoom))
        inner_radius = max(2, int((4 + 16 * progress) * map_layer.zoom))

        pygame.draw.circle(surface, ring_colour, screen_pos, ring_radius, 2)
        pygame.draw.circle(surface, ring_colour, screen_pos, inner_radius, 1)

        for angle, length in splash["spray"]:
            start_len = length * 0.2 * map_layer.zoom
            end_len = length * (0.4 + progress) * map_layer.zoom
            start = (
                screen_pos.x + math.cos(math.radians(angle)) * start_len,
                screen_pos.y + math.sin(math.radians(angle)) * start_len
            )
            end = (
                screen_pos.x + math.cos(math.radians(angle)) * end_len,
                screen_pos.y + math.sin(math.radians(angle)) * end_len
            )
            pygame.draw.line(surface, spray_colour, start, end, 1)

    splash_effects[:] = active_splashes


def iter_xbt_positions():
    seen = set()
    for profile in xbt_profiles.values():
        position = getattr(profile, "position", None)
        if position is not None:
            key = (round(float(position.x), 2), round(float(position.y), 2))
            if key not in seen:
                seen.add(key)
                yield pygame.Vector2(position.x, position.y), getattr(profile, "label", "XBT")

    for xbt_item in xbt_array:
        if hasattr(xbt_item, "x") and hasattr(xbt_item, "y"):
            position = pygame.Vector2(xbt_item.x, xbt_item.y)
        elif isinstance(xbt_item, (tuple, list)) and len(xbt_item) >= 2:
            position = pygame.Vector2(xbt_item[0], xbt_item[1])
        else:
            continue
        key = (round(float(position.x), 2), round(float(position.y), 2))
        if key not in seen:
            seen.add(key)
            yield position, "XBT"


def draw_xbt_map_icons(surface):
    for xbt_pos, label in iter_xbt_positions():
        screen_pos = map_layer.translate_point(xbt_pos)
        icon_rect = sonoB_surface.get_rect(center=screen_pos)
        surface.blit(sonoB_surface, icon_rect)
        label_surface = font.render(str(label), False, (0, 220, 235))
        surface.blit(label_surface, (screen_pos[0] + 9, screen_pos[1] - 10))


class Point:
    def __init__(self, x, y):
        self.x = x
        self.y = y

def latlong_to_pix(lat,long):
    if lat is not None:
        lat_offset = (lat * -1) + 90
        long_offset = long + 180
        converted_x = long_offset / 360 * 8000
        converted_y = lat_offset / 180 * 4000
        
        return (converted_x, converted_y)


def load_coastline_polylines(path=COASTLINE_FILE):
    """Load GeoJSON coastline geometry and cache bounds for quick radar drawing."""
    if not os.path.exists(path):
        return []

    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)

    polylines = []
    for feature in data.get("features", []):
        geometry = feature.get("geometry", {})
        geometry_type = geometry.get("type")
        coordinates = geometry.get("coordinates", [])

        if geometry_type == "LineString":
            lines = [coordinates]
        elif geometry_type == "MultiLineString":
            lines = coordinates
        else:
            continue

        for line in lines:
            points = []
            for coord in line:
                if len(coord) >= 2:
                    lon, lat = coord[0], coord[1]
                    points.append((float(lat), float(lon)))
            if len(points) >= 2:
                lats = [point[0] for point in points]
                lons = [point[1] for point in points]
                polylines.append({
                    "points": points,
                    "bounds": (min(lats), max(lats), min(lons), max(lons))
                })

    return polylines


def bounds_for_points(points):
    lats = [point[0] for point in points]
    lons = [point[1] for point in points]
    return (min(lats), max(lats), min(lons), max(lons))


def terrain_cell(value):
    return math.floor(value / TERRAIN_INDEX_CELL_DEG)


def build_terrain_index(geometries):
    index = {}

    for geometry in geometries:
        min_lat, max_lat, min_lon, max_lon = geometry["bounds"]
        min_lat_cell = terrain_cell(min_lat)
        max_lat_cell = terrain_cell(max_lat)
        min_lon_cell = terrain_cell(min_lon)
        max_lon_cell = terrain_cell(max_lon)

        for lat_cell in range(min_lat_cell, max_lat_cell + 1):
            for lon_cell in range(min_lon_cell, max_lon_cell + 1):
                index.setdefault((lat_cell, lon_cell), []).append(geometry)

    return index


def query_terrain_index(index, own_lat, own_lon, radar_range_nm):
    lat_margin = radar_range_nm / 60 + 0.25
    lon_scale = max(0.2, math.cos(math.radians(own_lat)))
    lon_margin = radar_range_nm / (60 * lon_scale) + 0.25

    min_lat_cell = terrain_cell(own_lat - lat_margin)
    max_lat_cell = terrain_cell(own_lat + lat_margin)
    min_lon_cell = terrain_cell(own_lon - lon_margin)
    max_lon_cell = terrain_cell(own_lon + lon_margin)

    candidates = []
    seen = set()
    for lat_cell in range(min_lat_cell, max_lat_cell + 1):
        for lon_cell in range(min_lon_cell, max_lon_cell + 1):
            for geometry in index.get((lat_cell, lon_cell), []):
                geometry_id = id(geometry)
                if geometry_id in seen:
                    continue

                seen.add(geometry_id)
                candidates.append(geometry)

    return candidates


def load_land_polygons(path=LAND_FILE):
    """Load land polygon exterior rings for filled terrain on the radar display."""
    if not os.path.exists(path):
        return []

    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)

    polygons = []
    for feature in data.get("features", []):
        geometry = feature.get("geometry", {})
        geometry_type = geometry.get("type")
        coordinates = geometry.get("coordinates", [])

        if geometry_type == "Polygon":
            polygon_rings = coordinates
        elif geometry_type == "MultiPolygon":
            polygon_rings = [ring for polygon in coordinates for ring in polygon]
        else:
            continue

        for ring in polygon_rings:
            points = []
            for coord in ring:
                if len(coord) >= 2:
                    lon, lat = coord[0], coord[1]
                    points.append((float(lat), float(lon)))
            if len(points) >= 3:
                polygons.append({
                    "points": points,
                    "bounds": bounds_for_points(points)
                })

    return polygons


def lon_to_raster_x(lon, width):
    return int((lon + 180) / 360 * width)


def lat_to_raster_y(lat, height):
    return int((90 - lat) / 180 * height)


def create_land_raster(polygons, size=LAND_RASTER_SIZE):
    if not polygons:
        return None

    width, height = size
    raster = pygame.Surface(size, pygame.SRCALPHA)
    land_fill = (32, 45, 105, 220)

    for polygon in polygons:
        raster_points = []
        last_point = None
        for lat, lon in polygon["points"]:
            point = (lon_to_raster_x(lon, width), lat_to_raster_y(lat, height))
            if point == last_point:
                continue
            raster_points.append(point)
            last_point = point

        if len(raster_points) >= 3:
            pygame.draw.polygon(raster, land_fill, raster_points)

    return raster


coastline_polylines = load_coastline_polylines()
land_polygons = load_land_polygons()
coastline_index = build_terrain_index(coastline_polylines)
land_index = build_terrain_index(land_polygons)
land_raster_surface = create_land_raster(land_polygons)


def point_in_polygon_latlon(lat_value, lon_value, polygon_points):
    inside = False
    count = len(polygon_points)
    if count < 3:
        return False
    j = count - 1
    for i in range(count):
        lat_i, lon_i = polygon_points[i]
        lat_j, lon_j = polygon_points[j]
        crosses = ((lat_i > lat_value) != (lat_j > lat_value))
        if crosses:
            lon_cross = (lon_j - lon_i) * (lat_value - lat_i) / ((lat_j - lat_i) or 1e-12) + lon_i
            if lon_value < lon_cross:
                inside = not inside
        j = i
    return inside


def point_is_land(lat_value, lon_value):
    for polygon in query_terrain_index(land_index, lat_value, lon_value, 1.0):
        min_lat, max_lat, min_lon, max_lon = polygon["bounds"]
        if not (min_lat <= lat_value <= max_lat and min_lon <= lon_value <= max_lon):
            continue
        if point_in_polygon_latlon(lat_value, lon_value, polygon["points"]):
            return True
    return False


def point_to_segment_distance_nm(lat_value, lon_value, start_point, end_point):
    ref_lat_rad = math.radians(lat_value)

    def to_xy(point):
        point_lat, point_lon = point
        return (
            (point_lon - lon_value) * 60.0 * max(0.05, math.cos(ref_lat_rad)),
            (point_lat - lat_value) * 60.0
        )

    ax, ay = to_xy(start_point)
    bx, by = to_xy(end_point)
    abx = bx - ax
    aby = by - ay
    denom = abx * abx + aby * aby
    if denom <= 1e-9:
        return math.hypot(ax, ay)
    t = max(0.0, min(1.0, -(ax * abx + ay * aby) / denom))
    closest_x = ax + abx * t
    closest_y = ay + aby * t
    return math.hypot(closest_x, closest_y)


def distance_to_nearest_coast_nm(lat_value, lon_value, search_nm=25.0):
    nearest = None
    for coastline in query_terrain_index(coastline_index, lat_value, lon_value, search_nm):
        points = coastline.get("points", [])
        for index in range(len(points) - 1):
            distance_nm = point_to_segment_distance_nm(lat_value, lon_value, points[index], points[index + 1])
            if nearest is None or distance_nm < nearest:
                nearest = distance_nm
    return nearest


def random_sea_point_near(origin_lat, origin_lon, min_range_nm=CIVILIAN_TRAFFIC_MIN_RANGE_NM, max_range_nm=CIVILIAN_TRAFFIC_MAX_RANGE_NM, min_offshore_nm=CIVILIAN_TRAFFIC_MIN_OFFSHORE_NM, attempts=160):
    fallback = None
    for _ in range(attempts):
        spawn_bearing = random.uniform(0, 360)
        spawn_range_nm = random.uniform(min_range_nm, max_range_nm)
        candidate_lat, candidate_lon = destination_from_bearing(origin_lat, origin_lon, spawn_bearing, spawn_range_nm)
        if point_is_land(candidate_lat, candidate_lon):
            continue
        coast_distance_nm = distance_to_nearest_coast_nm(candidate_lat, candidate_lon, max(min_offshore_nm + 8.0, 18.0))
        if coast_distance_nm is None:
            return candidate_lat, candidate_lon, spawn_range_nm, spawn_bearing
        if fallback is None:
            fallback = (candidate_lat, candidate_lon, spawn_range_nm, spawn_bearing)
        if coast_distance_nm >= min_offshore_nm:
            return candidate_lat, candidate_lon, spawn_range_nm, spawn_bearing
    return fallback


def random_global_latlon(lat_limit=CIVILIAN_TRAFFIC_GLOBAL_LAT_LIMIT):
    min_sin = math.sin(math.radians(-lat_limit))
    max_sin = math.sin(math.radians(lat_limit))
    lat_value = math.degrees(math.asin(random.uniform(min_sin, max_sin)))
    lon_value = random.uniform(-180.0, 180.0)
    return lat_value, lon_value


def random_global_sea_point(min_offshore_nm=CIVILIAN_TRAFFIC_MIN_OFFSHORE_NM, attempts=260):
    fallback = None
    for _ in range(attempts):
        candidate_lat, candidate_lon = random_global_latlon()
        if point_is_land(candidate_lat, candidate_lon):
            continue
        coast_distance_nm = distance_to_nearest_coast_nm(candidate_lat, candidate_lon, max(min_offshore_nm + 8.0, 18.0))
        if coast_distance_nm is None:
            return candidate_lat, candidate_lon, None, random.uniform(0, 360)
        if fallback is None:
            fallback = (candidate_lat, candidate_lon, None, random.uniform(0, 360))
        if coast_distance_nm >= min_offshore_nm:
            return candidate_lat, candidate_lon, None, random.uniform(0, 360)
    return fallback
#menu buttons







# ---------------------------------------------------------------------------
# XBT / water-column model
# ---------------------------------------------------------------------------
# XBT generates a temperature profile with depth, then derives sound speed.
# That profile is drawn in the data panel after the probe timer finishes.

class XBT:
    """The water at one place and time of year, and a probe falling through it.

    Temperature has three parts, as in the real sea: a mixed layer stirred by
    the wind, a seasonal thermocline under it, and a slow drop to cold deep
    water. The numbers follow typical open-ocean averages."""

    def __init__(self, lat_value, lon_value, max_depth=2600, position=None, label="XBT", when=None):
        self.max_depth = int(max_depth)
        # A dropped probe stops when it hits the seabed.
        self.water_depth = sea_depth_at(lat_value, lon_value) if position is not None else None
        self.position = pygame.Vector2(position) if position is not None else None
        self.label = label
        self.dropped_at = time.time() if position is not None else None  # None: already measured

        when = when or datetime.datetime.now(datetime.timezone.utc)
        month = when.month + (when.day - 1) / 31.0
        latitude = abs(float(lat_value))
        # +1 at the warmest time of year (late August in the north), -1 at the coldest.
        season = math.cos(2 * math.pi * (month - 8.7) / 12.0) * (1 if lat_value >= 0 else -1)
        # Smooth changes from place to place, so nearby drops nearly agree.
        patch = math.sin(lat_value * 2.1 + 0.7) * math.cos(lon_value * 1.7 * math.cos(math.radians(lat_value)) + 0.3)
        mean = max(0.5, 27.5 * max(0.0, math.cos(math.radians(latitude))) ** 1.6)
        swing = 0.5 + 3.2 * math.sin(math.radians(min(90.0, 2 * latitude))) if latitude < 80 else 0.5
        self.winter_temp = max(-1.5, mean - swing)
        self.temp_surface = max(-1.5, mean + swing * season + 0.6 * patch)
        self.temp_surface = max(self.temp_surface, self.winter_temp + 0.8)  # there is always some layer
        self.temp_deep = min(2.5, self.winter_temp - 0.2)
        winter_depth = 35.0 + 90.0 * min(1.0, latitude / 50.0)
        self.mixed_depth = (25.0 + winter_depth * (1 - season) / 2) * (1 + 0.18 * patch)
        # The water below is at the coldest winter's temperature; the change is thicker when the layer is deep.
        self.layer_scale = 22.0 + 0.26 * self.mixed_depth
        self.layer_width = 3.08 * self.layer_scale  # from 10% to 90% of the change
        self.wave_phases = (lat_value * 3.1 + lon_value * 2.3, lat_value * 5.7 - lon_value * 4.1)
        self.main_depth = 300.0 + 600.0 * min(1.0, latitude / 45.0)
        self.main_width = 110.0 + 0.16 * self.main_depth

    def update(self):
        self.profile = []  # (depth, temperature)
        self.sound_profile = []  # (depth, sound speed), evenly spaced
        for d in range(0, self.max_depth + 1, 10):
            self.profile.append((d, self.temp_at(d)))
            self.sound_profile.append((d, self.speed_at(d)))
        self.curve = []  # (depth, temperature, sound speed) every 2 m, for drawing
        self.probe_max = min(XBT_PROBE_MAX, float(self.max_depth))
        if self.water_depth:
            self.probe_max = max(10.0, min(self.probe_max, float(self.water_depth)))
        for d in range(0, int(self.probe_max) + 1, 2):
            self.curve.append((d, self.temp_at(d), self.speed_at(d)))
        self.channel_axis = min((row for row in self.sound_profile if row[0] >= self.layer_band()[1]), key=lambda row: row[1])[0]

    def temp_at(self, depth_m):
        # Internal waves push the water up and down a few metres, which leaves small steps in the curve.
        calm = min(1.0, depth_m / 60.0)
        depth_m = max(0.0, depth_m + calm * (
            2.6 * math.sin(2 * math.pi * depth_m / 97.0 + self.wave_phases[0]) +
            0.7 * math.sin(2 * math.pi * depth_m / 41.0 + self.wave_phases[1])
        ))
        # Rounded at the bottom of the mixed layer, then a long fading tail.
        centre = self.mixed_depth + 0.834 * self.layer_scale
        remaining = lambda d: 1 - math.exp(-math.exp(-(d - centre) / self.layer_scale))
        seasonal = (self.temp_surface - self.winter_temp) * remaining(depth_m) / remaining(0)
        sigmoid = lambda d: 1 / (1 + math.exp((d - self.main_depth) / self.main_width))
        main = (self.winter_temp - self.temp_deep) * sigmoid(depth_m) / sigmoid(0)
        return self.temp_deep + main + seasonal

    def probe_depth(self):
        """How deep the falling probe is now."""
        if self.dropped_at is None:
            return self.probe_max
        return min(self.probe_max, max(0.0, time.time() - self.dropped_at) * xbt_fall_rate())

    def finished(self):
        return self.probe_depth() >= self.probe_max

    def layer_band(self):
        """Top and bottom of the layer, where the temperature falls quickly."""
        return self.mixed_depth, self.mixed_depth + self.layer_width

    def speed_at(self, depth_m):
        return float(sound_speed(self.temp_at(depth_m), depth_m))

XBT_FALL_RATE_DEFAULT = 6.5  # metres per second
XBT_PROBE_MAX = 800.0  # metres: the wire ends here


def xbt_fall_rate():
    cfg = globals().get("config", {})
    rate = website_ship_number(cfg.get("xbt_fall_rate") if isinstance(cfg, dict) else None, XBT_FALL_RATE_DEFAULT)
    return max(0.5, min(500.0, rate))


def sound_speed(T, D, S=35):
    """
    T: temperature in Celsius
    S: salinity in PSU
    D: depth in meters (pressure effect)
    Returns sound speed in m/s
    """

    c = (1448.96
         + 4.591*T
         - 5.304e-2*T**2
         + 2.374e-4*T**3
         + 1.340*(S-35)
         + 1.630e-2*D
         + 1.675e-7*D**2
         - 1.025e-2*T*(S-35)
         - 7.139e-13*T*D**3)
    return c


LOCAL_WATER_REFRESH_NM = 5.0
local_water_profile = None
local_water_place = None


def local_water():
    """The water where the player is. Worked out again after moving or on a new day."""
    global local_water_profile, local_water_place
    position = player_pos
    place_lat, place_lon = (position.x, position.y) if hasattr(position, "x") else position
    today = datetime.datetime.now(datetime.timezone.utc).date()
    if (
        local_water_profile is None or local_water_place[2] != today or
        haversine(place_lat, place_lon, *local_water_place[:2]) > LOCAL_WATER_REFRESH_NM
    ):
        local_water_profile = XBT(place_lat, place_lon, seabed_depth, label="ENV")
        local_water_profile.update()
        local_water_place = (place_lat, place_lon, today)
    return local_water_profile


def water_speed(profile, depth_m):
    """Sound speed from an evenly spaced profile."""
    rows = profile.sound_profile
    depth_m = max(0.0, min(float(depth_m), rows[-1][0]))
    index = min(len(rows) - 2, int(depth_m // 10))
    (d0, c0), (d1, c1) = rows[index], rows[index + 1]
    return c0 + (c1 - c0) * (depth_m - d0) / (d1 - d0)


def sound_speed_at_depth(depth_m):
    return water_speed(local_water(), depth_m)


def layer_share_crossed(source_depth_m, receiver_depth_m):
    """How much of the layer lies between two depths, 0 to 1."""
    top, bottom = local_water().layer_band()
    upper, lower = sorted((source_depth_m, receiver_depth_m))
    return max(0.0, min(lower, bottom) - max(upper, top)) / (bottom - top)


def buoy_depth_m(buoy):
    """Buoy depths are set in feet. In shallow water the hydrophone stops just off the bottom."""
    depth = max(0.0, float(getattr(buoy, "depth", 0) or 0)) * 0.3048
    return buoy_depth_on_seabed(buoy, depth)


def buoy_depth_on_seabed(buoy, depth):
    try:
        water = sea_depth_at(*pix_to_latlong(buoy.x, buoy.y))
    except (AttributeError, TypeError):
        return depth
    if water:  # 0 means the coarse grid shows land here, so the real depth isn't known
        depth = min(depth, max(0.0, water - 3.0))
    return depth


BUOY_MIN_DEPTH_FT = 30
BUOY_MAX_DEPTH_FT = 1500


def read_buoy_depth(text, default):
    """The depth typed in the launch bar, in feet, kept to what a buoy can do."""
    try:
        value = int(str(text).strip())
    except ValueError:
        return default
    return max(BUOY_MIN_DEPTH_FT, min(BUOY_MAX_DEPTH_FT, value))


def announce_buoy_depth(buoy):
    """Say how deep the hydrophone went, and whether the seabed stopped it."""
    wanted_ft = float(buoy.depth or 0)
    actual_ft = buoy_depth_m(buoy) / 0.3048
    if actual_ft < wanted_ft - 1:
        notify(f"Buoy {buoy.channel}: shallow water, hydrophone at {actual_ft:.0f} ft (set to {wanted_ft:.0f} ft)", "warn")
    else:
        notify(f"Buoy {buoy.channel}: hydrophone at {actual_ft:.0f} ft", "info")


def environmental_acoustic_loss(distance_nmi, freq_hz, source_depth_m=0, receiver_depth_m=0, water_depth_m=None):
    bottom = seabed_depth if water_depth_m is None else float(water_depth_m)
    distance_nmi = max(0.0, float(distance_nmi))
    source_depth_m = max(0.0, float(source_depth_m or 0))
    receiver_depth_m = max(0.0, float(receiver_depth_m or 0))
    freq_khz = max(0.05, float(freq_hz) / 1000.0)
    extra_loss = 0.0

    water = local_water()
    layer_top, layer_bottom = water.layer_band()
    crossed = layer_share_crossed(source_depth_m, receiver_depth_m)
    if crossed > 0:
        # Up close, sound goes through steeply and is hardly bent. Low tones also leak through better.
        closeness = min(1.0, distance_nmi / 2.0)
        leak = max(0.4, min(1.0, 0.4 + 0.6 * math.log(max(freq_hz, 1) / 150.0) / math.log(1000.0 / 150.0)))
        extra_loss += crossed * closeness * leak * min(20.0, 8.0 + 2.5 * distance_nmi + 0.9 * freq_khz)

    axis_depth = water.channel_axis
    in_deep_channel = (
        distance_nmi >= 4.0 and
        bottom >= axis_depth + 300.0 and
        freq_khz <= 1.5 and
        abs(source_depth_m - axis_depth) <= 260.0 and
        abs(receiver_depth_m - axis_depth) <= 360.0
    )
    if in_deep_channel:
        extra_loss -= min(12.0, 3.0 + 0.38 * distance_nmi)

    # Sound stays near the surface when both ends are above the layer, but only
    # tones short enough to fit in it.
    same_surface_duct = (
        distance_nmi >= 2.0 and
        max(source_depth_m, receiver_depth_m) <= layer_top and
        freq_hz >= 176000.0 / max(10.0, layer_top) ** 1.5
    )
    if same_surface_duct:
        extra_loss -= min(6.0, 1.5 + 0.18 * distance_nmi)

    # In shallow water seabed_path_loss() counts the bottom instead.
    near_bottom = bottom >= DEEP_WATER_M and (
        source_depth_m >= bottom - 180 or
        receiver_depth_m >= bottom - 180
    )
    if near_bottom:
        extra_loss += min(10.0, 3.0 + 1.2 * distance_nmi)

    return extra_loss


def bottom_clutter_db(distance_nmi, sonar_depth_m, freq_hz, water_depth_m=None):
    bottom = seabed_depth if water_depth_m is None else float(water_depth_m)
    bottom_gap = max(0.0, bottom - float(sonar_depth_m or 0))
    if bottom_gap > 1400:
        bottom_factor = 0.35
    else:
        bottom_factor = 1.0 - min(0.65, bottom_gap / 2200)
    range_loss = 9.0 * math.log10(max(1.0, distance_nmi * 1852.0))
    freq_bonus = min(8.0, max(0.0, (freq_hz - 1200.0) / 450.0))
    return 88.0 + freq_bonus + (18.0 * bottom_factor) - range_loss


# ---------------------------------------------------------------------------
# Navigation/acoustic geometry
# ---------------------------------------------------------------------------
def haversine(lat1_d, lon1_d, lat2_d, lon2_d):
    """
    Calculate great-circle distance (in nautical miles) and initial bearing (in degrees)
    between two points given in decimal degrees.
    """
    # Convert degrees to radians
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1_d, lon1_d, lat2_d, lon2_d])
    
    # Differences
    dlat = lat2 - lat1
    dlon = lon2 - lon1

    # Haversine formula for distance
    a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    
    # Earth radius in nautical miles
    R = 3440.065
    distance = R * c

    # Bearing calculation
  

    return distance

def haversine_bearing(lat1, lon1, lat2, lon2):
    lat1, lon1, lat2, lon2 = map(math.radians, [lat1, lon1, lat2, lon2])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    x = math.sin(dlon) * math.cos(lat2)
    y = math.cos(lat1) * math.sin(lat2) - (math.sin(lat1) * math.cos(lat2) * math.cos(dlon))
    initial_bearing = math.atan2(x, y)
    
    # Convert from radians to degrees and normalize
    bearing = (math.degrees(initial_bearing) + 360) % 360
    return bearing


channel_array = []


class Channel:
    def __init__(self, channel_number):
        self.channel_number = channel_number



        
channel_array = [Channel(i) for i in range(1, 100)]
channel_names = [f"{ch.channel_number}" for ch in channel_array]

sono_selection = "SSQ-53D(DIFAR)"
DIPPER_SONARS = {  # launch bar choice: (name, aircraft that carry it)
    "TYPE 2069(DIPPER)": ("TYPE 2069", ("SK HAS5", "SK HAS6")),
    "FLASH(DIPPER)": ("FLASH", ("EH10",)),
}
DIPPER_NAMES = tuple(name for name, _ in DIPPER_SONARS.values())
sono_channel = '1'
displayed_channel = 1
auto_buoy_enabled = False
auto_buoy_pending_drops = []
auto_buoy_trigger_nm = 2.0
auto_buoy_last_drop_time = 0.0
auto_buoy_min_drop_interval = 0.8


# Create a panel to group all controls (optional but helps alignment)
controls_panel = pygame_gui.elements.UIPanel(
    relative_rect=pygame.Rect((10, 1000), (940, 74)),  # compact row around labels/buttons
    manager=manager
)

# Labels above elements
launch_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((20, 4), (150, 20)),
    text="Launch",
    manager=manager,
    container=controls_panel
)

arm_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((180, 4), (150, 20)),
    text="Arm",
    manager=manager,
    container=controls_panel
)

depth_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((332, 4), (66, 20)),
    text="Depth ft",
    manager=manager,
    container=controls_panel
)

sonobuoy_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((400, 4), (200, 20)),
    text="Sonobuoy",
    manager=manager,
    container=controls_panel
)

channel_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((610, 4), (100, 20)),
    text="Channel",
    manager=manager,
    container=controls_panel
)

torpedo_freq_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((830, 4), (100, 20)),
    text="Freq",
    manager=manager,
    container=controls_panel
)

# Buttons and dropdowns below labels
launch_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((20, 26), (150, 30)),
    text='LAUNCH',
    manager=manager,
    container=controls_panel,
    tool_tip_text="Launch your selected equipment."
)

arm_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((180, 26), (150, 30)),
    text="ARM", 
    manager=manager,
    container=controls_panel,
    tool_tip_text="Arm your selected equipment."
)
auto_buoy_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((720, 26), (100, 30)),
    text="AUTO",
    manager=manager,
    container=controls_panel,
    tool_tip_text="Toggle auto buoy drops from the active search pattern."
)
auto_buoy_status_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((824, 31), (96, 20)),
    text="OFF",
    manager=manager,
    container=controls_panel
)


def sync_arm_button_style():
    new_colour = pygame.Color("#99C979") if sonoArmed else pygame.Color("#b13b3b")
    apply_state_colour(arm_button, new_colour)
    arm_button.rebuild()


def sync_auto_buoy_button_style():
    new_colour = pygame.Color("#99C979") if auto_buoy_enabled else pygame.Color("#b13b3b")
    auto_buoy_button.set_text("AUTO ON" if auto_buoy_enabled else "AUTO")
    apply_state_colour(auto_buoy_button, new_colour)
    auto_buoy_button.rebuild()
    remaining = sum(1 for drop in auto_buoy_pending_drops if not drop.get("dropped"))
    if auto_buoy_enabled:
        auto_buoy_status_label.set_text(f"{remaining} @ {auto_buoy_trigger_nm:.1f}NM")
    else:
        auto_buoy_status_label.set_text("OFF")


def sync_ship_inject_button_style():
    new_colour = pygame.Color("#99C979") if ship_injection_enabled else pygame.Color("#b13b3b")
    prefix = "XPL " if xplane == 1 else ""
    ship_inject_button.set_text(f"{prefix}SHIPS ON" if ship_injection_enabled else f"{prefix}SHIPS OFF")
    apply_state_colour(ship_inject_button, new_colour)
    ship_inject_button.rebuild()


def multiplayer_is_host_role(role=None):
    return (role or multiplayer_role) in ("HOST", "SERVER")


def multiplayer_expected_contact_password():
    """The password this host enforces; clients have no way to know it."""
    if MULTIPLAYER_CONTACT_PASSWORD:
        return MULTIPLAYER_CONTACT_PASSWORD
    return multiplayer_contact_password if multiplayer_is_host_role() else ""


def multiplayer_contact_password_ok(password=None):
    """Check a password; an unset password never passes.

    With no argument on a JOIN client this only confirms one was entered,
    because the host validates the password on every protected packet.
    """
    candidate = str((multiplayer_contact_password if password is None else password) or "")
    if not candidate:
        return False
    if password is None and multiplayer_role == "JOIN":
        return True
    return candidate == multiplayer_expected_contact_password()


PROTECTED_CONTACT_COMMANDS = {"delete"}


def multiplayer_host_requires_password():
    return bool(multiplayer_host_seen and multiplayer_host_seen.get("password_required"))


def multiplayer_can_join_server():
    return True

def sanitize_multiplayer_callsign(text):
    clean = re.sub(r"[^A-Za-z0-9_-]", "", str(text or "").strip().upper())
    return (clean or "AIRCRAFT")[:12]


def dropdown_value(value):
    if isinstance(value, (list, tuple)) and value:
        return str(value[0])
    return str(value)


def set_registered_ui_base_rect(element, base_rect):
    for index, (registered, _) in enumerate(ui_elements):
        if registered is element:
            ui_elements[index] = (registered, base_rect.copy())
            break
    else:
        register_ui_element(element, base_rect.copy())
    element.set_relative_position(base_rect.topleft)
    element.set_dimensions(base_rect.size)


def multiplayer_platform_selector_rect():
    return menu_slot(MENU_MULTIPLAYER_RECT, 1, 1, 3)


def control_contact_allowed(contact, player_type=None):
    player_type = dropdown_value(player_type or MULTIPLAYER_PLAYER_TYPE)
    internal_type = getattr(contact, "internal_type", "")
    if player_type == "Ship":
        return internal_type == "Surface-Ship" and not contact_is_datalink(contact)
    if player_type == "Submarine":
        return internal_type == "Sub-surface" and not contact_is_secret(contact)
    return False


def control_contact_label(contact):
    return f"{int(getattr(contact, 'track_number', 0) or 0):04d} {getattr(contact, 'name', 'Contact')} {getattr(contact, 'internal_class', '')}".strip()


def control_contact_options_for_type(player_type=None):
    options = ["Auto"]
    if "contacts" not in globals():
        return options
    for contact in contacts:
        if control_contact_allowed(contact, player_type):
            label = control_contact_label(contact)
            if label not in options:
                options.append(label)
    return options


def selected_control_contact_track_from_label(label):
    match = re.match(r"(\d+)", dropdown_value(label).strip())
    return int(match.group(1)) if match else None


def refresh_control_contact_dropdown(selected=None):
    global multiplayer_contact_dropdown, ownship_control_contact_key, ownship_control_contact_options
    if "multiplayer_contact_dropdown" not in globals():
        return
    selected = dropdown_value(selected if selected is not None else ownship_control_contact_key)
    options = control_contact_options_for_type()
    selected_track = selected_control_contact_track_from_label(selected)
    if selected not in options and selected_track is None:
        selected_track = ownship_control_contact_track
    if selected not in options and selected_track is not None:
        track_prefix = f"{int(selected_track):04d} "
        selected = next((option for option in options if option.startswith(track_prefix)), selected)
    if selected not in options:
        selected = "Auto"
    current_selected = dropdown_value(getattr(multiplayer_contact_dropdown, "selected_option", selected))
    if options == ownship_control_contact_options and current_selected == selected:
        return
    visible = getattr(multiplayer_contact_dropdown, "visible", False)
    base_rect = multiplayer_platform_selector_rect()
    rect = base_rect
    ui_elements[:] = [item for item in ui_elements if item[0] is not multiplayer_contact_dropdown]
    multiplayer_contact_dropdown.kill()
    ownship_control_contact_options = options
    ownship_control_contact_key = selected
    multiplayer_contact_dropdown = force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
        options_list=options,
        starting_option=selected,
        relative_rect=rect,
        manager=manager
    ))
    register_ui_element(multiplayer_contact_dropdown, base_rect)
    if visible:
        multiplayer_contact_dropdown.show()
    else:
        multiplayer_contact_dropdown.hide()


def update_multiplayer_platform_selector_visibility():
    menu_visible = bool(getattr(contact_panel, "visible", False))
    set_registered_ui_base_rect(multiplayer_aircraft_dropdown, multiplayer_platform_selector_rect())
    set_registered_ui_base_rect(multiplayer_contact_dropdown, multiplayer_platform_selector_rect())
    if player_is_ship_or_sub():
        multiplayer_aircraft_dropdown.hide()
        if menu_visible:
            multiplayer_contact_dropdown.show()
        else:
            multiplayer_contact_dropdown.hide()
    else:
        multiplayer_contact_dropdown.hide()
        if menu_visible:
            multiplayer_aircraft_dropdown.show()
        else:
            multiplayer_aircraft_dropdown.hide()


def selected_ownship_control_contact():
    global ownship_control_contact_track, ownship_control_contact_key
    if "contacts" not in globals() or not player_is_ship_or_sub():
        return None
    selected_track = selected_control_contact_track_from_label(ownship_control_contact_key)
    if selected_track is not None:
        for contact in contacts:
            if int(getattr(contact, "track_number", -1) or -1) == selected_track and control_contact_allowed(contact):
                ownship_control_contact_track = selected_track
                return contact
    for contact in contacts:
        if control_contact_allowed(contact):
            ownship_control_contact_track = int(getattr(contact, "track_number", 0) or 0)
            return contact
    ownship_control_contact_track = None
    return None


def update_multiplayer_settings_from_menu():
    global MULTIPLAYER_CALLSIGN, MULTIPLAYER_AIRCRAFT_TYPE, MULTIPLAYER_PLAYER_TYPE, MULTIPLAYER_TEAM, ownship_control_contact_key, multiplayer_contact_password
    MULTIPLAYER_CALLSIGN = sanitize_multiplayer_callsign(multiplayer_callsign_entry.get_text())
    if multiplayer_callsign_entry.get_text() != MULTIPLAYER_CALLSIGN:
        multiplayer_callsign_entry.set_text(MULTIPLAYER_CALLSIGN)
    MULTIPLAYER_AIRCRAFT_TYPE = dropdown_value(getattr(multiplayer_aircraft_dropdown, "selected_option", MULTIPLAYER_AIRCRAFT_TYPE))
    MULTIPLAYER_PLAYER_TYPE = dropdown_value(getattr(multiplayer_player_type_dropdown, "selected_option", MULTIPLAYER_PLAYER_TYPE))
    MULTIPLAYER_TEAM = dropdown_value(getattr(multiplayer_team_dropdown, "selected_option", MULTIPLAYER_TEAM))
    multiplayer_contact_password = multiplayer_password_entry.get_text().strip()
    ownship_control_contact_key = dropdown_value(getattr(multiplayer_contact_dropdown, "selected_option", ownship_control_contact_key))


def multiplayer_platform_label():
    player_type = dropdown_value(MULTIPLAYER_PLAYER_TYPE)
    return dropdown_value(MULTIPLAYER_AIRCRAFT_TYPE) if player_type == "Aircraft" else player_type


def multiplayer_password_status_label_text():
    if not multiplayer_contact_password:
        return "PW NONE"
    if multiplayer_role == "JOIN":
        return "PW SET"
    return "PW OK" if multiplayer_contact_password_ok() else "PW BAD"


def sync_multiplayer_menu_status():
    player_type = dropdown_value(MULTIPLAYER_PLAYER_TYPE)
    platform = multiplayer_platform_label()
    team = dropdown_value(MULTIPLAYER_TEAM) if player_type != "Aircraft" else ""
    password_suffix = f" / {multiplayer_password_status_label_text()}" if multiplayer_role in ("SERVER", "HOST", "JOIN") else ""
    suffix = f" / {platform}" + (f" / {team}" if team else "") + password_suffix
    if multiplayer_role != "OFF":
        suffix += f" / {multiplayer_link_label()}"
    if player_type in ("Ship", "Submarine"):
        suffix += f" / {dropdown_value(ownship_control_contact_key)}"
    if multiplayer_role == "OFF":
        multiplayer_status_label.set_text("MP OFF" + suffix)
    elif multiplayer_role == "SERVER":
        multiplayer_status_label.set_text(f"SERVER {MULTIPLAYER_CALLSIGN}{suffix}")
    elif multiplayer_role == "HOST":
        multiplayer_status_label.set_text(f"HOSTING {MULTIPLAYER_CALLSIGN}{suffix}")
    elif multiplayer_host_seen:
        age = max(0.0, time.time() - multiplayer_host_seen.get("last_seen", time.time()))
        multiplayer_status_label.set_text(f"JOIN READY: host {multiplayer_host_seen.get('callsign', 'HOST')} ({age:.0f}s)")
    else:
        multiplayer_status_label.set_text("JOIN: waiting for host")

def set_multiplayer_role(role):
    global multiplayer_role, multiplayer_enabled, multiplayer_host_seen
    update_multiplayer_settings_from_menu()
    multiplayer_role = role if role in ("OFF", "SERVER", "HOST", "JOIN") else "OFF"
    multiplayer_enabled = multiplayer_role != "OFF"
    multiplayer_peers.clear()
    multiplayer_recently_lost_peers.clear()
    if multiplayer_role == "OFF":
        multiplayer_host_seen = None
        close_multiplayer_socket()
        print("[MP] multiplayer disabled")
    else:
        if multiplayer_role == "JOIN":
            multiplayer_host_seen = None
        ensure_multiplayer_socket()
        seed_direct_multiplayer_host()
        label = "server" if multiplayer_role == "SERVER" else multiplayer_role.lower()
        print(f"[MP] {label} mode as {MULTIPLAYER_CALLSIGN} ({MULTIPLAYER_AIRCRAFT_TYPE})")
    if "update_multiplayer_channel_assignments" in globals():
        update_multiplayer_channel_assignments()
    sync_multiplayer_menu_status()


def sync_bearing_lines_button_style():
    new_colour = pygame.Color("#99C979") if bearing_lines_visible else pygame.Color("#b13b3b")
    bearing_lines_button.set_text("LINES ON" if bearing_lines_visible else "LINES OFF")
    apply_state_colour(bearing_lines_button, new_colour)
    bearing_lines_button.rebuild()


depth_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((347, 1028), (56, 30)),
    manager=manager
)
depth_entry.set_allowed_characters("numbers")
depth_entry.set_text_length_limit(4)
depth_entry.set_text("90")
depth_entry.set_tooltip(f"Hydrophone depth in feet, {BUOY_MIN_DEPTH_FT}-{BUOY_MAX_DEPTH_FT}. Below the layer hears deep submarines better.")

sonobuoy_dropdown = force_dropdown_up(pygame_gui.elements.UIDropDownMenu(
    options_list=["SSQ-36B(XBT)","SSQ-53D(DIFAR)","STINGRAY(TORPEDO)","SSQ-62(DICASS)", *DIPPER_SONARS], 
    starting_option="SSQ-53D(DIFAR)", 
    relative_rect=pygame.Rect((410, 1028), (200, 30)),
    manager=manager,
    expansion_height_limit=220
), 220)

current_channel_label = pygame_gui.elements.UITextBox(
    html_text=f"{sono_channel}",
    relative_rect=pygame.Rect(610, 26, 100,30),
    manager=manager,
    container=controls_panel
)
channel_range_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((610, 54), (320, 14)),
    text="Range: 1-99",
    manager=manager,
    container=controls_panel
)

torpedo_mode_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((720, 4), (90, 20)),
    text="Mode",
    manager=manager,
    container=controls_panel
)
torpedo_mode_dropdown = force_dropdown_up(pygame_gui.elements.UIDropDownMenu(
    options_list=["PASSIVE", "ACTIVE"],
    starting_option="PASSIVE",
    relative_rect=pygame.Rect((730, 1028), (100, 30)),
    manager=manager,
    expansion_height_limit=100
), 100)
selected_torpedo_mode = "PASSIVE"

torpedo_frequency_options = ["250", "300", "350", "500", "1000", "1500", "1700", "2000", "2500", "2800", "3000"]
torpedo_frequency_dropdown = force_dropdown_up(pygame_gui.elements.UIDropDownMenu(
    options_list=torpedo_frequency_options,
    starting_option="500",
    relative_rect=pygame.Rect((840, 1028), (100, 30)),
    manager=manager,
    expansion_height_limit=220
), 220)
selected_torpedo_frequency = 500.0


def sync_torpedo_control_visibility():
    torpedo_selected = sono_selection == "STINGRAY(TORPEDO)"
    passive_selected = selected_torpedo_mode == "PASSIVE"

    if torpedo_selected:
        torpedo_mode_label.show()
        torpedo_mode_dropdown.show()
        auto_buoy_button.hide()
        auto_buoy_status_label.hide()
    else:
        torpedo_mode_label.hide()
        torpedo_mode_dropdown.hide()
        if not in_menu:
            auto_buoy_button.show()
            auto_buoy_status_label.show()

    if torpedo_selected and passive_selected:
        torpedo_freq_label.show()
        torpedo_frequency_dropdown.show()
    else:
        torpedo_freq_label.hide()
        torpedo_frequency_dropdown.hide()


display_mode = "MAP"
radar_orientation = "TRACK"
radar_range_options = [0.5, 2, 5, 10, 20, 30, 60, 120]
radar_range_index = 6


def step_radar_range(direction):
    global radar_range_index
    radar_range_index = (radar_range_index + direction) % len(radar_range_options)
    radar_range = radar_range_options[radar_range_index]
    radar_range_button.set_text(f"{radar_range:g} NM")
    radar_terrain_cache["key"] = None
    return radar_range
bearing_lines_visible = True
danger_areas_visible = True

map_mode_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((970, 10), (90, 28)),
    text="MAP",
    manager=manager
)
radar_mode_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1065, 10), (90, 28)),
    text="RADAR",
    manager=manager
)
radar_orientation_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1160, 10), (120, 28)),
    text="TRACK UP",
    manager=manager
)
radar_range_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1285, 10), (110, 28)),
    text="60 NM",
    manager=manager
)
bearing_lines_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1400, 10), (110, 28)),
    text="LINES ON",
    manager=manager,
    tool_tip_text="Toggle all passive sonobuoy bearing lines and uncertainty wedges."
)
ship_inject_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1515, 10), (110, 28)),
    text="SHIPS OFF",
    manager=manager,
    tool_tip_text="MSFS: inject GAIST ships. X-Plane: export ships and push multiplayer positions."
)

nav_heading_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((972, 47), (90, 24)),
    text="CMD HDG",
    manager=manager
)
nav_heading_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((1064, 44), (80, 30)),
    manager=manager
)
nav_heading_entry.set_text("120")
nav_speed_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((1152, 47), (90, 24)),
    text="CMD SPD",
    manager=manager
)
nav_speed_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((1244, 44), (80, 30)),
    manager=manager
)
nav_speed_entry.set_text("0")
nav_depth_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((1332, 47), (100, 24)),
    text="CMD DEPTH",
    manager=manager
)
nav_depth_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((1434, 44), (80, 30)),
    manager=manager
)
nav_depth_entry.set_text("0")
nav_route_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((972, 80), (542, 30)),
    manager=manager
)
nav_route_entry.set_text("")
nav_import_route_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1520, 80), (130, 30)),
    text="IMPORT ROUTE",
    manager=manager
)
nav_route_status_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((1656, 82), (240, 26)),
    text="No route",
    manager=manager
)
nav_elements = [
    nav_heading_label,
    nav_heading_entry,
    nav_speed_label,
    nav_speed_entry,
    nav_depth_label,
    nav_depth_entry,
    nav_route_entry,
    nav_import_route_button,
    nav_route_status_label
]
for element in nav_elements:
    element.hide()


# === REGISTER LABELS ===
register_ui_element(launch_label, pygame.Rect((20, 4), (150, 20)))
register_ui_element(arm_label, pygame.Rect((180, 4), (150, 20)))
register_ui_element(depth_label, pygame.Rect((332, 4), (66, 20)))
register_ui_element(sonobuoy_label, pygame.Rect((400, 4), (200, 20)))
register_ui_element(channel_label, pygame.Rect((610, 4), (100, 20)))
register_ui_element(channel_range_label, pygame.Rect((610, 54), (320, 14)))
register_ui_element(torpedo_mode_label, pygame.Rect((720, 4), (90, 20)))
register_ui_element(torpedo_freq_label, pygame.Rect((830, 4), (100, 20)))

# === REGISTER BUTTONS ===
register_ui_element(launch_button, pygame.Rect((20, 26), (150, 30)))
register_ui_element(arm_button, pygame.Rect((180, 26), (150, 30)))
register_ui_element(auto_buoy_button, pygame.Rect((720, 26), (100, 30)))
register_ui_element(auto_buoy_status_label, pygame.Rect((824, 31), (96, 20)))

# === REGISTER DROPDOWNS ===
register_ui_element(depth_entry, pygame.Rect((347, 1028), (56, 30)))
register_ui_element(sonobuoy_dropdown, pygame.Rect((410, 1028), (200, 30)))
register_ui_element(torpedo_mode_dropdown, pygame.Rect((730, 1028), (100, 30)))
register_ui_element(torpedo_frequency_dropdown, pygame.Rect((840, 1028), (100, 30)))
register_ui_element(map_mode_button, map_mode_button.relative_rect)
register_ui_element(radar_mode_button, radar_mode_button.relative_rect)
register_ui_element(radar_orientation_button, radar_orientation_button.relative_rect)
register_ui_element(radar_range_button, radar_range_button.relative_rect)
register_ui_element(bearing_lines_button, bearing_lines_button.relative_rect)
register_ui_element(ship_inject_button, ship_inject_button.relative_rect)
register_ui_element(nav_heading_label, nav_heading_label.relative_rect)
register_ui_element(nav_heading_entry, nav_heading_entry.relative_rect)
register_ui_element(nav_speed_label, nav_speed_label.relative_rect)
register_ui_element(nav_speed_entry, nav_speed_entry.relative_rect)
register_ui_element(nav_depth_label, nav_depth_label.relative_rect)
register_ui_element(nav_depth_entry, nav_depth_entry.relative_rect)
register_ui_element(nav_route_entry, nav_route_entry.relative_rect)
register_ui_element(nav_import_route_button, nav_import_route_button.relative_rect)
register_ui_element(nav_route_status_label, nav_route_status_label.relative_rect)
layout_top_mode_buttons(screen_width, screen_height)
sync_stateful_button_styles()
sync_bearing_lines_button_style()
sync_arm_button_style()
sync_auto_buoy_button_style()
sync_ship_inject_button_style()
sync_multiplayer_menu_status()
sync_torpedo_control_visibility()


search_pattern_anchor_world = None
search_pattern_waypoints = []
search_pattern_buoy_points = []
search_pattern_saved_references = []
search_pattern_output_string = ""
search_pattern_selected_type = "Parallel Sweep"
search_pattern_anchor_mode = "START"
search_pattern_imported = False  # the route came from typed waypoints, not the settings
search_editing = None  # the saved search being changed, or None
SEARCH_REACHED_NM = 0.5  # this close to a waypoint counts as flying over it

search_pattern_panel = pygame_gui.elements.UIPanel(
    relative_rect=pygame.Rect((1048, 54), (840, 386)),
    manager=manager
)
search_pattern_title = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((12, 8), (250, 24)),
    text="Search Pattern",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_close_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((764, 8), (56, 26)),
    text="CLOSE",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_type_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((12, 44), (82, 22)),
    text="Pattern",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_type_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=["Parallel Sweep"],
    starting_option="Parallel Sweep",
    relative_rect=pygame.Rect((96, 42), (170, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_heading_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((284, 44), (78, 22)),
    text="Heading",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_heading_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((366, 42), (70, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_heading_entry.set_text("000")
search_pattern_length_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((454, 44), (78, 22)),
    text="Leg NM",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_length_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((532, 42), (70, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_length_entry.set_text("12")
search_pattern_spacing_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((620, 44), (68, 22)),
    text="Spacing",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_spacing_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((690, 42), (70, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_spacing_entry.set_text("2")
search_pattern_count_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((12, 82), (82, 22)),
    text="Tracks",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_count_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((96, 80), (70, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_count_entry.set_text("6")
search_pattern_anchor_mode_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((500, 82), (92, 22)),
    text="Point",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_anchor_mode_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=["START", "CENTER"],
    starting_option=search_pattern_anchor_mode,
    relative_rect=pygame.Rect((598, 80), (112, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_generate_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((184, 80), (110, 28)),
    text="GENERATE",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_copy_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((304, 80), (84, 28)),
    text="COPY",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_import_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((398, 80), (84, 28)),
    text="IMPORT",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_status_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((716, 82), (104, 22)),
    text="Both mouse buttons on map to place.",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_datum_lat_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((12, 122), (70, 22)),
    text="Lat",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_datum_lat_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((82, 120), (116, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_datum_lon_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((206, 122), (70, 22)),
    text="Lon",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_datum_lon_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((276, 120), (116, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_apply_datum_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((402, 120), (74, 28)),
    text="SET",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_offset_bearing_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((492, 122), (54, 22)),
    text="BRG",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_offset_bearing_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((548, 120), (58, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_offset_bearing_entry.set_text("000")
search_pattern_offset_range_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((616, 122), (42, 22)),
    text="NM",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_offset_range_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((658, 120), (58, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_offset_range_entry.set_text("0.0")
search_pattern_apply_offset_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((726, 120), (94, 28)),
    text="OFFSET",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_import_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((12, 166), (92, 22)),
    text="Import",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_import_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((104, 164), (716, 30)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_output_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((12, 210), (92, 22)),
    text="Waypoints",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_output_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((104, 208), (716, 30)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_save_reference_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((104, 250), (118, 28)),
    text="SAVE REF",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_clear_reference_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((232, 250), (118, 28)),
    text="CLEAR REF",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_buoy_spacing_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((370, 252), (78, 22)),
    text="Buoy NM",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_buoy_spacing_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((452, 250), (64, 28)),
    manager=manager,
    container=search_pattern_panel
)
search_pattern_buoy_spacing_entry.set_text("2.0")
search_pattern_auto_buoy_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((532, 250), (118, 28)),
    text="AUTO BUOY",
    manager=manager,
    container=search_pattern_panel
)
search_pattern_hint = pygame_gui.elements.UITextBox(
    html_text="Datum snaps to nearest 0.5 NM from aircraft. Offset is bearing/range from aircraft. Pattern is a parallel sweep.",
    relative_rect=pygame.Rect((12, 294), (808, 58)),
    manager=manager,
    container=search_pattern_panel
)

search_pattern_ui_elements = [
    search_pattern_panel,
    search_pattern_title,
    search_pattern_close_button,
    search_pattern_type_label,
    search_pattern_type_dropdown,
    search_pattern_heading_label,
    search_pattern_heading_entry,
    search_pattern_length_label,
    search_pattern_length_entry,
    search_pattern_spacing_label,
    search_pattern_spacing_entry,
    search_pattern_count_label,
    search_pattern_count_entry,
    search_pattern_anchor_mode_label,
    search_pattern_anchor_mode_dropdown,
    search_pattern_generate_button,
    search_pattern_copy_button,
    search_pattern_import_button,
    search_pattern_status_label,
    search_pattern_datum_lat_label,
    search_pattern_datum_lat_entry,
    search_pattern_datum_lon_label,
    search_pattern_datum_lon_entry,
    search_pattern_apply_datum_button,
    search_pattern_offset_bearing_label,
    search_pattern_offset_bearing_entry,
    search_pattern_offset_range_label,
    search_pattern_offset_range_entry,
    search_pattern_apply_offset_button,
    search_pattern_import_label,
    search_pattern_import_entry,
    search_pattern_output_label,
    search_pattern_output_entry,
    search_pattern_save_reference_button,
    search_pattern_clear_reference_button,
    search_pattern_buoy_spacing_label,
    search_pattern_buoy_spacing_entry,
    search_pattern_auto_buoy_button,
    search_pattern_hint
]


def set_search_pattern_panel_visible(visible):
    if not visible and "stop_search_edit" in globals():
        stop_search_edit()
    for element in search_pattern_ui_elements:
        if visible:
            element.show()
        else:
            element.hide()


set_search_pattern_panel_visible(False)

register_ui_element(search_pattern_panel, pygame.Rect((1048, 54), (840, 386)))
register_ui_element(search_pattern_close_button, pygame.Rect((764, 8), (56, 26)))
register_ui_element(search_pattern_type_dropdown, pygame.Rect((96, 42), (170, 28)))
register_ui_element(search_pattern_heading_entry, pygame.Rect((366, 42), (70, 28)))
register_ui_element(search_pattern_length_entry, pygame.Rect((532, 42), (70, 28)))
register_ui_element(search_pattern_spacing_entry, pygame.Rect((690, 42), (70, 28)))
register_ui_element(search_pattern_count_entry, pygame.Rect((96, 80), (70, 28)))
register_ui_element(search_pattern_anchor_mode_dropdown, pygame.Rect((598, 80), (112, 28)))
register_ui_element(search_pattern_generate_button, pygame.Rect((184, 80), (110, 28)))
register_ui_element(search_pattern_copy_button, pygame.Rect((304, 80), (84, 28)))
register_ui_element(search_pattern_import_button, pygame.Rect((398, 80), (84, 28)))
register_ui_element(search_pattern_datum_lat_entry, pygame.Rect((82, 120), (116, 28)))
register_ui_element(search_pattern_datum_lon_entry, pygame.Rect((276, 120), (116, 28)))
register_ui_element(search_pattern_apply_datum_button, pygame.Rect((402, 120), (74, 28)))
register_ui_element(search_pattern_offset_bearing_entry, pygame.Rect((548, 120), (58, 28)))
register_ui_element(search_pattern_offset_range_entry, pygame.Rect((658, 120), (58, 28)))
register_ui_element(search_pattern_apply_offset_button, pygame.Rect((726, 120), (94, 28)))
register_ui_element(search_pattern_import_entry, pygame.Rect((104, 164), (716, 30)))
register_ui_element(search_pattern_output_entry, pygame.Rect((104, 208), (716, 30)))
register_ui_element(search_pattern_save_reference_button, pygame.Rect((104, 250), (118, 28)))
register_ui_element(search_pattern_clear_reference_button, pygame.Rect((232, 250), (118, 28)))
register_ui_element(search_pattern_buoy_spacing_entry, pygame.Rect((452, 250), (64, 28)))
register_ui_element(search_pattern_auto_buoy_button, pygame.Rect((532, 250), (118, 28)))


# === REGISTER PANEL LAST ===
register_ui_element(controls_panel, pygame.Rect((10, 1000), (940, 74)))


def is_too_close_to_edge(pos, margin=edge_margin):
    x, y = pos
    return (x < margin or x > screen.get_width() - margin or
            y < margin or y > screen.get_height() - margin)

def get_new_target_coord():
    return (random.randrange(edge_margin, screen.get_width() - edge_margin),
            random.randrange(edge_margin, screen.get_height() - edge_margin))


nperseg = 0
noverlap = 0



# define the surfaces used for screens
map_surf = pygame.Surface((1920/2,1080))
data_Surface = pygame.Surface((1920/2,1080))
sono_control_surface = pygame.Surface((1920/2,300))
map_overlay_surface = pygame.Surface((1920/2,1080),pygame.SRCALPHA)
map_overlay_surface.fill((0,0,0,0))

class Timer:
    def __init__(self, delay_seconds):
        self.delay = delay_seconds
        self.start_time = None
        self.finished = False

    def start(self):
        self.start_time = time.time()
        self.finished = False

    def check(self):
        if self.start_time is None:
            return False
        if not self.finished and time.time() - self.start_time >= self.delay:
            self.finished = True
            return True
        return False

import pygame
import math

def draw_heading_line(surface, start_pos, heading_deg, length=30, color=(255, 255, 0), width=3):
    """
    Draws a line pointing in a given heading.

    Parameters:
        surface (pygame.Surface): Surface to draw on.
        start_pos (tuple): Starting point (x, y).
        heading_deg (float): Heading in degrees (0 = right/East, 90 = down/South).
        length (float): Length of the line.
        color (tuple): Line color (R,G,B).
        width (int): Line width in pixels.
        arrowhead (bool): Whether to draw an arrowhead at the end.
        arrow_size (int): Size of the arrowhead.
    """
    x0, y0 = start_pos
    heading_rad = math.radians(heading_deg)

    # Compute end point
    x1 = x0 + length * math.cos(heading_rad)
    y1 = y0 + length * math.sin(heading_rad)

    # Draw main line
    pygame.draw.line(surface, color, (x0, y0), (x1, y1), width)


contact_possible_type_list = {
    "Biological": ["Whale", "Dolphin", "Krill"],
    "Air": ["Aircraft", "Helicopter", "Unknown"],
    "Land": ["Fixed Site", "Vehicle", "Unknown"],
    "Submarine": ["Kilo", "Akula", "Delta", "Borei", "Yasen", "Astute", "Vanguard", "Trafalgar"],
    "Surface-Ship": ["Destroyer", "Frigate", "Carrier", "Civilian", "Unknown"],
    "Unknown": ["Unknown"]
}
spectrogram_marker_type_list = ["Marks Off", "Submarine", "Mil Surface", "Civ Surface", "Biological"]
spectrogram_marker_class_list = {
    "Marks Off": ["None"],
    "Submarine": ["Kilo", "Akula", "Delta IV", "Borei", "Yasen", "Astute", "Vanguard", "Trafalgar", "Emitter"],
    "Mil Surface": ["Destroyer", "Frigate", "Carrier", "Warship", "USV"],
    "Civ Surface": ["Fishing", "Yacht", "Tug", "Ferry", "Tanker", "Cargo"],
    "Biological": ["Whale", "Dolphin", "Krill"]
}
spectrogram_marker_frequencies = {
    ("Submarine", "Kilo"): [250, 1000, 1500],
    ("Submarine", "Akula"): [350, 620, 1500, 2500],
    ("Submarine", "Delta IV"): [500, 640, 2000, 2800],
    ("Submarine", "Borei"): [300, 680, 1500, 2500],
    ("Submarine", "Yasen"): [500, 660, 1700, 3000],
    ("Submarine", "Astute"): [420, 740, 1650, 3200],
    ("Submarine", "Vanguard"): [280, 700, 1250, 2300],
    ("Submarine", "Trafalgar"): [380, 720, 1450, 2700],
    ("Submarine", "Emitter"): [500, 1000, 1500],
    ("Mil Surface", "Destroyer"): [120, 245, 980, 1850, 2400],
    ("Mil Surface", "Frigate"): [105, 215, 820, 1650, 2400],
    ("Mil Surface", "Carrier"): [60, 125, 360, 720, 2400],
    ("Mil Surface", "Warship"): [100, 205, 760, 2400],
    ("Mil Surface", "USV"): [175, 700, 2600],
    ("Civ Surface", "Fishing"): [95, 185, 740, 2100],
    ("Civ Surface", "Yacht"): [145, 520, 1180, 2100],
    ("Civ Surface", "Tug"): [80, 160, 620, 2100],
    ("Civ Surface", "Ferry"): [115, 235, 900, 2100],
    ("Civ Surface", "Tanker"): [55, 110, 410, 2100],
    ("Civ Surface", "Cargo"): [70, 140, 480, 2100],
    ("Biological", "Whale"): [95, 180, 360, 720, 1400, 2200, 3200],
    ("Biological", "Dolphin"): [],
    ("Biological", "Krill"): []
}
contact_identity_options = ["P", "U", "F", "?F", "N", "S", "H"]
contact_identity_labels = {
    "P": "Pending",
    "U": "Unknown",
    "F": "Friendly",
    "?F": "Assumed Friendly",
    "N": "Neutral",
    "S": "Suspect",
    "H": "Hostile"
}
contact_identity_colours = {
    "P": (214, 200, 96),
    "U": (230, 206, 110),
    "F": (96, 178, 236),
    "?F": (120, 205, 225),
    "N": (112, 196, 118),
    "S": (232, 142, 72),
    "H": (226, 88, 80)
}
contact_country_options = [
    "Unknown", "United States", "United Kingdom", "Russia", "China", "France", "Germany",
    "Norway", "Denmark", "Canada", "Australia", "India", "Japan", "Neutral", "Civilian"
]

selected_contact = None
torpedo_designated_contact = None
contact_context_last_text = ""
contact_status_dropdown = None
contact_country_dropdown = None
contact_context_user_closed = False
xbt_panel_visible = False
xbt_panel_selected_label = None
xbt_panel_select_dropdown = None
ray_trace_mode = "OFF"
ray_trace_source_buoy = None
ray_trace_result = None
ray_trace_status_text = "Ray trace idle."

contact_context_panel = pygame_gui.elements.UIPanel(
    relative_rect=pygame.Rect((8, 578), (930, 414)),
    manager=manager
)
contact_context_image = pygame_gui.elements.UIImage(
    relative_rect=pygame.Rect((0, 0), (928, 412)),
    image_surface=pygame.Surface((928, 412)),
    manager=manager,
    container=contact_context_panel
)
torpedo_designate_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((530, 180), (190, 26)),
    text="TORPEDO TARGET",
    manager=manager,
    container=contact_context_panel
)
contact_lines_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((730, 180), (190, 26)),
    text="LINES ON",
    manager=manager,
    container=contact_context_panel
)
ship_stop_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((530, 314), (190, 26)),
    text="STOP SHIP",
    manager=manager,
    container=contact_context_panel
)
ship_heading_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((530, 284), (60, 26)),
    manager=manager,
    container=contact_context_panel
)
ship_heading_entry.set_allowed_characters(['0','1','2','3','4','5','6','7','8','9'])
ship_heading_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((594, 284), (126, 26)),
    text="SET HEADING",
    manager=manager,
    container=contact_context_panel
)
ship_speed_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((730, 284), (60, 26)),
    manager=manager,
    container=contact_context_panel
)
ship_speed_entry.set_allowed_characters(['0','1','2','3','4','5','6','7','8','9','.'])
ship_speed_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((794, 284), (126, 26)),
    text="SET SPEED",
    manager=manager,
    container=contact_context_panel
)
ship_deck_lock_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((662, 374), (126, 26)),
    text="LOCK DECK",
    manager=manager,
    container=contact_context_panel
)
ship_resume_route_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((530, 374), (126, 26)),
    text="RESUME ROUTE",
    manager=manager,
    container=contact_context_panel
)
ship_route_speed_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((730, 314), (60, 26)),
    manager=manager,
    container=contact_context_panel
)
ship_route_speed_entry.set_allowed_characters(['0','1','2','3','4','5','6','7','8','9','.'])
ship_route_speed_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((794, 314), (126, 26)),
    text="ROUTE SPEED",
    manager=manager,
    container=contact_context_panel
)
ship_spawn_aft_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((794, 374), (126, 26)),
    text="SPAWN AFT",
    manager=manager,
    container=contact_context_panel
)
contact_route_entry = pygame_gui.elements.UITextEntryLine(
    placeholder_text="Type or paste a route",
    relative_rect=pygame.Rect((530, 344), (260, 26)),
    manager=manager,
    container=contact_context_panel
)
contact_route_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((794, 344), (126, 26)),
    text="SET ROUTE",
    manager=manager,
    container=contact_context_panel
)
datalink_label = pygame_gui.elements.UILabel(
    relative_rect=pygame.Rect((530, 284), (390, 26)),
    text="WEB DATALINK: steered by the website",
    manager=manager,
    container=contact_context_panel
)
datalink_label.hide()
sim_object_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((794, 232), (126, 26)),
    text="CHANGE",
    manager=manager,
    container=contact_context_panel
)
sim_object_button.hide()
contact_delete_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((764, 7), (80, 26)),
    text="DELETE",
    manager=manager,
    container=contact_context_panel
)
contact_context_close_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((850, 7), (70, 26)),
    text="CLOSE",
    manager=manager,
    container=contact_context_panel
)
contact_type_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=list(contact_possible_type_list.keys()),
    starting_option="Unknown",
    relative_rect=pygame.Rect((530, 616), (180, 30)),
    manager=manager,
    expansion_height_limit=180
)
contact_class_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=contact_possible_type_list["Unknown"],
    starting_option="Unknown",
    relative_rect=pygame.Rect((720, 616), (205, 30)),
    manager=manager,
    expansion_height_limit=180
)
contact_status_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=contact_identity_options,
    starting_option="P",
    relative_rect=pygame.Rect((530, 656), (180, 30)),
    manager=manager,
    expansion_height_limit=180
)
contact_country_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=contact_country_options,
    starting_option="Unknown",
    relative_rect=pygame.Rect((720, 656), (205, 30)),
    manager=manager,
    expansion_height_limit=180
)
contact_context_panel.hide()
torpedo_designate_button.hide()
contact_lines_button.hide()
ship_stop_button.hide()
ship_heading_entry.hide()
ship_heading_button.hide()
ship_speed_entry.hide()
ship_speed_button.hide()
ship_deck_lock_button.hide()
ship_resume_route_button.hide()
ship_route_speed_entry.hide()
ship_route_speed_button.hide()
ship_spawn_aft_button.hide()
contact_route_entry.hide()
contact_route_button.hide()
contact_delete_button.hide()
contact_context_close_button.hide()
contact_type_dropdown.hide()
contact_class_dropdown.hide()
contact_status_dropdown.hide()
contact_country_dropdown.hide()
register_ui_element(contact_context_panel, contact_context_panel.relative_rect)

xbt_tab_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((8, 578), (72, 26)),
    text="XBT",
    manager=manager,
    tool_tip_text="Open XBT temperature and sound-speed profile panel."
)
xbt_panel_close_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((862, 584), (64, 26)),
    text="CLOSE",
    manager=manager
)
xbt_raytrace_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((88, 584), (104, 26)),
    text="RAY POINT",
    manager=manager,
    tool_tip_text="Click a point to trace rays from the selected XBT using the selected XBT profile."
)
xbt_raytrace_clear_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((198, 584), (70, 26)),
    text="CLEAR",
    manager=manager
)
xbt_panel_select_dropdown = pygame_gui.elements.UIDropDownMenu(
    options_list=["None"],
    starting_option="None",
    relative_rect=pygame.Rect((690, 584), (160, 26)),
    manager=manager,
    expansion_height_limit=180
)
xbt_tab_button.change_layer(6)  # stays above the contact panel header
xbt_tab_button.hide()
xbt_panel_close_button.hide()
xbt_raytrace_button.hide()
xbt_raytrace_clear_button.hide()
xbt_panel_select_dropdown.hide()
register_ui_element(xbt_tab_button, xbt_tab_button.relative_rect)
register_ui_element(xbt_panel_close_button, xbt_panel_close_button.relative_rect)
register_ui_element(xbt_raytrace_button, xbt_raytrace_button.relative_rect)
register_ui_element(xbt_raytrace_clear_button, xbt_raytrace_clear_button.relative_rect)
register_ui_element(xbt_panel_select_dropdown, xbt_panel_select_dropdown.relative_rect)

def sync_torpedo_designate_button_style():
    if selected_contact is not None and torpedo_designated_contact is selected_contact:
        torpedo_designate_button.set_text("TARGET SET")
        new_colour = pygame.Color("#99C979")
    else:
        torpedo_designate_button.set_text("TORPEDO TARGET")
        new_colour = pygame.Color("#4d6fa8")
    apply_state_colour(torpedo_designate_button, new_colour)
    torpedo_designate_button.rebuild()



def hide_ship_command_controls():
    sim_object_button.hide()
    datalink_label.hide()
    ship_stop_button.hide()
    ship_heading_entry.hide()
    ship_heading_button.hide()
    ship_speed_entry.hide()
    ship_speed_button.hide()
    ship_deck_lock_button.hide()
    ship_resume_route_button.hide()
    ship_route_speed_entry.hide()
    ship_route_speed_button.hide()
    ship_spawn_aft_button.hide()
    contact_route_entry.hide()
    contact_route_button.hide()


def show_ship_command_controls(update_heading_text=False):
    if contact_is_datalink(selected_contact):
        hide_ship_command_controls()
        sim_object_button.show()
        datalink_label.show()
        ship_deck_lock_button.set_relative_position((530, 314))
        ship_spawn_aft_button.set_relative_position((794, 314))
        if ship_deck_carry_enabled:
            sync_ship_command_controls()
            ship_deck_lock_button.show()
        if not selected_contact_is_friendly_surface_ship():
            ship_spawn_aft_button.show()
        return
    datalink_label.hide()
    sim_object_button.show()
    ship_deck_lock_button.set_relative_position((662, 374))
    ship_spawn_aft_button.set_relative_position((794, 374))
    ship_stop_button.show()
    ship_heading_entry.show()
    ship_heading_button.set_text("SET HEADING")
    ship_heading_button.show()
    ship_speed_entry.show()
    ship_speed_button.show()
    ship_resume_route_button.show()
    ship_route_speed_entry.show()
    ship_route_speed_button.show()
    sync_ship_command_controls(update_heading_text=update_heading_text)
    if ship_deck_carry_enabled:
        ship_deck_lock_button.show()
    else:
        ship_deck_lock_button.hide()
    if selected_contact_is_friendly_surface_ship():
        contact_route_entry.show()
        contact_route_button.show()
        ship_spawn_aft_button.hide()
    else:
        contact_route_entry.hide()
        contact_route_button.hide()
        ship_spawn_aft_button.show()

def sync_ship_command_controls(update_heading_text=False):
    if not selected_contact_is_surface_ship():
        return
    ensure_ship_command_state(selected_contact)
    ship_stop_button.set_text("GET UNDERWAY" if ship_commanded_stopped(selected_contact) else "STOP SHIP")
    deck_locked = ship_deck_lock_is_active_for_contact(selected_contact)
    ship_deck_lock_button.set_text("UNLOCK DECK" if deck_locked else "LOCK DECK")
    deck_colour = pygame.Color("#99C979") if deck_locked else pygame.Color("#4d6fa8")
    apply_state_colour(ship_deck_lock_button, deck_colour)
    ship_deck_lock_button.rebuild()
    if update_heading_text or not ship_heading_entry.get_text().strip():
        ship_heading_entry.set_text(f"{float(getattr(selected_contact, 'commanded_heading', getattr(selected_contact, 'bearing', 0)) or 0) % 360:03.0f}")
    if update_heading_text or not ship_speed_entry.get_text().strip():
        ship_speed_entry.set_text(f"{float(getattr(selected_contact, 'commanded_speed', getattr(selected_contact, 'speed', 0.0)) or 0.0):.1f}")
    if update_heading_text or not ship_route_speed_entry.get_text().strip():
        route_speed = float(getattr(selected_contact, "route_speed_kts", getattr(selected_contact, "commanded_speed", getattr(selected_contact, "speed", 0.0))) or 0.0)
        ship_route_speed_entry.set_text(f"{route_speed:.1f}")
    has_route = len(getattr(selected_contact, "route_waypoints", []) or []) > 1
    ship_resume_route_button.set_text("RESUME ROUTE" if has_route else "NO ROUTE")


def sync_contact_lines_button_style():
    if selected_contact is not None and getattr(selected_contact, "bearing_lines_hidden", False):
        contact_lines_button.set_text("LINES OFF")
        new_colour = pygame.Color("#b13b3b")
    else:
        contact_lines_button.set_text("LINES ON")
        new_colour = pygame.Color("#99C979")
    apply_state_colour(contact_lines_button, new_colour)
    contact_lines_button.rebuild()

def selected_contact_is_surface_ship():
    if selected_contact is None:
        return False
    return (
        getattr(selected_contact, "internal_type", "") == "Surface-Ship" or
        getattr(selected_contact, "classification_type", "") == "Surface-Ship"
    )

def selected_contact_is_friendly_surface_ship():
    if not selected_contact_is_surface_ship():
        return False
    identity = str(getattr(selected_contact, "identity_status", "P") or "P")
    team = str(getattr(selected_contact, "team", "Neutral") or "Neutral")
    return identity in ("F", "?F") or team == "BLUFOR"

def pause_ship_route_for_manual(contact, reason="manual command"):
    if getattr(contact, "route_active", False):
        contact.route_active = False
        contact.route_manual_paused = True
        contact.route_status = f"Route paused: {reason}"
        print(f"Ship track {getattr(contact, 'track_number', '?')} route paused for {reason}")


def contact_is_datalink(contact):
    """Website ships are steered only by the website."""
    return getattr(contact, "source", "") == "Website"


def website_ships_locked(command):
    """Refuse a steering command for a website ship, whoever sent it."""
    @functools.wraps(command)
    def guarded(contact, *args, **kwargs):
        if contact_is_datalink(contact):
            notify(f"{getattr(contact, 'name', 'This ship')} is on the web datalink. Change it on the website.", "warn")
            return False
        return command(contact, *args, **kwargs)
    return guarded


@website_ships_locked
def request_ship_stop(contact):
    ensure_ship_command_state(contact)
    pause_ship_route_for_manual(contact, "speed command")
    if ship_commanded_stopped(contact):
        contact.commanded_speed = max(ship_default_underway_speed_kts, float(getattr(contact, "ship_underway_speed", ship_default_underway_speed_kts) or ship_default_underway_speed_kts))
        print(f"Ship track {getattr(contact, 'track_number', '?')} requested underway at {contact.commanded_speed:.1f} kt")
    else:
        contact.ship_underway_speed = max(ship_default_underway_speed_kts, float(getattr(contact, "speed", 0.0) or 0.0), float(getattr(contact, "commanded_speed", 0.0) or 0.0))
        contact.commanded_speed = 0.0
        current_speed = float(getattr(contact, "speed", 0.0) or 0.0)
        print(f"Ship track {getattr(contact, 'track_number', '?')} requested stop; slowing from {current_speed:.1f} kt")


@website_ships_locked
def request_ship_heading(contact, heading_deg):
    try:
        heading_deg = float(heading_deg) % 360.0
    except (TypeError, ValueError):
        heading_deg = float(getattr(contact, "bearing", 0) or 0) % 360.0
    ensure_ship_command_state(contact)
    pause_ship_route_for_manual(contact, "heading command")
    current_speed = max(0.0, float(getattr(contact, "speed", 0.0) or 0.0))
    if current_speed > 0.2:
        contact.commanded_speed = current_speed
        contact.ship_underway_speed = max(
            current_speed,
            float(getattr(contact, "ship_underway_speed", 0.0) or 0.0),
            float(getattr(contact, "commanded_speed", 0.0) or 0.0)
        )
    contact.commanded_heading = heading_deg
    print(f"Ship track {getattr(contact, 'track_number', '?')} requested heading {heading_deg:03.0f} at {float(getattr(contact, 'commanded_speed', current_speed) or 0.0):.1f} kt")


@website_ships_locked
def request_ship_speed(contact, speed_kts):
    try:
        speed_kts = max(0.0, float(speed_kts))
    except (TypeError, ValueError):
        speed_kts = max(0.0, float(getattr(contact, "commanded_speed", getattr(contact, "speed", 0.0)) or 0.0))
    ensure_ship_command_state(contact)
    pause_ship_route_for_manual(contact, "speed command")
    contact.commanded_speed = speed_kts
    if speed_kts > 0.2:
        contact.ship_underway_speed = speed_kts
    print(f"Ship track {getattr(contact, 'track_number', '?')} requested speed {speed_kts:.1f} kt")


@website_ships_locked
def set_ship_route_speed(contact, speed_kts):
    try:
        speed_kts = max(0.0, float(speed_kts))
    except (TypeError, ValueError):
        speed_kts = max(0.0, float(getattr(contact, "route_speed_kts", getattr(contact, "speed", 0.0)) or 0.0))
    if len(getattr(contact, "route_waypoints", []) or []) < 2:
        print(f"Ship track {getattr(contact, 'track_number', '?')} has no route speed to set")
        return False
    contact.route_speed_kts = speed_kts
    if getattr(contact, "route_active", False):
        contact.commanded_speed = speed_kts
    autosave_ship_route_to_config(contact)
    print(f"Ship track {getattr(contact, 'track_number', '?')} enroute speed set to {speed_kts:.1f} kt")
    return True


@website_ships_locked
def resume_ship_route(contact):
    points = getattr(contact, "route_waypoints", []) or []
    if len(points) < 2:
        print(f"Ship track {getattr(contact, 'track_number', '?')} has no route to resume")
        return False
    speed_kts = max(0.0, float(getattr(contact, "route_speed_kts", getattr(contact, "speed", 0.0)) or 0.0))
    if speed_kts <= 0.0:
        speed_kts = max(ship_default_underway_speed_kts, float(getattr(contact, "ship_underway_speed", 0.0) or 0.0), float(getattr(contact, "speed", 0.0) or 0.0))
        contact.route_speed_kts = speed_kts
    if not getattr(contact, "route_loop", False) and int(getattr(contact, "route_index", 0) or 0) >= len(points) - 1:
        contact.route_index = max(0, len(points) - 2)
    contact.route_active = True
    contact.route_manual_paused = False
    contact.route_status = "Route resumed"
    update_ship_route_following(contact)
    autosave_ship_route_to_config(contact)
    print(f"Ship track {getattr(contact, 'track_number', '?')} resumed route at {speed_kts:.1f} kt")
    return True


def current_aircraft_heading_deg(default=0.0):
    try:
        return float(hdg or default) % 360.0
    except (TypeError, ValueError):
        return float(default) % 360.0


def contact_context_dropdown_rect(kind):
    x, y = {"type": (530, 82), "class": (730, 82), "status": (530, 128), "country": (730, 128)}[kind]
    return pygame.Rect((8 + x, 578 + y), (190, 26))


def identity_option(status):
    return f"{status} - {contact_identity_labels[status]}"


def contact_panel_sections(contact):
    """The details shown on the left of the contact panel."""
    commanded_speed = float(getattr(contact, "commanded_speed", contact.speed) or 0)
    commanded_heading = float(getattr(contact, "commanded_heading", contact.bearing) or 0) % 360
    shadow = getattr(contact, "shadow_status", getattr(contact, "shadow_target_name", "")) or "None"
    identity = [
        ("Type", contact.classification_type),
        ("Class", contact.classification_class),
        ("Country", getattr(contact, "country", "Unknown")),
        ("Team", "Unknown" if contact_is_secret(contact) else getattr(contact, "team", "Neutral")),
    ]
    if contact_is_shown_to_viewer(contact):
        identity.append(("Viewer", f"{contact.name} ({contact.internal_class})"))
    if contact_is_datalink(contact):
        identity.append(("Source", "Web datalink"))
    motion = [
        ("Position", f"{contact.contact_lat:.5f}, {contact.contact_long:.5f}"),
        ("Heading", f"{contact.bearing % 360:03.0f} deg"),
        ("Speed", f"{contact.speed:.1f} kt"),
        ("Depth", f"{contact.depth:.0f} m"),
    ]
    if selected_contact_is_surface_ship():
        motion += [
            ("Ordered", f"{commanded_heading:03.0f} deg at {commanded_speed:.1f} kt"),
            ("Route", f"{getattr(contact, 'route_status', 'No route')} ({float(getattr(contact, 'route_speed_kts', 0.0) or 0.0):.1f} kt)"),
        ]
    if shadow != "None":
        motion.append(("Shadow", shadow))
    sensors = [
        ("Buoys", str(len(contact.detecting_buoys))),
        ("Torpedo", "DESIGNATED" if torpedo_designated_contact is contact else "None"),
    ]
    blades = contact_propulsor_summary(contact)
    if blades != "Blades: N/A":
        sensors.append(("Blades", blades.replace("Blades: ", "")))
    sensors.append(("Tones", contact_tone_summary(contact)))
    return [("IDENTITY", identity), ("MOVEMENT", motion), ("SENSORS", sensors)]


def sim_object_summary(contact):
    """(text, failed) for the SIM OBJECT line. Auto hides the model, which could give the ship away."""
    text = ship_model_pick(contact) or "Auto"
    failed = bool(ship_injections.get(contact.track_number, {}).get("failed"))
    return (f"{text} (not loaded)" if failed else text), failed


def fit_text(font, text, width):
    if font.size(text)[0] <= width:
        return text
    while text and font.size(text + "...")[0] > width:
        text = text[:-1]
    return text + "..."


def wrap_text(font, text, width, max_lines):
    """Words split into lines; the last line is shortened if it won't fit."""
    lines = []
    for word in text.split():
        if lines and font.size(f"{lines[-1]} {word}")[0] <= width:
            lines[-1] += f" {word}"
        else:
            lines.append(word)
    if len(lines) > max_lines:
        lines[max_lines - 1:] = [" ".join(lines[max_lines - 1:])]
    return [fit_text(font, line, width) for line in lines] or [""]


def paint_contact_panel(contact, title, subtitle, identity_status, sections, ship_controls, sim_object):
    surface = pygame.Surface((928, 412))
    surface.fill(TAC_PANEL)
    colour = contact_identity_colours.get(identity_status, contact_identity_colours["P"])
    small = cached_sys_font(TAC_FONT, 13)
    body = cached_sys_font(TAC_FONT, 15)
    heading = cached_sys_font(TAC_FONT, 19, True)

    # The XBT button covers the first 72 pixels of the header.
    pygame.draw.line(surface, TAC_LINE, (0, 39), (928, 39))
    x = 88
    surface.blit(heading.render(title, True, (255, 255, 255)), (x, 10))
    x += heading.size(title)[0] + 14
    badge = contact_identity_labels.get(identity_status, "Pending").upper()
    surface.blit(body.render(badge, True, colour), (x, 20 - body.get_height() // 2))
    x += body.size(badge)[0] + 14
    surface.blit(body.render(fit_text(body, subtitle, 750 - x), True, TAC_TEXT), (x, 20 - body.get_height() // 2))

    def section(label, left, top, width):
        surface.blit(small.render(label, True, TAC_BLUE), (left, top))
        line_left = left + small.size(label)[0] + 8
        pygame.draw.line(surface, TAC_LINE, (line_left, top + 8), (left + width, top + 8))

    y = 50
    for label, rows in sections:
        section(label, 14, y, 490)
        y += 19
        for name, value in rows:
            surface.blit(small.render(name, True, TAC_DIM), (14, y + 1))
            shown = TAC_AMBER if value == "DESIGNATED" else TAC_TEXT
            for line in wrap_text(body, str(value), 400, 2 if name == "Tones" and y < 372 else 1):
                surface.blit(body.render(line, True, shown), (104, y))
                y += 18
        y += 7
    pygame.draw.line(surface, TAC_LINE, (517, 50), (517, 400))

    section("CLASSIFY", 530, 46, 390)
    for text, left, top in (("Type", 530, 65), ("Class", 730, 65), ("Identity", 530, 111), ("Country", 730, 111)):
        surface.blit(small.render(text, True, TAC_DIM), (left, top))
    section("ACTIONS", 530, 162, 390)
    if ship_controls:
        section("SIM OBJECT", 530, 214, 390)
        text, failed = sim_object
        rendered = body.render(fit_text(body, text, 254), True, TAC_AMBER if failed else TAC_TEXT)
        surface.blit(rendered, (530, 245 - rendered.get_height() // 2))
        section("SHIP ORDERS", 530, 266, 390)
    contact_context_image.set_image(surface)


def draw_contact_menu_ui(contact, y):

    contact.type_dropdown = pygame_gui.elements.UIDropDownMenu(
        ["Biological", "Submarine", "Surface-Ship", "Unknown"],
        "Unknown",
        pygame.Rect(570, y + 540, 150, 25),
        manager
    )

    contact.class_dropdown = pygame_gui.elements.UIDropDownMenu(
        contact_possible_type_list["Unknown"],
        "Unknown",
        pygame.Rect(740, y + 540, 150, 25),
        manager
    )

    register_ui_element(contact.type_dropdown, pygame.Rect(570, y + 540, 150, 25))
    register_ui_element(contact.class_dropdown, pygame.Rect(740, y + 540, 150, 25))
    

    contact.ui_created = True
    
contact_menu_font = scaled_sys_font(17)

def draw_contact_menu():
    menu_surface = pygame.Surface((860, 400))
    menu_surface.fill((100,100,20))

    y = 30

    for contact in contacts:
        #if contact.detected:

        # create UI only once
        if contact.ui_drawn == False:
            draw_contact_menu_ui(contact, y)
            contact.ui_drawn = True
        label_strip = contact_menu_font.render(
            f"{'TRACK':<8}{'LAT':<12}{'LONG':<12}{'SPD':<8}{'DEPTH':<8}",
            True,
            (255,255,255)
        )

        contact_strip = contact_menu_font.render(
            f"{contact.track_number:<8}{contact.contact_lat:<12.3f}{contact.contact_long:<12.3f}{contact.speed:<8}{contact.depth:<8}",
            True,
            (255,255,255)
        )
        menu_surface.blit(label_strip, (10,0))
        menu_surface.blit(contact_strip, (10, y))
        y += 30

    data_Surface.blit(menu_surface, (50,540))


def contact_tone_summary(contact):
    parts = []
    for tone in getattr(contact, "tones", []):
        if tone.label == "FMCW":
            continue
        parts.append(f"{tone.label}: {tone.freq:.0f}Hz")
    return ", ".join(parts) if parts else "None"


def contact_propulsor_summary(contact):
    blade_count = getattr(contact, "blade_count", None)
    shaft_rate = getattr(contact, "shaft_rate_hz", None)
    blade_rate = getattr(contact, "blade_rate_hz", None)
    if not blade_count or shaft_rate is None or blade_rate is None:
        return "Blades: N/A"
    return f"Blades: {blade_count} | Shaft: {shaft_rate:.1f} Hz | Blade: {blade_rate:.1f} Hz"

def reset_contact_classification(contact):
    contact.classification_type = "Unknown"
    contact.classification_class = "Unknown"
    contact.identity_status = "P"


def apply_player_team_identity(contact):
    """Contacts on the player's own team spawn already identified as friendly.

    Without this, a BLUFOR ship spawned for a BLUFOR player showed up as an
    unknown/pending track. Operator classifications are left untouched.
    """
    if getattr(contact, "source", "") == "WebSub":
        return  # identity is shared with other players, so it would give the sub away
    team = str(getattr(contact, "team", "") or "").upper()
    if not team or team != str(MULTIPLAYER_TEAM or "").upper():
        return
    if getattr(contact, "operator_classified", False):
        return
    if getattr(contact, "identity_status", "P") not in ("P", "U"):
        return
    contact.classification_type = getattr(contact, "internal_type", "") or "Unknown"
    contact.classification_class = getattr(contact, "internal_class", "") or "Unknown"
    contact.identity_status = "F"
    contact.operator_classified = True


def mark_contact_detected_unknown(contact):
    contact.detected = True
    if not getattr(contact, "operator_classified", False):
        reset_contact_classification(contact)


def update_contact_context_panel():
    global contact_context_last_text

    if selected_contact is None:
        contact_context_panel.hide()
        torpedo_designate_button.hide()
        contact_lines_button.hide()
        hide_ship_command_controls()
        contact_delete_button.hide()
        contact_context_close_button.hide()
        contact_type_dropdown.hide()
        contact_class_dropdown.hide()
        contact_status_dropdown.hide()
        contact_country_dropdown.hide()
        contact_context_last_text = ""
        return

    if contact_context_user_closed:
        contact_context_panel.hide()
        torpedo_designate_button.hide()
        contact_lines_button.hide()
        hide_ship_command_controls()
        contact_delete_button.hide()
        contact_context_close_button.hide()
        contact_type_dropdown.hide()
        contact_class_dropdown.hide()
        contact_status_dropdown.hide()
        contact_country_dropdown.hide()
        return

    if not contact_is_radar_visible(selected_contact):
        contact_context_panel.hide()
        torpedo_designate_button.hide()
        contact_lines_button.hide()
        hide_ship_command_controls()
        contact_delete_button.hide()
        contact_context_close_button.hide()
        contact_type_dropdown.hide()
        contact_class_dropdown.hide()
        contact_status_dropdown.hide()
        contact_country_dropdown.hide()
        contact_context_last_text = ""
        return

    contact_context_panel.show()
    torpedo_designate_button.show()
    contact_lines_button.show()
    if selected_contact_is_surface_ship():
        show_ship_command_controls()
    else:
        hide_ship_command_controls()
    contact_delete_button.hide()
    contact_context_close_button.show()
    sync_torpedo_designate_button_style()
    sync_contact_lines_button_style()
    contact_type_dropdown.show()
    contact_class_dropdown.show()
    contact_status_dropdown.show()
    contact_country_dropdown.show()
    identity_status = getattr(selected_contact, "identity_status", "P")
    title_text = f"TRACK {selected_contact.track_number}"
    if contact_is_shown_to_viewer(selected_contact):
        subtitle = selected_contact.name
    else:
        subtitle = f"{selected_contact.classification_type} / {selected_contact.classification_class}"
    ship_controls = selected_contact_is_surface_ship()
    sections = contact_panel_sections(selected_contact)
    shown = (title_text, subtitle, identity_status, sections, ship_controls, sim_object_summary(selected_contact))
    if shown != contact_context_last_text:
        paint_contact_panel(selected_contact, *shown)
        contact_context_last_text = shown


def set_selected_contact(contact):
    global selected_contact, contact_type_dropdown, contact_class_dropdown, contact_status_dropdown, contact_country_dropdown, contact_context_user_closed, xbt_panel_visible

    selected_contact = contact
    contact_context_user_closed = False
    xbt_panel_visible = False
    xbt_panel_close_button.hide()
    if "xbt_raytrace_button" in globals():
        xbt_raytrace_button.hide()
    if "xbt_raytrace_clear_button" in globals():
        xbt_raytrace_clear_button.hide()
    if xbt_panel_select_dropdown is not None:
        xbt_panel_select_dropdown.hide()
    contact_context_panel.show()
    torpedo_designate_button.show()
    contact_lines_button.show()
    if selected_contact_is_surface_ship():
        show_ship_command_controls(update_heading_text=True)
    else:
        hide_ship_command_controls()
    contact_delete_button.hide()
    contact_context_close_button.show()
    sync_torpedo_designate_button_style()

    selected_type = getattr(contact, "classification_type", "Unknown")
    selected_class = getattr(contact, "classification_class", "Unknown")
    selected_status = getattr(contact, "identity_status", "P")
    selected_country = getattr(contact, "country", "Unknown")
    if selected_status not in contact_identity_options:
        selected_status = "P"
        contact.identity_status = selected_status
    if selected_country not in contact_country_options:
        selected_country = "Unknown"
        contact.country = selected_country
    class_options = contact_possible_type_list.get(selected_type, contact_possible_type_list["Unknown"])
    if selected_class not in class_options:
        selected_class = class_options[0]
        contact.classification_class = selected_class

    contact_type_dropdown.kill()
    contact_class_dropdown.kill()
    contact_status_dropdown.kill()
    contact_country_dropdown.kill()

    contact_type_dropdown = pygame_gui.elements.UIDropDownMenu(
        options_list=list(contact_possible_type_list.keys()),
        starting_option=selected_type,
        relative_rect=contact_context_dropdown_rect("type"),
        manager=manager,
        expansion_height_limit=180
    )
    contact_class_dropdown = pygame_gui.elements.UIDropDownMenu(
        options_list=class_options,
        starting_option=selected_class,
        relative_rect=contact_context_dropdown_rect("class"),
        manager=manager,
        expansion_height_limit=180
    )
    contact_status_dropdown = pygame_gui.elements.UIDropDownMenu(
        options_list=[identity_option(status) for status in contact_identity_options],
        starting_option=identity_option(selected_status),
        relative_rect=contact_context_dropdown_rect("status"),
        manager=manager,
        expansion_height_limit=180
    )
    contact_country_dropdown = pygame_gui.elements.UIDropDownMenu(
        options_list=contact_country_options,
        starting_option=selected_country,
        relative_rect=contact_context_dropdown_rect("country"),
        manager=manager,
        expansion_height_limit=180
    )
    update_contact_context_panel()


def internal_mouse_pos(screen_pos):
    x = (screen_pos[0] - display_viewport_rect.x) / max(0.0001, display_scale_x)
    y = (screen_pos[1] - display_viewport_rect.y) / max(0.0001, display_scale_y)
    return pygame.Vector2(x, y)


def update_ui_manager_mouse_position():
    """Keep pygame_gui hover/scroll hit testing in internal-canvas space."""
    position = internal_mouse_pos(pygame.mouse.get_pos())
    manager.mouse_position = (round(position.x), round(position.y))


# pygame_gui normally overwrites mouse_position from the physical window on
# every update. Our UI is rendered on the 1920x1080 internal canvas, so use
# the translated cursor position instead.
manager._update_mouse_position = update_ui_manager_mouse_position


def ui_event_for_internal_canvas(event):
    """Map pointer event coordinates to pygame_gui's 1920x1080 canvas."""
    if not hasattr(event, "pos"):
        return event

    event_data = dict(event.dict)
    position = internal_mouse_pos(event.pos)
    event_data["pos"] = (round(position.x), round(position.y))
    if "rel" in event_data:
        event_data["rel"] = (
            round(event_data["rel"][0] / max(0.0001, display_scale)),
            round(event_data["rel"][1] / max(0.0001, display_scale)),
        )
    return pygame.event.Event(event.type, event_data)


def find_contact_at_internal_pos(internal_pos):
    if internal_pos.x < LEFT_PANEL_WIDTH:
        return None

    map_pos = pygame.Vector2(internal_pos.x - LEFT_PANEL_WIDTH, internal_pos.y)
    click_radius = int(16 * map_overlay_symbol_scale())

    for contact in reversed(contacts):
        if not contact_is_radar_visible(contact):
            continue
        if any(tone.label == "FMCW" for tone in getattr(contact, "tones", [])):
            continue

        if display_mode == "RADAR":
            radar_width, radar_height = map_surf.get_size()
            center = pygame.Vector2(radar_width / 2, radar_height / 2)
            radar_radius = min(radar_width, radar_height) * 0.43
            radar_range_nm = radar_range_options[radar_range_index]
            pixels_per_nm = radar_radius / radar_range_nm
            rotation_deg = hdg if radar_orientation == "TRACK" else 0
            player_world = pygame.Vector2(latlong_to_pix(player_pos.x, player_pos.y))
            contact_world = pygame.Vector2(latlong_to_pix(contact.contact_lat, contact.contact_long))
            contact_pos = radar_point_from_world(contact_world, player_world, center, pixels_per_nm, rotation_deg)
            if center.distance_to(contact_pos) > radar_radius:
                continue
        else:
            contact_pos = pygame.Vector2(map_layer.translate_point(latlong_to_pix(contact.contact_lat, contact.contact_long)))

        if map_pos.distance_to(contact_pos) <= click_radius:
            return contact

    return None


def draw_sub_line(surf, color, center, radius, start_angle_deg, end_angle_deg, width=1):
    # Convert degrees → radians
    start_angle = math.radians(start_angle_deg)
    end_angle   = math.radians(end_angle_deg)

    # Calculate endpoints
    x1 = center[0] + radius * math.cos(start_angle)
    y1 = center[1] + radius * math.sin(start_angle)
    x2 = center[0] + radius * math.cos(end_angle)
    y2 = center[1] + radius * math.sin(end_angle)

   
    converted_x1,converted_y1 = map_layer.translate_point((x1,y1))
    converted_x2,converted_y2 = map_layer.translate_point((x2,y2))
    

    # Draw the 3 wedge edges
    """     pygame.draw.line(surf, color, center, (x1, y1), width)
        pygame.draw.line(surf, color, center, (x2, y2), width)
        pygame.draw.line(surf, color, (x1, y1),(x2, y2), width)  """

    return converted_x1,converted_y1,converted_x2,converted_y2 


def bearing_path_screen(lat_value, lon_value, bearing_deg, length_nm, steps=12):
    """Screen points along a true bearing.

    The map stretches east-west and long bearings curve on it, so each point is
    worked out on the globe instead of with a straight screen angle.
    """
    points = []
    for step in range(steps + 1):
        end_lat, end_lon = destination_from_bearing(lat_value, lon_value, bearing_deg, length_nm * step / steps)
        # Stay on the same side of the date line as the buoy.
        if end_lon - lon_value > 180:
            end_lon -= 360
        elif end_lon - lon_value < -180:
            end_lon += 360
        points.append(map_layer.translate_point(latlong_to_pix(end_lat, end_lon)))
    return points


map_wedge_layer = None


def draw_map_bearing_detection(surface, world_pos, bearing_deg, uncertainty_deg, colour=(255, 80, 80)):
    """The map version of draw_radar_bearing_detection(): same look, same range."""
    global map_wedge_layer
    lat_value, lon_value = pix_to_latlong(world_pos[0], world_pos[1])
    length_nm = radar_range_options[radar_range_index]
    if uncertainty_deg <= 1.0:
        pygame.draw.lines(surface, colour, False, bearing_path_screen(lat_value, lon_value, bearing_deg, length_nm), 1)
        return

    uncertainty_deg = min(85.0, max(2.0, uncertainty_deg))
    left = bearing_path_screen(lat_value, lon_value, bearing_deg - uncertainty_deg, length_nm)
    right = bearing_path_screen(lat_value, lon_value, bearing_deg + uncertainty_deg, length_nm)
    centre = bearing_path_screen(lat_value, lon_value, bearing_deg, length_nm * 0.88)
    if map_wedge_layer is None or map_wedge_layer.get_size() != surface.get_size():
        map_wedge_layer = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
    map_wedge_layer.fill((0, 0, 0, 0))
    pygame.draw.polygon(map_wedge_layer, (*colour, 16), left + right[::-1])
    surface.blit(map_wedge_layer, (0, 0))
    pygame.draw.lines(surface, colour, False, left, 1)
    pygame.draw.lines(surface, colour, False, right, 1)
    pygame.draw.line(surface, colour, left[-1], right[-1], 1)
    pygame.draw.lines(surface, (255, 135, 135), False, centre, 1)


def calc_bearing_uncert(highest_db, db_min=0, db_max=100, min_deg=1.0, max_deg=135.0, new_uncertainty = None):
    """
    Calculate bearing uncertainty in degrees based on highest received dB using a linear mapping.
    
    Parameters:
        highest_db : float
            Highest received signal level in dB.
        db_min : float
            Minimum expected dB (worst-case signal).
        db_max : float
            Maximum expected dB (best-case signal).
        min_deg : float
            Minimum possible uncertainty (best-case).
        max_deg : float
            Maximum possible uncertainty (worst-case).
    
    Returns:
        float: Bearing uncertainty in degrees.

    """
    # Clamp highest_db to expected range
    highest_db = max(db_min, min(highest_db, db_max))
    
    # Normalize between 0 and 1
    norm = (highest_db - db_min) / (db_max - db_min)
    
    # Linear mapping: higher dB → smaller uncertainty
    uncertainty = min_deg + (1.0 - norm) * (max_deg - min_deg)
    
    if uncertainty <= 30:
        new_uncertainty = 0
        

    return new_uncertainty if new_uncertainty is not None else uncertainty

colour_array = ["red"] * 512


class Active_Sonobuoy(pygame.sprite.Sprite):
    """Active DICASS-style buoy that emits a swept-frequency ping."""

    def __init__(self, position, depth, image, i, channel, start_freq, end_freq, sweep_time, source_db):
        super().__init__()
        self.image = pygame.Surface((1,1), pygame.SRCALPHA)
        self.image.fill((0,0,0,0))
        self.gap_time = 2
        self.icon_image = image.copy()
        self.rect = self.image.get_rect(center=position)
        self.x = position[0]
        self.y = position[1]
        self.line = None
        self.rect.x = position[0]
        self.rect.y = position[1]
        self.depth = depth
        self.corrected_range = None
        self.array_position = None
        self.db = None
        self.freq = None
        end_angle = math.radians(90)
        self.colour = colour_array[i]
        self.channel = channel       
        labele = font.render(str(self.channel),False,self.colour) 
        width, height = labele.get_size()
        new_label_size = width*1.1,height*1.3
        self.label = pygame.transform.scale(labele, new_label_size)


        self.start_khz = start_freq
        self.end_khz = end_freq
        self.sweep_time = sweep_time
        self.source_db = source_db
        self.bandwidth = end_freq - start_freq
        self.sweep_start_time = time.time()

    def update(self):
        self.icon_image.blit(self.label,(17,0))
        screen_pos = map_layer.translate_point(pygame.Vector2(self.x, self.y))

        self.icon_rect = self.icon_image.get_rect(center=screen_pos)
        map_overlay_surface.blit(self.icon_image, self.icon_rect)
    def generate_active_sonar_ping(self):
        """
        Generates one full active sonar cycle:
            - Sweep phase (ping)
            - Silent listen phase

        Returns:
            transmitting (bool)
            freq_hz (float or None)
            amplitude_db (float or None)
            progress (0-1 within sweep, or None if silent)
        """

        now = time.time()

        # Total cycle = transmit + silence
        total_cycle = self.sweep_time + self.gap_time

        elapsed = now - self.sweep_start_time

        # Reset cycle cleanly
        if elapsed >= total_cycle:
            self.sweep_start_time = now
            elapsed = 0

        # ----------------------------
        # SILENT PHASE
        # ----------------------------
        if elapsed > self.sweep_time:
            return False, 300, 0, 0

        # ----------------------------
        # TRANSMIT PHASE
        # ----------------------------
        progress = elapsed / self.sweep_time

        # Phase boundaries (45 / 45 / 10)
        phase1_end = 0.45
        phase2_end = 0.90

        base_start = self.start_khz
        base_end   = self.start_khz + self.bandwidth

        final_start = base_end * 1.1
        final_end   = final_start + self.bandwidth

        amplitude = self.source_db

        if progress <= phase1_end:
            local = progress / phase1_end
            freq_khz = base_start + (base_end - base_start) * local
            amplitude *= local  # fade in

        elif progress <= phase2_end:
            freq_khz = base_end
            amplitude = self.source_db

        else:
            local = (progress - phase2_end) / (1.0 - phase2_end)
            freq_khz = final_start + (final_end - final_start) * local
            amplitude *= (1.0 - local)  # fade out

        freq_hz = freq_khz * 1000

        return True, freq_hz, amplitude, progress

    def beat_frequency(self, target_range_nm, relative_velocity_m_s=0):
        """
        Estimate beat frequency for target at range and velocity (triangular FMCW).
        Uses only parameters from __init__: start_khz, end_khz, sweep_time.
        Returns beat frequency in kHz (realistic for small ranges).
        """
        c = 1500.0  # speed of sound in m/s
        R = target_range_nm * 1852.0  # nm -> meters

        # Convert kHz -> Hz for slope calculation
        start_hz = self.start_khz * 1e3
        end_hz = self.end_khz * 1e3
        slope_hz_per_s = (end_hz - start_hz) / self.sweep_time  # Hz/s

        # Time delay for round trip
        tau_range = 2 * R / c  # seconds
        f_range_hz = slope_hz_per_s * tau_range

        # Doppler contribution
        f_doppler_hz = slope_hz_per_s * (2 * relative_velocity_m_s / c) * self.sweep_time

        # Return in kHz
        return ((f_range_hz + f_doppler_hz) / 1e3) / 10


# --- Dipping sonars: Plessey Type 2069 (Sea King HAS5/HAS6) and FLASH (EH10) ---
# The helicopter hovers at about 40 ft and lowers the sonar body on a 700 ft
# cable. The cable is measured from the aircraft, so 660 ft is the deepest it
# gets at a 40 ft hover. Both sonars share the same figures for now. Range, pulse and winch figures are game values.
DIPPER_HOVER_FT = 40.0
DIPPER_HOVER_MIN_FT = 20.0
DIPPER_HOVER_MAX_FT = 60.0
DIPPER_HOVER_MAX_KT = 10.0
DIPPER_BREAK_FT = 80.0  # past these the sonar is winched in by itself
DIPPER_BREAK_KT = 15.0
DIPPER_BREAK_GRACE_S = 3.0
DIPPER_CABLE_FT = 700.0
DIPPER_WINCH_FT_S = 15.0
DIPPER_RANGE_NM = 8.0
DIPPER_SEND_SECONDS = 0.5
DIPPER_LOST_SECONDS = 10.0  # the host drops another player's sonar after this silence


class DippingSonar(Active_Sonobuoy):
    """Active sonar on a cable. It follows the aircraft and pings when the winch is still."""

    def __init__(self, position, image, i, channel, owner="", sonar_name=DIPPER_NAMES[0]):
        super().__init__(position, 0.0, image, i, channel, 9.3, 9.5, 1.0, 200)
        self.blank_icon = image
        self.sonar_name = sonar_name if sonar_name in DIPPER_NAMES else DIPPER_NAMES[0]
        self.gap_time = 3
        self.max_range_nm = DIPPER_RANGE_NM
        self.echo_hold_s = self.gap_time + 1.0  # keep the contact on the map between pings
        self.owner = str(owner)
        self.winch = "LOWERING"  # LOWERING, RAISING or "" when still
        self.recovering = False
        self.mode = dipper_mode  # ACTIVE pings, PASSIVE only listens
        self.hydrophone = None
        self.ping_echoes = {}
        self.last_heard = time.time()
        self.last_seq = 0.0

    def set_channel(self, channel):
        """The host gave it another channel: keep any display that shows it."""
        for slot in spectrogram_slot_array:
            if str(slot.selected) == str(self.channel):
                slot.selected = channel
        self.channel = channel
        self.icon_image = self.blank_icon.copy()
        text = font.render(str(channel), False, self.colour)
        self.label = pygame.transform.scale(text, (text.get_width() * 1.1, text.get_height() * 1.3))

    def listening(self):
        """Passive, and still in the water: the winch drowns everything else."""
        return self.mode == "PASSIVE" and not self.winch and self.depth > 0.0

    def ear(self):
        """The hydrophone: a DIFAR that is never dropped, at the sonar's position."""
        if self.hydrophone is None or self.hydrophone.channel != self.channel:
            self.hydrophone = Sonobuoy((self.x, self.y), self.depth, self.blank_icon, 0, self.channel)
        self.hydrophone.x, self.hydrophone.y, self.hydrophone.depth = self.x, self.y, self.depth
        return self.hydrophone

    def generate_active_sonar_ping(self):
        if self.winch or self.mode == "PASSIVE":
            self.sweep_start_time = time.time()
            return False, self.start_khz * 1000, 0, 0
        return super().generate_active_sonar_ping()


def listening_dipper_ears():
    """Hydrophones of every dipping sonar that is listening, also other players'."""
    return [item.ear() for item in active_sono_array if isinstance(item, DippingSonar) and item.listening()]


own_dipper = None
dipper_mode = "ACTIVE"
dipper_fix = None  # (time, lat, lon) for the aircraft's speed
dipper_speed_kt = None
dipper_unsteady_since = None
dipper_last_send = 0.0


def aircraft_height_ft():
    """Height above the sea, or None if the simulator hasn't said."""
    value = plane_altitude_ft if xplane != 1 and plane_altitude_ft is not None else alt
    return None if value is None else float(value)


def update_dipper_speed():
    """Speed over the sea from the positions, so it works with both simulators."""
    global dipper_fix, dipper_speed_kt
    now = time.time()
    if dipper_fix is None or now - dipper_fix[0] > 10.0:
        dipper_fix, dipper_speed_kt = (now, float(lat), float(long)), None
        return
    elapsed = now - dipper_fix[0]
    if elapsed >= 1.0:
        dipper_speed_kt = haversine(dipper_fix[1], dipper_fix[2], float(lat), float(long)) * 3600.0 / elapsed
        dipper_fix = (now, float(lat), float(long))


def aircraft_carries(sonar_name):
    if player_is_ship_or_sub():
        return False
    aircraft = dropdown_value(MULTIPLAYER_AIRCRAFT_TYPE)
    return any(name == sonar_name and aircraft in carriers for name, carriers in DIPPER_SONARS.values())


def aircraft_dipper_selection():
    """The launch bar choice for the sonar this aircraft carries, or None."""
    return next((choice for choice, (name, _) in DIPPER_SONARS.items() if aircraft_carries(name)), None)


def dipper_deploy_problem(selection):
    """Why this sonar can't be lowered now, or None."""
    sonar_name, carriers = DIPPER_SONARS[selection]
    if not aircraft_carries(sonar_name):
        return f"{sonar_name} is only on the {' and '.join(carriers)}. Set AIRCRAFT in the menu."
    height = aircraft_height_ft()
    if height is None or not DIPPER_HOVER_MIN_FT <= height <= DIPPER_HOVER_MAX_FT:
        now_at = "unknown" if height is None else f"{height:.0f} ft"
        return f"Hover at {DIPPER_HOVER_FT:.0f} ft to lower the sonar (now {now_at})."
    if dipper_speed_kt is None:
        return "Checking the hover: try again in a moment."
    if dipper_speed_kt > DIPPER_HOVER_MAX_KT:
        return f"Too fast to lower the sonar: {dipper_speed_kt:.0f} kt, {DIPPER_HOVER_MAX_KT:.0f} kt at most."
    if not sea_depth_at(float(lat), float(long)) and point_is_land(float(lat), float(long)):
        return "The sonar can't be lowered over land."
    if not displayed_channel:
        return "No free channel for the sonar."
    return None


def toggle_dipping_sonar(selection=None):
    """Lower the sonar, or winch it in. The selection defaults to the launch bar's."""
    global own_dipper, dipper_last_send, dipper_unsteady_since
    if own_dipper is not None:
        own_dipper.recovering = not own_dipper.recovering
        notify("Raising the sonar." if own_dipper.recovering else "Lowering the sonar.", "info")
        return
    selection = selection or sono_selection
    problem = dipper_deploy_problem(selection)
    if problem:
        notify(problem, "warn")
        return
    channel = int(displayed_channel)
    own_dipper = DippingSonar(latlong_to_pix(float(lat), float(long)), sonoS_surface, len(active_sono_array), channel, MULTIPLAYER_ID, DIPPER_SONARS[selection][0])
    active_sono_array.append(own_dipper)
    dipper_unsteady_since = None
    dipper_last_send = 0.0
    ensure_sono_channel_option(channel)
    advance_displayed_channel_after_launch(channel)
    for slot in spectrogram_slot_array:
        slot.update_ui()
    notify(f"{own_dipper.sonar_name} going down on channel {channel}.", "info")


def dipper_goal_ft(dipper, height_ft):
    """Depth ordered, limited by the cable and the seabed."""
    if dipper.recovering:
        return 0.0
    goal = min(float(depth), max(0.0, DIPPER_CABLE_FT - max(0.0, height_ft)))
    return min(goal, buoy_depth_on_seabed(dipper, goal * 0.3048) / 0.3048)


def update_dipping_sonar(dt_seconds):
    """Keep the player's own sonar under the aircraft and work the winch."""
    global dipper_unsteady_since, dipper_last_send
    if player_is_ship_or_sub() and own_dipper is None:
        return
    update_dipper_speed()
    dipper = own_dipper
    if dipper is None:
        return
    if not any(item is dipper for item in active_sono_array):
        active_sono_array.append(dipper)
    now = time.time()
    dipper.x, dipper.y = latlong_to_pix(float(lat), float(long))
    dipper.rect.x, dipper.rect.y = dipper.x, dipper.y
    height = aircraft_height_ft() or 0.0
    unsteady = (
        height > DIPPER_BREAK_FT or (dipper_speed_kt or 0.0) > DIPPER_BREAK_KT or
        not aircraft_carries(dipper.sonar_name)
    )
    if not unsteady:
        dipper_unsteady_since = None
    elif dipper_unsteady_since is None:
        dipper_unsteady_since = now
    elif now - dipper_unsteady_since >= DIPPER_BREAK_GRACE_S and not dipper.recovering:
        dipper.recovering = True
        notify("Hover broken: raising the sonar.", "warn")
    goal = dipper_goal_ft(dipper, height)
    # A foot of slack, so a bobbing hover doesn't keep stopping the pings.
    if abs(goal - dipper.depth) > (1.0 if not dipper.winch else 0.01):
        dipper.winch = "LOWERING" if goal > dipper.depth else "RAISING"
        dipper.depth = approach_value(dipper.depth, goal, DIPPER_WINCH_FT_S * max(0.0, dt_seconds))
    else:
        dipper.winch = ""
    if dipper.recovering and dipper.depth <= 0.0:
        stow_dipping_sonar()
        return
    if multiplayer_role == "JOIN" and now - dipper_last_send >= DIPPER_SEND_SECONDS:
        dipper_last_send = now
        send_dipper_state(True)


def stow_dipping_sonar():
    """The sonar is back aboard: free its channel."""
    global own_dipper
    dipper, own_dipper = own_dipper, None
    if multiplayer_role == "JOIN":
        send_dipper_state(False, dipper)
    remove_dipping_sonar(dipper)
    notify("Sonar aboard.", "ok")


def remove_dipping_sonar(dipper):
    global active_sono_array, multiplayer_last_state_broadcast
    active_sono_array = [item for item in active_sono_array if item is not dipper]
    channel = str(dipper.channel)
    if int(dipper.channel) not in deployed_sonobuoy_channels() and channel in sono_channel_array:
        sono_channel_array.remove(channel)
    update_launch_channel_pool()
    for slot in spectrogram_slot_array:
        if str(slot.selected) == channel and channel not in sono_channel_array:
            slot.selected = None
        slot.update_ui()
        slot.sync_listen_button_style()
    multiplayer_last_state_broadcast = 0.0


def send_dipper_state(active, dipper=None):
    """Tell the host where this player's sonar is."""
    dipper = dipper or own_dipper
    if multiplayer_host_seen is None:
        return
    sock = ensure_multiplayer_socket()
    if sock is None:
        return
    dip_lat, dip_lon = pix_to_latlong(dipper.x, dipper.y)
    payload = json.dumps({
        "kind": "vASW-action", "id": MULTIPLAYER_ID, "action": "dip", "active": active,
        "channel": int(dipper.channel), "lat": dip_lat, "lon": dip_lon,
        "depth": float(dipper.depth), "winch": dipper.winch, "sonar_name": dipper.sonar_name,
        "mode": dipper.mode, "seq": time.time()
    }).encode("utf-8")
    try:
        if active:  # another follows shortly, so a lost one doesn't matter
            send_multiplayer_payload(sock, payload, "dipping sonar")
        else:
            send_multiplayer_action_payload(sock, payload, "dipping sonar")
    except OSError as exc:
        print(f"[MP] dipping sonar update failed: {exc}")


dipper_closed_seq = {}  # player -> newest message handled, so a late one can't bring a stowed sonar back


def apply_multiplayer_dip(packet):
    """Host: another player's dipping sonar."""
    try:
        owner = str(packet["id"])
        seq, dip_lat, dip_lon, dip_depth = (float(packet[key]) for key in ("seq", "lat", "lon", "depth"))
        channel = int(packet["channel"])
    except (KeyError, TypeError, ValueError, OverflowError):
        return
    if not all(math.isfinite(value) for value in (seq, dip_lat, dip_lon, dip_depth)) or owner == MULTIPLAYER_ID:
        return
    if abs(dip_lat) > 90.0 or abs(dip_lon) > 180.0 or seq <= dipper_closed_seq.get(owner, 0.0):
        return
    dipper_closed_seq[owner] = seq
    dipper = next((item for item in active_sono_array if getattr(item, "owner", None) == owner), None)
    if not packet.get("active"):
        if dipper is not None:
            remove_dipping_sonar(dipper)
        return
    if dipper is None:
        update_multiplayer_channel_assignments()
        allowed = channel_range_for_player(owner)
        if not allowed[0] <= channel <= allowed[1] or channel in deployed_sonobuoy_channels():
            channel = first_available_channel_in_range(allowed)
            if channel is None:
                return
        dipper = DippingSonar(latlong_to_pix(dip_lat, dip_lon), sonoS_surface, len(active_sono_array), channel, owner, str(packet.get("sonar_name", "")))
        active_sono_array.append(dipper)
        ensure_sono_channel_option(channel)
        reserve_sono_channel(channel)
        for slot in spectrogram_slot_array:
            slot.update_ui()
    dipper.x, dipper.y = latlong_to_pix(dip_lat, dip_lon)
    dipper.rect.x, dipper.rect.y = dipper.x, dipper.y
    dipper.depth = max(0.0, min(DIPPER_CABLE_FT, dip_depth))
    winch = str(packet.get("winch", ""))
    dipper.winch = winch if winch in ("LOWERING", "RAISING") else ""
    dipper.mode = "PASSIVE" if packet.get("mode") == "PASSIVE" else "ACTIVE"
    dipper.last_heard = time.time()


def drop_lost_dippers():
    """Host: a player who left can't winch their sonar in."""
    if not multiplayer_is_host_role():
        return
    for item in list(active_sono_array):
        if isinstance(item, DippingSonar) and item is not own_dipper and time.time() - item.last_heard > DIPPER_LOST_SECONDS:
            remove_dipping_sonar(item)


class Sonobuoy(pygame.sprite.Sprite):
    """Passive buoy: listens for contact tones and draws bearing uncertainty."""

    def __init__(self, position, depth, image, i, channel):
        super().__init__()
        self.image = pygame.Surface((1,1), pygame.SRCALPHA)
        self.image.fill((0,0,0,0))

        self.icon_image = image.copy()
        self.rect = self.image.get_rect(center=position)
        self.x = position[0]
        self.y = position[1]
        self.line = None
        self.rect.x = position[0]
        self.rect.y = position[1]
        self.depth = depth
        self.corrected_range = None
        self.array_position = None
        self.db = None
        self.freq = None
        self.ray_array = []
        end_angle = math.radians(90)
        self.colour = colour_array[i]
        self.channel = channel       
        labele = font.render(str(self.channel),False,self.colour) 
        width, height = labele.get_size()
        new_label_size = width*1.1,height*1.3
        self.label = pygame.transform.scale(labele, new_label_size)
        self.hot = False
        self.range_circle = False
        self.bearing_lines_visible = True
        self.detections = []
        self.detected_contact = None
        self.bearing = 0
        self.next_detection_update = time.time() + random.uniform(0, DIFAR_DETECTION_UPDATE_INTERVAL_SEC)

    def update(self, offset, draw_map=True):
        now = time.time()
        should_refresh_detections = now >= getattr(self, "next_detection_update", 0.0)

        if should_refresh_detections:
            update_interval = DIFAR_DETECTION_UPDATE_INTERVAL_SEC if channel_is_selected_or_listened(self.channel) else DIFAR_HIDDEN_DETECTION_UPDATE_INTERVAL_SEC
            self.next_detection_update = now + update_interval + random.uniform(0, DIFAR_DETECTION_UPDATE_JITTER_SEC)
            candidate_detections = []
            sono_lat, sono_lon = pix_to_latlong(self.x, self.y)

            for contact in contacts:
                if is_dicass_ping_contact(contact) or not contact.tones:
                    continue

                contact_range_nm = haversine(
                    contact.contact_lat,
                    contact.contact_long,
                    sono_lat,
                    sono_lon
                )

                strongest_tone = None
                received_db = None
                best_snr = None
                path = seabed_path(contact.contact_lat, contact.contact_long, sono_lat, sono_lon)
                for tone in contact.tones:
                    tone_received_db = difar_received_db(
                        tone.db,
                        contact_range_nm,
                        tone.freq,
                        getattr(contact, "depth", 0),
                        buoy_depth_m(self),
                        path
                    )
                    tone_snr = tone_received_db - difar_background_noise_db(tone.freq)
                    if tone_snr < DIFAR_MIN_SNR_DB:
                        continue
                    if best_snr is None or tone_snr > best_snr:
                        received_db = tone_received_db
                        best_snr = tone_snr
                        strongest_tone = tone

                if strongest_tone is None or received_db is None or best_snr is None:
                    continue

                bearing = haversine_bearing(
                    sono_lat,
                    sono_lon,
                    contact.contact_lat,
                    contact.contact_long
                )
                uncert = calc_difar_bearing_uncert_from_snr(best_snr, contact_range_nm)
                if uncert < 90:
                    candidate_detections.append({
                        "contact": contact,
                        "bearing": bearing,
                        "db": received_db,
                        "snr": best_snr,
                        "freq": doppler_shifted_frequency(strongest_tone.freq, contact, sono_lat, sono_lon),
                        "uncert": uncert
                    })

            candidate_detections.extend(iter_passive_active_difar_detections(sono_lat, sono_lon))

            candidate_detections.sort(key=lambda detection: detection["db"], reverse=True)
            self.detections = []
            for candidate in candidate_detections:
                masked = False
                for existing in self.detections:
                    bearing_gap = abs((candidate["bearing"] - existing["bearing"] + 180) % 360 - 180)
                    occlusion_width = max(
                        DIFAR_BEARING_RESOLUTION_DEG,
                        min(18.0, max(candidate["uncert"], existing["uncert"]) * 0.5)
                    )
                    if bearing_gap <= occlusion_width and candidate["snr"] <= existing["snr"] + 3.0:
                        masked = True
                        break
                if not masked:
                    self.detections.append(candidate)
                    if len(self.detections) >= DIFAR_MAX_DETECTIONS_PER_BUOY:
                        break

            alert_new_buoy_contacts(self)
            strongest = self.detections[0] if self.detections else None
            self.db = strongest["db"] if strongest else None
            self.detected_contact = strongest["contact"] if strongest else None
            self.bearing = strongest["bearing"] if strongest else 0
            self.hot = any(detection["uncert"] == 0 for detection in self.detections)

        if not draw_map:
            return super().update()

        if bearing_lines_visible and getattr(self, "bearing_lines_visible", True):
            for detection in self.detections:
                if getattr(detection.get("contact"), "bearing_lines_hidden", False):
                    continue
                draw_map_bearing_detection(
                    map_overlay_surface, (self.x, self.y), detection["bearing"], detection.get("uncert", 0)
                )
        self.icon_image.blit(self.label,(17,0))

        screen_pos = map_layer.translate_point(pygame.Vector2(self.x, self.y))
        self.icon_rect = self.icon_image.get_rect(center=screen_pos)
        if self.range_circle:
            # A circle on the globe is an ellipse on this map.
            east, north = pixels_per_nm_axes_at(pygame.Vector2(self.x, self.y))
            radius_x = max(1, int(DIFAR_REFERENCE_RANGE_NM * east * map_layer.zoom))
            radius_y = max(1, int(DIFAR_REFERENCE_RANGE_NM * north * map_layer.zoom))
            circle_rect = pygame.Rect(0, 0, radius_x * 2, radius_y * 2)
            circle_rect.center = screen_pos
            pygame.draw.ellipse(map_overlay_surface, (0, 255, 0), circle_rect, 1)

        map_overlay_surface.blit(self.icon_image, self.icon_rect)
        self.icon_image
        return super().update()
        
torp_array = []


def world_distance_nm(pos_a, pos_b):
    """Distance between two world-map pixel positions, measured in nautical miles."""
    lat_a, lon_a = pix_to_latlong(pos_a.x, pos_a.y)
    lat_b, lon_b = pix_to_latlong(pos_b.x, pos_b.y)
    return haversine(lat_a, lon_a, lat_b, lon_b)


def pixels_per_nm_at(pos):
    """Local map scale used only to convert an NM step into world pixels."""
    one_pixel_east = pygame.Vector2(pos.x + 1, pos.y)
    nm_per_pixel = world_distance_nm(pos, one_pixel_east)
    if nm_per_pixel <= 0:
        return 1
    return 1 / nm_per_pixel


def pixels_per_nm_axes_at(pos):
    """Return local east-west and north-south map scales in pixels per NM."""
    pos = pygame.Vector2(pos)
    east_nm_per_pixel = world_distance_nm(pos, pygame.Vector2(pos.x + 1, pos.y))
    north_nm_per_pixel = world_distance_nm(pos, pygame.Vector2(pos.x, pos.y + 1))
    return (
        1 / east_nm_per_pixel if east_nm_per_pixel > 0 else 1.0,
        1 / north_nm_per_pixel if north_nm_per_pixel > 0 else 1.0,
    )


def draw_dotted_line(surface, colour, start, end, width=1, dash_length=8, gap_length=6):
    start = pygame.Vector2(start)
    end = pygame.Vector2(end)
    delta = end - start
    distance = delta.length()
    if distance <= 0:
        return

    direction = delta / distance
    travelled = 0
    while travelled < distance:
        dash_start = start + direction * travelled
        dash_end = start + direction * min(travelled + dash_length, distance)
        pygame.draw.line(surface, colour, dash_start, dash_end, width)
        travelled += dash_length + gap_length


def draw_dotted_circle(surface, colour, center, radius, width=1, dash_degrees=7, gap_degrees=5):
    if radius <= 0:
        return

    center = pygame.Vector2(center)
    angle = 0
    while angle < 360:
        start_angle = math.radians(angle)
        end_angle = math.radians(min(angle + dash_degrees, 360))
        start = (
            center.x + math.sin(start_angle) * radius,
            center.y - math.cos(start_angle) * radius
        )
        end = (
            center.x + math.sin(end_angle) * radius,
            center.y - math.cos(end_angle) * radius
        )
        pygame.draw.line(surface, colour, start, end, width)
        angle += dash_degrees + gap_degrees


def draw_dotted_ellipse(surface, colour, center, radius_x, radius_y, width=1, dash_degrees=7, gap_degrees=5):
    """Draw a dotted ellipse for a geographic circle on an equirectangular map."""
    if radius_x <= 0 or radius_y <= 0:
        return
    center = pygame.Vector2(center)
    angle = 0
    while angle < 360:
        start_angle = math.radians(angle)
        end_angle = math.radians(min(angle + dash_degrees, 360))
        start = (center.x + math.sin(start_angle) * radius_x, center.y - math.cos(start_angle) * radius_y)
        end = (center.x + math.sin(end_angle) * radius_x, center.y - math.cos(end_angle) * radius_y)
        pygame.draw.line(surface, colour, start, end, width)
        angle += dash_degrees + gap_degrees


class Torpedo:
    """Stingray torpedo that homes on the nearest contact with a chosen tone."""

    def __init__(self, position, target_frequency, launch_heading, image, seeker_mode="PASSIVE"):
        self.pos = pygame.Vector2(position)
        self.target_frequency = float(target_frequency)
        self.seeker_mode = seeker_mode
        self.heading = launch_heading
        self.display_heading = launch_heading
        self.image = pygame.transform.smoothscale(image.copy(), (32, 32))
        self.speed_kts = 45
        self.hit_radius_nm = 0.08
        self.active = True
        self.finished = False
        self.detonated = False
        self.detonation_started = 0
        self.impact_display_time = 4.0
        self.max_run_time = 45
        self.max_turn_rate_deg_s = 28.0 if seeker_mode == "ACTIVE" else 18.0
        self.launch_time = time.time()
        self.target = None
        self.destroyed_target = None
        self.trail = []
        self.last_target_track = None
        self.last_passive_track_print = {}

    def passive_contact_trackable(self, contact):
        if not getattr(contact, "tones", None):
            return False
        contact_pos = pygame.Vector2(latlong_to_pix(contact.contact_lat, contact.contact_long))
        distance_nm = world_distance_nm(self.pos, contact_pos)
        best_snr = None
        best_frequency_error = None
        path = seabed_path(*pix_to_latlong(self.pos.x, self.pos.y), contact.contact_lat, contact.contact_long)
        for tone in contact.tones:
            frequency_error = abs(tone.freq - self.target_frequency)
            if frequency_error > max(180.0, self.target_frequency * 0.22):
                continue
            received_db = difar_received_db(
                tone.db,
                distance_nm,
                tone.freq,
                getattr(contact, "depth", 0),
                getattr(contact, "depth", 0),  # the torpedo dives to its target
                path
            )
            snr = received_db - difar_background_noise_db(tone.freq)
            if best_snr is None or snr > best_snr:
                best_snr = snr
                best_frequency_error = frequency_error
        if best_snr is None:
            return False
        if best_snr < 8.0:
            track_number = getattr(contact, "track_number", "----")
            now = time.time()
            if now - self.last_passive_track_print.get(track_number, 0.0) > 3.0:
                self.last_passive_track_print[track_number] = now
                print(
                    f"[TORP PASSIVE] lost/ignored track {track_number} "
                    f"SNR {best_snr:.1f} dB at {distance_nm:.2f} NM"
                )
            return False
        return True

    def find_target(self, contact_list):
        best_contact = None
        best_score = None
        designated = globals().get("torpedo_designated_contact")

        if designated in contact_list and not is_dicass_ping_contact(designated):
            if self.seeker_mode == "ACTIVE" or self.passive_contact_trackable(designated):
                self.target = designated
                self.last_target_track = getattr(designated, "track_number", None)
                return

        for contact in contact_list:
            if is_dicass_ping_contact(contact):
                continue

            contact_pos = pygame.Vector2(latlong_to_pix(contact.contact_lat, contact.contact_long))
            distance = world_distance_nm(self.pos, contact_pos)
            if self.seeker_mode == "ACTIVE":
                score = distance
            else:
                if not self.passive_contact_trackable(contact):
                    continue
                frequency_error = min(abs(tone.freq - self.target_frequency) for tone in contact.tones)
                score = distance + (frequency_error * 0.001)

            if best_score is None or score < best_score:
                best_score = score
                best_contact = contact

        if self.seeker_mode == "PASSIVE" and self.target is not None and best_contact is None:
            print(f"[TORP PASSIVE] lost target {getattr(self.target, 'track_number', '----')} after quieting/evasion")
        self.target = best_contact
        self.last_target_track = getattr(best_contact, "track_number", None) if best_contact is not None else None

    def update(self, dt_seconds, contact_list, draw_map=True):
        global selected_contact, torpedo_designated_contact

        if self.finished:
            return

        if self.detonated:
            if draw_map:
                self.draw_impact()
            if time.time() - self.detonation_started > self.impact_display_time:
                self.finished = True
            return

        if time.time() - self.launch_time > self.max_run_time:
            self.finished = True
            return

        step_nm = (self.speed_kts / 3600) * dt_seconds
        self.find_target(contact_list)
        if self.target is None:
            # No acoustic target yet: run straight from the launch heading so
            # the weapon still visibly leaves the aircraft.
            step_pixels = step_nm * pixels_per_nm_at(self.pos)
            self.pos.x += math.sin(math.radians(self.heading)) * step_pixels
            self.pos.y += -math.cos(math.radians(self.heading)) * step_pixels
            append_fading_trail(self, self.pos, max_points=40)
            if draw_map:
                self.draw()
            return

        target_pos = pygame.Vector2(latlong_to_pix(self.target.contact_lat, self.target.contact_long))
        distance_nm = world_distance_nm(self.pos, target_pos)
        desired_heading = haversine_bearing(
            pix_to_latlong(self.pos.x, self.pos.y)[0],
            pix_to_latlong(self.pos.x, self.pos.y)[1],
            self.target.contact_lat,
            self.target.contact_long
        )
        heading_error = (desired_heading - self.heading + 180) % 360 - 180
        max_turn = self.max_turn_rate_deg_s * dt_seconds
        self.heading = (self.heading + max(-max_turn, min(max_turn, heading_error))) % 360

        if distance_nm <= self.hit_radius_nm:
            self.destroyed_target = self.target
            self.target.detected = False
            self.target.broadcasting = False
            if selected_contact is self.target:
                selected_contact = None
            if torpedo_designated_contact is self.target:
                torpedo_designated_contact = None
            if self.target in contacts:
                destroyed_track = getattr(self.target, "track_number", None)
                if destroyed_track is not None:
                    remove_injected_ship(destroyed_track)
                contacts.remove(self.target)
            self.target = None
            self.detonated = True
            self.detonation_started = time.time()
            return

        step_pixels = step_nm * pixels_per_nm_at(self.pos)
        self.pos.x += math.sin(math.radians(self.heading)) * step_pixels
        self.pos.y += -math.cos(math.radians(self.heading)) * step_pixels

        append_fading_trail(self, self.pos, max_points=40)
        if draw_map:
            self.draw()

    def draw(self):
        draw_fading_trail(map_overlay_surface, self.trail, map_layer.translate_point, (120, 210, 255), 2)

        screen_pos = map_layer.translate_point(self.pos)
        pygame.draw.circle(map_overlay_surface, (120, 210, 255), screen_pos, 10, 1)

        # Bearing pointer from the torpedo nose. This is drawn in overlay/screen
        # space, but the bearing itself comes from geographic target geometry.
        display_error = (self.heading - self.display_heading + 180) % 360 - 180
        self.display_heading = (self.display_heading + max(-6.0, min(6.0, display_error))) % 360
        pointer_end = (
            screen_pos[0] + math.sin(math.radians(self.display_heading)) * 34,
            screen_pos[1] - math.cos(math.radians(self.display_heading)) * 34
        )
        pygame.draw.line(map_overlay_surface, (255, 230, 120), screen_pos, pointer_end, 2)

        draw_target = self.target if self.target is not None else self.destroyed_target
        if draw_target is not None:
            target_pos = pygame.Vector2(latlong_to_pix(draw_target.contact_lat, draw_target.contact_long))
            target_screen_pos = map_layer.translate_point(target_pos)
            draw_dotted_line(map_overlay_surface, (255, 230, 120), screen_pos, target_screen_pos, 1)
            pygame.draw.circle(map_overlay_surface, (255, 230, 120), target_screen_pos, 18, 2)
            pygame.draw.line(
                map_overlay_surface,
                (255, 230, 120),
                (target_screen_pos[0] - 24, target_screen_pos[1]),
                (target_screen_pos[0] + 24, target_screen_pos[1]),
                1
            )
            pygame.draw.line(
                map_overlay_surface,
                (255, 230, 120),
                (target_screen_pos[0], target_screen_pos[1] - 24),
                (target_screen_pos[0], target_screen_pos[1] + 24),
                1
            )
            lock_label = font.render("LOCK", False, (255, 230, 120))
            map_overlay_surface.blit(lock_label, (target_screen_pos[0] + 12, target_screen_pos[1] - 28))

        rect = self.image.get_rect(center=screen_pos)
        map_overlay_surface.blit(self.image, rect)

    def draw_impact(self):
        screen_pos = map_layer.translate_point(self.pos)
        elapsed = time.time() - self.detonation_started
        draw_fading_trail(map_overlay_surface, self.trail, map_layer.translate_point, (120, 210, 255), 2)
        radius = int(12 + elapsed * 24)
        pygame.draw.circle(map_overlay_surface, (255, 230, 120), screen_pos, radius, 2)
        pygame.draw.circle(map_overlay_surface, (255, 110, 80), screen_pos, max(3, radius // 3), 1)
        pygame.draw.line(map_overlay_surface, (255, 230, 120), (screen_pos[0] - 12, screen_pos[1]), (screen_pos[0] + 12, screen_pos[1]), 2)
        pygame.draw.line(map_overlay_surface, (255, 230, 120), (screen_pos[0], screen_pos[1] - 12), (screen_pos[0], screen_pos[1] + 12), 2)

def launch_torp():
    global sonoArmed
    if sonoArmed == True:
        play_launch_sound()
        launch_pos = latlong_to_pix(player_pos.x, player_pos.y)
        torp_array.append(Torpedo(launch_pos, selected_torpedo_frequency, hdg, torpedo_surface, selected_torpedo_mode))
        sonoArmed = False
        sync_arm_button_style()




sono_duration = 5000  
        
sono_channel_array = ["None"]
active_sonobuoy = False
pending_sono_launch_channel = None
xbt_exists = False
timer = Timer(0.1 * 60)

def launch_xbt():
    global sonoArmed, xbt_counter, latest_xbt_profile, xbt_panel_selected_label
    global xbt_exists
    if sonoArmed == True:
        play_launch_sound()
        xbt_channel = displayed_channel
        bt_sono = pygame.Vector2(latlong_to_pix(player_pos.x, player_pos.y))
        spawn_splash(bt_sono)
        spawn_msfs_splash(player_pos.x, player_pos.y)
        xbt_counter += 1
        xbt_label = f"CH {xbt_channel}"
        xbt_profile = XBT(player_pos.x, player_pos.y, seabed_depth, position=bt_sono, label=xbt_label)
        xbt_profile.update()
        latest_xbt_profile = xbt_profile
        xbt_profiles[xbt_label] = xbt_profile
        xbt_array.append(bt_sono)
        sonoArmed = False
        sync_arm_button_style()
        xbt_exists = True
        xbt_panel_selected_label = xbt_label
        if contact_context_panel.visible:
            update_xbt_panel_selector()  # don't cover the contact being worked on
        else:
            open_xbt_panel(xbt_label)
        advance_displayed_channel_after_launch(xbt_channel)
        timer.start()
            
            
map_path = "Tiled.tmx"
map_surfaces = list()
tmx_data = load_pygame(map_path)

map_surfaces.append((map_surf, map_surf.get_size(), 0))

# create new renderer (camera)

map_surface = pygame.Surface((1920/2,1080),pygame.HWSURFACE | pygame.DOUBLEBUF)                              
map_layer = pyscroll.BufferedRenderer(
    data=pyscroll.data.TiledMapData(tmx_data),
    size=map_surface.get_size(),
    clamp_camera=False,
)
map_width = tmx_data.width * tmx_data.tilewidth
map_height = tmx_data.height * tmx_data.tileheight

full_map = pygame.Surface((map_width, map_height)).convert_alpha()
full_map.fill((0, 0, 0, 0))  # optional transparent background

map_rect = full_map.get_rect()
map_layer.draw(full_map, map_rect)


camera_offset = pygame.Vector2(0, 0)
is_panning = False
last_mouse_pos = pygame.Vector2(0, 0)

map_layer.zoom = 1

map_group = PyscrollGroup(map_layer=map_layer, default_layer=1)


def exact_map_translate(point):
    """World position -> map screen position.

    Replaces the map library's version, which rounds to whole world pixels
    (about 2.7 NM) and so moved symbols off their true place when zoomed in.
    This is the exact reverse of map_screen_pos_to_world().
    """
    return (
        int(round((point[0] - map_centre_x) * map_layer.zoom + map_surf.get_width() / 2)),
        int(round((point[1] - map_centre_y) * map_layer.zoom + map_surf.get_height() / 2)),
    )


map_layer.translate_point = exact_map_translate

def launch_active_sonobuoy():
    global sonoArmed, sono_time_up, active_sonobuoy
    play_launch_sound()
    if sonoArmed == True:

        sono_timer.start()
        active_sonobuoy = True
        
def launch_sonobuoy():
    global sonoArmed, sono_time_up
    play_launch_sound()

    
    if sonoArmed == True:
        active_sonobuoy = False
        sono_timer.start()



def arm_sonobuoy():
    global sonoArmed
    sonoArmed = not sonoArmed
    sync_arm_button_style()

    
    


def freq_to_x(freq, max_freq=3500, gram_width=450):
    return int((freq / max_freq) * gram_width)


def bearing_hue_colour(bearing_deg, intensity=1.0):
    intensity = max(0.0, min(1.0, float(intensity)))
    colour = pygame.Color(0, 0, 0)
    colour.hsva = (float(bearing_deg) % 360, 100, max(8, int(100 * intensity)), 100)
    return colour


def draw_azigram_colour_key(surface, center=(448, 15), radius=12):
    center_vec = pygame.Vector2(center)
    for bearing in range(0, 360, 4):
        angle = math.radians(bearing)
        end = (
            center_vec.x + math.sin(angle) * radius,
            center_vec.y - math.cos(angle) * radius
        )
        pygame.draw.line(surface, bearing_hue_colour(bearing, 1.0), center_vec, end, 1)
    pygame.draw.circle(surface, (210, 210, 210), center, radius, 1)
    key_font = getattr(draw_azigram_colour_key, "font", None)
    if key_font is None:
        key_font = scaled_sys_font(9, bold=True)
        draw_azigram_colour_key.font = key_font
    for text, pos in (
        ("N", (center[0] - 3, center[1] - radius - 9)),
        ("E", (center[0] + radius + 2, center[1] - 5)),
        ("S", (center[0] - 3, center[1] + radius - 1)),
        ("W", (center[0] - radius - 8, center[1] - 5)),
    ):
        surface.blit(key_font.render(text, False, (220, 220, 220)), pos)


def build_azigram_row(source_row, detections, width=450):
    row = pygame.Surface((width, 1))
    detection_bins = []
    for detection in detections:
        x = int(max(0, min(width - 1, (detection["freq"] / (fs / 2)) * (width - 1))))
        snr = max(DIFAR_MIN_SNR_DB, min(DIFAR_CLEAR_SNR_DB, detection.get("snr", DIFAR_MIN_SNR_DB)))
        snr_intensity = (snr - DIFAR_MIN_SNR_DB) / max(1, DIFAR_CLEAR_SNR_DB - DIFAR_MIN_SNR_DB)
        detection_bins.append((x, detection["bearing"], snr_intensity))

    for x in range(width):
        pixel = source_row.get_at((x, 0))
        amplitude = max(pixel.r, pixel.g, pixel.b) / 255.0

        sin_sum = 0.0
        cos_sum = 0.0
        weight_sum = 0.0
        intensity_boost = 0.0
        for detection_x, bearing, snr_intensity in detection_bins:
            distance = abs(x - detection_x)
            if distance > 18:
                continue
            falloff = math.exp(-((distance / 7.0) ** 2))
            weight = falloff * max(0.05, snr_intensity)
            bearing_rad = math.radians(bearing)
            sin_sum += math.sin(bearing_rad) * weight
            cos_sum += math.cos(bearing_rad) * weight
            weight_sum += weight
            intensity_boost = max(intensity_boost, falloff * snr_intensity)

        if weight_sum > 0:
            bearing = math.degrees(math.atan2(sin_sum, cos_sum)) % 360
            intensity = max(amplitude, 0.18 + 0.82 * intensity_boost)
            colour = bearing_hue_colour(bearing, intensity)
        else:
            if amplitude < 0.025 and random.random() > 0.08:
                colour = pygame.Color(0, 0, 0)
            else:
                noise_bearing = random.uniform(0, 360)
                intensity = max(0.04, min(0.45, amplitude * random.uniform(0.35, 0.9)))
                colour = bearing_hue_colour(noise_bearing, intensity)

        row.set_at((x, 0), colour)

    return row


def channel_has_azigram_slot(channel):
    return any(
        slot.active and
        slot.display_mode == "AZIGRAM" and
        slot.selected not in (None, "None") and
        str(slot.selected).isdigit() and
        int(slot.selected) == int(channel)
        for slot in spectrogram_slot_array
    )


def narrowband_window_for_channel(channel):
    if not is_numeric_channel(channel):
        return None
    channel_int = int(channel)
    windows = []
    for slot in spectrogram_slot_array:
        if (
            slot.active and
            slot.band_mode == "NARROWBAND" and
            is_numeric_channel(slot.selected) and
            int(slot.selected) == channel_int
        ):
            window = slot.current_frequency_window()
            if window is not None:
                windows.append(window)
    if not windows:
        return None
    return min(windows, key=lambda item: item[1] - item[0])


def narrowband_nfft_for_window(window, signal_len):
    if window is None:
        return None
    width_hz = max(1.0, float(window[1] - window[0]))
    if width_hz <= 100:
        target = 32768
    elif width_hz <= 250:
        target = 24576
    elif width_hz <= 500:
        target = 16384
    elif width_hz <= 1000:
        target = 8192
    else:
        target = 4096
    return max(int(signal_len), target)


def is_numeric_channel(value):
    return value is not None and str(value).isdigit()


def channel_is_selected_or_listened(channel):
    if not is_numeric_channel(channel):
        return False
    channel_int = int(channel)
    if own_dipper is not None and int(own_dipper.channel) == channel_int:
        return True
    for slot in spectrogram_slot_array:
        if is_numeric_channel(slot.selected) and int(slot.selected) == channel_int:
            return True
    with listen_audio_lock:
        listening_slot = listening_spectrogram_slot
    return listening_slot is not None and is_numeric_channel(listening_slot.selected) and int(listening_slot.selected) == channel_int


def get_xbt_profile_for_selection(selection):
    if selection in (None, "None"):
        return None
    return xbt_profiles.get(str(selection))


sono_control_surface.fill((5,5,10))


signal = 0


class SpectrogramUI:
    """Scrolling spectrogram image for one deployed sonobuoy."""

    def __init__(self, sono):
        self.sono = sono
        self.ui_surface = pygame.Surface((480,270),masks=(255,255,0))
        self.gram_surface = pygame.Surface((450,200))
        self.azi_surface = pygame.Surface((450,200))
        self.gram_highres_surface = pygame.Surface((1024, 200))
        self.azi_highres_surface = pygame.Surface((1024, 200))
        self.azi_surface.fill((0, 0, 0))
        self.gram_highres_surface.fill((0, 0, 0))
        self.azi_highres_surface.fill((0, 0, 0))
        self.current_time_sec = time.time()
        self.time_window_sec = 1.0  # how much time the spectrogram shows
        self.current_time_sec = time.time()
        self.spec_x, self.spec_y = 15, 30
        self.spec_width, self.spec_height = 450, 200
        self.tick_font = scaled_sys_font(12)
        self.tooltip_font = scaled_sys_font(14)
        self.border_colour = TAC_LINE

    def render_surface(self, display_mode, freq_window=None):
        self.ui_surface.fill(TAC_PANEL)
        pygame.draw.rect(self.ui_surface, self.border_colour, self.ui_surface.get_rect(), 1)
        if freq_window is not None:
            active_plot_surface = self.azi_highres_surface if display_mode == "AZIGRAM" else self.gram_highres_surface
        else:
            active_plot_surface = self.azi_surface if display_mode == "AZIGRAM" else self.gram_surface
        spec_x, spec_y = 15, 64
        spec_width, spec_height = 450, 156
        max_freq = fs / 2
        if freq_window is None:
            low_freq, high_freq = 0.0, max_freq
            src_h = active_plot_surface.get_height()
            src_rect = pygame.Rect(0, max(0, src_h - spec_height), active_plot_surface.get_width(), min(spec_height, src_h))
            plot_image = pygame.transform.smoothscale(active_plot_surface.subsurface(src_rect), (spec_width, spec_height))
            self.ui_surface.blit(plot_image, (spec_x, spec_y))
        else:
            low_freq, high_freq = freq_window
            low_freq = max(0.0, min(float(low_freq), max_freq - 1.0))
            high_freq = max(low_freq + 25.0, min(float(high_freq), max_freq))
            src_w = active_plot_surface.get_width()
            src_h = active_plot_surface.get_height()
            src_left = int((low_freq / max_freq) * src_w)
            src_right = int((high_freq / max_freq) * src_w)
            src_right = max(src_left + 1, min(src_w, src_right))
            src_rect = pygame.Rect(src_left, 0, src_right - src_left, src_h)
            zoomed = pygame.transform.smoothscale(active_plot_surface.subsurface(src_rect), (spec_width, spec_height))
            self.ui_surface.blit(zoomed, (spec_x, spec_y))

        num_freq_ticks = 5 if freq_window is not None else 7
        for i in range(num_freq_ticks + 1):
            x = spec_x + int(i * (spec_width / num_freq_ticks))
            tick_value = int(low_freq + (i / num_freq_ticks) * (high_freq - low_freq))
            pygame.draw.line(self.ui_surface, (200, 200, 200), (x, spec_y + spec_height), (x, spec_y + spec_height + 5), 1)
            label = self.tick_font.render(f"{tick_value}", True, (200, 200, 200))
            self.ui_surface.blit(label, (x - label.get_width() // 2, spec_y + spec_height + 8))

        return self.ui_surface

    def update(self):





        self.latest_row_signal = generate_signal_chunk(
            fs,
            SPECTROGRAM_CHUNK_SECONDS,
            contacts,
            random.randint(60, 85),
            (1, min(3499, fs / 2 - 1)),
            self.sono.channel
        )


        self.latest_row= generate_latest_spectrogram_row(
            self.latest_row_signal,
            fs=fs,
            nperseg=2048,
            noverlap=1536
            )
        narrow_window = narrowband_window_for_channel(self.sono.channel)
        highres_nfft = narrowband_nfft_for_window(narrow_window, len(self.latest_row_signal))
        if highres_nfft is not None:
            self.latest_highres_row = generate_latest_spectrogram_row(
                self.latest_row_signal,
                fs=fs,
                nperseg=min(len(self.latest_row_signal), 4096),
                noverlap=max(0, min(len(self.latest_row_signal), 4096) - 512),
                nfft=highres_nfft
                )
        else:
            self.latest_highres_row = None

            # Scroll left and blit new column
    # Scroll spectrogram surface UP by 1 pixel
        self.gram_surface.scroll(dx=0, dy=-1)

        # Clear the bottom row to avoid artifacts

        #scrolling_spectrogram_surface.fill((255, 0, 0))  # TEMP: force red for debug
        last_save_time = self.current_time_sec
        # Blit the latest row at the bottom (x=0, y=height-1)
        if self.latest_highres_row is not None:
            highres_width = max(1, self.latest_highres_row.get_width())
            if self.gram_highres_surface.get_width() != highres_width:
                self.gram_highres_surface = pygame.Surface((highres_width, self.gram_surface.get_height()))
                self.azi_highres_surface = pygame.Surface((highres_width, self.azi_surface.get_height()))
                self.gram_highres_surface.fill((0, 0, 0))
                self.azi_highres_surface.fill((0, 0, 0))
            self.gram_highres_surface.scroll(dx=0, dy=-1)
            self.gram_highres_surface.blit(self.latest_highres_row, (0, self.gram_highres_surface.get_height() - 1))
        self.scaled_latest_row = pygame.transform.scale(self.latest_row,(450,1))
        if channel_has_azigram_slot(self.sono.channel):
            self.azi_surface.scroll(dx=0, dy=-1)
            pygame.draw.rect(self.azi_surface, (0, 0, 0), pygame.Rect(0, self.azi_surface.get_height() - 1, self.azi_surface.get_width(), 1))
            azigram_row = build_azigram_row(self.scaled_latest_row, getattr(self.sono, "detections", []), 450)
            self.azi_surface.blit(azigram_row, (0, self.azi_surface.get_height() - 1))
            if self.latest_highres_row is not None:
                self.azi_highres_surface.scroll(dx=0, dy=-1)
                pygame.draw.rect(self.azi_highres_surface, (0, 0, 0), pygame.Rect(0, self.azi_highres_surface.get_height() - 1, self.azi_highres_surface.get_width(), 1))
                azigram_highres_row = build_azigram_row(self.latest_highres_row, getattr(self.sono, "detections", []), self.azi_highres_surface.get_width())
                self.azi_highres_surface.blit(azigram_highres_row, (0, self.azi_highres_surface.get_height() - 1))
        if self.sono.hot:
            self.border_colour = (153, 201, 121)

            #self.border_colour = (177, 59, 59) RED COLOUR
        else:
            self.border_colour = TAC_LINE
        self.gram_surface.blit(self.scaled_latest_row, (0, self.gram_surface.get_height() - 1))
        if torpedo_explosion_audible(self.sono.channel):
            pygame.draw.rect(
                self.gram_surface,
                (255, 210, 80),
                pygame.Rect(0, self.gram_surface.get_height() - 8, self.gram_surface.get_width(), 8)
            )
        if water_impact_audible(self.sono.channel):
            pygame.draw.rect(
                self.gram_surface,
                (170, 225, 255),
                pygame.Rect(0, self.gram_surface.get_height() - 5, self.gram_surface.get_width(), 5)
            )
        self.render_surface("SPECTROGRAM")

        #data_Surface.blit(self.ui_surface,(0,0))


def add_manual_azigram_bearing_line(sono, detection):
    if sono is None or detection is None:
        return
    manual_azigram_bearing_lines.append({
        "sono": sono,
        "bearing": float(detection.get("bearing", 0.0)),
        "freq": float(detection.get("freq", 0.0)),
        "label": str(detection.get("label", "AZI")),
        "created": time.time(),
    })
    del manual_azigram_bearing_lines[:-12]


def draw_manual_azigram_bearing_lines_map(surface):
    for item in manual_azigram_bearing_lines:
        sono = item.get("sono")
        if sono not in sono_array:
            continue
        start_world = pygame.Vector2(sono.x, sono.y)
        start_lat, start_lon = pix_to_latlong(start_world.x, start_world.y)
        draw_map_bearing_detection(surface, start_world, item.get("bearing", 0.0), 0.0, (255, 230, 90))
        label_nm = min(DIFAR_BEARING_DISPLAY_LENGTH_NM, radar_range_options[radar_range_index])
        end_screen = bearing_path_screen(start_lat, start_lon, item.get("bearing", 0.0), label_nm, 1)[-1]
        label = font.render(f"{item.get('bearing', 0):03.0f} {item.get('freq', 0):.0f}", False, (255, 230, 90))
        surface.blit(label, (end_screen[0] + 4, end_screen[1] - 8))


def draw_manual_azigram_bearing_lines_radar(surface, center, radar_radius, rotation_deg):
    player_world = pygame.Vector2(latlong_to_pix(player_pos.x, player_pos.y))
    pixels_per_nm = radar_radius / radar_range_options[radar_range_index]
    for item in manual_azigram_bearing_lines:
        sono = item.get("sono")
        if sono not in sono_array:
            continue
        sono_screen = radar_point_from_world(pygame.Vector2(sono.x, sono.y), player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(sono_screen) <= radar_radius:
            draw_radar_bearing_detection(surface, sono_screen, item.get("bearing", 0.0), 0.0, rotation_deg, radar_radius, colour=(255, 230, 90))


#1920,1080            960, 480

class SpectrogramSlot:
    """One visible display slot that can be assigned to a sonobuoy channel."""

    def __init__(self, topleft, index):
        self.topleft = topleft
        self.index = index
        self.selected = None        # which channel is assigned
        self.display_mode = "SPECTROGRAM"
        self.band_mode = "BROADBAND"
        self.narrowband_window = None
        self.narrowband_drag_start_freq = None
        self.narrowband_drag_current_freq = None
        self.narrowband_drag_base_window = None
        self.marker_type = "Marks Off"
        self.marker_class = "None"
        self.active = True          # <-- NEW flag: whether the slot is active
        self._last_in_menu = None
        self.bearing_lines_visible = True
        self.update_ui()
        self.disable_slot_ui()
        self.last_audio_time = 0  # timestamp of last audi
        self.ui_slot_surface = pygame.Surface((480,270))
        self.crosshair_surface = pygame.Surface((480,270))
        self.marker_font = scaled_sys_font(10, bold=True)

        data_Surface.blit(self.ui_slot_surface, topleft)
        self.time_window_sec = 6
        self.class_rects = {
        "Kilo": [freq_to_x(250),freq_to_x(1000),freq_to_x(1500)],
        "Akula": [freq_to_x(350),freq_to_x(1500),freq_to_x(2500)],
        "Delta": [freq_to_x(500),freq_to_x(2000),freq_to_x(2800)],
        "Borei": [freq_to_x(300),freq_to_x(1500),freq_to_x(2500)],
        "Yasen": [freq_to_x(500),freq_to_x(1700),freq_to_x(3000)],
        "Astute": [freq_to_x(420),freq_to_x(1650),freq_to_x(3200)],
        "Vanguard": [freq_to_x(280),freq_to_x(1250),freq_to_x(2300)],
        "Trafalgar": [freq_to_x(380),freq_to_x(1450),freq_to_x(2700)]
        }
    def disable_slot_ui(self):
        # Showing/hiding pygame_gui elements is relatively expensive. Only apply
        # visibility changes when the app actually switches menu/game state.
        if self._last_in_menu == in_menu:
            return
        self._last_in_menu = in_menu

        if not in_menu:
            self.channel_dropdown.show()
            self.scuttle_button.show()

            depth_entry.show()
            launch_button.show()
            arm_button.show()
            auto_buoy_button.show()
            auto_buoy_status_label.show()

            sonobuoy_dropdown.show()
            sync_torpedo_control_visibility()
            self.difar_display_button.show()
            self.band_mode_button.show()
            self.listen_button.show()
            self.toggle_range_circle_button.show()
            self.toggle_bearing_lines_button.show()
            self.marker_type_dropdown.show()
            self.marker_class_dropdown.show()
            controls_panel.show()
            #IN MENU BUTTONS

            simulator_button.hide()

            save_button.hide()
            load_button.hide()
            civilian_traffic_button.hide()
            whale_traffic_button.hide()
            ship_source_website_button.hide()
            ship_source_local_button.hide()

            start_button.hide()
            map_mode_button.show()
            radar_mode_button.show()
            radar_orientation_button.show()
            radar_range_button.show()
            bearing_lines_button.show()
            ship_inject_button.show()


        
        elif in_menu == True:

            self.channel_dropdown.hide()
            self.scuttle_button.hide()
            self.toggle_range_circle_button.hide()
            depth_entry.hide()
            launch_button.hide()
            arm_button.hide()
            auto_buoy_button.hide()
            auto_buoy_status_label.hide()
            controls_panel.hide()

            sonobuoy_dropdown.hide()
            torpedo_mode_label.hide()
            torpedo_mode_dropdown.hide()
            torpedo_freq_label.hide()
            torpedo_frequency_dropdown.hide()
            self.difar_display_button.hide()
            self.band_mode_button.hide()
            self.listen_button.hide()
            self.toggle_bearing_lines_button.hide()
            self.marker_type_dropdown.hide()
            self.marker_class_dropdown.hide()
            #IN MENU BUTTONS
            simulator_button.show()

            start_button.show()
            save_button.show()
            load_button.show()
            civilian_traffic_button.show()
            whale_traffic_button.show()
            ship_source_website_button.show()
            ship_source_local_button.show()
            map_mode_button.hide()
            radar_mode_button.hide()
            radar_orientation_button.hide()
            radar_range_button.hide()
            bearing_lines_button.hide()
            ship_inject_button.hide()







    def update_ui(self):
        channel_options = ["None"] + [option for option in sono_channel_array if option != "None"]
        if self.selected is not None and str(self.selected) not in channel_options:
            self.selected = None

        for e in (
            getattr(self, "channel_dropdown", None),
            getattr(self, "scuttle_button", None),
            getattr(self, "toggle_range_circle_button", None),
            getattr(self, "difar_display_button", None),
            getattr(self, "band_mode_button", None),
            getattr(self, "listen_button", None),
            getattr(self, "toggle_bearing_lines_button", None),
            getattr(self, "marker_type_dropdown", None),
            getattr(self, "marker_class_dropdown", None)
            ):
            
            if e is not None:
                e.kill()

        if self.selected != None:
            self.channel_dropdown = pygame_gui.elements.UIDropDownMenu(
                    channel_options,
                    starting_option=str(self.selected),
                    relative_rect=scale_rect(pygame.Rect((self.topleft[0], self.topleft[1]+1), (70, 25)),screen))
                
        if self.selected == None:
            self.channel_dropdown = pygame_gui.elements.UIDropDownMenu(
            channel_options,
            starting_option="None",
            relative_rect=scale_rect(pygame.Rect((self.topleft[0], self.topleft[1]+1), (72, 25)),screen))
        if self.topleft[1] <= TAC_BAR_H:
            force_dropdown_down(self.channel_dropdown, 220)
        
        
        self.scuttle_button = pygame_gui.elements.UIButton(
            scale_rect(pygame.Rect((self.topleft[0]+398, self.topleft[1]+1), (78, 25)),screen),
            "SCUTTLE"
        )

        self.toggle_range_circle_button = pygame_gui.elements.UIButton(
            scale_rect(pygame.Rect((self.topleft[0]+76, self.topleft[1]+1), (22, 25)),screen),
            "O"
        )
        self.difar_display_button = pygame_gui.elements.UIButton(
            scale_rect(pygame.Rect((self.topleft[0]+102, self.topleft[1]+1), (58, 25)),screen),
            "SPEC" if self.display_mode == "SPECTROGRAM" else "AZI"
        )
        self.listen_button = pygame_gui.elements.UIButton(
            scale_rect(pygame.Rect((self.topleft[0]+164, self.topleft[1]+1), (58, 25)),screen),
            "L"
        )
        self.band_mode_button = pygame_gui.elements.UIButton(
            scale_rect(pygame.Rect((self.topleft[0], self.topleft[1]+29), (128, 24)),screen),
            "BROADBAND" if self.band_mode == "BROADBAND" else "NARROWBAND"
        )
        self.toggle_bearing_lines_button = pygame_gui.elements.UIButton(
            scale_rect(pygame.Rect((self.topleft[0]+134, self.topleft[1]+29), (68, 24)),screen),
            "LINES"
        )
        marker_class_options = spectrogram_marker_class_list.get(self.marker_type, ["None"])
        if self.marker_class not in marker_class_options:
            self.marker_class = marker_class_options[0]
        self.marker_type_dropdown = pygame_gui.elements.UIDropDownMenu(
            spectrogram_marker_type_list,
            starting_option=self.marker_type,
            relative_rect=scale_rect(pygame.Rect((self.topleft[0]+208, self.topleft[1]+29), (132, 24)),screen)
        )
        self.marker_class_dropdown = pygame_gui.elements.UIDropDownMenu(
            marker_class_options,
            starting_option=self.marker_class,
            relative_rect=scale_rect(pygame.Rect((self.topleft[0]+348, self.topleft[1]+29), (128, 24)),screen)
        )
        if self.topleft[1] <= TAC_BAR_H:
            force_dropdown_down(self.marker_type_dropdown, 220)
            force_dropdown_down(self.marker_class_dropdown, 220)
        self.sync_difar_display_button_style()
        self.sync_band_mode_button_style()
        self.sync_bearing_lines_button_style()
        self.sync_listen_button_style()
        # Register the channel dropdown
        register_ui_element(self.channel_dropdown, scale_rect(pygame.Rect((self.topleft[0], self.topleft[1]+1), (72, 25)),screen))
        #Register the range ring button
        register_ui_element(self.toggle_range_circle_button , scale_rect(pygame.Rect((self.topleft[0]+76, self.topleft[1]+1), (22, 25)),screen))
        register_ui_element(self.difar_display_button , scale_rect(pygame.Rect((self.topleft[0]+102, self.topleft[1]+1), (58, 25)),screen))
        register_ui_element(self.listen_button, scale_rect(pygame.Rect((self.topleft[0]+164, self.topleft[1]+1), (58, 25)),screen))
        register_ui_element(self.band_mode_button, scale_rect(pygame.Rect((self.topleft[0], self.topleft[1]+29), (128, 24)),screen))
        register_ui_element(self.toggle_bearing_lines_button, scale_rect(pygame.Rect((self.topleft[0]+134, self.topleft[1]+29), (68, 24)),screen))
        register_ui_element(self.marker_type_dropdown, scale_rect(pygame.Rect((self.topleft[0]+208, self.topleft[1]+29), (132, 24)),screen))
        register_ui_element(self.marker_class_dropdown, scale_rect(pygame.Rect((self.topleft[0]+348, self.topleft[1]+29), (128, 24)),screen))
        # Register the SCUTTLE button
        register_ui_element(self.scuttle_button, scale_rect(pygame.Rect((self.topleft[0]+398, self.topleft[1]+1), (78, 25)),screen))
        self._last_in_menu = None


    def sync_difar_display_button_style(self):
        if not hasattr(self, "difar_display_button"):
            return
        if self.display_mode == "AZIGRAM":
            self.difar_display_button.set_text("AZI")
            new_colour = pygame.Color("#99C979")
        else:
            self.difar_display_button.set_text("SPEC")
            new_colour = pygame.Color("#4d6fa8")
        apply_state_colour(self.difar_display_button, new_colour)
        self.difar_display_button.rebuild()


    def sync_band_mode_button_style(self):
        if not hasattr(self, "band_mode_button"):
            return
        narrow = self.band_mode == "NARROWBAND"
        self.band_mode_button.set_text("NARROWBAND" if narrow else "BROADBAND")
        new_colour = pygame.Color("#99C979") if narrow else pygame.Color("#4d6fa8")
        apply_state_colour(self.band_mode_button, new_colour)
        self.band_mode_button.rebuild()


    def current_frequency_window(self):
        max_freq = fs / 2
        if self.band_mode != "NARROWBAND":
            return None
        if self.narrowband_drag_start_freq is not None and self.narrowband_drag_current_freq is not None:
            low = min(self.narrowband_drag_start_freq, self.narrowband_drag_current_freq)
            high = max(self.narrowband_drag_start_freq, self.narrowband_drag_current_freq)
            return (max(0.0, low), min(max_freq, max(high, low + 25.0)))
        if self.narrowband_window is not None:
            low, high = self.narrowband_window
            return (max(0.0, low), min(max_freq, max(high, low + 25.0)))
        return (0.0, min(max_freq, 1000.0))


    def plot_rect(self):
        return pygame.Rect(self.topleft[0] + 15, self.topleft[1] + 64, 450, 156)


    def screen_pos_to_plot_freq(self, screen_pos):
        internal_pos = internal_mouse_pos(screen_pos)
        internal_x = internal_pos.x
        internal_y = internal_pos.y
        spec_rect = self.plot_rect()
        if not spec_rect.collidepoint(internal_x, internal_y):
            return None
        rel_x = max(0, min(internal_x - spec_rect.left, spec_rect.width - 1))
        window = self.current_frequency_window() if self.band_mode == "NARROWBAND" else None
        if window is None:
            low, high = 0.0, fs / 2
        else:
            low, high = window
        return low + (rel_x / spec_rect.width) * (high - low)


    def full_freq_to_plot_x(self, freq, spec_rect):
        max_freq = fs / 2
        return int(spec_rect.left + (max(0.0, min(float(freq), max_freq)) / max_freq) * spec_rect.width)


    def narrowband_handle_rect(self):
        spec_rect = self.plot_rect()
        return pygame.Rect(spec_rect.left, spec_rect.bottom, spec_rect.width, 36)


    def screen_pos_to_narrowband_handle_freq(self, screen_pos):
        internal_pos = internal_mouse_pos(screen_pos)
        internal_x = internal_pos.x
        internal_y = internal_pos.y
        handle_rect = self.narrowband_handle_rect()
        if not handle_rect.collidepoint(internal_x, internal_y):
            return None
        rel_x = max(0, min(internal_x - handle_rect.left, handle_rect.width - 1))
        return (rel_x / handle_rect.width) * (fs / 2)


    def handle_narrowband_drag_start(self, screen_pos):
        freq = self.screen_pos_to_narrowband_handle_freq(screen_pos)
        if freq is None:
            return False
        self.narrowband_drag_base_window = (0.0, fs / 2)
        self.narrowband_drag_start_freq = freq
        self.narrowband_drag_current_freq = freq
        return True


    def handle_narrowband_drag_motion(self, screen_pos):
        if self.narrowband_drag_start_freq is None:
            return False
        internal_pos = internal_mouse_pos(screen_pos)
        internal_x = internal_pos.x
        handle_rect = self.narrowband_handle_rect()
        internal_x = max(handle_rect.left, min(internal_x, handle_rect.right))
        rel_x = internal_x - handle_rect.left
        self.narrowband_drag_current_freq = (rel_x / handle_rect.width) * (fs / 2)
        return True


    def handle_narrowband_drag_end(self, screen_pos):
        if self.narrowband_drag_start_freq is None:
            return False
        self.handle_narrowband_drag_motion(screen_pos)
        low = min(self.narrowband_drag_start_freq, self.narrowband_drag_current_freq)
        high = max(self.narrowband_drag_start_freq, self.narrowband_drag_current_freq)
        max_freq = fs / 2
        if high - low < 25.0:
            center = (low + high) * 0.5
            low = center - 125.0
            high = center + 125.0
        low = max(0.0, min(low, max_freq - 25.0))
        high = min(max_freq, max(high, low + 25.0))
        self.narrowband_window = (low, high)
        self.narrowband_drag_start_freq = None
        self.narrowband_drag_current_freq = None
        self.narrowband_drag_base_window = None
        return True


    def draw_narrowband_boundaries(self, spec_rect):
        if self.narrowband_drag_start_freq is not None and self.narrowband_drag_current_freq is not None:
            window = (min(self.narrowband_drag_start_freq, self.narrowband_drag_current_freq), max(self.narrowband_drag_start_freq, self.narrowband_drag_current_freq))
        elif self.narrowband_window is not None:
            window = self.narrowband_window
        else:
            window = (0.0, min(fs / 2, 1000.0))
        colour = (255, 230, 90)
        muted = (90, 110, 115)
        label_font = self.marker_font
        handle_y = spec_rect.bottom
        pygame.draw.line(data_Surface, muted, (spec_rect.left, handle_y), (spec_rect.right, handle_y), 1)
        for freq in window:
            x = self.full_freq_to_plot_x(freq, spec_rect)
            handle_points = [(x, handle_y - 8), (x - 6, handle_y + 2), (x + 6, handle_y + 2)]
            pygame.draw.polygon(data_Surface, colour, handle_points)
            pygame.draw.line(data_Surface, colour, (x, handle_y + 2), (x, handle_y + 12), 1)
            label = label_font.render(f"{freq:.0f}", False, colour)
            label_x = max(spec_rect.left, min(x - label.get_width() // 2, spec_rect.right - label.get_width()))
            data_Surface.blit(label, (label_x, handle_y + 13))
        if self.narrowband_drag_start_freq is not None and self.narrowband_drag_current_freq is not None:
            x0 = self.full_freq_to_plot_x(self.narrowband_drag_start_freq, spec_rect)
            x1 = self.full_freq_to_plot_x(self.narrowband_drag_current_freq, spec_rect)
            pygame.draw.line(data_Surface, colour, (x0, handle_y), (x1, handle_y), 3)


    def freq_to_plot_x(self, freq, spec_rect):
        window = self.current_frequency_window()
        max_freq = fs / 2
        if window is None:
            low, high = 0.0, max_freq
        else:
            low, high = window
        if freq < low or freq > high:
            return None
        return int(spec_rect.left + ((freq - low) / max(1.0, high - low)) * spec_rect.width)


    def sync_bearing_lines_button_style(self):
        if not hasattr(self, "toggle_bearing_lines_button"):
            return
        selected_sono = self.get_passive_sonobuoy_for_slot()
        line_state = self.bearing_lines_visible if selected_sono is None else getattr(selected_sono, "bearing_lines_visible", True)
        new_colour = pygame.Color("#99C979") if line_state else pygame.Color("#b13b3b")
        self.toggle_bearing_lines_button.set_text("LINES")
        apply_state_colour(self.toggle_bearing_lines_button, new_colour)
        self.toggle_bearing_lines_button.rebuild()


    def sync_listen_button_style(self):
        if not hasattr(self, "listen_button"):
            return
        active = listening_spectrogram_slot is self
        new_colour = pygame.Color("#99C979") if active else pygame.Color("#4d6fa8")
        self.listen_button.set_text("L")
        apply_state_colour(self.listen_button, new_colour)
        self.listen_button.rebuild()


    def get_passive_sonobuoy_for_slot(self):
        if self.selected in (None, "None") or not is_numeric_channel(self.selected):
            return None

        for sono in sono_array:
            if int(sono.channel) == int(self.selected):
                return sono

        return None


    def get_active_sonobuoy_for_slot(self):
        if self.selected in (None, "None") or not is_numeric_channel(self.selected):
            return None

        for active_sono in active_sono_array:
            if int(active_sono.channel) == int(self.selected):
                return active_sono

        return None


    def get_xbt_for_slot(self):
        return get_xbt_profile_for_selection(self.selected)


    def draw_xbt_profile_panel(self, xbt_profile, slot_rect):
        data_Surface.fill(TAC_PANEL, rect=slot_rect)
        pygame.draw.rect(data_Surface, TAC_LINE, slot_rect, 1)
        title_font = internal_canvas_font(16, bold=True)
        small_font = internal_canvas_font(13)
        depth_now = xbt_profile.probe_depth()
        falling = not xbt_profile.finished()
        data_Surface.blit(title_font.render(f"XBT {xbt_profile.label}", True, TAC_TEXT), (slot_rect.x + 12, slot_rect.y + 66))
        state = f"Falling, {depth_now:.0f} m" if falling else "Complete"
        data_Surface.blit(small_font.render(state, True, TAC_DIM), (slot_rect.x + 12, slot_rect.y + 92))


    def active_sonobuoy_status(self, active_sono):
        now = time.time()
        total_cycle = active_sono.sweep_time + active_sono.gap_time
        elapsed = (now - active_sono.sweep_start_time) % total_cycle
        if getattr(active_sono, "winch", "") or getattr(active_sono, "mode", "ACTIVE") == "PASSIVE":
            return {
                "state": active_sono.winch or "PASSIVE",
                "freq_hz": 0,
                "source_db": 0,
                "progress": 0,
                "cycle_elapsed": 0,
                "total_cycle": total_cycle
            }

        if elapsed > active_sono.sweep_time:
            listen_elapsed = elapsed - active_sono.sweep_time
            return {
                "state": "LISTEN",
                "freq_hz": 0,
                "source_db": 0,
                "progress": listen_elapsed / active_sono.gap_time if active_sono.gap_time else 0,
                "cycle_elapsed": elapsed,
                "total_cycle": total_cycle
            }

        progress = elapsed / active_sono.sweep_time if active_sono.sweep_time else 0
        phase1_end = 0.45
        phase2_end = 0.90
        base_start = active_sono.start_khz
        base_end = active_sono.start_khz + active_sono.bandwidth
        final_start = base_end * 1.1
        final_end = final_start + active_sono.bandwidth
        source_db = active_sono.source_db

        if progress <= phase1_end:
            local = progress / phase1_end
            freq_khz = base_start + (base_end - base_start) * local
            source_db *= local
        elif progress <= phase2_end:
            freq_khz = base_end
        else:
            local = (progress - phase2_end) / (1.0 - phase2_end)
            freq_khz = final_start + (final_end - final_start) * local
            source_db *= (1.0 - local)

        return {
            "state": "TRANSMIT",
            "freq_hz": freq_khz * 1000,
            "source_db": source_db,
            "progress": progress,
            "cycle_elapsed": elapsed,
            "total_cycle": total_cycle
        }


    def marker_frequencies(self):
        if self.marker_type == "Marks Off":
            return []
        return spectrogram_marker_frequencies.get((self.marker_type, self.marker_class), [])


    def draw_frequency_markers(self, spec_rect):
        marker_freqs = self.marker_frequencies()
        if not marker_freqs:
            return

        marker_colour = (255, 190, 65)
        label_colour = (255, 220, 125)
        tick_top = spec_rect.bottom + 2
        tick_bottom = spec_rect.bottom + 12
        for freq in marker_freqs:
            x = self.freq_to_plot_x(freq, spec_rect)
            if x is None:
                continue
            pygame.draw.line(data_Surface, marker_colour, (x, tick_top), (x, tick_bottom), 1)
            pygame.draw.line(data_Surface, label_colour, (x - 4, tick_top), (x + 4, tick_top), 1)
            label = self.marker_font.render(f"{int(freq)}", False, label_colour)
            label_x = max(spec_rect.left, min(x - label.get_width() // 2, spec_rect.right - label.get_width()))
            data_Surface.blit(label, (label_x, tick_bottom + 12))


    def nearest_contact_range_nm(self, active_sono):
        nearest = None
        active_lat, active_lon = pix_to_latlong(active_sono.x, active_sono.y)

        for contact in contacts:
            if any(tone.label == "FMCW" for tone in getattr(contact, "tones", [])):
                continue

            distance = haversine(active_lat, active_lon, contact.contact_lat, contact.contact_long)
            if nearest is None or distance < nearest:
                nearest = distance

        return nearest


    def draw_active_sonobuoy_info(self, active_sono, slot_rect):
        status = self.active_sonobuoy_status(active_sono)
        lat, lon = pix_to_latlong(active_sono.x, active_sono.y)
        nearest = self.nearest_contact_range_nm(active_sono)
        nearest_text = f"{nearest:.1f} NM" if nearest is not None else "NONE"
        clutter_level = bottom_clutter_db(max(0.2, nearest or 3.0), buoy_depth_m(active_sono), max(100.0, status["freq_hz"]))
        panel_colour = (153, 201, 121) if status["state"] == "TRANSMIT" else (92, 96, 98)
        small_font = scaled_sys_font(12)
        title_font = scaled_sys_font(14, bold=True)

        pygame.draw.rect(data_Surface, panel_colour, slot_rect, 1)
        header = title_font.render(f"{getattr(active_sono, 'sonar_name', 'ACTIVE DICASS')}  CH {active_sono.channel}", False, panel_colour)
        data_Surface.blit(header, (slot_rect.x + 12, slot_rect.y + 58))

        rows = [
            f"State: {status['state']}",
            f"Sweep: {active_sono.start_khz:.1f}-{active_sono.end_khz:.1f} kHz",
            f"Now: {status['freq_hz']:.0f} Hz  SL: {status['source_db']:.0f} dB",
            f"Cycle: {status['cycle_elapsed']:.1f}/{status['total_cycle']:.1f}s",
            f"Nearest contact: {nearest_text}",
            f"Layer: {local_water().layer_band()[0]:.0f}-{local_water().layer_band()[1]:.0f} m  Bottom clutter: {clutter_level:.1f} dB",
            f"Depth: {buoy_depth_m(active_sono) / 0.3048:.0f} ft",
            f"Lat {lat:.4f}  Lon {lon:.4f}"
        ]

        for i, text in enumerate(rows):
            label = small_font.render(text, False, (235, 235, 235))
            data_Surface.blit(label, (slot_rect.x + 12, slot_rect.y + 80 + i * 12))

        bar_rect = pygame.Rect(slot_rect.x + 220, slot_rect.y + 62, 230, 8)
        pygame.draw.rect(data_Surface, (35, 40, 42), bar_rect)
        fill_rect = bar_rect.copy()
        fill_rect.width = int(bar_rect.width * max(0, min(1, status["progress"])))
        pygame.draw.rect(data_Surface, panel_colour, fill_rect)
        pygame.draw.rect(data_Surface, TAC_LINE, bar_rect, 1)



    def handle_azigram_right_click(self, screen_pos):
        if self.display_mode != "AZIGRAM" or self.selected in (None, "None") or not is_numeric_channel(self.selected):
            return False
        spectro_to_use = None
        for spectro in spectro_array:
            if int(spectro.sono.channel) == int(self.selected):
                spectro_to_use = spectro
                break
        if spectro_to_use is None:
            return False
        internal_pos = internal_mouse_pos(screen_pos)
        internal_x = internal_pos.x
        internal_y = internal_pos.y
        spec_rect = self.plot_rect()
        if not spec_rect.collidepoint(internal_x, internal_y):
            return False
        rel_x = max(0, min(internal_x - spec_rect.left, spec_rect.width - 1))
        freq_window = self.current_frequency_window()
        if freq_window is None:
            low_freq, high_freq = 0.0, fs / 2
        else:
            low_freq, high_freq = freq_window
        clicked_freq = low_freq + (rel_x / spec_rect.width) * (high_freq - low_freq)
        nearest = None
        nearest_distance = float("inf")
        for detection in getattr(spectro_to_use.sono, "detections", []):
            distance = abs(float(detection.get("freq", 0.0)) - clicked_freq)
            if distance < nearest_distance:
                nearest = detection
                nearest_distance = distance
        if nearest is None or nearest_distance > max(40.0, (high_freq - low_freq) * 0.08):
            return True
        add_manual_azigram_bearing_line(spectro_to_use.sono, nearest)
        return True


    def draw(self):
        if not self.active:
            return

        slot_rect = pygame.Rect(self.topleft[0], self.topleft[1], 480, 270)
        data_Surface.fill(TAC_PANEL, rect=slot_rect)
        pygame.draw.rect(data_Surface, TAC_LINE, slot_rect, 1)

        active_sono = self.get_active_sonobuoy_for_slot()
        if active_sono is not None:
            self.draw_active_sonobuoy_info(active_sono, slot_rect)
            return

        # --- Draw spectrogram if channel selected ---
        spectro_to_use = None
        if self.selected not in (None, "None"):
            for spectro in spectro_array:
                if int(spectro.sono.channel) == int(self.selected):
                    data_Surface.blit(spectro.render_surface(self.display_mode, self.current_frequency_window()), (self.topleft[0], self.topleft[1]))
                    spectro_to_use = spectro
                    break

        if spectro_to_use is None:
            return

        # --- Spectrogram plot rectangle inside slot ---
        spec_x_offset = 15
        spec_y_offset = 64
        spec_width = 450
        spec_height = 156
        spec_rect = pygame.Rect(
            self.topleft[0] + spec_x_offset,
            self.topleft[1] + spec_y_offset,
            spec_width,
            spec_height
        )
        self.draw_frequency_markers(spec_rect)
        self.draw_narrowband_boundaries(spec_rect)

        # --- Mouse position ---
        mouse_x, mouse_y = pygame.mouse.get_pos()

        # --- Convert mouse to INTERNAL coords ---
        internal_mouse = internal_mouse_pos((mouse_x, mouse_y))
        internal_mouse_x = internal_mouse.x
        internal_mouse_y = internal_mouse.y

        # spec_rect is already in the app's internal coordinate space.
        internal_rect = spec_rect

        if internal_rect.collidepoint(internal_mouse_x, internal_mouse_y):

                # --- Relative coords ---
                rel_x = internal_mouse_x - internal_rect.left
                rel_y = internal_mouse_y - internal_rect.top

                rel_x = max(0, min(rel_x, internal_rect.width - 1))
                rel_y = max(0, min(rel_y, internal_rect.height - 1))

                # --- Data conversion ---
                freq_window = self.current_frequency_window()
                if freq_window is None:
                    low_freq, high_freq = 0.0, fs / 2
                else:
                    low_freq, high_freq = freq_window
                x_value_at_mouse = low_freq + (rel_x / internal_rect.width) * (high_freq - low_freq)
                seconds_ago = (1 - rel_y / internal_rect.height) * self.time_window_sec

                # --- Map to spectrogram/azigram plot surface ---
                plot_surface = spectro_to_use.azi_surface if self.display_mode == "AZIGRAM" else spectro_to_use.gram_surface
                surf_w, surf_h = plot_surface.get_size()

                if freq_window is None:
                    surf_x = int((rel_x / internal_rect.width) * surf_w)
                else:
                    surf_x = int((x_value_at_mouse / (fs / 2)) * surf_w)
                surf_y = int((rel_y / internal_rect.height) * surf_h)

                surf_x = max(0, min(surf_x, surf_w - 1))
                surf_y = max(0, min(surf_y, surf_h - 1))

                # --- Read pixel ---
                pixel_color = plot_surface.get_at((surf_x, surf_y))


                display_amplitude = sum(pixel_color[:3]) / (3 * 255)
                dbfs_value = 20 * math.log10(max(display_amplitude, 1e-6))
                # --- Crosshair and readout ---
                cursor_colour = (255, 230, 90)
                pygame.draw.line(
                    data_Surface,
                    cursor_colour,
                    (int(internal_mouse_x), internal_rect.top),
                    (int(internal_mouse_x), internal_rect.bottom),
                    1
                )
                pygame.draw.line(
                    data_Surface,
                    cursor_colour,
                    (internal_rect.left, int(internal_mouse_y)),
                    (internal_rect.right, int(internal_mouse_y)),
                    1
                )

                amplitude_text = f"{display_amplitude:.2f} FS  {dbfs_value:.1f} dBFS"
                if self.display_mode == "AZIGRAM":
                    bearing_text = "--"
                    nearest = None
                    nearest_distance = 999
                    for detection in getattr(spectro_to_use.sono, "detections", []):
                        detection_x_abs = self.freq_to_plot_x(detection["freq"], internal_rect)
                        if detection_x_abs is None:
                            continue
                        detection_x = detection_x_abs - internal_rect.left
                        distance = abs(rel_x - detection_x)
                        if distance < nearest_distance:
                            nearest = detection
                            nearest_distance = distance
                    if nearest is not None and nearest_distance <= 18:
                        bearing_text = f"{nearest['bearing']:.0f} deg"
                    tooltip_text = f"{x_value_at_mouse:.0f} Hz   {amplitude_text}   BRG {bearing_text}   {seconds_ago:.2f}s"
                else:
                    tooltip_text = f"{x_value_at_mouse:.0f} Hz   {amplitude_text}   {seconds_ago:.2f}s"
                tooltip_surf = spectro_to_use.tooltip_font.render(tooltip_text, True, cursor_colour)
                tooltip_bg = pygame.Surface(
                    (tooltip_surf.get_width() + 8, tooltip_surf.get_height() + 6),
                    pygame.SRCALPHA
                )
                tooltip_bg.fill((0, 0, 0, 190))
                tooltip_bg.blit(tooltip_surf, (4, 3))

                tooltip_x = int(min(
                    max(internal_mouse_x + 10, slot_rect.left + 4),
                    slot_rect.right - tooltip_bg.get_width() - 4
                ))
                tooltip_y = int(max(
                    slot_rect.top + 28,
                    internal_mouse_y - tooltip_bg.get_height() - 10
                ))
                data_Surface.blit(tooltip_bg, (tooltip_x, tooltip_y))
spectrogram_slot_position_array = [(0, TAC_BAR_H), (480, TAC_BAR_H), (0, TAC_BAR_H + 270), (480, TAC_BAR_H + 270)]    
spectrogram_slot_array = []
for i,spectrogram_slot_position in enumerate(spectrogram_slot_position_array):
    spectrogram_slot_array.append(SpectrogramSlot(spectrogram_slot_position,i))



        





depth = 90





class Submarine(pygame.sprite.Sprite):
    def __init__(self, sub_pos, prop_noise, pump_noise, cav_noise, prop_noise_db, pump_noise_db, cav_noise_db, depth, source_noise):
        self.image = sub_surface
        self.rect = self.image.get_rect(center=latlong_to_pix(submarine_latitude,submarine_longitude))
        self.x = sub_pos.x
        self.y = sub_pos.y
        self.prop_noise = prop_noise
        self.pump_noise = pump_noise
        self.cav_noise = cav_noise
        self.prop_noise_db = prop_noise_db
        self.pump_noise_db = pump_noise_db
        self.cav_noise_db = cav_noise_db
        self.depth = depth
        self.source_noise = source_noise
        self.angle = 0                # current heading angle in degrees
        self.turn_speed = 2 






class Tone:
    """A tonal source component emitted by a contact, with optional harmonics."""

    def __init__(self, freq, db, label,
                 harmonics=1, harmonic_drop=6):
        
        self.freq = freq
        self.db = db
        self.label = label
        self.received_db = {}
        self.received_freq = {}
        self.harmonics = harmonics          # number of harmonics
        self.harmonic_drop = harmonic_drop  # dB drop per harmonic

    def set_received_db_and_freq(self,sono_channel,received_db,received_freq):
        self.received_db[str(sono_channel)] = received_db
        self.received_freq[str(sono_channel)] = received_freq
    

    def get_components(self,sono_channel):
        components = []
        if str(sono_channel) not in self.received_db:
            return components

        for n in range(1, self.harmonics + 1):

            # Small RPM wobble
            wobble = random.uniform(0.998, 1.002)

            base_freq = self.received_freq.get(str(sono_channel), self.freq)
            freq = base_freq * n * wobble
            db = self.received_db[str(sono_channel)] - (self.harmonic_drop * (n - 1))

            components.append((freq, db))

        return components
    
    def calc_received_db(self,sono_latlong, contact_lat,contact_long):
        sono_lat, sono_lon = pix_to_latlong(sono_latlong[0], sono_latlong[1])
        dist = haversine(contact_lat, contact_long, sono_lat, sono_lon)
        path = seabed_path(contact_lat, contact_long, sono_lat, sono_lon)
        return self.db - difar_transmission_loss(dist, self.freq) - seabed_path_loss(path, dist, self.freq)
        

        
    def __repr__(self):
        return (f"Tone(freq={self.freq:.2f} Hz, db={self.db}"
                f"label={self.label}, harmonics={self.harmonics}, "
                f"harmonic_drop={self.harmonic_drop},received_db ={self.received_db},received_freq ={self.received_freq})")


class WhaleCallTone(Tone):
    """Biological tonal call with a slow swept contour and pulsed amplitude."""

    def __init__(self, freq, db, label, sweep_hz=80, period_sec=7.0, phase=0.0,
                 duty=0.55, harmonics=1, harmonic_drop=7):
        super().__init__(freq, db, label, harmonics=harmonics, harmonic_drop=harmonic_drop)
        self.sweep_hz = sweep_hz
        self.period_sec = max(0.5, period_sec)
        self.phase = phase
        self.duty = max(0.1, min(1.0, duty))

    def get_components(self, sono_channel):
        components = []
        if str(sono_channel) not in self.received_db:
            return components

        now = time.time()
        cycle = ((now / self.period_sec) + self.phase) % 1.0
        if cycle > self.duty:
            return components

        call_progress = cycle / self.duty
        envelope = math.sin(math.pi * call_progress) ** 0.75
        sweep_shape = math.sin((call_progress * math.pi * 1.25) - (math.pi * 0.25))
        base_freq = self.received_freq.get(str(sono_channel), self.freq)
        swept_freq = max(15.0, base_freq + (self.sweep_hz * sweep_shape))
        pulsed_db = self.received_db[str(sono_channel)] - 18.0 + (10.0 * envelope)

        for n in range(1, self.harmonics + 1):
            wobble = random.uniform(0.995, 1.005)
            freq = swept_freq * n * wobble
            db = pulsed_db - (self.harmonic_drop * (n - 1))
            components.append((freq, db))

        return components


class Contact:
    """A moving object in the acoustic world, usually a submarine contact."""

    def __init__(self, name, tones, contact_lat, contact_long, speed, depth, bearing):

        self.name = name
        self.tones = tones
        self.contact_lat = contact_lat
        self.contact_long = contact_long
        self.speed = speed
        self.depth = depth
        self.bearing = bearing
        self.detected = False
        self.detecting_buoys = set()
        self.type_dropdown = None
        self.class_dropdown = None
        self.internal_type = "Sub-surface"
        self.internal_class = self.name
        self.classification_type = "Unknown"
        self.classification_class = "Unknown"
        self.identity_status = "P"
        self.country = "Unknown"
        self.operator_classified = False
        self.gaist_model_title = ""
        self.broadcasting = False
        self.bearing_lines_hidden = False
        self.ui_drawn = False
        self.trail = []
        self.base_tone_dbs = None
        self.behaviour_state = "NORMAL"
        self.behaviour_until = 0.0
        self.evading_torpedo = None
        self.last_behaviour_print = ""
        self.next_evasion_turn_time = 0.0
        self.desired_bearing = bearing
        self.original_speed = speed
        self.target_speed = speed
        self.target_depth = depth
        self.current_acoustic_reduction_db = 0.0
        self.target_acoustic_reduction_db = 0.0
        self.blade_count = None
        self.shaft_rate_hz = None
        self.blade_rate_hz = None
        self.team = "Neutral"
        self.route_waypoints = []
        self.shadow_target_name = ""
        self.shadow_distance_nm = 5.0
        self.route_index = 0
        self.route_active = False
        self.route_loop = False
        self.route_speed_kts = None
        self.route_started_at_utc = None
        self.route_status = "No route"
        # Convert lat/long to pixel position
        x, y = latlong_to_pix(contact_lat, contact_long)

        # FLOAT position (real physics position)
        self.pos = pygame.Vector2(x, y)

        # Rect for drawing and clicking
        self.contact_rect = pygame.Rect(0, 0, 32, 32)


        # Track numbers are how ships are found everywhere (MSFS, orders, multiplayer), so never reuse one.
        in_use = {getattr(other, "track_number", None) for other in globals().get("contacts", [])}
        self.track_number = random.randint(1, 9999)
        for _ in range(50):
            if self.track_number not in in_use:
                break
            self.track_number = random.randint(1, 9999)
    def __iter__(self):
        return iter(self.tones)

    def __len__(self):
        return len(self.tones)

    def move(self, dt_seconds=1/60, nm_per_pix=2.6):

        pix_per_frame = (self.speed / nm_per_pix) * (dt_seconds / 3600.0)

        dx = math.sin(math.radians(self.bearing)) * pix_per_frame
        dy = -math.cos(math.radians(self.bearing)) * pix_per_frame

        # Update FLOAT position
        self.pos.x += dx
        self.pos.y += dy

        # Sync rect to float position
        self.contact_rect.center = (round(self.pos.x), round(self.pos.y))

        # Update lat/long from float position
        self.contact_lat, self.contact_long = pix_to_latlong(
            self.pos.x,
            self.pos.y
        )
    def set_bearing(self, new_bearing_deg):
        """Update the contact's bearing."""
        self.bearing = new_bearing_deg % 360  # keep within 0-359


    def __repr__(self):
        tone_str = "[" + ", ".join(repr(t) for t in self.tones) + "]"
        return f"Contact({self.name}, lat={self.contact_lat:.2f}, lon={self.contact_long:.2f}, tones={tone_str})"
contacts = []


def contact_is_submarine(contact):
    return (
        getattr(contact, "internal_type", "Sub-surface") == "Sub-surface" and
        not is_dicass_ping_contact(contact) and
        hasattr(contact, "tones")
    )


def ensure_contact_base_tones(contact):
    if getattr(contact, "base_tone_dbs", None) is None:
        contact.base_tone_dbs = [tone.db for tone in getattr(contact, "tones", [])]
    if len(contact.base_tone_dbs) != len(getattr(contact, "tones", [])):
        contact.base_tone_dbs = [tone.db for tone in getattr(contact, "tones", [])]


SUB_QUIET_SPEED_KT = 8.0  # up to here the sub makes its normal (base) noise


PROPELLER_FADE_KT = 3.0  # below this the propeller dies away, to silence when stopped
PROPELLER_STOPPED_DB = 80.0
PROPELLER_TONE_LABELS = ("Shaft Rate", "Blade Rate", "Propeller", "Pump-jet", "Cavitation")


def is_acoustic_emitter(contact):
    """The BUTEC emitter is a fixed sound source, not a boat, so it never goes quiet."""
    return getattr(contact, "internal_class", "") == "Emitter" or getattr(contact, "cav_speed", None) == 0


def sub_speed_noise_db(contact, label):
    """How speed changes the noise: a stopped propeller is silent, a fast one is louder."""
    speed = max(0.0, float(getattr(contact, "speed", 0.0) or 0.0))
    if speed < PROPELLER_FADE_KT and label in PROPELLER_TONE_LABELS and not is_acoustic_emitter(contact):
        return -PROPELLER_STOPPED_DB * (1.0 - speed / PROPELLER_FADE_KT) ** 2
    if speed <= SUB_QUIET_SPEED_KT:
        return 0.0
    if label == REACTOR_TONE_LABEL:
        return 5.0 * math.log10(speed / SUB_QUIET_SPEED_KT)
    rise = math.log10(speed / SUB_QUIET_SPEED_KT)
    if label == "Cavitation":
        # Water pressure stops bubbles forming, so a deep sub can go faster first.
        depth = max(0.0, float(getattr(contact, "depth", 0.0) or 0.0))
        onset = float(getattr(contact, "cav_speed", None) or 12.0) * math.sqrt((10.0 + depth) / 40.0)
        onset = max(SUB_QUIET_SPEED_KT, onset)
        return min(18.0, 1.5 * max(0.0, speed - onset))
    if label == "Pump":
        return 10.0 * rise
    return 20.0 * rise


def set_contact_acoustic_scale(contact, reduction_db):
    if multiplayer_role == "JOIN" and getattr(contact, "mp_from_server", False):
        return  # the host's levels already include its speed and silent running
    ensure_contact_base_tones(contact)
    for tone, base_db in zip(contact.tones, contact.base_tone_dbs):
        if tone.label == REACTOR_TONE_LABEL:
            reduction = 0.0  # the plant can't be shut down, not even for silent running
        else:
            reduction = reduction_db
        tone.db = max(25.0, base_db - reduction + sub_speed_noise_db(contact, tone.label))


def print_sub_behaviour(contact, state_key, message):
    if getattr(contact, "last_behaviour_print", "") == state_key:
        return
    contact.last_behaviour_print = state_key
    if contact_is_secret(contact):
        return
    print(f"[SUB {getattr(contact, 'track_number', '----')} {contact.name}] {message}")


def bearing_from_world_to_world(start_world, end_world):
    start_lat, start_lon = pix_to_latlong(start_world.x, start_world.y)
    end_lat, end_lon = pix_to_latlong(end_world.x, end_world.y)
    return haversine_bearing(start_lat, start_lon, end_lat, end_lon)


# --- Seabed (NOAA ETOPO1, around the UK) ---
SEABED_FILE = os.path.join("assets", "uk_seabed.npz")
SEABED_CLEARANCE_M = 20.0  # a sub keeps this much water under it
SEABED_LOOK_AHEAD_S = 60.0  # and comes up early for shallower water ahead


def load_seabed():
    try:
        with np.load(SEABED_FILE) as data:
            return {"z": data["z"], "south": float(data["south"]), "west": float(data["west"]), "step": float(data["step"])}
    except (OSError, KeyError, ValueError) as exc:
        print(f"Seabed depths were not loaded: {exc}")
        return None


seabed = load_seabed()


def sea_depth_at(lat_value, lon_value):
    """Metres of water here, 0 on land, or None outside the area vASW knows."""
    if seabed is None or lat_value is None or lon_value is None:
        return None
    heights = seabed["z"]
    row = (float(lat_value) - seabed["south"]) / seabed["step"]
    col = (float(lon_value) - seabed["west"]) / seabed["step"]
    if not (0 <= row <= heights.shape[0] - 1 and 0 <= col <= heights.shape[1] - 1):
        return None
    r0, c0 = min(int(row), heights.shape[0] - 2), min(int(col), heights.shape[1] - 2)
    fr, fc = row - r0, col - c0
    height = (
        float(heights[r0, c0]) * (1 - fr) * (1 - fc) + float(heights[r0, c0 + 1]) * (1 - fr) * fc
        + float(heights[r0 + 1, c0]) * fr * (1 - fc) + float(heights[r0 + 1, c0 + 1]) * fr * fc
    )
    return max(0.0, -height)


def sub_depth_limit(contact, lat_value=None, lon_value=None):
    """Deepest a sub may go here: the seabed less clearance, checking a minute ahead. None if unknown."""
    lat_value = contact.contact_lat if lat_value is None else lat_value
    lon_value = contact.contact_long if lon_value is None else lon_value
    depths = [sea_depth_at(lat_value, lon_value)]
    ahead_nm = float(getattr(contact, "speed", 0.0) or 0.0) * SEABED_LOOK_AHEAD_S / 3600.0
    if ahead_nm > 0.05:
        depths.append(sea_depth_at(*destination_from_bearing(lat_value, lon_value, float(contact.bearing or 0.0), ahead_nm)))
    depths = [depth for depth in depths if depth is not None]
    if not depths:
        return None
    return max(0.0, min(depths) - SEABED_CLEARANCE_M)


# --- Seabed and sound ---
SEABED_PATH_STEP_NM = 0.5
SEABED_PATH_POINTS = 40
SEABED_END_NM = 0.5  # land this close to either end doesn't block (the grid is about 1 NM)
DEEP_WATER_M = 600.0  # deeper than this the seabed hardly matters
SEABED_LAND_LOSS_DB = 80.0
seabed_path_cache = {}


def seabed_path(lat1, lon1, lat2, lon2):
    """Water depths on the straight line between two places: shallowest, mean, land in the way, or None if not known."""
    if seabed is None or None in (lat1, lon1, lat2, lon2):
        return None
    key = (round(float(lat1), 3), round(float(lon1), 3), round(float(lat2), 3), round(float(lon2), 3))
    if key in seabed_path_cache:
        return seabed_path_cache[key]
    if len(seabed_path_cache) > 20000:
        seabed_path_cache.clear()
    distance_nm = haversine(lat1, lon1, lat2, lon2)
    count = int(min(SEABED_PATH_POINTS, max(3, distance_nm / SEABED_PATH_STEP_NM + 2)))
    share = np.linspace(0.0, 1.0, count)
    heights = seabed["z"]
    rows = (lat1 + (lat2 - lat1) * share - seabed["south"]) / seabed["step"]
    cols = (lon1 + (lon2 - lon1) * share - seabed["west"]) / seabed["step"]
    inside = (rows >= 0) & (rows <= heights.shape[0] - 1) & (cols >= 0) & (cols <= heights.shape[1] - 1)
    if inside.sum() < 2:
        seabed_path_cache[key] = None
        return None
    rows, cols, share = rows[inside], cols[inside], share[inside]
    r0 = np.minimum(rows.astype(int), heights.shape[0] - 2)
    c0 = np.minimum(cols.astype(int), heights.shape[1] - 2)
    fr, fc = rows - r0, cols - c0
    height = (
        heights[r0, c0] * (1 - fr) * (1 - fc) + heights[r0, c0 + 1] * (1 - fr) * fc
        + heights[r0 + 1, c0] * fr * (1 - fc) + heights[r0 + 1, c0 + 1] * fr * fc
    )
    depths = np.maximum(0.0, -height)
    edge = SEABED_END_NM / max(distance_nm, 0.01)
    middle = depths[(share > edge) & (share < 1.0 - edge)]
    if middle.size == 0:
        # Too close for the grid to know what lies between: nothing blocks it.
        deepest = float(depths.max())
        found = {"shallowest": deepest, "mean": deepest, "land": False, "close": True}
    else:
        found = {
            "shallowest": float(middle.min()),
            "mean": float(depths.mean()),
            "land": bool((middle <= 1.0).any()),
            "close": False,
        }
    seabed_path_cache[key] = found
    return found


def seabed_path_loss(path, distance_nmi, freq_hz, source_depth_m=0, receiver_depth_m=0):
    """Extra dB the seabed takes on the way. 0 in deep water or where depths aren't known."""
    if not path:
        return 0.0
    if path["land"]:
        return SEABED_LAND_LOSS_DB
    distance_km = max(0.0, float(distance_nmi)) * 1.852
    freq_hz = max(1.0, float(freq_hz))
    mean = max(5.0, path["mean"])
    shallowest = max(2.0, path["shallowest"])
    if path.get("close"):
        # Both ends are in the water, so it is at least as deep as they are.
        deepest_end = max(float(source_depth_m or 0), float(receiver_depth_m or 0))
        mean, shallowest = max(mean, deepest_end), max(shallowest, deepest_end)
    loss = 0.0
    # In shallow water the sound keeps hitting the bottom and loses some each time. High tones lose more.
    if mean < DEEP_WATER_M:
        per_km = min(2.0, 30.0 / mean) * (0.6 + 0.4 * min(1.0, freq_hz / 1000.0)) * (1.0 - mean / DEEP_WATER_M)
        loss += min(25.0, per_km * distance_km)
    # Low tones don't fit in very shallow water and die out.
    cutoff_hz = 1500.0 / (4.0 * shallowest * 0.47)
    if freq_hz < cutoff_hz:
        loss += min(30.0, 20.0 * math.log10(cutoff_hz / freq_hz))
    # A bank or ridge higher than both ends hides one from the other.
    hidden_m = min(float(source_depth_m or 0), float(receiver_depth_m or 0)) - shallowest
    if hidden_m > 0:
        loss += min(15.0, hidden_m / 15.0)
    return loss


def seabed_profile(lat1, lon1, lat2, lon2, count=60):
    """(range NM, water depth) along a line for the ray trace, or None if not known."""
    if seabed is None:
        return None
    distance_nm = haversine(lat1, lon1, lat2, lon2)
    points = []
    for index in range(count):
        share = index / (count - 1)
        depth = sea_depth_at(lat1 + (lat2 - lat1) * share, lon1 + (lon2 - lon1) * share)
        if depth is None:
            return None
        if distance_nm * share <= SEABED_END_NM:
            depth = max(depth, 5.0)
        points.append((distance_nm * share, depth))
    return points


def update_seabed_depths(dt_seconds):
    """Keep subs off the seabed. A sub held shallower goes down to its depth once the water is deep enough."""
    if multiplayer_role == "JOIN" or (in_menu and not multiplayer_is_host_role()):
        return
    rate = HF_DEPTH_RATE_MPS * max(0.0, dt_seconds)
    for contact in contacts:
        if not contact_is_submarine(contact):
            continue
        if player_is_submarine() and contact.track_number == ownship_control_contact_track:
            continue  # handled with the player's own controls
        first = not hasattr(contact, "depth_limit")
        limit = contact.depth_limit = sub_depth_limit(contact)
        if limit is None:
            continue
        depth = float(contact.depth or 0.0)
        target = float(getattr(contact, "target_depth", depth) or 0.0)
        normal = getattr(contact, "behaviour_state", "NORMAL") == "NORMAL"
        if target > limit:
            if normal:  # remember where it wants to be
                contact.wanted_depth = max(float(getattr(contact, "wanted_depth", None) or 0.0), target)
            contact.target_depth = limit
        if depth > limit:
            if normal and getattr(contact, "wanted_depth", None) is None:
                contact.wanted_depth = depth
            contact.depth = limit if first else approach_value(depth, limit, rate)
            continue
        wanted = getattr(contact, "wanted_depth", None)
        if wanted is None or not normal or getattr(contact, "hf_state", "IDLE") != "IDLE":
            continue
        goal = min(wanted, limit)
        if depth < goal:
            contact.depth = contact.target_depth = approach_value(depth, goal, rate)
        if goal >= wanted and abs(float(contact.depth) - wanted) < 0.5:
            contact.wanted_depth = None


def approach_value(current, target, max_delta):
    if current < target:
        return min(target, current + max_delta)
    return max(target, current - max_delta)


def approach_bearing(current, target, max_delta):
    error = (target - current + 180) % 360 - 180
    return (current + max(-max_delta, min(max_delta, error))) % 360


def set_sub_reaction_targets(contact, state, reduction_db, target_speed=None, target_depth=None, desired_bearing=None):
    contact.behaviour_state = state
    contact.target_acoustic_reduction_db = reduction_db
    if target_speed is not None:
        contact.target_speed = target_speed
    if target_depth is not None:
        contact.target_depth = target_depth
    if desired_bearing is not None:
        contact.desired_bearing = desired_bearing % 360


def apply_sub_reaction_dynamics(contact, dt_seconds):
    reduction_rate_db_s = 2.0
    speed_rate_kts_s = 1.2
    depth_rate_ft_s = 70.0
    turn_rate_deg_s = 5.0

    contact.current_acoustic_reduction_db = approach_value(
        getattr(contact, "current_acoustic_reduction_db", 0.0),
        getattr(contact, "target_acoustic_reduction_db", 0.0),
        reduction_rate_db_s * dt_seconds
    )
    set_contact_acoustic_scale(contact, contact.current_acoustic_reduction_db)

    contact.speed = approach_value(
        float(getattr(contact, "speed", 0.0) or 0.0),
        float(getattr(contact, "target_speed", getattr(contact, "speed", 0.0)) or 0.0),
        speed_rate_kts_s * dt_seconds
    )
    contact.depth = approach_value(
        float(getattr(contact, "depth", 0.0) or 0.0),
        float(getattr(contact, "target_depth", getattr(contact, "depth", 0.0)) or 0.0),
        depth_rate_ft_s * dt_seconds
    )
    contact.bearing = approach_bearing(
        float(getattr(contact, "bearing", 0.0) or 0.0),
        float(getattr(contact, "desired_bearing", getattr(contact, "bearing", 0.0)) or 0.0),
        turn_rate_deg_s * dt_seconds
    )


def update_submarine_reactions(dt_seconds):
    now = time.time()

    for contact in contacts:
        if not contact_is_submarine(contact):
            continue
        if str(getattr(contact, "shadow_target_name", "") or "").strip():
            set_contact_acoustic_scale(contact, getattr(contact, "current_acoustic_reduction_db", 0.0))
            continue

        ensure_contact_base_tones(contact)
        contact_pos = pygame.Vector2(latlong_to_pix(contact.contact_lat, contact.contact_long))
        contact.original_speed = max(float(getattr(contact, "original_speed", getattr(contact, "speed", 0)) or 0), 0.0)

        nearest_passive_buoy_nm = None
        for sono in sono_array:
            distance_nm = world_distance_nm(contact_pos, pygame.Vector2(sono.x, sono.y))
            if nearest_passive_buoy_nm is None or distance_nm < nearest_passive_buoy_nm:
                nearest_passive_buoy_nm = distance_nm

        nearest_dicass_nm = None
        active_dicass_close = False
        for active_sono in active_sono_array:
            if getattr(active_sono, "winch", "") or getattr(active_sono, "mode", "ACTIVE") == "PASSIVE":
                continue  # not pinging, so the sub can't hear it
            active_pos = pygame.Vector2(active_sono.x, active_sono.y)
            distance_nm = world_distance_nm(contact_pos, active_pos)
            if nearest_dicass_nm is None or distance_nm < nearest_dicass_nm:
                nearest_dicass_nm = distance_nm
            if distance_nm <= 8.0:
                active_dicass_close = True

        nearest_torpedo = None
        nearest_torpedo_nm = None
        for torpedo in torp_array:
            if getattr(torpedo, "finished", False) or getattr(torpedo, "detonated", False):
                continue
            distance_nm = world_distance_nm(contact_pos, torpedo.pos)
            if nearest_torpedo_nm is None or distance_nm < nearest_torpedo_nm:
                nearest_torpedo_nm = distance_nm
                nearest_torpedo = torpedo

        threatened_by_torpedo = nearest_torpedo is not None and nearest_torpedo_nm <= 2.5
        threatened_by_dicass = active_dicass_close
        disturbed_by_difar = nearest_passive_buoy_nm is not None and nearest_passive_buoy_nm <= 3.0

        if threatened_by_torpedo:
            contact.behaviour_until = now + 35.0
            contact.evading_torpedo = nearest_torpedo
            if now >= getattr(contact, "next_evasion_turn_time", 0.0):
                away_bearing = bearing_from_world_to_world(nearest_torpedo.pos, contact_pos)
                contact.desired_bearing = (away_bearing + random.uniform(-35.0, 35.0)) % 360
                contact.next_evasion_turn_time = now + random.uniform(4.0, 7.0)
            set_sub_reaction_targets(
                contact,
                "EVADING",
                5.0,
                target_speed=max(float(getattr(contact, "target_speed", 0) or 0), 14.0),
                target_depth=min(10000, float(getattr(contact, "target_depth", contact.depth) or 0) + 900.0),
                desired_bearing=getattr(contact, "desired_bearing", contact.bearing)
            )
            apply_sub_reaction_dynamics(contact, dt_seconds)
            print_sub_behaviour(
                contact,
                "TORPEDO_EVADING",
                f"TORPEDO EVASION: range {nearest_torpedo_nm:.2f} NM, turning toward {contact.desired_bearing:03.0f}, target speed {contact.target_speed:.1f} kt, quieting toward -5 dB"
            )
            continue

        if threatened_by_dicass:
            contact.behaviour_until = now + 45.0
            set_sub_reaction_targets(
                contact,
                "SILENT",
                4.0,
                target_speed=min(float(getattr(contact, "target_speed", getattr(contact, "speed", 0)) or 0), 4.0)
            )
            apply_sub_reaction_dynamics(contact, dt_seconds)
            print_sub_behaviour(
                contact,
                "DICASS_SILENT",
                f"DICASS NEARBY: silent running, slowing toward {contact.target_speed:.1f} kt, quieting toward -4 dB"
            )
            continue

        if disturbed_by_difar:
            contact.behaviour_until = max(getattr(contact, "behaviour_until", 0.0), now + 18.0)
            set_sub_reaction_targets(
                contact,
                "CAUTIOUS",
                2.0,
                target_speed=min(float(getattr(contact, "target_speed", getattr(contact, "speed", 0)) or 0), 6.0)
            )
            apply_sub_reaction_dynamics(contact, dt_seconds)
            print_sub_behaviour(
                contact,
                "DIFAR_CAUTIOUS",
                f"DIFAR SPLASH/BUOY CLOSE: nearest buoy {nearest_passive_buoy_nm:.2f} NM, slowing toward {contact.target_speed:.1f} kt, quieting toward -2 dB"
            )
            continue

        if now <= getattr(contact, "behaviour_until", 0.0):
            if getattr(contact, "behaviour_state", "NORMAL") == "EVADING":
                set_sub_reaction_targets(contact, "EVADING", 4.0)
            elif getattr(contact, "behaviour_state", "NORMAL") == "SILENT":
                set_sub_reaction_targets(contact, "SILENT", 3.0)
            else:
                set_sub_reaction_targets(contact, "CAUTIOUS", 1.5)
            apply_sub_reaction_dynamics(contact, dt_seconds)
            continue

        if getattr(contact, "behaviour_state", "NORMAL") != "NORMAL":
            contact.evading_torpedo = None
            set_sub_reaction_targets(
                contact,
                "NORMAL",
                0.0,
                target_speed=getattr(contact, "original_speed", contact.speed),
                target_depth=getattr(contact, "target_depth", contact.depth),
                desired_bearing=getattr(contact, "bearing", 0.0)
            )
            apply_sub_reaction_dynamics(contact, dt_seconds)
            print_sub_behaviour(contact, "NORMAL", "resuming normal acoustic profile")
        else:
            set_sub_reaction_targets(contact, "NORMAL", 0.0, target_speed=getattr(contact, "original_speed", contact.speed))
            apply_sub_reaction_dynamics(contact, dt_seconds)


def scaled_tone(freq, db, speed, reference_speed, label, harmonics=1, harmonic_drop=6, frequency_speed_strength=0.0):
    raw_speed_scale = max(0.65, min(1.45, speed / reference_speed))
    speed_scale = 1.0 + ((raw_speed_scale - 1.0) * frequency_speed_strength)
    freq_jitter = random.uniform(0.96, 1.04)
    db_jitter = random.uniform(-2.0, 2.0)
    return Tone(
        freq=freq * speed_scale * freq_jitter,
        db=db + db_jitter,
        label=label,
        harmonics=harmonics,
        harmonic_drop=harmonic_drop
    )


def propulsor_tones(blade_rate_hz, blade_count, db, speed, reference_speed, speed_strength=0.75):
    blade_count = max(1, int(blade_count))
    raw_speed_scale = max(0.65, min(1.45, float(speed or 0) / max(1.0, reference_speed)))
    speed_scale = 1.0 + ((raw_speed_scale - 1.0) * speed_strength)
    freq_jitter = random.uniform(0.985, 1.015)
    db_jitter = random.uniform(-1.5, 1.5)
    blade_rate = blade_rate_hz * speed_scale * freq_jitter
    shaft_rate = blade_rate / blade_count
    return [
        Tone(freq=shaft_rate, db=db - 14 + db_jitter, label="Shaft Rate", harmonics=min(3, blade_count), harmonic_drop=7),
        Tone(freq=blade_rate, db=db + db_jitter, label="Blade Rate", harmonics=2, harmonic_drop=8)
    ], shaft_rate, blade_rate


def set_propulsor_metadata(contact, blade_count, shaft_rate_hz, blade_rate_hz):
    contact.blade_count = int(blade_count)
    contact.shaft_rate_hz = float(shaft_rate_hz)
    contact.blade_rate_hz = float(blade_rate_hz)

BLADE_COUNT_BY_PROFILE = {
    "Fishing": 4,
    "Yacht": 3,
    "Tug": 4,
    "Ferry": 5,
    "Tanker": 5,
    "Cargo": 5,
    "Destroyer": 5,
    "Frigate": 5,
    "Carrier": 5,
    "Warship": 5,
    "USV": 6,  # water-jet impeller
    "Kilo": 7,
    "Akula": 7,
    "Delta IV": 7,
    "Borei": 7,
    "Yasen": 7,
    "Astute": 9,
    "Vanguard": 9,
    "Trafalgar": 7,
    "Emitter": 4,
}


def apply_blade_count_metadata(contact, profile_name=None):
    profile_name = profile_name or getattr(contact, "acoustic_profile", None) or getattr(contact, "name", "")
    blade_count = BLADE_COUNT_BY_PROFILE.get(profile_name)
    if blade_count is None:
        return contact

    blade_tone = None
    for tone in getattr(contact, "tones", []):
        if tone.label in ("Propeller", "Blade Rate"):
            blade_tone = tone
            break
    if blade_tone is None:
        return contact

    blade_tone.label = "Blade Rate"
    blade_rate = max(0.1, float(blade_tone.freq))
    shaft_rate = blade_rate / max(1, int(blade_count))
    contact.tones = [tone for tone in contact.tones if tone.label != "Shaft Rate"]
    contact.tones.insert(
        0,
        Tone(
            freq=shaft_rate,
            db=max(25.0, float(blade_tone.db) - 14.0),
            label="Shaft Rate",
            harmonics=min(3, int(blade_count)),
            harmonic_drop=7
        )
    )
    set_propulsor_metadata(contact, blade_count, shaft_rate, blade_rate)
    return contact

def civilian_acoustic_profile_for_model(model_title, speed):
    title = (model_title or "").lower()

    if any(word in title for word in ("fishing", "trawler", "shen")):
        profile_name = "Fishing"
        tones = [
            scaled_tone(95, 94, speed, 10, "Diesel", 4, 5),
            scaled_tone(185, 91, speed, 10, "Propeller", 5, 6),
            scaled_tone(740, 78, speed, 10, "Generator", 2, 5)
        ]
    elif any(word in title for word in ("yacht", "motoryacht", "pleasure", "sail")):
        profile_name = "Yacht"
        tones = [
            scaled_tone(145, 84, speed, 16, "Propeller", 3, 7),
            scaled_tone(520, 74, speed, 16, "Generator", 2, 6),
            scaled_tone(1180, 68, speed, 16, "Aux Pump", 1, 6)
        ]
    elif any(word in title for word in ("tug", "asd", "supply", "psv")):
        profile_name = "Tug"
        tones = [
            scaled_tone(80, 102, speed, 12, "Diesel", 5, 5),
            scaled_tone(160, 100, speed, 12, "Propeller", 6, 5),
            scaled_tone(620, 86, speed, 12, "Hydraulic", 2, 6)
        ]
    elif any(word in title for word in ("ferry", "ro-ro", "roro", "passenger")):
        profile_name = "Ferry"
        tones = [
            scaled_tone(115, 99, speed, 18, "Diesel", 4, 5),
            scaled_tone(235, 96, speed, 18, "Propeller", 5, 6),
            scaled_tone(900, 82, speed, 18, "Generator", 2, 6)
        ]
    elif any(word in title for word in ("tanker", "lng", "lpg", "oil")):
        profile_name = "Tanker"
        tones = [
            scaled_tone(55, 108, speed, 14, "Slow Diesel", 5, 4),
            scaled_tone(110, 104, speed, 14, "Propeller", 6, 5),
            scaled_tone(410, 86, speed, 14, "Cargo Pump", 3, 6)
        ]
    else:
        profile_name = "Cargo"
        tones = [
            scaled_tone(70, 104, speed, 16, "Diesel", 5, 5),
            scaled_tone(140, 100, speed, 16, "Propeller", 6, 5),
            scaled_tone(480, 84, speed, 16, "Generator", 2, 6)
        ]

    if speed >= 18:
        tones.append(scaled_tone(2100, 78, speed, 20, "Flow Noise", 1, 6))

    return profile_name, tones


def apply_civilian_acoustic_profile(contact):
    if not getattr(contact, "gaist_model_title", ""):
        gaist_model_title_for_contact(contact)

    profile_name, tones = civilian_acoustic_profile_for_model(
        getattr(contact, "gaist_model_title", ""),
        float(getattr(contact, "speed", 0) or 0)
    )
    contact.acoustic_profile = profile_name
    contact.tones = tones
    apply_blade_count_metadata(contact, profile_name)
    return contact


def military_surface_acoustic_profile(contact_class, speed):
    contact_class = contact_class or "Unknown"
    if contact_class == "Destroyer":
        profile_name = "Destroyer"
        tones = [
            scaled_tone(120, 112, speed, 20, "Gas Turbine", 4, 5),
            scaled_tone(245, 108, speed, 20, "Propeller", 6, 5),
            scaled_tone(980, 92, speed, 20, "Gearbox", 3, 6),
            scaled_tone(1850, 84, speed, 22, "Pump", 2, 6)
        ]
    elif contact_class == "Frigate":
        profile_name = "Frigate"
        tones = [
            scaled_tone(105, 108, speed, 18, "Diesel Turbine", 4, 5),
            scaled_tone(215, 104, speed, 18, "Propeller", 5, 5),
            scaled_tone(820, 90, speed, 18, "Generator", 3, 6),
            scaled_tone(1650, 82, speed, 20, "Pump", 2, 6)
        ]
    elif contact_class == "Carrier":
        profile_name = "Carrier"
        tones = [
            scaled_tone(60, 118, speed, 18, "Main Machinery", 5, 4),
            scaled_tone(125, 114, speed, 18, "Propeller", 6, 5),
            scaled_tone(360, 101, speed, 18, "Reduction Gear", 4, 5),
            scaled_tone(720, 94, speed, 18, "Aux Machinery", 3, 6)
        ]
    elif contact_class == "USV":
        # A small uncrewed drone boat: a fast-revving petrol engine driving a water jet.
        # Its tones climb with speed far more than a ship's do.
        profile_name = "USV"
        tones = [
            scaled_tone(175, 100, speed, 35, "Engine", 4, 5, frequency_speed_strength=0.8),
            scaled_tone(700, 98, speed, 35, "Propeller", 3, 6, frequency_speed_strength=0.8),
            scaled_tone(1400, 86, speed, 35, "Jet Whine", 2, 6, frequency_speed_strength=0.8),
        ]
        if speed >= 12:
            tones.append(scaled_tone(2600, 94, speed, 35, "Cavitation", 1, 6, frequency_speed_strength=0.4))
        return profile_name, tones
    else:
        profile_name = "Warship"
        tones = [
            scaled_tone(100, 106, speed, 18, "Machinery", 4, 5),
            scaled_tone(205, 102, speed, 18, "Propeller", 5, 5),
            scaled_tone(760, 88, speed, 18, "Generator", 2, 6)
        ]

    if speed >= 18:
        tones.append(scaled_tone(2400, 86, speed, 22, "Flow Noise", 1, 6))

    return profile_name, tones


def apply_surface_ship_acoustic_profile(contact):
    if getattr(contact, "internal_class", "") == "Civilian":
        return apply_civilian_acoustic_profile(contact)

    profile_name, tones = military_surface_acoustic_profile(
        getattr(contact, "internal_class", "Unknown"),
        float(getattr(contact, "speed", 0) or 0)
    )
    contact.acoustic_profile = profile_name
    contact.tones = tones
    apply_blade_count_metadata(contact, profile_name)
    return contact


def fresh_msfs_aircraft_latlon(max_wait_sec=1.25):
    global lat, long, hdg

    if not ensure_msfs_connection():
        return None

    aq_obj = globals().get("aq")
    if aq_obj is None:
        return None

    deadline = time.time() + max_wait_sec
    while time.time() <= deadline:
        sim_lat = aq_obj.get("PLANE_LATITUDE")
        sim_long = aq_obj.get("PLANE_LONGITUDE")
        sim_hdg = aq_obj.get("PLANE_HEADING_DEGREES_TRUE")
        try:
            if (
                sim_lat is not None and
                sim_long is not None and
                math.isfinite(float(sim_lat)) and
                math.isfinite(float(sim_long))
            ):
                lat = sim_lat
                long = sim_long
                if sim_hdg is not None:
                    hdg = math.degrees(sim_hdg)
                return float(lat), float(long)
        except (TypeError, ValueError):
            pass
        time.sleep(0.05)

    return None


def current_ownship_latlon():
    if xplane == 0:
        msfs_pos = fresh_msfs_aircraft_latlon()
        if msfs_pos is None:
            print("Civilian traffic skipped: MSFS returned no fresh aircraft lat/lon")
        return msfs_pos

    if lat is not None and long is not None:
        if abs(float(lat) - 1.0) < 0.0001 and abs(float(long) - 1.0) < 0.0001:
            msfs_pos = fresh_msfs_aircraft_latlon(max_wait_sec=0.5)
            if msfs_pos is not None:
                print("X-Plane position is still 1,1; using live MSFS position instead")
                return msfs_pos
        print(f"Generating civilian traffic in X-Plane position mode at {float(lat):.5f}, {float(long):.5f}")
        return float(lat), float(long)

    try:
        with open("aircraft_position.json", "r", encoding="utf-8") as f:
            position_data = json.load(f)
        json_lat = float(position_data["latitude"])
        json_lon = float(position_data["longitude"])
        if abs(json_lat - 1.0) < 0.0001 and abs(json_lon - 1.0) < 0.0001:
            msfs_pos = fresh_msfs_aircraft_latlon(max_wait_sec=0.5)
            if msfs_pos is not None:
                print("aircraft_position.json is still 1,1; using live MSFS position instead")
                return msfs_pos
        print(f"Generating civilian traffic from aircraft_position.json at {json_lat:.5f}, {json_lon:.5f}")
        return json_lat, json_lon
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError):
        return 0.0, 0.0


def make_civilian_surface_contact(name, contact_lat, contact_long, speed, bearing):
    contact = Contact(
        name=name,
        tones=[],
        contact_lat=contact_lat,
        contact_long=contact_long,
        speed=speed,
        depth=0,
        bearing=bearing
    )
    contact.internal_type = "Surface-Ship"
    contact.internal_class = "Civilian"
    contact.classification_type = "Surface-Ship"
    contact.classification_class = "Civilian"
    contact.identity_status = "N"
    contact.operator_classified = True
    contact.detected = True
    contact.broadcasting = True
    gaist_model_title_for_contact(contact)
    apply_surface_ship_acoustic_profile(contact)
    return contact


def aishub_config_value(config_obj, key, default=None):
    ais_config = config_obj.get("aishub", {}) if isinstance(config_obj, dict) else {}
    if isinstance(ais_config, dict) and key in ais_config:
        return ais_config.get(key)
    flat_key = f"aishub_{key}"
    if isinstance(config_obj, dict) and flat_key in config_obj:
        return config_obj.get(flat_key)
    return default


def aishub_enabled(config_obj):
    username = aishub_username(config_obj)
    enabled = aishub_config_value(config_obj, "enabled", bool(username))
    return bool(enabled and username)


def aishub_username(config_obj):
    return str(aishub_config_value(config_obj, "username", os.environ.get("AISHUB_USERNAME", "")) or "").strip()


def aishub_max_contacts(config_obj):
    try:
        value = int(aishub_config_value(config_obj, "max_contacts", os.environ.get("AISHUB_MAX_CONTACTS", AISHUB_DEFAULT_MAX_CONTACTS)))
    except (TypeError, ValueError):
        value = AISHUB_DEFAULT_MAX_CONTACTS
    return max(1, min(1000, value))


def aishub_interval_minutes(config_obj):
    try:
        value = int(aishub_config_value(config_obj, "interval_minutes", os.environ.get("AISHUB_INTERVAL_MINUTES", 180)))
    except (TypeError, ValueError):
        value = 180
    return max(1, value)


def aishub_bounds(config_obj):
    bounds = aishub_config_value(config_obj, "bounds", None)
    if not isinstance(bounds, dict):
        bounds = {}
    result = {}
    for key in ("latmin", "latmax", "lonmin", "lonmax"):
        value = bounds.get(key, aishub_config_value(config_obj, key, None))
        if value is None or value == "":
            continue
        try:
            result[key] = float(value)
        except (TypeError, ValueError):
            continue
    return result


def normalize_ais_float(value, default=0.0):
    try:
        result = float(value)
    except (TypeError, ValueError):
        return float(default)
    if not math.isfinite(result):
        return float(default)
    return result


def aishub_vessel_dimensions(vessel):
    a = max(0.0, normalize_ais_float(vessel.get("A"), 0.0))
    b = max(0.0, normalize_ais_float(vessel.get("B"), 0.0))
    c = max(0.0, normalize_ais_float(vessel.get("C"), 0.0))
    d = max(0.0, normalize_ais_float(vessel.get("D"), 0.0))
    length_m = a + b
    width_m = c + d
    return length_m, width_m, length_m * max(1.0, width_m)


def aishub_is_civilian_vessel(vessel):
    try:
        vessel_type = int(vessel.get("TYPE", 0) or 0)
    except (TypeError, ValueError):
        vessel_type = 0
    if vessel_type == 35:
        return False
    return 30 <= vessel_type <= 89


def aishub_fetch_vessels(config_obj, force=False):
    global aishub_last_fetch_at, aishub_last_error
    if not aishub_enabled(config_obj):
        return []
    now = time.time()
    if not force and now - aishub_last_fetch_at < AISHUB_MIN_REFRESH_SECONDS:
        return []

    params = {
        "username": aishub_username(config_obj),
        "format": 1,
        "output": "json",
        "compress": 0,
        "interval": aishub_interval_minutes(config_obj)
    }
    params.update(aishub_bounds(config_obj))
    url = AISHUB_API_URL + "?" + urllib.parse.urlencode(params)
    try:
        with urllib.request.urlopen(url, timeout=30, context=https_context()) as response:
            payload = json.loads(response.read().decode("utf-8"))
    except Exception as exc:
        aishub_last_error = str(exc)
        print(f"[AISHub] fetch failed: {exc}")
        aishub_last_fetch_at = now
        return []

    aishub_last_fetch_at = now
    meta = payload[0] if isinstance(payload, list) and payload else {}
    if isinstance(meta, dict) and meta.get("ERROR"):
        aishub_last_error = str(meta)
        print(f"[AISHub] API error: {aishub_last_error}")
        return []
    vessels = payload[1] if isinstance(payload, list) and len(payload) > 1 and isinstance(payload[1], list) else []
    aishub_last_error = ""
    return vessels


def aishub_civilian_contacts_from_vessels(vessels, max_contacts):
    ranked = []
    seen_mmsi = set()
    for vessel in vessels:
        if not isinstance(vessel, dict) or not aishub_is_civilian_vessel(vessel):
            continue
        mmsi = str(vessel.get("MMSI", "")).strip()
        if not mmsi or mmsi in seen_mmsi:
            continue
        seen_mmsi.add(mmsi)
        lat_value = normalize_ais_float(vessel.get("LATITUDE"), None)
        lon_value = normalize_ais_float(vessel.get("LONGITUDE"), None)
        if lat_value is None or lon_value is None or not (-90 <= lat_value <= 90 and -180 <= lon_value <= 180):
            continue
        length_m, width_m, size_score = aishub_vessel_dimensions(vessel)
        ranked.append((size_score, length_m, width_m, vessel))

    ranked.sort(key=lambda item: (item[0], item[1], item[2]), reverse=True)
    contacts_created = []
    for _, length_m, width_m, vessel in ranked[:max_contacts]:
        name = str(vessel.get("NAME") or vessel.get("MMSI") or "AIS CIV").strip()[:32]
        speed = normalize_ais_float(vessel.get("SOG"), 0.0)
        if speed >= 102.3:
            speed = 0.0
        bearing = normalize_ais_float(vessel.get("HEADING"), 511.0)
        if bearing >= 360.0:
            bearing = normalize_ais_float(vessel.get("COG"), 0.0)
            if bearing >= 360.0:
                bearing = 0.0
        contact = make_civilian_surface_contact(
            name=name,
            contact_lat=normalize_ais_float(vessel.get("LATITUDE"), 0.0),
            contact_long=normalize_ais_float(vessel.get("LONGITUDE"), 0.0),
            speed=max(0.0, speed),
            bearing=bearing % 360.0
        )
        contact.source = "AISHub"
        contact.aishub_mmsi = str(vessel.get("MMSI", ""))
        contact.aishub_imo = str(vessel.get("IMO", ""))
        contact.aishub_type = int(vessel.get("TYPE", 0) or 0)
        contact.length_m = length_m
        contact.width_m = width_m
        contact.track_number = int(vessel.get("MMSI", contact.track_number) or contact.track_number) % 100000
        contacts_created.append(contact)
    return contacts_created


def refresh_aishub_civilian_contacts(config_obj, force=False):
    global aishub_disabled_notice_shown
    if website_ship_source_active():
        return 0
    if not aishub_enabled(config_obj):
        if not aishub_disabled_notice_shown:
            if not aishub_username(config_obj):
                print("[AISHub] disabled: set aishub.username in config.json or AISHUB_USERNAME")
            else:
                print("[AISHub] disabled by config")
            aishub_disabled_notice_shown = True
        return 0
    aishub_disabled_notice_shown = False
    vessels = aishub_fetch_vessels(config_obj, force=force)
    if not vessels:
        return 0
    contacts[:] = [contact for contact in contacts if getattr(contact, "source", "") != "AISHub"]
    max_contacts = aishub_max_contacts(config_obj)
    ais_contacts = aishub_civilian_contacts_from_vessels(vessels, max_contacts)
    contacts.extend(ais_contacts)
    print(f"[AISHub] imported {len(ais_contacts)} civilian vessels from {len(vessels)} AIS records, largest-first cap {max_contacts}")
    return len(ais_contacts)


# ---------------------------------------------------------------------------
# Website ship feed
# ---------------------------------------------------------------------------
# The MODv website (https://modvirtual.net) owns the surface-ship picture. It
# publishes GET /api/map/ships (see docs/website_ship_feed.md); vASW polls it in a
# background thread and creates, moves and removes ships to match. While the feed
# is live, surface ships cannot be added locally.
# modvirtual.net rate-limits per IP (HTTP 429 with Retry-After). Every website request
# (ships, subs, sub reports, HF) shares one pause, so one 429 quietens them all.
website_host_pause_until = 0.0
website_host_rate_hits = 0


def website_host_paused():
    return time.time() < website_host_pause_until


def website_host_ok():
    global website_host_rate_hits
    website_host_rate_hits = 0


def note_website_rate_limit(exc):
    """Pause all website requests for as long as the website asks. Returns the seconds."""
    global website_host_pause_until, website_host_rate_hits
    website_host_rate_hits += 1
    try:
        wait = float(exc.headers.get("Retry-After", ""))
    except (AttributeError, TypeError, ValueError):
        wait = 30.0 * 2 ** min(website_host_rate_hits - 1, 4)
    wait = max(10.0, min(wait, 900.0))
    website_host_pause_until = max(website_host_pause_until, time.time() + wait)
    return wait


WEBSITE_SHIPS_DEFAULT_URL = "https://modvirtual.net/api/map/ships"
WEBSITE_SHIPS_DEFAULT_INTERVAL = 10.0
WEBSITE_SHIPS_MIN_INTERVAL = 10.0  # the website rate-limits harder than this
website_ships_backoff_until = 0.0  # set when the website says "too many requests"
website_ships_rejected_token = None  # a token the website refused; not retried until it changes
website_ships_rate_hits = 0
WEBSITE_SHIPS_LIVE_SECONDS = 90.0
WEBSITE_SHIPS_MAX_EXTRAPOLATE_SECONDS = 120.0
website_ships_results = Queue()
website_ships_fetch_running = False
website_ships_last_request = 0.0
website_ships_last_success = 0.0
website_ships_last_error = ""
website_ships_error_logged = ""


def website_ships_settings():
    cfg = globals().get("config", {})
    section = cfg.get("website_ships", {}) if isinstance(cfg, dict) else {}
    if not isinstance(section, dict):
        section = {}
    try:
        interval = max(WEBSITE_SHIPS_MIN_INTERVAL, float(section.get("interval_seconds", WEBSITE_SHIPS_DEFAULT_INTERVAL)))
    except (TypeError, ValueError):
        interval = WEBSITE_SHIPS_DEFAULT_INTERVAL
    return {
        "enabled": bool(section.get("enabled", True)),
        "url": str(os.environ.get("VASW_SHIP_FEED_URL") or section.get("url") or WEBSITE_SHIPS_DEFAULT_URL).strip(),
        "token": str(os.environ.get("VASW_SHIP_FEED_TOKEN") or section.get("token") or "").strip(),
        "interval": interval,
    }


def website_ships_feed_should_run():
    # A joining client receives the host's ships over multiplayer, so only a
    # single-player session or the host talks to the website.
    return website_ships_settings()["enabled"] and multiplayer_role != "JOIN"


def website_ships_feed_live():
    """True while the website has answered recently."""
    return website_ships_feed_should_run() and time.time() - website_ships_last_success <= WEBSITE_SHIPS_LIVE_SECONDS


def website_ship_source_active():
    """Ship source is WEBSITE: surface ships come only from the website, so local
    surface ships and generated traffic are locked out."""
    return website_ships_feed_should_run()


# Local surface ships set aside while Ship Source is WEBSITE, so switching back
# to LOCAL (or saving the scenario) still has them.
parked_local_ships = []


def contacts_for_saving():
    """Everything that belongs to the scenario: parked ships too, website ships never."""
    return [
        contact for contact in contacts + parked_local_ships
        if getattr(contact, "source", "") != "WebSub"
        and (getattr(contact, "source", "") != "Website" or getattr(contact, "mp_from_server", False))
    ]


def apply_ship_source_filter():
    """Show one ship source only: website ships, or local ships, never both."""
    global multiplayer_last_state_broadcast
    for contact in list(contacts):
        # A website sub is only real while the feed is tracking it.
        if getattr(contact, "source", "") == "WebSub" and not getattr(contact, "mp_from_server", False):
            record = website_subs_state.get(getattr(contact, "website_sub_id", ""))
            if record is None or record["contact"] is not contact:
                delete_contact(contact, delete_rows=False)
    if website_ship_source_active():
        subs_locked = website_subs_active()
        own_track = ownship_control_contact_track if player_is_ship_or_sub() else None
        for contact in list(contacts):
            kind = getattr(contact, "internal_type", "")
            if kind != "Surface-Ship" and not (subs_locked and kind == "Sub-surface"):
                continue
            if is_dicass_ping_contact(contact) or getattr(contact, "source", "") == "WebSub":
                continue
            if getattr(contact, "source", "") == "Website" and getattr(contact, "website_ship_id", ""):
                continue
            if own_track is not None and contact.track_number == own_track:
                continue  # the vessel the player is driving
            delete_contact(contact, delete_rows=False)
            disposable = (
                getattr(contact, "source", "") in ("Website", "HostCivilian", "AISHub")
                or getattr(contact, "mp_contributed", False) or getattr(contact, "mp_from_server", False)
            )
            if not disposable:
                parked_local_ships.append(contact)
        return
    for contact in list(contacts):
        if getattr(contact, "source", "") == "Website" and not getattr(contact, "mp_from_server", False):
            delete_contact(contact, delete_rows=False)
    if parked_local_ships:
        contacts.extend(parked_local_ships)
        parked_local_ships.clear()
        multiplayer_last_state_broadcast = 0.0


def set_website_ship_source(enabled):
    """Menu toggle: WEBSITE (server) ships or LOCAL (own) ships."""
    global website_ships_last_success, website_ships_last_request, website_ships_last_error
    global website_ships_error_logged, multiplayer_last_state_broadcast
    enabled = bool(enabled)
    cfg = globals().get("config")
    if not isinstance(cfg, dict):
        return
    section = cfg.get("website_ships")
    if not isinstance(section, dict):
        section = cfg["website_ships"] = {}
    if section.get("enabled", True) == enabled:
        return
    section["enabled"] = enabled
    clear_website_subs()
    website_ships_last_success = 0.0
    website_ships_last_error = ""
    website_ships_error_logged = ""
    if enabled:
        website_ships_last_request = 0.0  # fetch straight away
        notify("Ship source: WEBSITE. Surface ships now come from modvirtual.net.", "info", replaces="Ship source")
    else:
        removed = [contact for contact in contacts if getattr(contact, "source", "") == "Website"]
        for contact in removed:
            delete_contact(contact, delete_rows=False)
        multiplayer_last_state_broadcast = 0.0
        notify(
            f"Ship source: LOCAL. Add your own ships with the contact cards"
            f"{f' ({len(removed)} website ship' + ('s' if len(removed) != 1 else '') + ' removed)' if removed else ''}.",
            "info", replaces="Ship source"
        )


# ---------------------------------------------------------------------------
# Website submarines
# ---------------------------------------------------------------------------
# Staff place submarines on the website, and they load for everyone. A token is
# optional: the website uses it to say who may see subs and report them. The
# website sets where a sub starts, its course and its class. After that vASW
# runs it, so it can evade and send HF, until staff change it on the website.
# See docs/website_submarines.md.
WEBSITE_SUBS_DEFAULT_URL = "https://modvirtual.net/api/map/subs"
WEBSITE_SUBS_SECONDS = 10.0
WEBSITE_SUBS_REFUSED_SECONDS = 300.0  # the website wants a token and there is none: ask again after this
website_subs_results = Queue()
website_subs_fetch_running = False
website_subs_last_request = 0.0
website_subs_backoff_until = 0.0  # set when the website says "too many requests"
website_subs_rejected_token = ""  # a token the website refused; asked without one until it changes
website_subs_rate_hits = 0
website_subs_connected = False
website_subs_error = ""
website_subs_clock_offset = 0.0  # website clock minus this computer's clock
website_subs_session = 0  # a reply from before the last reset is ignored
website_sub_reports = {"running": False, "last": 0.0, "wait_until": 0.0, "refused": False, "error": ""}
website_sub_report_results = Queue()
website_subs_state = {}  # website id -> {"stamp", "class", "contact"}


def website_token(name, variable, section):
    """A token typed in Settings wins over one set in Windows or config.json."""
    return (secret_store.get(name) or str(os.environ.get(variable) or section.get("token") or "")).strip()


def require_https(url):
    parts = urllib.parse.urlsplit(url)
    if parts.scheme != "https" and parts.hostname not in ("localhost", "127.0.0.1"):
        raise ValueError("the address must start with https, so the token stays secret")


def website_subs_settings():
    cfg = globals().get("config", {})
    section = cfg.get("website_subs", {}) if isinstance(cfg, dict) else {}
    if not isinstance(section, dict):
        section = {}
    return {
        "url": str(os.environ.get("VASW_SUB_FEED_URL") or section.get("url") or WEBSITE_SUBS_DEFAULT_URL).strip(),
        "report_url": str(os.environ.get("VASW_SUB_REPORT_URL") or section.get("report_url") or "").strip(),
        "token": website_token("subs", "VASW_SUB_TOKEN", section),
    }


def website_subs_should_run():
    return website_ship_source_active()


def website_subs_active():
    """Submarines come only from the website once the feed has answered."""
    return website_subs_connected and website_subs_should_run()


def clear_website_subs():
    global website_subs_connected, website_subs_error, website_subs_last_request
    global website_subs_session, website_subs_fetch_running
    global website_subs_backoff_until, website_subs_rate_hits, website_subs_rejected_token
    for record in list(website_subs_state.values()):
        if record["contact"] in contacts:
            delete_contact(record["contact"], delete_rows=False)
    website_subs_state.clear()
    website_subs_connected = False
    website_subs_error = ""
    website_subs_last_request = 0.0
    website_subs_backoff_until = 0.0
    website_subs_rate_hits = 0
    website_subs_rejected_token = ""
    website_subs_session += 1
    website_subs_fetch_running = False
    website_sub_reports.update(running=False, last=0.0, wait_until=0.0, refused=False, error="")


def _website_subs_fetch(url, token, session):
    global website_subs_clock_offset, website_subs_backoff_until, website_subs_rate_hits, website_subs_rejected_token
    try:
        require_https(url)
        headers = {"Accept": "application/json", "User-Agent": f"vASW/{APP_VERSION}"}
        if token:
            headers["Authorization"] = f"Bearer {token}"
        request = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(request, timeout=10, context=https_context()) as response:
            try:
                offset = email.utils.parsedate_to_datetime(response.headers["Date"]).timestamp() - time.time()
                # The header is whole seconds, so ignore tiny differences.
                website_subs_clock_offset = offset if abs(offset) > 3.0 else 0.0
            except (TypeError, ValueError):
                pass
            payload = json.loads(response.read().decode("utf-8"))
        if not isinstance(payload, dict) or not isinstance(payload.get("submarines"), list):
            raise ValueError("the reply has no submarine list")
        website_host_ok()
        website_subs_results.put((session, payload["submarines"], ""))
    except urllib.error.HTTPError as exc:
        if exc.code == 429:
            # Too many requests: wait as long as the website asks, else back off 30s, 60s, 120s... (max 15 min).
            wait = note_website_rate_limit(exc)
            website_subs_results.put((session, None, f"the website is busy (too many requests), retrying in {int(wait)}s"))
            return
        if exc.code in (401, 403):
            # Retrying a refused token only trips the website's rate limit, so go on without it.
            website_subs_rejected_token = token
        no_token = "the website won't send submarines without a token. Only subs you add yourself are in this game"
        reasons = {401: "wrong token, check it in Settings" if token else no_token,
                   403: "this token is not allowed" if token else no_token,
                   404: "the website has no submarine page yet"}
        website_subs_results.put((session, None, reasons.get(exc.code, f"the website returned HTTP {exc.code}")))
    except (urllib.error.URLError, TimeoutError, socket.timeout):
        website_subs_results.put((session, None, "can't reach the website"))
    except Exception as exc:
        website_subs_results.put((session, None, str(exc)))


def website_sub_plan(sub):
    """Route timing, or None when the sub is stopped or has no start time."""
    start = parse_feed_timestamp(sub["stamp"])
    if sub["speed"] <= 0 or start is None or start > time.time() + website_subs_clock_offset + 60:
        return None
    lengths = []  # distance from the start to each route point
    total = 0.0
    last = (sub["lat"], sub["lon"])
    for point in sub["route"]:
        total += haversine(*last, *point)
        lengths.append(total)
        last = point
    lap = 0.0
    if sub["loop"] and len(sub["route"]) > 1:
        lap = total - lengths[0] + haversine(*sub["route"][-1], *sub["route"][0])
    return {"time": start, "speed": sub["speed"], "lengths": lengths, "lap": lap, "sub": sub, "off": False}


def website_sub_position(plan):
    """(lat, lon, bearing, speed, route index) by the website's clock.

    The website does the same sum; see docs/website_submarines.md before changing it."""
    sub, lengths, route = plan["sub"], plan["lengths"], plan["sub"]["route"]
    elapsed = max(0.0, time.time() + website_subs_clock_offset - plan["time"])
    distance = plan["speed"] * elapsed / 3600.0
    start = (sub["lat"], sub["lon"])
    if not route:  # straight along its heading
        position = destination_from_bearing(*start, sub["heading"], distance)
        # A great circle's bearing changes along the way.
        bearing = (haversine_bearing(*position, *start) + 180.0) % 360.0 if distance > 0.01 else sub["heading"]
        return (*position, bearing, plan["speed"], 0)
    if plan["lap"] > 0 and distance > lengths[0]:
        distance = lengths[0] + (distance - lengths[0]) % plan["lap"]
    index = next((i for i, length in enumerate(lengths) if distance < length), len(route))
    if index < len(route):
        before = route[index - 1] if index else start
        travelled = distance - (lengths[index - 1] if index else 0.0)
    elif plan["lap"] > 0:  # on the way back to the first point
        before, travelled, index = route[-1], distance - lengths[-1], 0
    else:  # finished
        before = route[-2] if len(route) > 1 else start
        return (*route[-1], haversine_bearing(*before, *route[-1]), 0.0, index)
    target = route[index]
    position = destination_from_bearing(*before, haversine_bearing(*before, *target), travelled)
    return (*position, haversine_bearing(*position, *target), plan["speed"], index)


WEBSITE_SUB_REJOIN_NM = 0.05


def follow_website_position(contact, plan):
    """Keep the sub exactly where the website shows it, or bring it back after it dodged."""
    if getattr(contact, "behaviour_state", "NORMAL") == "EVADING":
        plan["off"] = True
        return
    position_lat, position_lon, bearing, speed, index = website_sub_position(plan)
    contact.website_route_index = index
    if plan["off"]:
        gap = haversine(contact.contact_lat, contact.contact_long, position_lat, position_lon)
        if gap > WEBSITE_SUB_REJOIN_NM:
            contact.desired_bearing = haversine_bearing(contact.contact_lat, contact.contact_long, position_lat, position_lon)
            contact.original_speed = contact.target_speed = min(45.0, plan["speed"] * 1.25 + 2.0)
            return
        plan["off"] = False
    set_contact_latlon(contact, position_lat, position_lon)
    contact.bearing = contact.desired_bearing = bearing
    contact.speed = contact.original_speed = contact.target_speed = speed


def place_website_sub(contact, sub):
    """Put the sub exactly where staff set it."""
    set_contact_latlon(contact, sub["lat"], sub["lon"])
    contact.speed = contact.original_speed = contact.target_speed = sub["speed"]
    contact.bearing = contact.desired_bearing = sub["heading"]
    contact.commanded_speed = sub["speed"]
    contact.commanded_heading = sub["heading"]
    contact.depth = contact.target_depth = sub["depth"]
    contact.wanted_depth = None
    limit = sub_depth_limit(contact)
    if limit is not None and sub["depth"] > limit:
        contact.wanted_depth = sub["depth"]
        contact.depth = contact.target_depth = limit
    contact.hf_ordered_depth = contact.vlf_depth = contact.hf_reply = contact.sea_route_request = None
    if getattr(contact, "hf_state", "IDLE") != "IDLE":
        hf_stop_transmission(contact)
        contact.hf_state = "IDLE"


WEBSITE_SUB_ROUTE_MAX = 200
WEBSITE_SUB_ARRIVAL_NM = 0.3


def read_website_route(points):
    route = []
    for point in (points if isinstance(points, list) else [])[:WEBSITE_SUB_ROUTE_MAX]:
        if not isinstance(point, dict):
            continue
        lat_value = website_ship_number(point.get("latitude"), None, -90.0, 90.0)
        lon_value = website_ship_number(point.get("longitude"), None, -180.0, 180.0)
        if lat_value is not None and lon_value is not None:
            route.append((lat_value, lon_value))
    return route


def start_website_sub_route(contact, sub):
    """Follow the route from its first point. Kept apart from ship routes, which are shared and drawn."""
    contact.website_route = sub["route"]
    contact.website_route_loop = sub["loop"]
    contact.website_route_index = 0
    contact.website_plan = None  # set by the caller when the route began at positionAt
    contact.original_speed = contact.target_speed = sub["speed"]


def update_website_sub_routes():
    """Steer website subs along their routes. Torpedo evasion comes first."""
    if multiplayer_role == "JOIN":
        return
    for contact in contacts:
        plan = getattr(contact, "website_plan", None)
        if plan:
            if player_is_submarine() and contact.track_number == ownship_control_contact_track:
                contact.website_plan = None  # the player drives this one
                contact.website_left = True
            elif not str(getattr(contact, "shadow_target_name", "") or "").strip():
                follow_website_position(contact, plan)
                continue
        route = getattr(contact, "website_route", None)
        if not route:
            continue
        index = getattr(contact, "website_route_index", 0)
        if index >= len(route):
            continue
        if player_is_submarine() and contact.track_number == ownship_control_contact_track:
            continue  # the player drives this one
        if getattr(contact, "behaviour_state", "NORMAL") == "EVADING":
            continue
        for _ in range(len(route)):
            if haversine(contact.contact_lat, contact.contact_long, *route[index]) > WEBSITE_SUB_ARRIVAL_NM:
                break
            index += 1
            if index >= len(route) and contact.website_route_loop and len(route) > 1:
                index = 0
            if index >= len(route):
                break
        contact.website_route_index = index
        if index >= len(route):
            contact.original_speed = contact.target_speed = 0.0  # end of the route: stop
            continue
        contact.desired_bearing = haversine_bearing(contact.contact_lat, contact.contact_long, *route[index])


def read_website_sub(item):
    """Check one website entry. None if it can't be used."""
    if not isinstance(item, dict):
        return None
    sub_id = str(item.get("id") or "").strip()
    lat_value = website_ship_number(item.get("latitude"), None, -90.0, 90.0)
    lon_value = website_ship_number(item.get("longitude"), None, -180.0, 180.0)
    if not sub_id or lat_value is None or lon_value is None:
        return None
    sub_class = str(item.get("class") or "").strip()
    if sub_class not in REAL_SUBMARINE_CLASS_OPTIONS + BRITISH_SUBMARINE_CLASS_OPTIONS:
        sub_class = "Akula"
    team = str(item.get("team") or "REDFOR").strip().upper()
    return {
        "id": sub_id,
        "name": str(item.get("name") or sub_id).strip()[:32],
        "lat": lat_value,
        "lon": lon_value,
        "heading": website_ship_number(item.get("heading"), 0.0) % 360.0,
        "speed": website_ship_number(item.get("speed"), 5.0, 0.0, 40.0),
        "depth": website_ship_number(item.get("depth"), 100.0, 0.0, 600.0),
        "class": sub_class,
        "team": next((option for option in CONTACT_TEAM_OPTIONS if option.upper() == team), "REDFOR"),
        "stamp": str(item.get("positionAt") or ""),
        "route": read_website_route(item.get("route")),
        "loop": item.get("routeLoop") is True,
        "viewer": item.get("viewer") is True,  # anything else means: say nothing
        "report": read_website_sub_report(item.get("report")),
    }


def read_website_sub_report(report):
    """The newest report any host sent for this sub (see docs/website_sub_reports.md), or None."""
    if not isinstance(report, dict):
        return None
    sent = parse_feed_timestamp(report.get("sentAt"))
    if sent is None:
        return None
    if report.get("inGame") is False:
        return {"time": sent, "inGame": False}
    lat_value = website_ship_number(report.get("latitude"), None, -90.0, 90.0)
    lon_value = website_ship_number(report.get("longitude"), None, -180.0, 180.0)
    if lat_value is None or lon_value is None:
        return None
    ordered = report.get("orderedDepth")
    return {
        "time": sent,
        "inGame": True,
        "lat": lat_value,
        "lon": lon_value,
        "heading": website_ship_number(report.get("heading"), 0.0) % 360.0,
        "speed": website_ship_number(report.get("speed"), 0.0, 0.0, 60.0),
        "depth": website_ship_number(report.get("depth"), 0.0, 0.0, 600.0),
        "ordered": None if ordered is None else website_ship_number(ordered, None, 0.0, 600.0),
        "onRoute": report.get("onWebsiteRoute") is not False,
    }


WEBSITE_SUB_RESUME_MAX_S = 6 * 3600.0  # older reports are ignored
WEBSITE_SUB_RESUME_RUN_S = 1800.0  # moved on along its course for at most this long


def website_sub_newer_report(sub):
    """The report, if it was sent after staff last placed the sub and isn't too old."""
    report = sub.get("report")
    if not report:
        return None
    placed = parse_feed_timestamp(sub["stamp"])
    if placed is not None and report["time"] <= placed:
        return None
    age = time.time() + website_subs_clock_offset - report["time"]
    if age < -60 or age > WEBSITE_SUB_RESUME_MAX_S:
        return None
    return report


def resume_website_sub(contact, sub):
    """Carry on from what another host last reported: its course after an HF order, and its depth."""
    report = website_sub_newer_report(sub)
    if not report or not report["inGame"]:
        return False
    if report["ordered"] is not None:
        contact.hf_ordered_depth = report["ordered"]
        contact.depth = report["depth"]
        contact.target_depth = report["ordered"]
    if report["onRoute"]:
        return report["ordered"] is not None
    age = max(0.0, time.time() + website_subs_clock_offset - report["time"])
    run_nm = report["speed"] * min(age, WEBSITE_SUB_RESUME_RUN_S) / 3600.0
    position = destination_from_bearing(report["lat"], report["lon"], report["heading"], run_nm) if run_nm > 0.01 else (report["lat"], report["lon"])
    set_contact_latlon(contact, *position)
    contact.bearing = contact.desired_bearing = contact.commanded_heading = report["heading"]
    contact.speed = contact.original_speed = contact.target_speed = contact.commanded_speed = report["speed"]
    contact.depth = report["depth"]
    contact.target_depth = report["ordered"] if report["ordered"] is not None else report["depth"]
    contact.website_plan = None
    contact.website_route = []
    contact.website_left = True
    contact.wanted_depth = None
    limit = sub_depth_limit(contact)
    if limit is not None and contact.depth > limit:
        contact.wanted_depth = contact.target_depth
        contact.depth = contact.target_depth = limit
    return True


def sync_website_subs(items):
    global multiplayer_last_state_broadcast
    subs = {}
    for item in items:
        sub = read_website_sub(item)
        if sub is not None:
            subs.setdefault(sub["id"], sub)
    for sub_id in [key for key in website_subs_state if key not in subs]:
        record = website_subs_state.pop(sub_id)
        if record["contact"] in contacts:
            delete_contact(record["contact"], delete_rows=False)
    for sub_id, sub in subs.items():
        record = website_subs_state.get(sub_id)
        moved = record is None or record["stamp"] != sub["stamp"]
        rebuild = record is None or record["class"] != sub["class"]
        if record is not None and record["contact"] not in contacts and not moved:
            continue  # sunk or deleted here; staff bring it back by placing it again
        gone = website_sub_newer_report(sub)
        if record is None and gone and not gone["inGame"]:
            # Another host sank or deleted it after staff placed it.
            website_subs_state[sub_id] = {"stamp": sub["stamp"], "class": sub["class"], "contact": None, "route": (tuple(sub["route"]), sub["loop"])}
            continue
        contact = None if record is None or rebuild else record["contact"]
        if contact is None or contact not in contacts:
            if record is not None and record["contact"] in contacts:
                delete_contact(record["contact"], delete_rows=False)
            contact = sub_classes[sub["class"]](
                name=sub["name"], contact_lat=sub["lat"], contact_long=sub["lon"],
                speed=sub["speed"], depth=sub["depth"], bearing=sub["heading"]
            )
            contact.track_number = website_ship_track_number(f"sub:{sub_id}")
            contact.internal_type = "Sub-surface"
            contact.internal_class = sub["class"]
            contact.source = "WebSub"
            contact.website_sub_id = sub_id
            contact.detected = False
            contact.broadcasting = False
            contacts.append(contact)
            moved = True
        contact.name = sub["name"]
        contact.team = sub["team"]
        contact.web_viewer = sub["viewer"]  # kept on this computer, never sent to other players
        if moved:
            place_website_sub(contact, sub)
            multiplayer_last_state_broadcast = 0.0
        route_key = (tuple(sub["route"]), sub["loop"])
        if moved or record["route"] != route_key:
            start_website_sub_route(contact, sub)
            if moved:
                contact.behaviour_state = "NORMAL"
                contact.website_left = False
                contact.website_plan = website_sub_plan(sub)
                if contact.website_plan:
                    follow_website_position(contact, contact.website_plan)
                resume_website_sub(contact, sub)
        website_subs_state[sub_id] = {"stamp": sub["stamp"], "class": sub["class"], "contact": contact, "route": route_key}


# --- Reporting subs back to the website ---
# The host tells the website what each website sub is really doing, so the
# website's map can show depth changes and HF orders. See docs/website_sub_reports.md.
WEBSITE_SUB_REPORT_SECONDS = 15.0


def website_sub_report_url(settings):
    if settings["report_url"]:
        return settings["report_url"]
    return settings["url"].split("?")[0].rstrip("/") + "/state"


def website_sub_report(sub_id, record):
    """One sub as vASW has it now."""
    contact = record["contact"]
    if contact not in contacts:
        return {"id": sub_id, "inGame": False}
    ordered = getattr(contact, "hf_ordered_depth", None)
    if ordered is None:
        ordered = getattr(contact, "vlf_depth", None)
    return {
        "id": sub_id,
        "inGame": True,
        "latitude": round(float(contact.contact_lat), 5),
        "longitude": round(float(contact.contact_long), 5),
        "heading": round(float(contact.bearing or 0.0) % 360.0, 1),
        "speed": round(float(contact.speed or 0.0), 1),
        "depth": round(float(contact.depth or 0.0), 1),
        "orderedDepth": None if ordered is None else round(float(ordered), 1),
        "onWebsiteRoute": not getattr(contact, "website_left", False),
        "evading": getattr(contact, "behaviour_state", "NORMAL") == "EVADING",
        "radio": str(getattr(contact, "hf_state", "IDLE") or "IDLE").lower(),
    }


def _website_sub_report_send(url, token, body, session):
    try:
        require_https(url)
        request = urllib.request.Request(url, data=json.dumps(body).encode("utf-8"), method="POST", headers={
            "Content-Type": "application/json", "User-Agent": f"vASW/{APP_VERSION}", "Authorization": f"Bearer {token}"
        })
        with urllib.request.urlopen(request, timeout=10, context=https_context()) as response:
            response.read()
        website_host_ok()
        website_sub_report_results.put((session, None))
    except urllib.error.HTTPError as exc:
        if exc.code == 429:
            note_website_rate_limit(exc)
        website_sub_report_results.put((session, exc.code))
    except Exception as exc:
        website_sub_report_results.put((session, str(exc) or type(exc).__name__))


def report_website_subs(now):
    """Host only: send every website sub's real state every few seconds."""
    while not website_sub_report_results.empty():
        session, problem = website_sub_report_results.get()
        if session != website_subs_session:
            continue
        website_sub_reports["running"] = False
        if problem in (401, 403):
            # This token may read the subs but not report them. Normal for most members.
            website_sub_reports["refused"] = True
            print("Website submarines: this token can't send sub reports, so vASW won't try again")
        elif problem == 429:
            pass  # the shared website pause already covers this
        elif problem == 404:
            website_sub_reports["wait_until"] = now + 300.0  # the website hasn't added the page yet
        elif problem is not None:
            if problem != website_sub_reports["error"]:
                print(f"Website submarine report failed: {problem}")
            website_sub_reports["wait_until"] = now + 30.0
        website_sub_reports["error"] = "" if problem is None else str(problem)
    if multiplayer_role == "JOIN" or not website_subs_connected or not website_subs_state:
        return
    if (website_sub_reports["running"] or website_sub_reports["refused"] or now < website_sub_reports["wait_until"]
            or website_host_paused()):
        return
    if now - website_sub_reports["last"] < WEBSITE_SUB_REPORT_SECONDS:
        return
    website_sub_reports.update(last=now, running=True)
    settings = website_subs_settings()
    if not settings["token"]:
        return  # only a token holder may report
    at = datetime.datetime.fromtimestamp(now + website_subs_clock_offset, datetime.timezone.utc)
    body = {
        "sentAt": at.isoformat(timespec="milliseconds").replace("+00:00", "Z"),
        "submarines": [website_sub_report(sub_id, record) for sub_id, record in website_subs_state.items()],
    }
    Thread(
        target=_website_sub_report_send,
        args=(website_sub_report_url(settings), settings["token"], body, website_subs_session), daemon=True
    ).start()


def update_website_subs():
    """Called once per frame: apply a finished fetch, start the next when due."""
    global website_subs_fetch_running, website_subs_last_request, website_subs_connected, website_subs_error
    if not website_subs_should_run():
        if website_subs_state or website_subs_connected:
            clear_website_subs()
        return
    while not website_subs_results.empty():
        session, items, error = website_subs_results.get()
        if session != website_subs_session:
            continue
        website_subs_fetch_running = False
        if items is None:
            if error != website_subs_error:
                notify(f"Website submarines: {error}", "warn", replaces="Website submarines")
            website_subs_error = error
            if "without a token" in error:
                website_subs_last_request = time.time() + WEBSITE_SUBS_REFUSED_SECONDS - WEBSITE_SUBS_SECONDS
            continue
        first_reply = not website_subs_connected or website_subs_error
        website_subs_error = ""
        website_subs_connected = True
        sync_website_subs(items)
        shown = sum(1 for record in website_subs_state.values() if contact_is_shown_to_viewer(record["contact"]))
        if first_reply and shown:
            # Only count what this person may see; otherwise stay silent.
            notify(f"Website submarines: you can see {shown}", "ok", replaces="Website submarines")
    now = time.time()
    report_website_subs(now)
    if website_subs_fetch_running or now - website_subs_last_request < WEBSITE_SUBS_SECONDS or website_host_paused():
        return
    settings = website_subs_settings()
    token = "" if settings["token"] == website_subs_rejected_token else settings["token"]
    website_subs_last_request = now
    website_subs_fetch_running = True
    Thread(target=_website_subs_fetch, args=(settings["url"], token, website_subs_session), daemon=True).start()


def _website_ships_fetch(url, token):
    global website_ships_backoff_until, website_ships_rate_hits, website_ships_rejected_token
    try:
        headers = {"Accept": "application/json", "User-Agent": f"vASW/{APP_VERSION}"}
        if token:
            headers["Authorization"] = f"Bearer {token}"
        request = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(request, timeout=10, context=https_context()) as response:
            payload = json.loads(response.read().decode("utf-8"))
        ships = payload.get("ships") if isinstance(payload, dict) else None
        if not isinstance(ships, list):
            raise ValueError("response has no 'ships' list")
        website_host_ok()
        website_ships_results.put(("ok", payload, time.time()))
    except urllib.error.HTTPError as exc:
        if exc.code == 429:
            # Wait as long as the website asks, else 30s, 60s, 120s... (max 15 min).
            wait = note_website_rate_limit(exc)
            website_ships_results.put(("error", f"the website is busy (too many requests), retrying in {int(wait)}s", time.time()))
            return
        if exc.code in (401, 403):
            website_ships_rejected_token = token
        reason = ("access denied, check the feed token (not retrying until it changes)"
                  if exc.code in (401, 403) else f"the website returned HTTP {exc.code}")
        website_ships_results.put(("error", reason, time.time()))
    except urllib.error.URLError as exc:
        reason = exc.reason
        if isinstance(reason, ssl.SSLError):
            text = f"secure connection failed ({getattr(reason, 'reason', None) or reason})"
        elif isinstance(reason, (ConnectionRefusedError, socket.gaierror, OSError)):
            text = "can't reach the website (check your internet connection)"
        else:
            text = str(reason)
        website_ships_results.put(("error", text, time.time()))
    except (TimeoutError, socket.timeout):
        website_ships_results.put(("error", "the website took too long to answer", time.time()))
    except (ValueError, json.JSONDecodeError) as exc:
        website_ships_results.put(("error", f"unexpected reply from the website ({exc})", time.time()))
    except Exception as exc:
        website_ships_results.put(("error", str(exc), time.time()))


def parse_feed_timestamp(value):
    """ISO-8601 string (with Z or offset) or epoch seconds -> epoch seconds, or None."""
    if value is None or value == "":
        return None
    if isinstance(value, (int, float)):
        return float(value)
    try:
        text = str(value).strip().replace("Z", "+00:00")
        return datetime.datetime.fromisoformat(text).timestamp()
    except ValueError:
        return None


def website_ship_number(value, default=None, low=None, high=None):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(number):
        return default
    if (low is not None and number < low) or (high is not None and number > high):
        return default
    return number


def website_ship_track_number(ship_id):
    # Stable across polls and restarts, in the same 1-9999 range as other tracks.
    return zlib.crc32(ship_id.encode("utf-8")) % 9999 + 1


def apply_website_ship_fields(contact, ship, ship_id):
    contact_type = "Surface-Ship"
    classes = internal_contact_type_list.get(contact_type, [])
    contact_class = str(ship.get("class") or "Unknown").strip()
    if contact_class not in classes:
        contact_class = "Unknown"
    team = str(ship.get("team") or "Neutral").strip()
    team = next((option for option in CONTACT_TEAM_OPTIONS if option.upper() == team.upper()), "Neutral")
    model = str(ship.get("model") or "").strip()
    library = normalize_model_library(ship.get("modelLibrary") or MODEL_LIBRARY_AUTO)

    changed_class = (
        getattr(contact, "internal_class", None) != contact_class or
        getattr(contact, "gaist_model_title", "") != model and model or
        normalize_model_library(getattr(contact, "model_library", MODEL_LIBRARY_AUTO)) != library
    )
    contact.name = str(ship.get("name") or ship_id).strip()[:32]
    contact.source = "Website"
    contact.website_ship_id = ship_id
    contact.internal_type = contact_type
    contact.internal_class = contact_class
    contact.team = team
    contact.depth = 0
    contact.broadcasting = True
    contact.route_active = False
    contact.shadow_target_name = ""
    contact.model_library = library
    if changed_class:
        contact.gaist_model_title = model
        if not model:
            gaist_model_title_for_contact(contact)
        apply_surface_ship_acoustic_profile(contact)
    if contact_class == "Civilian":
        contact.classification_type = "Surface-Ship"
        contact.classification_class = "Civilian"
        contact.identity_status = "N"
        contact.operator_classified = True
        contact.detected = True
    else:
        apply_player_team_identity(contact)


def sync_website_ships(payload, received_at):
    """Make the Website-sourced contacts match the feed exactly."""
    global multiplayer_last_state_broadcast
    feed_time = parse_feed_timestamp(payload.get("updatedAt")) or received_at
    existing = {
        getattr(contact, "website_ship_id", ""): contact
        for contact in contacts if getattr(contact, "source", "") == "Website"
    }
    seen = set()
    created = 0
    for ship in payload.get("ships", []):
        if not isinstance(ship, dict):
            continue
        ship_id = str(ship.get("id") or "").strip()
        lat_value = website_ship_number(ship.get("latitude"), None, -90.0, 90.0)
        lon_value = website_ship_number(ship.get("longitude"), None, -180.0, 180.0)
        if not ship_id or ship_id in seen or lat_value is None or lon_value is None:
            continue
        seen.add(ship_id)
        heading = website_ship_number(ship.get("heading"), 0.0) % 360.0
        speed = max(0.0, website_ship_number(ship.get("speed"), 0.0, 0.0, 60.0))

        # Dead-reckon from when the website says the position was true, so every
        # client lands on the same spot whatever its poll timing.
        position_time = parse_feed_timestamp(ship.get("positionAt")) or feed_time
        elapsed = max(0.0, min(WEBSITE_SHIPS_MAX_EXTRAPOLATE_SECONDS, received_at - position_time))
        if speed > 0 and elapsed > 0:
            lat_value, lon_value = destination_from_bearing(lat_value, lon_value, heading, speed * elapsed / 3600.0)

        contact = existing.get(ship_id)
        if contact is None:
            contact = Contact(
                name=ship_id, tones=[], contact_lat=lat_value, contact_long=lon_value,
                speed=speed, depth=0, bearing=heading
            )
            contact.track_number = website_ship_track_number(ship_id)
            contacts.append(contact)
            created += 1
        apply_website_ship_fields(contact, ship, ship_id)
        contact.speed = speed
        contact.commanded_speed = speed
        contact.bearing = heading
        contact.commanded_heading = heading
        set_contact_latlon(contact, lat_value, lon_value)

    removed = 0
    for ship_id, contact in existing.items():
        if ship_id not in seen:
            delete_contact(contact, delete_rows=False)
            removed += 1
    if created or removed:
        multiplayer_last_state_broadcast = 0.0
        print(f"[Website] ships: {len(seen)} live, +{created}, -{removed}")


def update_website_ships():
    """Called once per frame: apply any finished fetch, start the next when due."""
    global website_ships_fetch_running, website_ships_last_request
    global website_ships_last_success, website_ships_last_error, website_ships_error_logged
    while not website_ships_results.empty():
        status, data, received_at = website_ships_results.get()
        website_ships_fetch_running = False
        if not website_ships_feed_should_run():
            continue  # switched to LOCAL while this request was in flight
        if status == "ok":
            was_live = website_ships_last_success > 0 and not website_ships_error_logged
            website_ships_last_success = received_at
            website_ships_last_error = ""
            website_ships_error_logged = ""
            sync_website_ships(data, received_at)
            if not was_live:
                count = sum(1 for contact in contacts if getattr(contact, "source", "") == "Website")
                notify(f"Website ship feed connected · {count} ship{'s' if count != 1 else ''}", "ok",
                       replaces="Website ship feed")
        else:
            website_ships_last_error = data
            if data != website_ships_error_logged:
                notify(f"Website ship feed unavailable: {data}", "warn")
                website_ships_error_logged = data

    if website_ships_fetch_running or not website_ships_feed_should_run():
        return
    settings = website_ships_settings()
    now = time.time()
    if now - website_ships_last_request < settings["interval"] or website_host_paused():
        return
    if website_ships_rejected_token is not None and settings["token"] == website_ships_rejected_token:
        return
    website_ships_last_request = now
    website_ships_fetch_running = True
    Thread(target=_website_ships_fetch, args=(settings["url"], settings["token"]), daemon=True).start()


def whale_acoustic_profile():
    base_shift = random.uniform(0.85, 1.15)
    source_db = random.uniform(82, 94)
    tones = [
        WhaleCallTone(95 * base_shift, source_db, "Whale Moan", sweep_hz=35, period_sec=random.uniform(6.0, 11.0), phase=random.random(), duty=0.55, harmonics=3, harmonic_drop=11),
        WhaleCallTone(180 * base_shift, source_db - 6, "Whale Harmonic", sweep_hz=75, period_sec=random.uniform(5.0, 9.0), phase=random.random(), duty=0.46, harmonics=3, harmonic_drop=10),
        WhaleCallTone(360 * base_shift, source_db - 12, "Whale Upsweep", sweep_hz=160, period_sec=random.uniform(4.5, 8.5), phase=random.random(), duty=0.32, harmonics=2, harmonic_drop=11),
        WhaleCallTone(720 * base_shift, source_db - 18, "Whale Phrase", sweep_hz=260, period_sec=random.uniform(3.5, 7.5), phase=random.random(), duty=0.26, harmonics=2, harmonic_drop=12),
        WhaleCallTone(random.uniform(1300, 2300), source_db - 24, "Whale Chirp", sweep_hz=random.uniform(450, 850), period_sec=random.uniform(2.8, 5.8), phase=random.random(), duty=0.18, harmonics=1),
        WhaleCallTone(random.uniform(2600, 3400), source_db - 32, "Whale High Call", sweep_hz=random.uniform(250, 700), period_sec=random.uniform(4.0, 7.0), phase=random.random(), duty=0.14, harmonics=1)
    ]
    return tones


def make_whale_contact(name, contact_lat, contact_long, speed, bearing):
    contact = Contact(
        name=name,
        tones=whale_acoustic_profile(),
        contact_lat=contact_lat,
        contact_long=contact_long,
        speed=speed,
        depth=random.uniform(30, 260),
        bearing=bearing
    )
    contact.internal_type = "Biological"
    contact.internal_class = "Whale"
    contact.classification_type = "Biological"
    contact.classification_class = "Whale"
    contact.identity_status = "N"
    contact.operator_classified = True
    contact.detected = False
    contact.broadcasting = False
    contact.acoustic_profile = "Whale"
    return contact

def normalized_range_nm(value, default=0.0):
    if value in (None, False, "", "False", "false"):
        return float(default)
    try:
        return max(0.0, min(250.0, float(value)))
    except (TypeError, ValueError):
        return float(default)


def add_contact_creation_row_for_contact(contact, range_nm=0):
    if contact_define_row_array:
        new_x = contact_define_row_array[-1].row_panel.rect.right + 10
    else:
        new_x = 5

    row = ContactDefineRow(y=0, manager=manager, container=contact_define_container)
    row.row_panel.set_relative_position((new_x, 10))
    contact_define_row_array.append(row)

    row.contact_name_textbox.set_text(str(getattr(contact, "name", "")))
    row.sub_lat_textbox.set_text(f"{float(getattr(contact, 'contact_lat', 0)):.5f}")
    row.sub_long_textbox.set_text(f"{float(getattr(contact, 'contact_long', 0)):.5f}")
    row.sub_range_textbox.set_text(f"{float(range_nm):.1f}")
    row.set_internal_type(
        getattr(contact, "internal_type", "Sub-surface"),
        getattr(contact, "internal_class", "Akula"),
        getattr(contact, "gaist_model_title", "Auto") or "Auto"
    )
    row.set_broadcasting(getattr(contact, "broadcasting", False))
    row.set_team(getattr(contact, "team", "Neutral"))
    row.sub_speed_textbox.set_text(str(int(round(float(getattr(contact, "speed", 0) or 0)))))
    row.sub_bearing_textbox.set_text(str(int(round(float(getattr(contact, "bearing", 0) or 0)))))
    row.sub_depth_textbox.set_text(str(int(round(float(getattr(contact, "depth", 0) or 0)))))
    row.update_from_textboxes()
    row.defined_contact_track = getattr(contact, "track_number", None)
    update_contact_define_scroll_area()
    return row


def typed_civilian_origin_latlon():
    lat_text = civilian_lat_entry.get_text().strip()
    lon_text = civilian_lon_entry.get_text().strip()
    if lat_text == "" and lon_text == "":
        return None
    try:
        typed_lat = float(lat_text)
        typed_lon = float(lon_text)
    except ValueError:
        print("Civilian traffic skipped: enter valid decimal lat/lon or leave both blank")
        return False
    if not (-90 <= typed_lat <= 90 and -180 <= typed_lon <= 180):
        print("Civilian traffic skipped: lat/lon outside valid range")
        return False
    return typed_lat, typed_lon


def generate_dynamic_civilian_traffic(count=24, origin=None):
    if website_ship_source_active():
        notify("Civilian traffic is off while Ship Source is WEBSITE. Switch to LOCAL to generate it.", "info")
        return []
    print("Generating civilian traffic around the world")
    created_contacts = []
    start_number = len([c for c in contacts if getattr(c, "internal_class", "") == "Civilian"]) + 1

    skipped = 0
    for index in range(count):
        sea_point = random_global_sea_point()
        if sea_point is None:
            skipped += 1
            continue
        contact_lat, contact_lon, _, spawn_bearing = sea_point
        speed = random.uniform(6, 24)
        course = (spawn_bearing + random.uniform(65, 295)) % 360
        contact = make_civilian_surface_contact(
            f"CIV {start_number + len(created_contacts):02d}",
            contact_lat,
            contact_lon,
            speed,
            course
        )
        contact.source = "RandomCivilian"
        contacts.append(contact)
        created_contacts.append(contact)
        add_contact_creation_row_for_contact(contact, 0)

    print(f"Generated {len(created_contacts)} global civilian surface contacts offshore; skipped {skipped}")
    return created_contacts


def cleanup_recently_lost_multiplayer_peers(now=None):
    if now is None:
        now = time.time()
    for peer_id, peer in list(multiplayer_recently_lost_peers.items()):
        if now - float(peer.get("lost_at", now) or now) > MULTIPLAYER_CIVILIAN_CONTACT_RETENTION_SECONDS:
            multiplayer_recently_lost_peers.pop(peer_id, None)


def multiplayer_player_traffic_origins(include_recently_lost=False):
    cleanup_recently_lost_multiplayer_peers()
    origins = []
    own_latlon = None if DEDICATED_HOST_MODE else (current_player_lat_lon_for_mp() if "current_player_lat_lon_for_mp" in globals() else None)
    if own_latlon is not None:
        origins.append({
            "id": MULTIPLAYER_ID,
            "label": MULTIPLAYER_CALLSIGN,
            "lat": float(own_latlon[0]),
            "lon": float(own_latlon[1]),
            "active": True
        })
    for peer in multiplayer_peers.values():
        try:
            origins.append({
                "id": str(peer.get("id", "")),
                "label": str(peer.get("callsign", "MP")),
                "lat": float(peer.get("lat")),
                "lon": float(peer.get("lon")),
                "active": True
            })
        except (TypeError, ValueError):
            continue
    if include_recently_lost:
        active_ids = {str(origin.get("id", "")) for origin in origins}
        for peer_id, peer in multiplayer_recently_lost_peers.items():
            if peer_id in active_ids:
                continue
            try:
                origins.append({
                    "id": str(peer_id),
                    "label": str(peer.get("callsign", "MP")),
                    "lat": float(peer.get("lat")),
                    "lon": float(peer.get("lon")),
                    "active": False,
                    "lost_at": float(peer.get("lost_at", 0.0) or 0.0)
                })
            except (TypeError, ValueError):
                continue
    return origins

def contact_within_any_origin(contact, origins, radius_nm):
    for origin in origins:
        if haversine(origin["lat"], origin["lon"], contact.contact_lat, contact.contact_long) <= radius_nm:
            return True
    return False


def random_host_civilian_contact(origin, name):
    sea_point = random_sea_point_near(
        origin["lat"],
        origin["lon"],
        min_range_nm=5.0,
        max_range_nm=HOST_CIVILIAN_TRAFFIC_RADIUS_NM,
        min_offshore_nm=CIVILIAN_TRAFFIC_MIN_OFFSHORE_NM,
        attempts=220
    )
    if sea_point is None:
        return None
    contact_lat, contact_lon, _, spawn_bearing = sea_point
    contact = make_civilian_surface_contact(
        name,
        contact_lat,
        contact_lon,
        random.uniform(6, 24),
        (spawn_bearing + random.uniform(65, 295)) % 360
    )
    contact.source = "HostCivilian"
    contact.host_civilian_owner = str(origin["id"])
    return contact


def update_host_civilian_traffic(force=False):
    global host_civilian_traffic_last_update, multiplayer_last_state_broadcast
    if not multiplayer_is_host_role() or website_ship_source_active():
        return 0
    now = time.time()
    if not force and now - host_civilian_traffic_last_update < HOST_CIVILIAN_TRAFFIC_REFRESH_SECONDS:
        return 0
    host_civilian_traffic_last_update = now
    cleanup_recently_lost_multiplayer_peers(now)

    active_origins = multiplayer_player_traffic_origins(include_recently_lost=False)
    retained_origins = multiplayer_player_traffic_origins(include_recently_lost=True)
    if not active_origins and not retained_origins:
        before_count = len(contacts)
        contacts[:] = [contact for contact in contacts if getattr(contact, "source", "") != "HostCivilian"]
        removed = before_count - len(contacts)
        if removed:
            multiplayer_last_state_broadcast = 0.0
            print(f"[HOST] civilian traffic: +0, -{removed}, no retained player areas")
        return 0

    before_count = len(contacts)
    contacts[:] = [
        contact for contact in contacts
        if getattr(contact, "source", "") != "HostCivilian" or
        contact_within_any_origin(contact, retained_origins, HOST_CIVILIAN_TRAFFIC_RADIUS_NM * 1.15)
    ]

    created = 0
    start_number = len([contact for contact in contacts if getattr(contact, "internal_class", "") == "Civilian"]) + 1
    for origin in active_origins:
        origin_id = str(origin.get("id", ""))
        if not origin_id:
            continue
        nearby = [
            contact for contact in contacts
            if contact_is_civilian_surface(contact) and
            (getattr(contact, "source", "") == "HostCivilian" or getattr(contact, "mp_contributed", False)) and
            haversine(origin["lat"], origin["lon"], contact.contact_lat, contact.contact_long) <= HOST_CIVILIAN_TRAFFIC_RADIUS_NM
        ]
        needed = max(0, HOST_CIVILIAN_TRAFFIC_TARGET_PER_PLAYER - len(nearby))
        made_for_origin = 0
        for _ in range(needed):
            contact = random_host_civilian_contact(origin, f"CIV {start_number + created:02d}")
            if contact is None:
                continue
            contacts.append(contact)
            created += 1
            made_for_origin += 1
        if made_for_origin or nearby:
            host_civilian_traffic_generated_origins.add(origin_id)

    removed = before_count + created - len(contacts)
    if created or removed:
        multiplayer_last_state_broadcast = 0.0
        print(f"[HOST] civilian traffic: +{created}, -{removed}, {len(active_origins)} active player areas, {len(retained_origins) - len(active_origins)} retained stale areas")
    return created

def generate_random_whales(count=None, origin=None):
    if count is None:
        count = random.randint(3, 7)
    if origin is None:
        typed_origin = typed_civilian_origin_latlon()
        if typed_origin is False:
            return []
        origin = typed_origin or current_ownship_latlon()
    if origin is None:
        return []

    origin_lat, origin_lon = origin
    print(f"Generating whale biologics around {origin_lat:.5f}, {origin_lon:.5f}")
    created_contacts = []
    start_number = len([c for c in contacts if getattr(c, "internal_class", "") == "Whale"]) + 1
    group_bearing = random.uniform(0, 360)
    group_range_nm = random.uniform(3, 18)
    group_lat, group_lon = destination_from_bearing(origin_lat, origin_lon, group_bearing, group_range_nm)

    for index in range(count):
        local_range_nm = random.uniform(0.2, 4.5)
        local_bearing = random.uniform(0, 360)
        contact_lat, contact_lon = destination_from_bearing(
            group_lat,
            group_lon,
            local_bearing,
            local_range_nm
        )
        speed = random.uniform(1.5, 6.0)
        course = (local_bearing + random.uniform(80, 280)) % 360
        contact = make_whale_contact(
            f"WHALE {start_number + index:02d}",
            contact_lat,
            contact_lon,
            speed,
            course
        )
        contacts.append(contact)
        created_contacts.append(contact)
        add_contact_creation_row_for_contact(contact, group_range_nm + local_range_nm)

    print(f"Generated {len(created_contacts)} random whale biologic contacts")
    return created_contacts


def ensure_random_whales(min_count=5):
    existing_whales = [
        contact for contact in contacts
        if getattr(contact, "internal_type", "") == "Biological" and
        getattr(contact, "internal_class", "") == "Whale"
    ]
    missing_count = max(0, min_count - len(existing_whales))
    if missing_count <= 0:
        return []

    origin = None
    try:
        if lat is not None and long is not None:
            own_lat = float(lat)
            own_lon = float(long)
            if math.isfinite(own_lat) and math.isfinite(own_lon):
                origin = (own_lat, own_lon)
    except (TypeError, ValueError):
        origin = None

    return generate_random_whales(count=missing_count, origin=origin)


# Nuclear boats must keep cooling the reactor, so this is there even when stopped.
REACTOR_TONE_LABEL = "Reactor"
REACTOR_TONES = {  # class: (Hz, dB)
    "Akula": (620, 90),
    "Delta IV": (640, 96),
    "Borei": (680, 86),
    "Yasen": (660, 86),
    "Astute": (740, 83),
    "Vanguard": (700, 85),
    "Trafalgar": (720, 88),
}


def add_reactor_tone(contact, profile_name):
    freq, db = REACTOR_TONES[profile_name]
    contact.tones.append(Tone(freq=freq, db=db, label=REACTOR_TONE_LABEL, harmonics=2, harmonic_drop=8))


class KiloSubmarine(Contact):
    def __init__(self,name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Kilo", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 250
        self.pump_noise = 1000
        self.cav_noise = 1500
        self.prop_noise_db = 87.5
        self.pump_noise_db = 77.5
        self.cav_noise_db = 90
        self.source_noise = 100
        self.cav_speed = 6

        # Preload tones
        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Propeller", harmonics=3, harmonic_drop=6),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)
        ]
        apply_blade_count_metadata(self, "Kilo")


class AkulaSubmarine(Contact):
    def __init__(self,name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Akula", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 350
        self.pump_noise = 1500
        self.cav_noise = 2500
        self.prop_noise_db = 97.5
        self.pump_noise_db = 87.5
        self.cav_noise_db = 95
        self.source_noise = 115
        self.cav_speed = 9

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Propeller", harmonics=3, harmonic_drop=6),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)
        ]
        apply_blade_count_metadata(self, "Akula")
        add_reactor_tone(self, "Akula")


class DeltaIVSubmarine(Contact):
    def __init__(self,name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Delta IV", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 500
        self.pump_noise = 2000
        self.cav_noise = 2800
        self.prop_noise_db = 107.5
        self.pump_noise_db = 97.5
        self.cav_noise_db = 102.5
        self.source_noise = 120
        self.cav_speed = 10

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Propeller", harmonics=3, harmonic_drop=6),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)
        ]
        apply_blade_count_metadata(self, "Delta IV")
        add_reactor_tone(self, "Delta IV")


class BoreiSubmarine(Contact):
    def __init__(self,name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Borei", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 300
        self.pump_noise = 1500
        self.cav_noise = 2500
        self.prop_noise_db = 92.5
        self.pump_noise_db = 82.5
        self.cav_noise_db = 90
        self.source_noise = 110
        self.cav_speed = 12

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Propeller", harmonics=3, harmonic_drop=6),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)
        ]
        apply_blade_count_metadata(self, "Borei")
        add_reactor_tone(self, "Borei")


class YasenSubmarine(Contact):
    def __init__(self, name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Yasen", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 500
        self.pump_noise = 1700
        self.cav_noise = 3000
        self.prop_noise_db = 95
        self.pump_noise_db = 82.5
        self.cav_noise_db = 87.5
        self.source_noise = 105
        self.cav_speed = 14

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Propeller", harmonics=3, harmonic_drop=6),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)]
        apply_blade_count_metadata(self, "Yasen")
        add_reactor_tone(self, "Yasen")
# mathsy variables for acoustic formulas

class AstuteSubmarine(Contact):
    # RN Astute-class SSN: pump-jet propulsor, rafted machinery. Quietest profile in the sim.
    def __init__(self, name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Astute", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 420
        self.pump_noise = 1650
        self.cav_noise = 3200
        self.prop_noise_db = 88
        self.pump_noise_db = 78
        self.cav_noise_db = 84
        self.source_noise = 98
        self.cav_speed = 16

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Pump-jet", harmonics=2, harmonic_drop=8),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)
        ]
        apply_blade_count_metadata(self, "Astute")
        add_reactor_tone(self, "Astute")


class VanguardSubmarine(Contact):
    # RN Vanguard-class SSBN: large pump-jet boat, low-frequency machinery, patrols slow.
    def __init__(self, name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Vanguard", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 280
        self.pump_noise = 1250
        self.cav_noise = 2300
        self.prop_noise_db = 91
        self.pump_noise_db = 81
        self.cav_noise_db = 86
        self.source_noise = 102
        self.cav_speed = 13

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Pump-jet", harmonics=2, harmonic_drop=8),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)
        ]
        apply_blade_count_metadata(self, "Vanguard")
        add_reactor_tone(self, "Vanguard")


class TrafalgarSubmarine(Contact):
    # RN Trafalgar-class SSN: older pump-jet boat, louder machinery than Astute.
    def __init__(self, name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Trafalgar", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 380
        self.pump_noise = 1450
        self.cav_noise = 2700
        self.prop_noise_db = 94
        self.pump_noise_db = 85
        self.cav_noise_db = 90
        self.source_noise = 108
        self.cav_speed = 11

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Pump-jet", harmonics=3, harmonic_drop=7),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)
        ]
        apply_blade_count_metadata(self, "Trafalgar")
        add_reactor_tone(self, "Trafalgar")


class BUTECEmitter(Contact):
    def __init__(self, name, contact_lat, contact_long, speed, depth, bearing):
        super().__init__("Yasen", [], contact_lat, contact_long, speed, depth, bearing)
        self.prop_noise = 500
        self.pump_noise = 1000
        self.cav_noise = 1500
        self.prop_noise_db = 100
        self.pump_noise_db = 100
        self.cav_noise_db = 100
        self.source_noise = 100
        self.cav_speed = 0

        self.tones = [
            Tone(freq=self.prop_noise, db=self.prop_noise_db, label="Propeller", harmonics=3, harmonic_drop=6),
            Tone(freq=self.pump_noise, db=self.pump_noise_db, label="Pump", harmonics=2, harmonic_drop=4),
            Tone(freq=self.cav_noise, db=self.cav_noise_db, label="Cavitation", harmonics=1)]
        apply_blade_count_metadata(self, "Emitter")
# mathsy variables for acoustic formulas







sub_classes = {
    'Kilo': KiloSubmarine,
    'Akula': AkulaSubmarine,
    'Delta': DeltaIVSubmarine,
    'Borei': BoreiSubmarine,
    'Yasen': YasenSubmarine,
    'Astute': AstuteSubmarine,
    'Vanguard': VanguardSubmarine,
    'Trafalgar': TrafalgarSubmarine,
    'American': AstuteSubmarine,  # legacy saves
    'Emitter': BUTECEmitter
}


def resolve_submarine_class_selection(selected_class):
    selected_class = str(selected_class or '').strip()
    if selected_class.lower() == 'random':
        return random.choice(REAL_SUBMARINE_CLASS_OPTIONS)
    return LEGACY_SUBMARINE_CLASS_ALIASES.get(selected_class, selected_class)


# ---------------------------------------------------------------------------
# Acoustic loss model
# ---------------------------------------------------------------------------
# These formulas reduce source dB by spreading and absorption losses. They are
# used by Tone.calc_received_db() when each sonobuoy estimates contact strength.
sub_trail = []
max_trail_length = 100  # Maximum number of points to store

def prop_absorption_loss(distance_nmi, prop_freq_khz):
    """
    Calculate absorption loss for propeller noise.
    Distance in nautical miles, freq in kHz.
    """
    distance_km = distance_nmi * 1.852
    f2 = prop_freq_khz ** 2
    alpha = (0.11 * f2) / (1 + f2) + (44 * f2) / (4100 + f2) + 2.75e-4 * f2 + 0.003  # dB/km
    return alpha * distance_km 


def circular_spreading_loss(distance_nmi):
    distance_m = max(distance_nmi * 1852.0, 1.0)
    return 10 * math.log10(distance_m)


def difar_transmission_loss(distance_nmi, freq_hz):
    return circular_spreading_loss(distance_nmi) + prop_absorption_loss(distance_nmi, freq_hz / 1000)


def difar_background_noise_db(freq_hz):
    freq_hz = max(10.0, float(freq_hz))
    low_frequency_shipping = 56.0 - 9.0 * math.log10(max(freq_hz / 100.0, 1.0))
    wind_sea_noise = 42.0 + 12.0 * math.log10(max(freq_hz / 1000.0, 0.1))
    electronics_floor = 34.0
    powers = [10 ** (level / 10) for level in (low_frequency_shipping, wind_sea_noise, electronics_floor)]
    return 10 * math.log10(sum(powers))


def difar_received_db(source_db, distance_nmi, freq_hz, source_depth_m=0, receiver_depth_m=0, path=None):
    """path is seabed_path() between the two ends, or None to leave the seabed out."""
    return (
        source_db -
        difar_transmission_loss(distance_nmi, freq_hz) -
        environmental_acoustic_loss(distance_nmi, freq_hz, source_depth_m, receiver_depth_m, path["mean"] if path else None) -
        seabed_path_loss(path, distance_nmi, freq_hz, source_depth_m, receiver_depth_m)
    )


def difar_snr_db(source_db, distance_nmi, freq_hz):
    return difar_received_db(source_db, distance_nmi, freq_hz) - difar_background_noise_db(freq_hz)


def calc_difar_bearing_uncert_from_snr(snr_db, range_nm=None):
    snr_db = max(DIFAR_MIN_SNR_DB, float(snr_db))
    snr_margin = snr_db - DIFAR_MIN_SNR_DB

    if range_nm is not None:
        range_nm = max(0.0, float(range_nm))
        if range_nm <= 2.2 and snr_margin >= 3.0:
            return 0.0
        if range_nm <= 2.2:
            return 3.0
        if range_nm <= 3.0 and snr_margin >= 6.0:
            return 0.0
        if range_nm <= 3.0:
            return 6.0

    if snr_margin >= 14.0:
        return 0.0

    return min(35.0, 2.0 + 28.0 * math.exp(-snr_margin / 4.0))


def contact_radial_velocity_towards_receiver_mps(contact, receiver_lat, receiver_lon):
    speed_mps = float(getattr(contact, "speed", 0) or 0) * 0.514444
    if speed_mps == 0:
        return 0.0

    course_rad = math.radians(float(getattr(contact, "bearing", 0) or 0))
    velocity_north = math.cos(course_rad) * speed_mps
    velocity_east = math.sin(course_rad) * speed_mps
    bearing_to_receiver = math.radians(
        haversine_bearing(
            float(contact.contact_lat),
            float(contact.contact_long),
            receiver_lat,
            receiver_lon
        )
    )
    receiver_unit_north = math.cos(bearing_to_receiver)
    receiver_unit_east = math.sin(bearing_to_receiver)
    return velocity_north * receiver_unit_north + velocity_east * receiver_unit_east


def doppler_shifted_frequency(freq_hz, contact, receiver_lat, receiver_lon):
    radial_towards_receiver = contact_radial_velocity_towards_receiver_mps(contact, receiver_lat, receiver_lon)
    radial_towards_receiver = max(-80.0, min(80.0, radial_towards_receiver))
    return freq_hz * SOUND_SPEED_MPS / max(1.0, SOUND_SPEED_MPS - radial_towards_receiver)


ACTIVE_TORPEDO_PING_FREQ_HZ = 3200.0
ACTIVE_TORPEDO_PING_SOURCE_DB = 124.0
ACTIVE_TORPEDO_PING_PERIOD_SEC = 2.0
ACTIVE_TORPEDO_PING_WIDTH_SEC = 0.35


def active_torpedo_ping_phase(torpedo, timestamp):
    return (timestamp - getattr(torpedo, "launch_time", timestamp)) % ACTIVE_TORPEDO_PING_PERIOD_SEC


def active_torpedo_ping_state(torpedo, now=None):
    if now is None:
        now = time.time()
    if (
        getattr(torpedo, "seeker_mode", "PASSIVE") != "ACTIVE" or
        getattr(torpedo, "finished", False) or
        getattr(torpedo, "detonated", False)
    ):
        return False, ACTIVE_TORPEDO_PING_FREQ_HZ, 0.0, 0.0

    phase = active_torpedo_ping_phase(torpedo, now)
    if phase > ACTIVE_TORPEDO_PING_WIDTH_SEC:
        return False, ACTIVE_TORPEDO_PING_FREQ_HZ, 0.0, phase / ACTIVE_TORPEDO_PING_PERIOD_SEC

    pulse_progress = phase / max(0.001, ACTIVE_TORPEDO_PING_WIDTH_SEC)
    sweep = math.sin(pulse_progress * math.pi)
    freq_hz = ACTIVE_TORPEDO_PING_FREQ_HZ + (90.0 * sweep)
    source_db = ACTIVE_TORPEDO_PING_SOURCE_DB - (2.0 * pulse_progress)
    return True, freq_hz, source_db, pulse_progress


def build_passive_difar_emitter_detection(source, source_lat, source_lon, sono_lat, sono_lon,
                                          freq_hz, source_db, label):
    if source_db <= 0:
        return None

    distance_nm = haversine(source_lat, source_lon, sono_lat, sono_lon)
    path = seabed_path(source_lat, source_lon, sono_lat, sono_lon)
    received_db = difar_received_db(source_db, distance_nm, freq_hz, path=path)
    snr_db = received_db - difar_background_noise_db(freq_hz)
    if snr_db < DIFAR_MIN_SNR_DB:
        return None

    bearing = haversine_bearing(sono_lat, sono_lon, source_lat, source_lon)
    uncert = calc_difar_bearing_uncert_from_snr(snr_db, distance_nm)
    if uncert >= 90:
        return None

    return {
        "contact": source,
        "contact_like": False,
        "label": label,
        "bearing": bearing,
        "db": received_db,
        "snr": snr_db,
        "freq": freq_hz,
        "uncert": uncert
    }


def iter_passive_active_difar_detections(sono_lat, sono_lon):
    detections = []
    now = time.time()

    for active_sono in globals().get("active_sono_array", []):
        if not getattr(active_sono, "current_transmitting", False):
            continue
        freq_hz = float(getattr(active_sono, "current_freq_hz", 0.0) or 0.0)
        source_db = float(getattr(active_sono, "current_source_db", 0.0) or 0.0)
        if freq_hz <= 0 or source_db <= 0 or freq_hz > fs / 2:
            continue  # silent, or too high for a DIFAR to hear
        source_lat, source_lon = pix_to_latlong(active_sono.x, active_sono.y)
        detection = build_passive_difar_emitter_detection(
            active_sono,
            source_lat,
            source_lon,
            sono_lat,
            sono_lon,
            freq_hz,
            source_db,
            "DICASS PING"
        )
        if detection is not None:
            detections.append(detection)

    for torpedo in globals().get("torp_array", []):
        transmitting, freq_hz, source_db, _ = active_torpedo_ping_state(torpedo, now)
        if transmitting:
            torpedo.last_active_ping_until = now + 0.45
        elif now <= getattr(torpedo, "last_active_ping_until", 0.0):
            transmitting = True
            freq_hz = ACTIVE_TORPEDO_PING_FREQ_HZ
            source_db = ACTIVE_TORPEDO_PING_SOURCE_DB - 6.0
        if not transmitting:
            continue
        torp_lat, torp_lon = pix_to_latlong(torpedo.pos.x, torpedo.pos.y)
        detection = build_passive_difar_emitter_detection(
            torpedo,
            torp_lat,
            torp_lon,
            sono_lat,
            sono_lon,
            freq_hz,
            source_db,
            "ACTIVE TORP"
        )
        if detection is not None:
            detections.append(detection)

    return detections


def pump_absorption_loss(distance_nmi, pump_freq_khz):
    distance_km = distance_nmi * 1.852
    f2 = pump_freq_khz ** 2
    alpha = (0.11 * f2) / (1 + f2) + (44 * f2) / (4100 + f2) + 2.75e-4 * f2 + 0.003
    return alpha * distance_km

def cav_absorption_loss(distance_nmi, cav_freq_khz):
    distance_km = distance_nmi * 1.852
    f2 = cav_freq_khz ** 2
    alpha = (0.11 * f2) / (1 + f2) + (44 * f2) / (4100 + f2) + 2.75e-4 * f2 + 0.003
    return alpha * distance_km



def spherical_spreading_loss(distance_nmi):
    """
    Calculate spherical spreading loss in dB.
    Distance in nautical miles.
    """
    distance_km = distance_nmi * 1.852
    if distance_km <= 0:
        return 0
    # Convert nmi to meters for log10 calculation (optional)
    # or directly calculate log10(distance_nmi) if you want spreading in nmi units
    # Usually spreading is distance-based, so just use nmi directly:
    return 20 * math.log10(distance_km)

noise_amplitude = 0

buffer_duration = 60  # seconds
signal_buffer = np.array([], dtype=np.float32)

chunk_duration = SPECTROGRAM_CHUNK_SECONDS  # seconds per update
samples_per_chunk = int(fs * chunk_duration)

last_signal_update = 0
last_spec_update = 0




def band_limited_noise(min_freq, max_freq, fs, duration, amplitude):
    t = np.linspace(0, duration, int(fs * duration), endpoint=False)
    noise = np.random.normal(0, 1, len(t))
    # Bandpass filter
    b, a = butter(4, [min_freq / (fs / 2), max_freq / (fs / 2)], btype='band')
    filtered = filtfilt(b, a, noise)
    # Normalize and scale
    filtered /= np.max(np.abs(filtered))
    return amplitude * filtered


def get_sonobuoy_by_channel(sono_channel):
    for sono in sono_array:
        if str(sono.channel) == str(sono_channel):
            return sono
    return next((ear for ear in listening_dipper_ears() if str(ear.channel) == str(sono_channel)), None)


def generate_torpedo_acoustic_signal(t, fs, duration, sono_channel):
    """Generate torpedo runner/impact audio using the existing Tone loss model."""
    sono = get_sonobuoy_by_channel(sono_channel)
    if sono is None:
        return np.zeros_like(t)

    torpedo_signal = np.zeros_like(t)

    for torpedo in torp_array:
        torp_lat, torp_lon = pix_to_latlong(torpedo.pos.x, torpedo.pos.y)

        if torpedo.detonated:
            elapsed = time.time() - torpedo.detonation_started
            if elapsed <= 0.25:
                explosion_tone = Tone(freq=120, db=88, label="Torpedo Explosion")
                received_db = explosion_tone.calc_received_db((sono.x, sono.y), torp_lat, torp_lon)
                burst_amp = min(0.012, 10 ** ((received_db - 102) / 20))
                envelope = np.exp(-28 * t)
                torpedo_signal += band_limited_noise(80, fs / 2 - 100, fs, duration, burst_amp) * envelope
            continue

        if torpedo.finished:
            continue

        blade_freq = 650 + (torpedo.speed_kts * 8)
        runner_tone = Tone(freq=blade_freq, db=108, label="Torpedo Runner", harmonics=2, harmonic_drop=7)
        received_db = runner_tone.calc_received_db((sono.x, sono.y), torp_lat, torp_lon)
        runner_tone.set_received_db_and_freq(sono_channel, received_db, runner_tone.freq)

        for freq, db in runner_tone.get_components(str(sono_channel)):
            amp = 10 ** (db / 20)
            torpedo_signal += amp * np.sin(2 * np.pi * freq * t)

        cav_amp = 10 ** ((received_db - 12) / 20)
        torpedo_signal += band_limited_noise(450, 2600, fs, duration, cav_amp)

        if getattr(torpedo, "seeker_mode", "PASSIVE") == "ACTIVE":
            chunk_start = time.time()
            phases = np.mod(
                chunk_start + t - getattr(torpedo, "launch_time", chunk_start),
                ACTIVE_TORPEDO_PING_PERIOD_SEC
            )
            pulse_mask = phases <= ACTIVE_TORPEDO_PING_WIDTH_SEC
            if np.any(pulse_mask):
                pulse_progress = phases / max(0.001, ACTIVE_TORPEDO_PING_WIDTH_SEC)
                sweep = np.sin(np.clip(pulse_progress, 0.0, 1.0) * math.pi)
                ping_freqs = ACTIVE_TORPEDO_PING_FREQ_HZ + (90.0 * sweep)
                ping_tone = Tone(
                    freq=ACTIVE_TORPEDO_PING_FREQ_HZ,
                    db=ACTIVE_TORPEDO_PING_SOURCE_DB,
                    label="Active Torpedo Ping",
                    harmonics=1
                )
                ping_received_db = ping_tone.calc_received_db((sono.x, sono.y), torp_lat, torp_lon)
                ping_amp = min(0.16, 10 ** ((ping_received_db - 88) / 20))
                pulse_env = np.where(
                    pulse_mask,
                    np.sin(np.clip(pulse_progress, 0.0, 1.0) * math.pi),
                    0.0
                )
                torpedo_signal += ping_amp * pulse_env * np.sin(2 * np.pi * ping_freqs * t)

    return torpedo_signal


def torpedo_explosion_audible(sono_channel, max_distance_nm=4):
    sono = get_sonobuoy_by_channel(sono_channel)
    if sono is None:
        return False

    sono_pos = pygame.Vector2(sono.x, sono.y)
    for torpedo in torp_array:
        if not torpedo.detonated:
            continue
        if time.time() - torpedo.detonation_started > 0.35:
            continue
        if world_distance_nm(torpedo.pos, sono_pos) <= max_distance_nm:
            return True
    return False


def water_impact_signal(t, fs, duration, sono_channel):
    sono = get_sonobuoy_by_channel(sono_channel)
    if sono is None:
        return np.zeros_like(t)

    signal = np.zeros_like(t)
    now = time.time()
    sono_pos = pygame.Vector2(sono.x, sono.y)
    for splash in splash_effects:
        age = now - float(splash.get("start", now))
        if age < 0 or age > 0.55:
            continue
        splash_pos = pygame.Vector2(splash.get("pos", sono_pos))
        distance_nm = max(0.02, world_distance_nm(splash_pos, sono_pos))
        received_db = 96.0 - difar_transmission_loss(distance_nm, 900.0)
        amp = min(0.09, 10 ** ((received_db - 82.0) / 20))
        local_t = age + t
        envelope = np.exp(-16.0 * local_t) * (local_t <= 0.55)
        signal += band_limited_noise(80, min(fs / 2 - 100, 3100), fs, duration, amp) * envelope
    return signal


def water_impact_audible(sono_channel, max_distance_nm=4):
    sono = get_sonobuoy_by_channel(sono_channel)
    if sono is None:
        return False
    sono_pos = pygame.Vector2(sono.x, sono.y)
    now = time.time()
    for splash in splash_effects:
        if now - float(splash.get("start", now)) > 0.65:
            continue
        if world_distance_nm(pygame.Vector2(splash.get("pos", sono_pos)), sono_pos) <= max_distance_nm:
            return True
    return False






def generate_signal_chunk(fs, chunk_duration, contacts,
                          background_db, background_range, sono_channel):
    """Build one synthetic audio/spectrogram chunk for a sonobuoy channel."""

    t = np.linspace(0, chunk_duration, int(fs * chunk_duration), endpoint=False)
    absolute_t = time.time() + t
    signal = np.zeros_like(t)

    for contact in contacts:
        for tone in contact:
            for freq, db in tone.get_components(str(sono_channel)):
                amp = 10 ** (db / 20)
                signal += amp * np.sin(2 * np.pi * freq * absolute_t)

    signal += generate_torpedo_acoustic_signal(t, fs, chunk_duration, sono_channel)
    signal += water_impact_signal(t, fs, chunk_duration, sono_channel)

    background = band_limited_noise(
        background_range[0],
        background_range[1],
        fs,
        chunk_duration,
        10 ** (background_db / 20)
    )

    return (signal + background).astype(np.float32)




def generate_latest_spectrogram_row(signal, fs=7000, nperseg=1000, noverlap=750, nfft=None):
    """Convert the latest signal chunk into a 1-pixel-high pygame surface."""
    nperseg = min(int(nperseg), len(signal))
    noverlap = min(int(noverlap), max(0, nperseg - 1))
    nfft = None if nfft is None else max(int(nfft), nperseg)
    f, t_spec, Sxx = spectrogram(signal, fs=fs, nperseg=nperseg, noverlap=noverlap, nfft=nfft)
    Sxx_db = 10 * np.log10(Sxx + 1e-10)


    db_min = 0
    db_max = 150


   

    # Normalize between 0 and 1
    #Sxx_db_norm = (Sxx_db - Sxx_db.min()) / (Sxx_db.max() - Sxx_db.min())
    Sxx_db_norm = (Sxx_db - db_min) / (db_max - db_min)

    # Take the latest time slice as a horizontal line (last row)
    latest_row = Sxx_db_norm[:, -1]  # this is freq_bins length

    # Apply colormap (viridis, turbo, plasma, inferno)
    color_row = cm.gray(latest_row)[:, :3]  # shape (freq_bins, 3)

    # Convert to 0-255 uint8 and reshape for surface
    row_img = (color_row * 255).astype(np.uint8)

    # We want a 1-pixel high image, width = freq_bins
    # pygame.surfarray.make_surface expects (width, height, 3)
    # So transpose to (width, height, channels)
    row_img = row_img[np.newaxis, :, :]  # shape (1, freq_bins, 3)

    # Swap axes to (width, height, 3)
    row_img = np.swapaxes(row_img, 0, 1)  # shape (freq_bins, 1, 3)
    noise = np.random.normal(0, 5, row_img.shape)
    #noisy_img = np.clip(row_img.astype(np.float32) + noise, 0, 255).astype(np.uint8)
    noisy_img = np.clip(row_img.astype(np.float32), 0, 255).astype(np.uint8)
    # Create pygame surface (width x height)
    surface = pygame.surfarray.make_surface(noisy_img)
    
    return surface


def update_spectrogram_listener():
    global listening_spectrogram_slot

    with listen_audio_lock:
        slot = listening_spectrogram_slot
    if slot is None or in_menu:
        return
    if slot.selected in (None, "None") or not is_numeric_channel(slot.selected):
        with listen_audio_lock:
            listening_spectrogram_slot = None
        for display_slot in spectrogram_slot_array:
            display_slot.sync_listen_button_style()
        return

    if slot.get_passive_sonobuoy_for_slot() is None:
        with listen_audio_lock:
            listening_spectrogram_slot = None
        for display_slot in spectrogram_slot_array:
            display_slot.sync_listen_button_style()
        return


def normalize_listen_audio(audio):
    audio = np.asarray(audio, dtype=np.float32)
    if not audio.size:
        return audio
    audio -= float(np.mean(audio))
    peak = float(np.max(np.abs(audio)))
    if peak > 1e-6:
        audio = audio / peak
    return (np.tanh(audio * 2.0) * 0.20 * master_sound_level).astype(np.float32)


def listen_audio_worker_loop():
    global listening_spectrogram_slot

    chunk_seconds = LISTEN_AUDIO_CHUNK_SECONDS
    idle_sleep = 0.02
    while running_audio:
        with listen_audio_lock:
            slot = listening_spectrogram_slot

        if slot is None or in_menu:
            time.sleep(idle_sleep)
            continue

        try:
            if slot.selected in (None, "None") or not is_numeric_channel(slot.selected):
                with listen_audio_lock:
                    if listening_spectrogram_slot is slot:
                        listening_spectrogram_slot = None
                time.sleep(idle_sleep)
                continue

            if slot.get_passive_sonobuoy_for_slot() is None:
                with listen_audio_lock:
                    if listening_spectrogram_slot is slot:
                        listening_spectrogram_slot = None
                time.sleep(idle_sleep)
                continue

            audio = generate_signal_chunk(
                fs,
                chunk_seconds,
                contacts,
                58,
                (1, min(3499, fs / 2 - 1)),
                int(slot.selected)
            )
            audio = normalize_listen_audio(audio)
            stream.write(audio.tobytes(), exception_on_underflow=False)
        except Exception as exc:
            print(f"[AUDIO] DIFAR listen failed: {exc}")
            with listen_audio_lock:
                if listening_spectrogram_slot is slot:
                    listening_spectrogram_slot = None
            time.sleep(0.2)


def start_listen_audio_thread():
    global listen_audio_thread
    if listen_audio_thread is not None and listen_audio_thread.is_alive():
        return
    listen_audio_thread = Thread(target=listen_audio_worker_loop, daemon=True)
    listen_audio_thread.start()


if not DEDICATED_HOST_MODE:
    start_listen_audio_thread()


def stop_listen_audio():
    global running_audio, listening_spectrogram_slot
    running_audio = False
    with listen_audio_lock:
        listening_spectrogram_slot = None
    try:
        stream.stop_stream()
        stream.close()
        p.terminate()
    except Exception:
        pass


''''''''''''''''''''''

def check_thermocline_side():
    if sub_depth > thermocline_depth and sono.depth < thermocline_depth:


    if sub_depth < thermocline_depth and sono.depth > thermocline_depth:



'''''''''''''''

data_Surface.fill(TAC_BG)













XBT_TEMP_COLOUR = (226, 150, 120)
XBT_SPEED_COLOUR = (130, 185, 215)


@functools.lru_cache(maxsize=4)
def xbt_axis_ranges(profile):
    """Fixed scales, so the graph doesn't give away water the probe hasn't reached."""
    temps = [value for _, value in profile.profile]
    speeds = [row[2] for row in profile.curve]
    temp_low, temp_high = math.floor(min(temps) / 5) * 5, math.ceil((max(temps) + 0.5) / 5) * 5
    speed_low, speed_high = math.floor((min(speeds) - 4) / 10) * 10, math.ceil((max(speeds) + 4) / 10) * 10
    return (temp_low, temp_high), (speed_low, speed_high)


def xbt_seen_layer(profile):
    """The part of the layer the probe has passed through, or None."""
    top, bottom = profile.layer_band()
    depth_now = profile.probe_depth()
    return (top, min(bottom, depth_now)) if depth_now > top else None


def draw_xbt_graph(surface, profile, rect, title, column, limits, colour, hover_depth):
    """One curve against depth, drawn only as far as the probe has fallen."""
    small = cached_sys_font(TAC_FONT, 12)
    low, high = limits
    depth_now = profile.probe_depth()
    to_y = lambda depth: rect.top + depth / profile.probe_max * rect.height
    to_x = lambda value: rect.left + (value - low) / max(0.001, high - low) * rect.width
    pygame.draw.rect(surface, (10, 12, 15), rect)
    layer = xbt_seen_layer(profile)
    tick = next((size for size in (5, 10, 20, 40, 50, 100) if (high - low) / size * 45 <= rect.width), 200)
    for value in range(int(math.ceil(low / tick) * tick), int(high) + 1, tick):
        x = to_x(value)
        pygame.draw.line(surface, (28, 32, 37), (x, rect.top), (x, rect.bottom))
        label = small.render(str(value), True, TAC_DIM)
        surface.blit(label, (max(rect.left, min(rect.right - label.get_width(), x - label.get_width() / 2)), rect.bottom + 3))
    for depth in range(0, int(profile.probe_max) + 1, 100):
        pygame.draw.line(surface, (28, 32, 37), (rect.left, to_y(depth)), (rect.right, to_y(depth)))
    if layer is not None and to_y(layer[1]) - to_y(layer[0]) > 16:
        surface.blit(small.render("LAYER", True, TAC_DIM), (rect.left + 5, (to_y(layer[0]) + to_y(layer[1])) / 2 - 7))
    surface.blit(small.render(title, True, TAC_TEXT), (rect.left, rect.top - 17))

    tip_value = profile.temp_at(depth_now) if column == 1 else profile.speed_at(depth_now)
    points = [(to_x(row[column]), to_y(row[0])) for row in profile.curve if row[0] < depth_now]
    points.append((to_x(tip_value), to_y(depth_now)))
    old_clip = surface.get_clip()
    surface.set_clip(rect)
    if len(points) > 1:
        pygame.draw.aalines(surface, colour, False, points)
    surface.set_clip(old_clip)
    if hover_depth is not None:
        pygame.draw.line(surface, (80, 88, 96), (rect.left, to_y(hover_depth)), (rect.right, to_y(hover_depth)))
    pygame.draw.rect(surface, TAC_LINE, rect, 1)


def draw_xbt_readout(surface, profile, left, top, width, hover_depth):
    font = cached_sys_font(TAC_FONT, 14)
    depth_now = profile.probe_depth()
    shown_depth = depth_now if hover_depth is None else hover_depth
    layer = xbt_seen_layer(profile)
    if layer is None:
        layer_text = "None found" if profile.finished() else "---"
    else:
        complete = depth_now >= profile.layer_band()[1]
        layer_text = f"{layer[0]:.0f} - {layer[1]:.0f} m" if complete else f"{layer[0]:.0f} m and below"
    rows = [
        ("Depth", f"{shown_depth:.0f} m"),
        ("Temp", f"{profile.temp_at(shown_depth):.1f} C"),
        ("Sound speed", f"{profile.speed_at(shown_depth):.1f} m/s"),
        None,
        ("Layer", layer_text),
        ("Surface temp", f"{profile.temp_at(0):.1f} C"),
        ("Status", "Complete" if profile.finished() else "Falling"),
    ]
    for index, row in enumerate(rows):
        if row is None:
            continue
        y = top + index * 22
        surface.blit(font.render(row[0], True, TAC_DIM), (left, y))
        value = font.render(row[1], True, TAC_TEXT)
        surface.blit(value, (left + width - value.get_width(), y))


def latest_xbt_label():
    if not xbt_profiles:
        return None
    if latest_xbt_profile is not None:
        return latest_xbt_profile.label
    return next(reversed(xbt_profiles.keys()))



def buoy_depth_m_for_ray(buoy):
    depth_value = getattr(buoy, "depth", None)
    try:
        depth_ft = float(depth_value)
    except (TypeError, ValueError):
        depth_ft = 90.0
    return buoy_depth_on_seabed(buoy, max(0.0, depth_ft * 0.3048))


def world_distance_nm(start_world, end_world):
    start_lat, start_lon = pix_to_latlong(start_world.x, start_world.y)
    end_lat, end_lon = pix_to_latlong(end_world.x, end_world.y)
    return haversine(start_lat, start_lon, end_lat, end_lon)


def find_raytrace_buoy_near_world(world_pos, radius_px=48):
    if world_pos is None:
        return None
    world_pos = pygame.Vector2(world_pos)
    pointer_screen = world_to_right_display_pos(world_pos)
    best_buoy = None
    best_screen_distance = float(radius_px)
    best_world_distance_nm = 0.75

    for buoy in list(sono_array) + list(active_sono_array):
        buoy_world = pygame.Vector2(getattr(buoy, "x", 0), getattr(buoy, "y", 0))
        buoy_screen = world_to_right_display_pos(buoy_world)
        if pointer_screen is not None and buoy_screen is not None:
            screen_distance = pygame.Vector2(pointer_screen).distance_to(buoy_screen)
            if screen_distance <= best_screen_distance:
                best_screen_distance = screen_distance
                best_buoy = buoy
                continue

        world_distance = world_distance_nm(world_pos, buoy_world)
        if world_distance <= best_world_distance_nm:
            best_world_distance_nm = world_distance
            best_buoy = buoy

    return best_buoy


def sound_speed_at_depth_for_profile(profile, depth_m):
    return water_speed(profile or local_water(), depth_m)


def bottom_at_range(bottom, range_nm):
    """Water depth from a seabed_profile() list at a range along it."""
    for (r0, d0), (r1, d1) in zip(bottom, bottom[1:]):
        if range_nm <= r1:
            share = 0.0 if r1 <= r0 else (range_nm - r0) / (r1 - r0)
            return d0 + (d1 - d0) * max(0.0, min(1.0, share))
    return bottom[-1][1]


def trace_acoustic_ray(source_depth_m, angle_deg, range_nm, step_nm=0.04, profile=None, bottom=None):
    points = []
    max_depth = max(50.0, float(seabed_depth or 1000.0))
    if bottom:
        max_depth = max(5.0, bottom_at_range(bottom, 0.0))
    source_depth_m = max(0.0, min(float(source_depth_m or 0.0), max_depth))
    range_nm = max(0.1, float(range_nm or 0.1))
    c0 = max(1.0, sound_speed_at_depth_for_profile(profile, source_depth_m))
    launch_angle = math.radians(abs(float(angle_deg)))
    horizontal_slowness = math.cos(launch_angle) / c0
    vertical_direction = -1.0 if angle_deg < 0 else 1.0
    if abs(angle_deg) < 0.01:
        vertical_direction = 1.0
    depth_m = source_depth_m
    range_done = 0.0
    points.append((0.0, depth_m))
    steps = max(10, min(700, int(math.ceil(range_nm / max(0.02, step_nm)))))
    step_nm = range_nm / steps
    step_m = step_nm * 1852.0
    for _ in range(steps):
        if bottom:
            max_depth = bottom_at_range(bottom, range_done + step_nm)
            if max_depth < 2.0:
                break  # it runs into land
        c_here = max(1.0, sound_speed_at_depth_for_profile(profile, depth_m))
        c_for_bend = max(1.0, c0 + (c_here - c0) * 7.0)
        cos_angle = horizontal_slowness * c_for_bend
        if cos_angle >= 0.999:
            cos_angle = 0.999
            vertical_direction *= -1.0
        elif cos_angle <= 0.02:
            cos_angle = 0.02
        ray_angle = math.acos(cos_angle)
        depth_m += vertical_direction * math.tan(ray_angle) * step_m
        if depth_m < 0.0:
            depth_m = -depth_m
            vertical_direction = 1.0
        elif depth_m > max_depth:
            depth_m = max_depth - (depth_m - max_depth)
            depth_m = max(0.0, depth_m)
            vertical_direction = -1.0
        range_done += step_nm
        points.append((min(range_done, range_nm), max(0.0, min(depth_m, max_depth))))
    return points


def build_ray_trace_result_from_xbt(xbt_profile, target_world):
    source_pos = getattr(xbt_profile, "position", None)
    if xbt_profile is None or source_pos is None:
        return None
    source_world = pygame.Vector2(source_pos)
    target_world = pygame.Vector2(target_world)
    range_nm = max(0.1, world_distance_nm(source_world, target_world))
    source_lat, source_lon = pix_to_latlong(source_world.x, source_world.y)
    target_lat, target_lon = pix_to_latlong(target_world.x, target_world.y)
    bearing_deg = haversine_bearing(source_lat, source_lon, target_lat, target_lon)
    source_depth_m = 0.0
    bottom = seabed_profile(source_lat, source_lon, target_lat, target_lon)
    angles = [-32, -24, -16, -9, -4, 0, 4, 9, 16, 24, 32]
    paths = [trace_acoustic_ray(source_depth_m, angle, range_nm, profile=xbt_profile, bottom=bottom) for angle in angles]
    return {"source": source_world, "target": target_world, "range_nm": range_nm, "bottom": bottom, "bearing": bearing_deg, "source_depth_m": source_depth_m, "paths": paths, "angles": angles, "axis_depth": xbt_profile.channel_axis, "layer_band": xbt_profile.layer_band(), "label": getattr(xbt_profile, "label", "XBT")}


XBT_WAIT_TEXT = "Wait for the probe to finish."


def begin_ray_trace_selection():
    global ray_trace_mode, ray_trace_source_buoy, ray_trace_status_text, xbt_panel_visible, xbt_panel_selected_label
    xbt_panel_visible = True
    if xbt_panel_selected_label is None:
        xbt_panel_selected_label = latest_xbt_label()
    selected_profile = selected_xbt_for_panel()
    if selected_profile is None or getattr(selected_profile, "position", None) is None:
        ray_trace_mode = "OFF"
        ray_trace_status_text = "Select/deploy an XBT first."
    elif not selected_profile.finished():
        ray_trace_mode = "WAIT"  # draw_xbt_panel() moves on when the probe is down
        ray_trace_status_text = XBT_WAIT_TEXT
    else:
        ray_trace_mode = "SELECT_POINT"
        ray_trace_status_text = f"{selected_profile.label}: click raytrace endpoint."
    ray_trace_source_buoy = None
    update_xbt_panel_selector()
    xbt_panel_close_button.show()
    xbt_raytrace_button.show()
    xbt_raytrace_clear_button.show()
    if xbt_panel_select_dropdown is not None:
        xbt_panel_select_dropdown.show()


def clear_ray_trace():
    global ray_trace_mode, ray_trace_source_buoy, ray_trace_result, ray_trace_status_text
    ray_trace_mode = "OFF"
    ray_trace_source_buoy = None
    ray_trace_result = None
    ray_trace_status_text = "Ray trace cleared."


def handle_ray_trace_click(world_pos):
    global ray_trace_mode, ray_trace_source_buoy, ray_trace_result, ray_trace_status_text
    if ray_trace_mode == "SELECT_POINT":
        selected_profile = selected_xbt_for_panel()
        ray_trace_result = build_ray_trace_result_from_xbt(selected_profile, world_pos)
        if ray_trace_result is None:
            ray_trace_status_text = "Select/deploy an XBT first."
            ray_trace_mode = "OFF"
            return True
        ray_trace_status_text = f"{ray_trace_result['label']} {ray_trace_result['range_nm']:.1f} NM {ray_trace_result['bearing']:03.0f} deg."
        ray_trace_mode = "OFF"
        return True
    return False


def draw_ray_trace_graph(surface, result, rect):
    if not result:
        return
    rect = pygame.Rect(rect)
    plot_rect = rect.inflate(-54, -34)
    plot_rect.left += 34
    plot_rect.top += 16
    plot_rect.width -= 14
    title_font = cached_sys_font(TAC_FONT, 13)
    tick_font = cached_sys_font(TAC_FONT, 12)
    border = TAC_LINE
    grid = (30, 35, 41)
    text_colour = TAC_DIM
    pygame.draw.rect(surface, TAC_PANEL, rect)
    pygame.draw.rect(surface, (10, 12, 15), plot_rect)
    pygame.draw.rect(surface, border, plot_rect, 1)
    surface.blit(title_font.render("RAY TRACE", True, TAC_TEXT), (rect.x + 8, rect.y + 4))
    range_nm = max(0.1, result.get("range_nm", 0.1))
    max_depth = max(50.0, float(seabed_depth or 1000.0))
    bottom = result.get("bottom")
    if bottom:
        deepest = max(depth for _, depth in bottom)
        max_depth = max(50.0, math.ceil(deepest * 1.1 / 50.0) * 50.0)
    for i in range(5):
        y = plot_rect.top + i / 4 * plot_rect.height
        pygame.draw.line(surface, grid, (plot_rect.left, y), (plot_rect.right, y), 1)
        depth_label = tick_font.render(f"{int(i / 4 * max_depth)}", True, text_colour)
        surface.blit(depth_label, (rect.left + 4, y - depth_label.get_height() // 2))
    for i in range(4):
        x = plot_rect.left + i / 3 * plot_rect.width
        pygame.draw.line(surface, grid, (x, plot_rect.top), (x, plot_rect.bottom), 1)
        range_label = tick_font.render(f"{i / 3 * range_nm:.1f}", True, text_colour)
        surface.blit(range_label, (x - range_label.get_width() // 2, plot_rect.bottom + 2))
    to_y = lambda depth: plot_rect.top + depth / max_depth * plot_rect.height
    if sum(result["layer_band"]) / 2 < max_depth:
        layer_top = to_y(sum(result["layer_band"]) / 2) - 8
        surface.blit(tick_font.render("LAYER", True, text_colour), (plot_rect.left + 10, layer_top + 2))
    for depth, colour, label in ((result.get("axis_depth", 0), (90, 180, 235), "DSC"),):
        if 0 <= depth <= max_depth:
            y = plot_rect.top + depth / max_depth * plot_rect.height
            draw_dotted_line(surface, colour, (plot_rect.left, y), (plot_rect.right, y), 1, dash_length=5, gap_length=4)
            surface.blit(tick_font.render(label, True, colour), (plot_rect.left + 10, y + 2))
    ray_colours = [(60, 185, 255), (80, 225, 170), (230, 210, 80), (235, 120, 80)]
    for index, path in enumerate(result.get("paths", [])):
        points = []
        for range_point, depth_point in path:
            x = plot_rect.left + (range_point / range_nm) * plot_rect.width
            y = plot_rect.top + (depth_point / max_depth) * plot_rect.height
            points.append((x, y))
        if len(points) >= 2:
            pygame.draw.aalines(surface, ray_colours[index % len(ray_colours)], False, points)
    if bottom:
        ground = [(plot_rect.left + (range_point / range_nm) * plot_rect.width, to_y(min(depth, max_depth))) for range_point, depth in bottom]
        pygame.draw.polygon(surface, (46, 40, 30), ground + [(plot_rect.right, plot_rect.bottom), (plot_rect.left, plot_rect.bottom)])
        pygame.draw.lines(surface, (120, 100, 70), False, ground, 1)
        surface.blit(tick_font.render("SEABED", True, (150, 128, 92)), (plot_rect.right - 60, plot_rect.bottom - 16))
    source_y = plot_rect.top + (result.get("source_depth_m", 0.0) / max_depth) * plot_rect.height
    pygame.draw.circle(surface, (0, 240, 120), (plot_rect.left, int(source_y)), 4)


def draw_ray_trace_overlay(surface):
    if not ray_trace_result:
        return
    start_screen = world_to_right_display_pos(ray_trace_result["source"])
    end_screen = world_to_right_display_pos(ray_trace_result["target"])
    if start_screen is None or end_screen is None:
        return
    draw_dotted_line(surface, (115, 170, 205), start_screen, end_screen, 2, dash_length=8, gap_length=6)
    pygame.draw.circle(surface, (115, 220, 205), start_screen, 5, 1)
    pygame.draw.circle(surface, (115, 220, 205), end_screen, 5, 1)


def update_xbt_panel_selector():
    global xbt_panel_select_dropdown, xbt_panel_selected_label

    options = list(xbt_profiles.keys()) or ["None"]
    selected = xbt_panel_selected_label if xbt_panel_selected_label in options else options[-1]
    if selected == "None":
        xbt_panel_selected_label = None
    else:
        xbt_panel_selected_label = selected

    was_visible = bool(xbt_panel_visible)
    if xbt_panel_select_dropdown is not None:
        xbt_panel_select_dropdown.kill()
    xbt_panel_select_dropdown = pygame_gui.elements.UIDropDownMenu(
        options_list=options,
        starting_option=selected,
        relative_rect=pygame.Rect((690, 584), (160, 26)),
        manager=manager,
        expansion_height_limit=180
    )
    register_ui_element(xbt_panel_select_dropdown, xbt_panel_select_dropdown.relative_rect)
    if was_visible:
        xbt_panel_select_dropdown.show()
    else:
        xbt_panel_select_dropdown.hide()


def selected_xbt_for_panel():
    label = xbt_panel_selected_label if xbt_panel_selected_label in xbt_profiles else latest_xbt_label()
    return xbt_profiles.get(label) if label is not None else None


def open_xbt_panel(label=None):
    """Show the XBT screen in place of the contact details."""
    global xbt_panel_visible, xbt_panel_selected_label, contact_context_user_closed
    xbt_panel_visible = True
    xbt_panel_selected_label = label or latest_xbt_label()
    update_xbt_panel_selector()
    contact_context_user_closed = True
    hide_contact_context_controls()
    xbt_panel_close_button.show()
    xbt_raytrace_button.show()
    xbt_raytrace_clear_button.show()
    if xbt_panel_select_dropdown is not None:
        xbt_panel_select_dropdown.show()


def draw_xbt_panel(surface):
    panel_rect = pygame.Rect((8, 578), (930, 414))
    if not xbt_panel_visible:
        surface.fill(TAC_PANEL, rect=panel_rect)
        return

    small = cached_sys_font(TAC_FONT, 13)
    profile = selected_xbt_for_panel()
    pygame.draw.rect(surface, TAC_PANEL, panel_rect)
    pygame.draw.rect(surface, TAC_LINE, panel_rect, 1)
    if profile is None:
        surface.blit(small.render("No XBT deployed.", True, TAC_DIM), (panel_rect.left + 14, panel_rect.top + 50))
        return

    top, height = panel_rect.top + 64, 300
    temp_limits, speed_limits = xbt_axis_ranges(profile)
    graph_width = 206 if ray_trace_result is not None else 320
    temp_rect = pygame.Rect(panel_rect.left + 14, top, graph_width, height)
    speed_rect = pygame.Rect(temp_rect.right + 14, top, graph_width, height)
    mouse = internal_mouse_pos(pygame.mouse.get_pos())
    hover_depth = None
    if temp_rect.collidepoint(mouse) or speed_rect.collidepoint(mouse):
        pointed = (mouse.y - top) / height * profile.probe_max
        if pointed <= profile.probe_depth():
            hover_depth = pointed
    draw_xbt_graph(surface, profile, temp_rect, "TEMP C", 1, temp_limits, XBT_TEMP_COLOUR, hover_depth)
    draw_xbt_graph(surface, profile, speed_rect, "SOUND SPEED m/s", 2, speed_limits, XBT_SPEED_COLOUR, hover_depth)
    if ray_trace_result is not None:
        draw_ray_trace_graph(surface, ray_trace_result, pygame.Rect(panel_rect.left + 456, panel_rect.top + 46, 460, 338))
    else:
        draw_xbt_readout(surface, profile, panel_rect.left + 692, top, 222, hover_depth)
    global ray_trace_mode, ray_trace_status_text
    if ray_trace_mode == "WAIT" and profile.finished():
        ray_trace_mode = "SELECT_POINT"
        ray_trace_status_text = f"{profile.label}: click raytrace endpoint."
    status = ray_trace_status_text
    if status == XBT_WAIT_TEXT and profile.finished():
        status = "Ready for a ray trace."
    elif status == XBT_WAIT_TEXT:
        left = (profile.probe_max - profile.probe_depth()) / xbt_fall_rate()
        status = f"Probe at {profile.probe_depth():.0f} m of {profile.probe_max:.0f} m. Ray trace in {left:.0f} s."
        if ray_trace_mode == "WAIT":
            status += " Then click the end point."
    if ray_trace_result is not None and hover_depth is not None:
        status = f"{hover_depth:.0f} m: {profile.temp_at(hover_depth):.1f} C, {profile.speed_at(hover_depth):.1f} m/s"
    surface.blit(small.render(status, True, TAC_DIM), (panel_rect.left + 14, panel_rect.bottom - 22))


ray_angle_array = [340]  # angles in degrees


mouse_down = False
measure_dragging = False
measure_drag_start_world = None
measure_drag_current_world = None
measure_locked = None
measure_last_click_time = 0.0
measure_last_click_pos = None


def internal_pos_on_right_display(internal_pos):
    return internal_pos.x >= LEFT_PANEL_WIDTH and 0 <= internal_pos.y <= canvas_height


def map_screen_pos_to_world(map_pos):
    return pygame.Vector2(
        ((map_pos.x - map_surf.get_width() / 2) / map_layer.zoom) + map_centre_x,
        ((map_pos.y - map_surf.get_height() / 2) / map_layer.zoom) + map_centre_y
    )


def radar_screen_pos_to_world(map_pos):
    radar_width, radar_height = map_surf.get_size()
    center = pygame.Vector2(radar_width / 2, radar_height / 2)
    radar_radius = min(radar_width, radar_height) * 0.43
    radar_range_nm = radar_range_options[radar_range_index]
    pixels_per_nm = radar_radius / radar_range_nm
    rotation_deg = hdg if radar_orientation == "TRACK" else 0

    relative = pygame.Vector2(map_pos) - center
    distance_px = relative.length()
    if distance_px > radar_radius:
        return None

    display_bearing = math.degrees(math.atan2(relative.x, -relative.y)) % 360
    true_bearing = (display_bearing + rotation_deg) % 360
    distance_nm = distance_px / pixels_per_nm
    start_lat, start_lon = pix_to_latlong(*latlong_to_pix(player_pos.x, player_pos.y))
    target_lat, target_lon = destination_from_bearing(start_lat, start_lon, true_bearing, distance_nm)
    return pygame.Vector2(latlong_to_pix(target_lat, target_lon))


def right_display_pos_to_world(internal_pos):
    if not internal_pos_on_right_display(internal_pos):
        return None
    map_pos = pygame.Vector2(internal_pos.x - LEFT_PANEL_WIDTH, internal_pos.y)
    if display_mode == "RADAR":
        return radar_screen_pos_to_world(map_pos)
    return map_screen_pos_to_world(map_pos)


def measurement_snap_candidates():
    candidates = []
    for contact in contacts:
        if is_dicass_ping_contact(contact) or not contact_is_radar_visible(contact):
            continue
        if hasattr(contact, "contact_lat") and hasattr(contact, "contact_long"):
            candidates.append(pygame.Vector2(latlong_to_pix(contact.contact_lat, contact.contact_long)))

    for sono in sono_array:
        candidates.append(pygame.Vector2(sono.x, sono.y))

    for active_sono in active_sono_array:
        candidates.append(pygame.Vector2(active_sono.x, active_sono.y))

    for xbt_item in xbt_array:
        if hasattr(xbt_item, "x") and hasattr(xbt_item, "y"):
            candidates.append(pygame.Vector2(xbt_item.x, xbt_item.y))
        elif isinstance(xbt_item, (tuple, list)) and len(xbt_item) >= 2:
            candidates.append(pygame.Vector2(xbt_item[0], xbt_item[1]))

    for torpedo in torp_array:
        candidates.append(pygame.Vector2(torpedo.pos))

    return candidates


def snap_measurement_world(world_pos, radius_px=16):
    if world_pos is None:
        return None

    world_pos = pygame.Vector2(world_pos)
    pointer_screen = world_to_right_display_pos(world_pos)
    if pointer_screen is None:
        return world_pos

    best_world = world_pos
    best_distance = radius_px
    for candidate in measurement_snap_candidates():
        candidate_screen = world_to_right_display_pos(candidate)
        if candidate_screen is None:
            continue
        distance = pygame.Vector2(pointer_screen).distance_to(candidate_screen)
        if distance <= best_distance:
            best_distance = distance
            best_world = candidate

    return pygame.Vector2(best_world)


def snapped_right_display_pos_to_world(internal_pos):
    return snap_measurement_world(right_display_pos_to_world(internal_pos))


def world_to_right_display_pos(world_pos):
    world_pos = pygame.Vector2(world_pos)
    if display_mode == "RADAR":
        radar_width, radar_height = map_surf.get_size()
        center = pygame.Vector2(radar_width / 2, radar_height / 2)
        radar_radius = min(radar_width, radar_height) * 0.43
        radar_range_nm = radar_range_options[radar_range_index]
        pixels_per_nm = radar_radius / radar_range_nm
        rotation_deg = hdg if radar_orientation == "TRACK" else 0
        player_world = pygame.Vector2(latlong_to_pix(player_pos.x, player_pos.y))
        screen_pos = radar_point_from_world(world_pos, player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(screen_pos) > radar_radius:
            return None
        return screen_pos
    return pygame.Vector2(map_layer.translate_point(world_pos))


def measure_text(start_world, end_world):
    start_lat, start_lon = pix_to_latlong(start_world.x, start_world.y)
    end_lat, end_lon = pix_to_latlong(end_world.x, end_world.y)
    distance_nm = haversine(start_lat, start_lon, end_lat, end_lon)
    bearing_deg = haversine_bearing(start_lat, start_lon, end_lat, end_lon)
    return f"{distance_nm:.2f} NM  {bearing_deg:03.0f} deg"


def draw_measurement(surface, start_world, end_world, locked=False):
    start_screen = world_to_right_display_pos(start_world)
    end_screen = world_to_right_display_pos(end_world)
    if start_screen is None or end_screen is None:
        return

    colour = (175, 180, 185) if locked else (135, 140, 145)
    draw_dotted_line(surface, colour, start_screen, end_screen, 2, dash_length=7, gap_length=5)
    pygame.draw.circle(surface, colour, start_screen, 5, 1)
    pygame.draw.circle(surface, colour, end_screen, 5, 1)

    midpoint = (pygame.Vector2(start_screen) + pygame.Vector2(end_screen)) * 0.5
    label = font.render(measure_text(pygame.Vector2(start_world), pygame.Vector2(end_world)), False, colour)
    label_bg = pygame.Surface((label.get_width() + 8, label.get_height() + 6), pygame.SRCALPHA)
    label_bg.fill((0, 0, 0, 185))
    label_bg.blit(label, (4, 3))
    label_x = max(4, min(int(midpoint.x + 8), surface.get_width() - label_bg.get_width() - 4))
    label_y = max(4, min(int(midpoint.y - label_bg.get_height() - 8), surface.get_height() - label_bg.get_height() - 4))
    surface.blit(label_bg, (label_x, label_y))


def draw_measurements(surface):
    if measure_locked is not None:
        draw_measurement(surface, measure_locked["start"], measure_locked["end"], locked=True)
    if measure_dragging and measure_drag_start_world is not None and measure_drag_current_world is not None:
        draw_measurement(surface, measure_drag_start_world, measure_drag_current_world, locked=False)


def search_pattern_float(entry, default, minimum=None, maximum=None):
    try:
        value = float(entry.get_text())
    except ValueError:
        return default
    if minimum is not None:
        value = max(minimum, value)
    if maximum is not None:
        value = min(maximum, value)
    return value


def search_pattern_int(entry, default, minimum=None, maximum=None):
    return int(round(search_pattern_float(entry, default, minimum, maximum)))


def latlon_to_navigraph(lat_deg, lon_deg):
    def split_dms(value, deg_width):
        total_seconds = int(round(abs(float(value)) * 3600))
        degrees = total_seconds // 3600
        minutes = (total_seconds % 3600) // 60
        seconds = total_seconds % 60
        return f"{degrees:0{deg_width}d}{minutes:02d}{seconds:02d}"

    lat_hemi = "N" if lat_deg >= 0 else "S"
    lon_hemi = "E" if lon_deg >= 0 else "W"
    return f"{split_dms(lat_deg, 2)}{lat_hemi}{split_dms(lon_deg, 3)}{lon_hemi}"


def navigraph_to_latlon(token):
    match = re.fullmatch(r"\s*(\d{2})(\d{2})(\d{2})([NS])\s*(\d{3})(\d{2})(\d{2})([EW])\s*", token, re.IGNORECASE)
    if not match:
        return None

    lat_deg, lat_min, lat_sec, lat_hemi, lon_deg, lon_min, lon_sec, lon_hemi = match.groups()
    lat_value = int(lat_deg) + int(lat_min) / 60 + int(lat_sec) / 3600
    lon_value = int(lon_deg) + int(lon_min) / 60 + int(lon_sec) / 3600
    if lat_hemi.upper() == "S":
        lat_value *= -1
    if lon_hemi.upper() == "W":
        lon_value *= -1
    if not (-90 <= lat_value <= 90 and -180 <= lon_value <= 180):
        return None
    return lat_value, lon_value


def parse_navigraph_waypoints(text):
    waypoints = []
    pattern = re.compile(r"\d{2}\d{2}\d{2}[NS]\s*\d{3}\d{2}\d{2}[EW]", re.IGNORECASE)
    for match in pattern.finditer(text or ""):
        latlon = navigraph_to_latlon(match.group(0))
        if latlon is not None:
            waypoints.append(pygame.Vector2(latlong_to_pix(latlon[0], latlon[1])))
    return waypoints


def set_contact_latlon(contact, lat_value, lon_value):
    contact.contact_lat = float(lat_value)
    contact.contact_long = float(lon_value)
    x, y = latlong_to_pix(contact.contact_lat, contact.contact_long)
    contact.pos = pygame.Vector2(x, y)
    if hasattr(contact, "contact_rect"):
        contact.contact_rect.center = (round(contact.pos.x), round(contact.pos.y))


def shadow_target_name_from_saved_config(data):
    if not isinstance(data, dict):
        return ""
    return str(data.get("shadow_target", data.get("shadow_target_name", "")) or "").strip()


def shadow_distance_from_saved_config(data):
    if not isinstance(data, dict):
        return 5.0
    try:
        return max(0.1, float(data.get("shadow_distance_nm", data.get("shadow_distance", 5.0)) or 5.0))
    except (TypeError, ValueError):
        return 5.0


def contact_shadow_target(contact):
    target_name = str(getattr(contact, "shadow_target_name", "") or "").strip()
    if not target_name:
        return None
    contact_name = str(getattr(contact, "name", "") or "").strip().lower()
    target_key = target_name.lower()
    for candidate in contacts:
        if candidate is contact or is_dicass_ping_contact(candidate):
            continue
        if str(getattr(candidate, "name", "") or "").strip().lower() == target_key:
            return candidate
    return None


def shadow_slot_for_contact(contact, target):
    distance_nm = max(0.1, float(getattr(contact, "shadow_distance_nm", 5.0) or 5.0))
    target_bearing = float(getattr(target, "bearing", 0.0) or 0.0) % 360.0
    return destination_from_bearing(
        float(getattr(target, "contact_lat", 0.0) or 0.0),
        float(getattr(target, "contact_long", 0.0) or 0.0),
        (target_bearing + 180.0) % 360.0,
        distance_nm
    )


# --- USV attack runs (training only: a hit is scored, nothing is damaged) ---
USV_ATTACK_SPEED_KTS = 38.0
USV_HIT_NM = 0.03  # about 55 m: alongside the target
USV_ACCEL_KTS_S = 2.0
USV_TURN_RATE_DPS = 10.0
usv_hits = []  # newest last: {"id", "time", "usv", "target", "lat", "lon"}
usv_spent = []  # USVs that have made their run, removed at the start of the next frame
usv_hits_seen = set()  # hits already shown, so a joiner shows each once


def contact_is_usv(contact):
    return getattr(contact, "internal_type", "") == "Surface-Ship" and getattr(contact, "internal_class", "") == "USV"


def command_usv_attack_run(contact, target):
    """Steer at where the target will be, flat out. Score a hit when alongside."""
    if getattr(contact, "usv_spent", False):
        contact.commanded_speed = contact.target_speed = 0.0
        return True
    target_lat, target_lon = float(target.contact_lat), float(target.contact_long)
    range_nm = haversine(contact.contact_lat, contact.contact_long, target_lat, target_lon)
    closest = getattr(contact, "usv_closest_nm", None)
    # Alongside, or it was close and has just gone past (a long frame can step over the target).
    # Only the host (or a solo game) scores hits; joiners get them in the host's state.
    if multiplayer_role != "JOIN" and (range_nm <= USV_HIT_NM or (closest is not None and closest < 0.12 and range_nm > closest + 0.005)):
        score_usv_hit(contact, target)
        return True
    contact.usv_closest_nm = range_nm if closest is None else min(closest, range_nm)
    speed = max(USV_ATTACK_SPEED_KTS, float(getattr(contact, "original_speed", 0.0) or 0.0))
    target_speed = float(getattr(target, "speed", 0.0) or 0.0)
    target_course = float(getattr(target, "bearing", 0.0) or 0.0)
    aim = (target_lat, target_lon)
    if target_speed > 0.1:
        for _ in range(3):
            hours = haversine(contact.contact_lat, contact.contact_long, *aim) / speed
            aim = destination_from_bearing(target_lat, target_lon, target_course, target_speed * hours)
    contact.commanded_heading = contact.desired_bearing = haversine_bearing(contact.contact_lat, contact.contact_long, *aim)
    contact.commanded_speed = contact.target_speed = speed
    minutes = range_nm / max(speed, float(getattr(contact, "speed", 0.0) or 0.0), 1.0) * 60.0
    contact.shadow_status = f"Attack run on {getattr(target, 'name', '?')} {range_nm:.1f}NM ETA {minutes:.0f}m"
    return True


def score_usv_hit(contact, target, at=None):
    """Training hit: tell everyone and show a splash. The target carries on unharmed; the USV is used up."""
    contact.usv_spent = True
    contact.speed = contact.commanded_speed = contact.target_speed = 0.0
    lat_value, lon_value = at or (float(target.contact_lat), float(target.contact_long))
    usv_name, target_name = str(getattr(contact, "name", "USV")), str(getattr(target, "name", "target"))
    contact.shadow_status = f"Simulated hit on {target_name}"
    target.usv_hits_taken = int(getattr(target, "usv_hits_taken", 0) or 0) + 1
    hit = {"id": f"{MULTIPLAYER_ID}:{len(usv_hits)}:{usv_name}", "time": time.time(), "usv": usv_name,
           "target": target_name, "lat": round(lat_value, 5), "lon": round(lon_value, 5)}
    usv_hits.append(hit)
    del usv_hits[:-20]
    show_usv_hit(hit)
    usv_spent.append(contact)


def show_usv_hit(hit):
    if hit["id"] in usv_hits_seen:
        return
    usv_hits_seen.add(hit["id"])
    spawn_splash(pygame.Vector2(latlong_to_pix(hit["lat"], hit["lon"])))
    try:
        spawn_msfs_splash(hit["lat"], hit["lon"])
    except Exception as exc:
        print(f"USV hit splash skipped: {exc}")
    notify(f"{hit['usv']}: simulated hit on {hit['target']} (training, no damage)", "warn")


def remove_spent_usvs():
    """Called before contacts move, so the list isn't changed while it's being walked."""
    while usv_spent:
        contact = usv_spent.pop()
        if contact in contacts:
            delete_contact(contact, delete_rows=False)


def show_remote_usv_hits(packet):
    for hit in packet.get("usv_hits", []) if isinstance(packet.get("usv_hits"), list) else []:
        try:
            show_usv_hit({"id": str(hit["id"]), "usv": str(hit["usv"])[:32], "target": str(hit["target"])[:32],
                          "lat": float(hit["lat"]), "lon": float(hit["lon"])})
        except (KeyError, TypeError, ValueError):
            continue


def command_contact_shadow_following(contact):
    target = contact_shadow_target(contact)
    if target is None:
        return False
    if contact_is_usv(contact):
        return command_usv_attack_run(contact, target)
    slot_lat, slot_lon = shadow_slot_for_contact(contact, target)
    range_to_slot_nm = haversine(contact.contact_lat, contact.contact_long, slot_lat, slot_lon)
    target_speed = max(0.0, float(getattr(target, "speed", getattr(contact, "speed", 0.0)) or 0.0))
    max_shadow_speed = max(
        target_speed + shadow_catchup_speed_margin_kts,
        float(getattr(contact, "original_speed", target_speed) or target_speed),
        float(getattr(contact, "ship_underway_speed", target_speed) or target_speed),
        float(getattr(contact, "commanded_speed", target_speed) or target_speed)
    )
    if range_to_slot_nm <= 0.05:
        commanded_heading = float(getattr(target, "bearing", getattr(contact, "bearing", 0.0)) or 0.0) % 360.0
        commanded_speed = target_speed
    else:
        commanded_heading = haversine_bearing(contact.contact_lat, contact.contact_long, slot_lat, slot_lon)
        commanded_speed = min(max_shadow_speed, target_speed + min(shadow_catchup_speed_margin_kts, range_to_slot_nm * 2.0))
    contact.commanded_heading = commanded_heading
    contact.commanded_speed = max(0.0, commanded_speed)
    contact.desired_bearing = contact.commanded_heading
    contact.target_speed = contact.commanded_speed
    contact.shadow_status = f"Shadow {getattr(target, 'name', '?')} {range_to_slot_nm:.1f}NM HDG {contact.commanded_heading:03.0f} SPD {contact.commanded_speed:.1f}"
    return True


def apply_shadow_command_dynamics(contact, dt_seconds):
    ensure_ship_command_state(contact)
    dt_seconds = max(0.0, float(dt_seconds or 0.0))
    current_speed = max(0.0, float(getattr(contact, "speed", 0.0) or 0.0))
    target_speed = max(0.0, float(getattr(contact, "commanded_speed", current_speed) or 0.0))
    speed_rate = ship_command_accel_kts_s if target_speed > current_speed else ship_command_decel_kts_s
    turn_rate = ship_command_turn_rate_dps
    if contact_is_usv(contact):
        speed_rate, turn_rate = USV_ACCEL_KTS_S, USV_TURN_RATE_DPS
    contact.speed = ship_approach_value(current_speed, target_speed, speed_rate * dt_seconds)
    contact.bearing = ship_approach_bearing(
        float(getattr(contact, "bearing", 0.0) or 0.0),
        float(getattr(contact, "commanded_heading", getattr(contact, "bearing", 0.0)) or 0.0),
        turn_rate * dt_seconds
    )


def update_contact_shadow_following(contact, dt_seconds):
    if not command_contact_shadow_following(contact):
        return False
    apply_shadow_command_dynamics(contact, dt_seconds)
    if getattr(contact, "speed", 0) != 0:
        contact.move(dt_seconds)
    return True


def snap_contact_shadow_to_slot(contact):
    target = contact_shadow_target(contact)
    if target is None:
        return False
    shadow_lat, shadow_lon = shadow_slot_for_contact(contact, target)
    set_contact_latlon(contact, shadow_lat, shadow_lon)
    contact.bearing = float(getattr(target, "bearing", getattr(contact, "bearing", 0.0)) or 0.0) % 360.0
    contact.speed = float(getattr(target, "speed", getattr(contact, "speed", 0.0)) or 0.0)
    contact.commanded_heading = contact.bearing
    contact.commanded_speed = contact.speed
    return True


def update_all_contact_shadow_following(passes=3, snap=False):
    updated = False
    for _ in range(max(1, int(passes))):
        pass_updated = False
        for contact in list(contacts):
            if is_dicass_ping_contact(contact):
                continue
            did_update = snap_contact_shadow_to_slot(contact) if snap else command_contact_shadow_following(contact)
            if did_update:
                pass_updated = True
        updated = updated or pass_updated
        if not pass_updated:
            break
    return updated


def parse_route_timestamp(value, default=None):
    if value is None or value == "":
        return default
    if isinstance(value, (int, float)):
        return float(value)
    text = str(value).strip()
    if not text:
        return default
    try:
        return float(text)
    except ValueError:
        pass
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    try:
        return datetime.datetime.fromisoformat(text).timestamp()
    except ValueError:
        return default


def route_timestamp_to_config(value):
    if value is None:
        return None
    try:
        return datetime.datetime.fromtimestamp(float(value), datetime.timezone.utc).isoformat().replace("+00:00", "Z")
    except (TypeError, ValueError, OSError):
        return None


def route_waypoints_to_config(points):
    return [[float(lat_value), float(lon_value)] for lat_value, lon_value in points]


def parse_route_waypoints(value):
    points = []
    if value is None:
        return points
    if isinstance(value, str):
        for point in parse_navigraph_waypoints(value):
            points.append(pix_to_latlong(point.x, point.y))
        if points:
            return points
        decimal_pattern = re.compile(r"(-?\d+(?:\.\d+)?)\s*[, ]\s*(-?\d+(?:\.\d+)?)")
        for match in decimal_pattern.finditer(value):
            lat_value = float(match.group(1))
            lon_value = float(match.group(2))
            if -90 <= lat_value <= 90 and -180 <= lon_value <= 180:
                points.append((lat_value, lon_value))
        return points
    if isinstance(value, dict):
        value = value.get("waypoints", [])
    if not isinstance(value, list):
        return points
    for item in value:
        try:
            if isinstance(item, dict):
                lat_value = float(item.get("lat", item.get("latitude")))
                lon_value = float(item.get("lon", item.get("longitude")))
            elif isinstance(item, str):
                nested = parse_route_waypoints(item)
                points.extend(nested)
                continue
            else:
                lat_value = float(item[0])
                lon_value = float(item[1])
            if -90 <= lat_value <= 90 and -180 <= lon_value <= 180:
                points.append((lat_value, lon_value))
        except (TypeError, ValueError, IndexError):
            continue
    return points


def route_total_distance_nm(points, loop=False):
    if len(points) < 2:
        return 0.0
    total = 0.0
    leg_count = len(points) if loop else len(points) - 1
    for index in range(leg_count):
        start = points[index]
        end = points[(index + 1) % len(points)]
        total += haversine(start[0], start[1], end[0], end[1])
    return total


def route_position_at_elapsed(points, speed_kts, elapsed_seconds, loop=False):
    if not points:
        return None
    if len(points) == 1 or speed_kts <= 0:
        lat_value, lon_value = points[0]
        return lat_value, lon_value, 0.0, 0, False

    remaining_nm = max(0.0, float(speed_kts) * max(0.0, float(elapsed_seconds)) / 3600.0)
    total_nm = route_total_distance_nm(points, loop)
    if loop and total_nm > 1e-6:
        remaining_nm = remaining_nm % total_nm

    index = 0
    while index < len(points) - 1 or loop:
        start = points[index]
        next_index = (index + 1) % len(points)
        end = points[next_index]
        leg_nm = haversine(start[0], start[1], end[0], end[1])
        if leg_nm <= 1e-6:
            index = next_index
            if not loop and index >= len(points) - 1:
                break
            continue
        bearing = haversine_bearing(start[0], start[1], end[0], end[1])
        if remaining_nm <= leg_nm:
            lat_value, lon_value = destination_from_bearing(start[0], start[1], bearing, remaining_nm)
            return lat_value, lon_value, bearing, index, True
        remaining_nm -= leg_nm
        index = next_index
        if not loop and index >= len(points) - 1:
            break

    last = points[-1]
    previous = points[-2] if len(points) > 1 else last
    bearing = haversine_bearing(previous[0], previous[1], last[0], last[1]) if previous != last else 0.0
    return last[0], last[1], bearing, max(0, len(points) - 1), False


def route_points_with_contact_start(contact, points):
    points = list(points or [])
    if not points:
        return points, False
    try:
        current = (float(contact.contact_lat), float(contact.contact_long))
    except (TypeError, ValueError):
        return points, False
    if not (-90 <= current[0] <= 90 and -180 <= current[1] <= 180):
        return points, False
    if haversine(current[0], current[1], points[0][0], points[0][1]) <= ship_route_arrival_radius_nm:
        return points, False
    return [current] + points, True


def route_points_for_config(contact):
    points = list(getattr(contact, "route_waypoints", []) or [])
    if getattr(contact, "route_runtime_start_inserted", False) and len(points) > 1:
        return points[1:]
    return points


def configure_ship_route(contact, route_config, now=None):
    points = parse_route_waypoints(route_config.get("waypoints", route_config) if isinstance(route_config, dict) else route_config)
    points, inserted_start = route_points_with_contact_start(contact, points)
    contact.route_waypoints = points
    contact.route_runtime_start_inserted = inserted_start
    contact.route_index = 0
    contact.route_active = False
    contact.route_status = "No route"
    if not points:
        return False

    route_source = route_config if isinstance(route_config, dict) else {}
    speed_default = float(getattr(contact, "commanded_speed", getattr(contact, "speed", 0.0)) or getattr(contact, "speed", 0.0) or 0.0)
    contact.route_speed_kts = max(0.0, float(route_source.get("speed", route_source.get("speed_kts", speed_default)) or 0.0))
    contact.route_loop = bool(route_source.get("loop", route_source.get("route_loop", False)))
    start_default = now if now is not None else time.time()
    if inserted_start:
        contact.route_started_at_utc = start_default
    else:
        contact.route_started_at_utc = parse_route_timestamp(
            route_source.get("started_at_utc", route_source.get("start_utc", route_source.get("started_at"))),
            start_default
        )
    contact.route_active = len(points) > 1 and contact.route_speed_kts > 0.0
    contact.route_manual_paused = False
    contact.route_status = f"Route: {len(points)} WPT" if contact.route_active else "Route idle"
    return True


def apply_ship_route_elapsed_position(contact, now=None):
    if getattr(contact, "internal_type", "") != "Surface-Ship" or not getattr(contact, "route_waypoints", None):
        return False
    if now is None:
        now = time.time()
    speed_kts = float(getattr(contact, "route_speed_kts", None) or getattr(contact, "speed", 0.0) or 0.0)
    started_at = parse_route_timestamp(getattr(contact, "route_started_at_utc", None), now)
    result = route_position_at_elapsed(
        getattr(contact, "route_waypoints", []),
        speed_kts,
        now - started_at,
        bool(getattr(contact, "route_loop", False))
    )
    if result is None:
        return False
    lat_value, lon_value, bearing, route_index, active = result
    set_contact_latlon(contact, lat_value, lon_value)
    contact.bearing = bearing % 360.0
    contact.speed = speed_kts if active else 0.0
    contact.commanded_heading = contact.bearing
    contact.commanded_speed = contact.speed
    contact.route_index = route_index
    contact.route_active = bool(active)
    contact.route_manual_paused = False
    contact.route_status = f"Route WPT {route_index + 1}/{len(contact.route_waypoints)}" if active else "Route complete"
    return True


def ship_route_acceptance_radius_nm(contact):
    # A ship can't get closer to a waypoint than its turning circle allows, so a
    # fixed ~93 m capture radius makes faster ships orbit a waypoint forever.
    # Scale the capture radius with the current turning radius instead.
    speed_kts = max(0.0, float(getattr(contact, "speed", 0.0) or 0.0))
    turn_rate_rad_s = math.radians(max(0.01, ship_command_turn_rate_dps))
    turn_radius_nm = (speed_kts / 3600.0) / turn_rate_rad_s
    return max(ship_route_arrival_radius_nm, turn_radius_nm)


def ship_route_waypoint_reached(contact, leg_start, leg_end, distance_nm):
    radius_nm = ship_route_acceptance_radius_nm(contact)
    if distance_nm <= radius_nm:
        return True
    # Also count the waypoint as reached once the ship has passed abeam of it
    # (crossed the line through the waypoint perpendicular to the leg), as long
    # as it is still nearby. This catches overshoots that would otherwise circle.
    if distance_nm > max(4.0 * radius_nm, 0.25):
        return False
    if haversine(leg_start[0], leg_start[1], leg_end[0], leg_end[1]) <= 1e-6:
        return True
    leg_bearing = haversine_bearing(leg_start[0], leg_start[1], leg_end[0], leg_end[1])
    to_wpt_bearing = haversine_bearing(contact.contact_lat, contact.contact_long, leg_end[0], leg_end[1])
    return abs((to_wpt_bearing - leg_bearing + 180.0) % 360.0 - 180.0) > 90.0


def update_ship_route_following(contact):
    if getattr(contact, "internal_type", "") != "Surface-Ship" or not getattr(contact, "route_active", False):
        return False
    points = getattr(contact, "route_waypoints", [])
    if len(points) < 2:
        contact.route_active = False
        contact.route_status = "No route"
        return False
    index = min(max(0, int(getattr(contact, "route_index", 0) or 0)), len(points) - 1)
    next_index = (index + 1) % len(points)
    if not getattr(contact, "route_loop", False) and index >= len(points) - 1:
        contact.route_active = False
        contact.commanded_speed = 0.0
        contact.route_status = "Route complete"
        return False
    target_lat, target_lon = points[next_index]
    distance_nm = haversine(contact.contact_lat, contact.contact_long, target_lat, target_lon)
    if ship_route_waypoint_reached(contact, points[index], (target_lat, target_lon), distance_nm):
        contact.route_index = next_index
        if not getattr(contact, "route_loop", False) and next_index >= len(points) - 1:
            contact.route_active = False
            contact.commanded_speed = 0.0
            contact.route_status = "Route complete"
            return False
        next_index = (contact.route_index + 1) % len(points)
        target_lat, target_lon = points[next_index]
    contact.commanded_heading = haversine_bearing(contact.contact_lat, contact.contact_long, target_lat, target_lon)
    contact.commanded_speed = max(0.0, float(getattr(contact, "route_speed_kts", getattr(contact, "speed", 0.0)) or 0.0))
    contact.route_status = f"Route WPT {contact.route_index + 1}/{len(points)}"
    return True



def ship_route_config_from_saved_config(data):
    if not isinstance(data, dict):
        return None
    route_config = data.get("route", data.get("ship_route"))
    if route_config is not None:
        return route_config
    route_text = str(data.get("route_text", "") or "").strip()
    if route_text:
        waypoints = parse_route_waypoints(route_text)
        if waypoints:
            return {
                "waypoints": waypoints,
                "speed_kts": data.get("route_speed_kts", data.get("route_speed", data.get("speed"))),
                "loop": data.get("route_loop", False),
                "started_at_utc": data.get("route_started_at_utc", data.get("route_start_utc", data.get("route_started_at", time.time())))
            }
    waypoints = data.get("route_waypoints", data.get("waypoints"))
    if waypoints is None:
        return None
    return {
        "waypoints": waypoints,
        "speed_kts": data.get("route_speed_kts", data.get("route_speed", data.get("speed"))),
        "loop": data.get("route_loop", False),
        "started_at_utc": data.get("route_started_at_utc", data.get("route_start_utc", data.get("route_started_at")))
    }


def route_text_from_saved_config(data):
    if not isinstance(data, dict):
        return ""
    route_text = str(data.get("route_text", "") or "").strip()
    if route_text:
        return route_text
    route_config = data.get("route", data.get("ship_route"))
    if isinstance(route_config, dict):
        waypoints = route_config.get("waypoints", [])
    else:
        waypoints = data.get("route_waypoints", data.get("waypoints", []))
    formatted = []
    for point in waypoints or []:
        try:
            lat_value = float(point.get("lat", point.get("latitude"))) if isinstance(point, dict) else float(point[0])
            lon_value = float(point.get("lon", point.get("longitude"))) if isinstance(point, dict) else float(point[1])
        except (TypeError, ValueError, IndexError, AttributeError):
            continue
        formatted.append(f"{lat_value:.5f},{lon_value:.5f}")
    return " ".join(formatted)
def ship_route_config_from_contact(contact):
    points = route_points_for_config(contact)
    if not points:
        return None
    return {
        "waypoints": route_waypoints_to_config(points),
        "speed_kts": float(getattr(contact, "route_speed_kts", getattr(contact, "speed", 0.0)) or 0.0),
        "loop": bool(getattr(contact, "route_loop", False)),
        "started_at_utc": route_timestamp_to_config(getattr(contact, "route_started_at_utc", None))
    }

def merge_live_contact_state_into_saved(saved_contact, contact):
    if contact is None:
        return saved_contact
    saved_contact["classification_type"] = str(getattr(contact, "classification_type", "Unknown"))
    saved_contact["classification_class"] = str(getattr(contact, "classification_class", "Unknown"))
    saved_contact["identity_status"] = str(getattr(contact, "identity_status", "P"))
    saved_contact["country"] = str(getattr(contact, "country", "Unknown"))
    saved_contact["operator_classified"] = bool(getattr(contact, "operator_classified", False))
    saved_contact["detected"] = bool(getattr(contact, "detected", False))
    saved_contact["commanded_speed"] = float(getattr(contact, "commanded_speed", getattr(contact, "speed", 0.0)) or 0.0)
    saved_contact["commanded_heading"] = float(getattr(contact, "commanded_heading", getattr(contact, "bearing", 0.0)) or 0.0) % 360.0
    saved_contact["ship_underway_speed"] = float(getattr(contact, "ship_underway_speed", saved_contact["commanded_speed"]) or 0.0)
    if getattr(contact, "route_speed_kts", None) is not None:
        saved_contact["route_speed_kts"] = float(getattr(contact, "route_speed_kts", 0.0) or 0.0)
    saved_contact["route_active"] = bool(getattr(contact, "route_active", False))
    saved_contact["route_manual_paused"] = bool(getattr(contact, "route_manual_paused", False))
    saved_contact["route_index"] = int(getattr(contact, "route_index", 0) or 0)
    saved_contact["route_status"] = str(getattr(contact, "route_status", "No route"))
    shadow_target = str(getattr(contact, "shadow_target_name", "") or "").strip()
    if shadow_target:
        saved_contact["shadow_target"] = shadow_target
        saved_contact["shadow_distance_nm"] = float(getattr(contact, "shadow_distance_nm", 5.0) or 5.0)
    return saved_contact


def apply_saved_contact_state(contact, data):
    if not isinstance(data, dict):
        return contact
    contact.classification_type = str(data.get("classification_type", getattr(contact, "classification_type", "Unknown")))
    contact.classification_class = str(data.get("classification_class", getattr(contact, "classification_class", "Unknown")))
    contact.identity_status = str(data.get("identity_status", getattr(contact, "identity_status", "P")))
    contact.country = str(data.get("country", getattr(contact, "country", "Unknown")))
    contact.operator_classified = bool(data.get("operator_classified", getattr(contact, "operator_classified", False)))
    contact.detected = bool(data.get("detected", getattr(contact, "detected", False)))
    contact.broadcasting = bool(data.get("broadcasting", getattr(contact, "broadcasting", False)))
    contact.source = str(data.get("source", getattr(contact, "source", "")) or "")
    contact.host_civilian_owner = str(data.get("host_civilian_owner", getattr(contact, "host_civilian_owner", "")) or "")
    contact.team = str(data.get("team", getattr(contact, "team", "Neutral")))
    contact.shadow_target_name = shadow_target_name_from_saved_config(data)
    contact.shadow_distance_nm = shadow_distance_from_saved_config(data)
    if "commanded_speed" in data:
        contact.commanded_speed = max(0.0, float(data.get("commanded_speed", 0.0) or 0.0))
    if "commanded_heading" in data:
        contact.commanded_heading = float(data.get("commanded_heading", getattr(contact, "bearing", 0.0)) or 0.0) % 360.0
    if "ship_underway_speed" in data:
        contact.ship_underway_speed = max(0.0, float(data.get("ship_underway_speed", 0.0) or 0.0))
    if "route_speed_kts" in data and getattr(contact, "route_waypoints", None):
        contact.route_speed_kts = max(0.0, float(data.get("route_speed_kts", 0.0) or 0.0))
    if getattr(contact, "route_waypoints", None):
        if "route_index" in data:
            contact.route_index = max(0, min(int(data.get("route_index", 0) or 0), len(contact.route_waypoints) - 1))
        if "route_active" in data:
            contact.route_active = bool(data.get("route_active", getattr(contact, "route_active", False)))
        contact.route_manual_paused = bool(data.get("route_manual_paused", getattr(contact, "route_manual_paused", False)))
        contact.route_status = str(data.get("route_status", getattr(contact, "route_status", "No route")))
    return contact


def current_aircraft_latlon_for_search():
    return float(player_pos.x), float(player_pos.y)


def player_is_surface_ship():
    return dropdown_value(MULTIPLAYER_PLAYER_TYPE) == "Ship"


def player_is_submarine():
    return dropdown_value(MULTIPLAYER_PLAYER_TYPE) == "Submarine"


def player_is_ship_or_sub():
    return player_is_surface_ship() or player_is_submarine()


def autosave_ship_route_to_config(contact):
    route_config = ship_route_config_from_contact(contact)
    if route_config is None:
        return False
    cfg_path = globals().get("config_path", "config.json")
    try:
        with open(cfg_path, "r") as f:
            saved_config = json.load(f)
    except (OSError, json.JSONDecodeError) as exc:
        print(f"Ship route autosave failed: could not read config.json: {exc}")
        return False

    entries = saved_config.get("submarines", [])
    contact_name = str(getattr(contact, "name", ""))
    matched = None
    for entry in entries:
        if str(entry.get("name", "")) == contact_name:
            matched = entry
            break
    if matched is None:
        print(f"Ship route autosave skipped: no config entry named {contact_name}")
        return False

    matched["route"] = route_config
    try:
        with open(cfg_path, "w") as f:
            json.dump(saved_config, f, indent=4)
    except OSError as exc:
        print(f"Ship route autosave failed: could not write config.json: {exc}")
        return False
    print(f"Ship route autosaved for {contact_name}")
    return True

def live_contact_to_config_entry(contact):
    entry = {
        "name": str(getattr(contact, "name", "Contact")),
        "latitude": float(getattr(contact, "contact_lat", 0.0) or 0.0),
        "longitude": float(getattr(contact, "contact_long", 0.0) or 0.0),
        "range": 0.0,
        "speed": float(getattr(contact, "speed", 0.0) or 0.0),
        "depth": float(getattr(contact, "depth", 0.0) or 0.0),
        "bearing": float(getattr(contact, "bearing", 0.0) or 0.0) % 360.0,
        "class": str(getattr(contact, "internal_class", "Akula") or "Akula"),
        "internal_type": str(getattr(contact, "internal_type", "Unknown") or "Unknown"),
        "internal_class": str(getattr(contact, "internal_class", "Unknown") or "Unknown"),
        "broadcasting": bool(getattr(contact, "broadcasting", False)),
        "team": str(getattr(contact, "team", "Neutral") or "Neutral"),
        "source": str(getattr(contact, "source", "") or ""),
        "host_civilian_owner": str(getattr(contact, "host_civilian_owner", "") or ""),
        "model_library": normalize_model_library(getattr(contact, "model_library", MODEL_LIBRARY_AUTO)),
        "model": str(getattr(contact, "gaist_model_title", "Auto") or "Auto")
    }
    if entry["internal_type"] != "Sub-surface":
        entry["class"] = "Akula"
    route_config = ship_route_config_from_contact(contact)
    if route_config is not None:
        entry["route"] = route_config
    merge_live_contact_state_into_saved(entry, contact)
    return entry


crash_recovery_last_snapshot = 0.0


def write_crash_recovery_snapshot(reason="periodic"):
    """Atomically save live state without altering the user's normal config."""
    global crash_recovery_last_snapshot
    live_contacts = [
        live_contact_to_config_entry(contact)
        for contact in contacts_for_saving()
        if not is_dicass_ping_contact(contact)
    ]
    base_config = globals().get("config", {})
    snapshot = dict(base_config) if isinstance(base_config, dict) else {}
    snapshot.update({
        "description": "vASW crash recovery",
        "recovery_version": 1,
        "saved_at": time.time(),
        "reason": str(reason),
        "xplane": globals().get("xplane", 1),
        "submarines": live_contacts,
        "possubs": globals().get("possub_areas", []),
        "runtime": {
            "latitude": globals().get("lat"),
            "longitude": globals().get("long"),
            "altitude_ft": globals().get("alt"),
            "heading": globals().get("hdg"),
            "display_mode": globals().get("display_mode", "MAP"),
            "sound_level": globals().get("master_sound_level", 1.0),
            "window_mode": globals().get("settings_window_mode", "Windowed"),
            "window_size": [globals().get("screen_width", 1920), globals().get("screen_height", 1080)],
            "multiplayer_role": globals().get("multiplayer_role", "OFF"),
            "multiplayer_player_type": globals().get("MULTIPLAYER_PLAYER_TYPE", "Aircraft"),
            "multiplayer_team": globals().get("MULTIPLAYER_TEAM", "Neutral"),
        },
    })
    temporary_path = f"{CRASH_RECOVERY_FILE}.tmp"
    try:
        with open(temporary_path, "w", encoding="utf-8") as recovery_file:
            json.dump(snapshot, recovery_file, indent=4)
        os.replace(temporary_path, CRASH_RECOVERY_FILE)
        crash_recovery_last_snapshot = time.time()
        return True
    except OSError as exc:
        print(f"Crash recovery snapshot failed: {exc}")
        return False


def maybe_write_crash_recovery_snapshot():
    if globals().get("in_menu", True):
        return
    if time.time() - crash_recovery_last_snapshot >= CRASH_RECOVERY_INTERVAL_SECONDS:
        write_crash_recovery_snapshot("periodic")


def clear_crash_recovery_snapshot():
    try:
        if os.path.isfile(CRASH_RECOVERY_FILE):
            os.remove(CRASH_RECOVERY_FILE)
    except OSError as exc:
        print(f"Could not clear crash recovery snapshot: {exc}")


def save_all_live_contacts_to_config(reason="autosave"):
    cfg_path = globals().get("config_path", "config.json")
    try:
        with open(cfg_path, "r") as f:
            saved_config = json.load(f)
    except (OSError, json.JSONDecodeError) as exc:
        print(f"[SERVER] contact {reason} failed: could not read config.json: {exc}")
        return False
    entries = saved_config.setdefault("submarines", [])
    live_names = {
        str(getattr(contact, "name", "") or "").strip()
        for contact in contacts_for_saving()
        if str(getattr(contact, "name", "") or "").strip() and not is_dicass_ping_contact(contact)
    }
    entries[:] = [
        entry
        for entry in entries
        if not isinstance(entry, dict) or not str(entry.get("name", "") or "").strip() or str(entry.get("name", "") or "").strip() in live_names
    ]
    by_name = {str(entry.get("name", "")): entry for entry in entries if isinstance(entry, dict)}
    for contact in contacts_for_saving():
        name = str(getattr(contact, "name", "") or "").strip()
        if not name or is_dicass_ping_contact(contact):
            continue
        live_entry = live_contact_to_config_entry(contact)
        if name in by_name:
            by_name[name].update(live_entry)
        else:
            entries.append(live_entry)
            by_name[name] = live_entry
    try:
        with open(cfg_path, "w") as f:
            json.dump(saved_config, f, indent=4)
    except OSError as exc:
        print(f"[SERVER] contact {reason} failed: could not write config.json: {exc}")
        return False
    print(f"[SERVER] contact {reason} saved {len(entries)} config contacts")
    return True


def maybe_server_contact_autosave():
    global server_contact_autosave_last
    if not DEDICATED_HOST_MODE:
        return
    now = time.time()
    if now - server_contact_autosave_last >= SERVER_CONTACT_AUTOSAVE_SECONDS:
        server_contact_autosave_last = now
        save_all_live_contacts_to_config("autosave")


def server_console_reader():
    while True:
        try:
            line = sys.stdin.readline()
        except Exception:
            break
        if not line:
            break
        server_command_queue.put(line.strip())


def start_server_console_thread():
    global server_command_thread
    if server_command_thread is not None:
        return
    server_command_thread = Thread(target=server_console_reader, daemon=True)
    server_command_thread.start()


def parse_server_contact_name(name):
    name = str(name or "").strip().strip("\"\"")
    return contact_by_name(name)


def handle_server_command(line):
    if not line:
        return
    lower = line.lower()
    if lower in ("help", "?"):
        print("[SERVER] commands: hdg <contact> <000>, spd <contact> <kts>, stop <contact>, delete <contact>, <contact> shadow <target>, <usv> attack <target>, <contact> unshadow, save")
        return
    if lower == "save":
        save_all_live_contacts_to_config("manual save")
        return
    if " attack " in lower and " shadow " not in lower:
        line = line[:lower.index(" attack ")] + " shadow " + line[lower.index(" attack ") + len(" attack "):]
        lower = line.lower()
    if " shadow " in lower:
        split_at = lower.index(" shadow ")
        source_name = line[:split_at].strip()
        target_name = line[split_at + len(" shadow "):].strip()
        contact = parse_server_contact_name(source_name)
        target = parse_server_contact_name(target_name)
        if contact is None or target is None:
            print("[SERVER] shadow failed: contact or target not found")
            return
        contact.shadow_target_name = getattr(target, "name", target_name)
        contact.shadow_distance_nm = 5.0
        update_all_contact_shadow_following()
        print(f"[SERVER] {contact.name} shadowing {target.name}")
        return
    if lower.endswith(" unshadow"):
        source_name = line[:-len(" unshadow")].strip()
        contact = parse_server_contact_name(source_name)
        if contact is None:
            print("[SERVER] unshadow failed: contact not found")
            return
        contact.shadow_target_name = ""
        contact.shadow_status = "No shadow target"
        print(f"[SERVER] {contact.name} shadow cleared")
        return
    parts = line.split()
    if len(parts) >= 3 and parts[0].lower() in ("hdg", "heading"):
        contact = parse_server_contact_name(" ".join(parts[1:-1]))
        if contact is None:
            print("[SERVER] heading failed: contact not found")
            return
        request_ship_heading(contact, float(parts[-1]))
        print(f"[SERVER] {contact.name} heading {float(parts[-1]) % 360.0:03.0f}")
        return
    if len(parts) >= 3 and parts[0].lower() in ("spd", "speed"):
        contact = parse_server_contact_name(" ".join(parts[1:-1]))
        if contact is None:
            print("[SERVER] speed failed: contact not found")
            return
        request_ship_speed(contact, parts[-1])
        print(f"[SERVER] {contact.name} speed {parts[-1]}")
        return
    if len(parts) >= 2 and parts[0].lower() in ("delete", "del", "rm"):
        contact = parse_server_contact_name(" ".join(parts[1:]))
        if contact is None:
            print("[SERVER] delete failed: contact not found")
            return
        contact_name = str(getattr(contact, "name", "Contact"))
        delete_contact(contact)
        save_all_live_contacts_to_config("delete")
        print(f"[SERVER] deleted {contact_name}")
        return
    if len(parts) >= 2 and parts[0].lower() == "stop":
        contact = parse_server_contact_name(" ".join(parts[1:]))
        if contact is None:
            print("[SERVER] stop failed: contact not found")
            return
        request_ship_stop(contact)
        print(f"[SERVER] {contact.name} stopped")
        return
    print(f"[SERVER] unknown command: {line}")


def process_server_commands():
    while not server_command_queue.empty():
        handle_server_command(server_command_queue.get())

@website_ships_locked
def assign_ship_route_from_text(contact, route_text, loop=False):
    if contact is None or getattr(contact, "internal_type", "") != "Surface-Ship":
        print("Ship route ignored: select a surface ship contact first")
        return False
    imported = parse_route_waypoints(route_text)
    if not imported:
        print(f"Ship route ignored for track {getattr(contact, 'track_number', '?')}: no valid waypoints")
        return False
    current_point = (float(contact.contact_lat), float(contact.contact_long))
    if haversine(current_point[0], current_point[1], imported[0][0], imported[0][1]) > ship_route_arrival_radius_nm:
        imported = [current_point] + imported
    speed_kts = max(
        ship_default_underway_speed_kts,
        float(getattr(contact, "commanded_speed", 0.0) or 0.0),
        float(getattr(contact, "speed", 0.0) or 0.0),
        float(getattr(contact, "route_speed_kts", 0.0) or 0.0)
    )
    route_config = {
        "waypoints": imported,
        "speed_kts": speed_kts,
        "loop": loop,
        "started_at_utc": time.time()
    }
    if configure_ship_route(contact, route_config):
        target_index = min(1, len(imported) - 1)
        contact.commanded_speed = speed_kts
        contact.commanded_heading = haversine_bearing(
            contact.contact_lat,
            contact.contact_long,
            imported[target_index][0],
            imported[target_index][1]
        )
        print(f"Ship track {getattr(contact, 'track_number', '?')} assigned route with {len(imported)} waypoints at {speed_kts:.1f} kt")
        autosave_ship_route_to_config(contact)
        return True
    return False

def clamp_float(value, default, minimum=None, maximum=None):
    try:
        result = float(value)
    except (TypeError, ValueError):
        result = float(default)
    if minimum is not None:
        result = max(float(minimum), result)
    if maximum is not None:
        result = min(float(maximum), result)
    return result


def update_nav_control_visibility():
    # Only someone driving a ship or submarine steers from here.
    visible = not in_menu and display_mode in ("MAP", "RADAR") and player_is_ship_or_sub()
    for element in nav_elements:
        if visible:
            element.show()
        else:
            element.hide()
    if player_is_submarine():
        nav_depth_label.show() if visible else nav_depth_label.hide()
        nav_depth_entry.show() if visible else nav_depth_entry.hide()
    else:
        nav_depth_label.hide()
        nav_depth_entry.hide()


def apply_nav_command_entries(format_fields=True):
    global ownship_commanded_heading, ownship_commanded_speed, ownship_commanded_depth
    ownship_commanded_heading = clamp_float(nav_heading_entry.get_text(), ownship_commanded_heading, 0.0, 359.9) % 360
    ownship_commanded_speed = clamp_float(nav_speed_entry.get_text(), ownship_commanded_speed, 0.0, 45.0 if player_is_surface_ship() else 35.0)
    ownship_commanded_depth = clamp_float(nav_depth_entry.get_text(), ownship_commanded_depth, 0.0, 2000.0)
    if not player_is_submarine():
        ownship_commanded_depth = 0.0
    if format_fields:
        nav_heading_entry.set_text(f"{ownship_commanded_heading:03.0f}")
        nav_speed_entry.set_text(f"{ownship_commanded_speed:.1f}")
        nav_depth_entry.set_text(f"{ownship_commanded_depth:.0f}")


def import_ownship_route_from_nav_entry():
    global ownship_route_waypoints, ownship_route_index, ownship_route_active, ownship_route_status
    imported = parse_navigraph_waypoints(nav_route_entry.get_text())
    ownship_route_waypoints = [pygame.Vector2(point) for point in imported]
    ownship_route_index = 0
    ownship_route_active = bool(ownship_route_waypoints)
    ownship_route_status = f"Route: {len(ownship_route_waypoints)} WPT" if ownship_route_active else "No valid route"
    nav_route_status_label.set_text(ownship_route_status)


def update_ship_sub_ownship(dt_seconds):
    global lat, long, hdg, alt, ownship_current_heading, ownship_last_heading, ownship_heading_rate_dps
    global ownship_current_speed, ownship_current_depth, ownship_commanded_heading, ownship_commanded_speed, ownship_commanded_depth, ownship_route_index, ownship_route_active, ownship_route_status
    global ownship_control_initialized_track
    contact = selected_ownship_control_contact()
    if contact is None:
        ownship_route_status = "No controllable contact"
        nav_route_status_label.set_text(ownship_route_status)
        return

    lat = float(contact.contact_lat)
    long = float(contact.contact_long)
    selected_track = int(getattr(contact, "track_number", 0) or 0)
    if ownship_control_initialized_track != selected_track:
        ownship_control_initialized_track = selected_track
        ownship_current_speed = float(getattr(contact, "speed", 0.0) or 0.0)
        ownship_current_heading = float(getattr(contact, "bearing", ownship_current_heading) or ownship_current_heading) % 360
        ownship_current_depth = float(getattr(contact, "depth", 0.0) or 0.0)
        ownship_commanded_heading = ownship_current_heading
        ownship_commanded_speed = ownship_current_speed
        ownship_commanded_depth = ownship_current_depth if player_is_submarine() else 0.0
        nav_heading_entry.set_text(f"{ownship_commanded_heading:03.0f}")
        nav_speed_entry.set_text(f"{ownship_commanded_speed:.1f}")
        nav_depth_entry.set_text(f"{ownship_commanded_depth:.0f}")

    if ownship_route_active and ownship_route_index < len(ownship_route_waypoints):
        target_world = ownship_route_waypoints[ownship_route_index]
        target_lat, target_lon = pix_to_latlong(target_world.x, target_world.y)
        distance_nm = haversine(lat, long, target_lat, target_lon)
        if distance_nm <= max(0.05, ownship_current_speed / 720.0):
            ownship_route_index += 1
            if ownship_route_index >= len(ownship_route_waypoints):
                ownship_route_active = False
                ownship_route_status = "Route complete"
                nav_route_status_label.set_text(ownship_route_status)
            else:
                target_world = ownship_route_waypoints[ownship_route_index]
                target_lat, target_lon = pix_to_latlong(target_world.x, target_world.y)
        if ownship_route_active:
            ownship_commanded_heading = haversine_bearing(lat, long, target_lat, target_lon)
            nav_heading_entry.set_text(f"{ownship_commanded_heading:03.0f}")

    max_turn = (1.5 if player_is_surface_ship() else 1.0) * max(0.0, dt_seconds)
    previous_heading = ownship_current_heading
    ownship_current_heading = approach_bearing(ownship_current_heading, ownship_commanded_heading, max_turn)
    if dt_seconds > 0:
        delta = (ownship_current_heading - previous_heading + 180) % 360 - 180
        ownship_heading_rate_dps = delta / dt_seconds
    ownship_last_heading = previous_heading
    ownship_current_speed = approach_value(ownship_current_speed, ownship_commanded_speed, (0.8 if player_is_surface_ship() else 0.5) * max(0.0, dt_seconds))
    depth_goal = ownship_commanded_depth if player_is_submarine() else 0.0
    globals()["ownship_depth_limit"] = sub_depth_limit(contact) if player_is_submarine() else None
    if ownship_depth_limit is not None and depth_goal > ownship_depth_limit:
        depth_goal = ownship_depth_limit  # not into the seabed
    ownship_current_depth = approach_value(ownship_current_depth, depth_goal, 35.0 * max(0.0, dt_seconds))

    contact.bearing = ownship_current_heading
    contact.speed = ownship_current_speed
    contact.depth = ownship_current_depth if player_is_submarine() else 0.0
    contact.detected = True
    hdg = ownship_current_heading
    alt = -ownship_current_depth if player_is_submarine() else 0.0

def update_permanent_ownship_sonar():
    if not player_is_ship_or_sub() or lat is None or long is None:
        return
    controlled = selected_ownship_control_contact()
    sonar_range_nm = 14.0 if player_is_submarine() else 8.0
    for contact in contacts:
        if contact is controlled or is_dicass_ping_contact(contact):
            continue
        distance_nm = haversine(float(lat), float(long), contact.contact_lat, contact.contact_long)
        if distance_nm <= sonar_range_nm:
            contact.detected = True
            contact.last_ownship_sonar_range_nm = distance_nm
            contact.last_ownship_sonar_bearing = haversine_bearing(float(lat), float(long), contact.contact_lat, contact.contact_long)

def snap_search_anchor_latlon(lat_value, lon_value):
    own_lat, own_lon = current_aircraft_latlon_for_search()
    range_nm = haversine(own_lat, own_lon, lat_value, lon_value)
    bearing_deg = haversine_bearing(own_lat, own_lon, lat_value, lon_value)
    snapped_range_nm = round(range_nm * 2) / 2
    if snapped_range_nm <= 0:
        return own_lat, own_lon
    return destination_from_bearing(own_lat, own_lon, bearing_deg, snapped_range_nm)


def set_search_anchor_from_latlon(lat_value, lon_value, status_prefix="Datum"):
    global search_pattern_anchor_world

    snapped_lat, snapped_lon = snap_search_anchor_latlon(lat_value, lon_value)
    search_pattern_anchor_world = pygame.Vector2(latlong_to_pix(snapped_lat, snapped_lon))
    search_pattern_datum_lat_entry.set_text(f"{snapped_lat:.5f}")
    search_pattern_datum_lon_entry.set_text(f"{snapped_lon:.5f}")
    own_lat, own_lon = current_aircraft_latlon_for_search()
    offset_bearing = haversine_bearing(own_lat, own_lon, snapped_lat, snapped_lon)
    offset_range = haversine(own_lat, own_lon, snapped_lat, snapped_lon)
    search_pattern_offset_bearing_entry.set_text(f"{int(round(offset_bearing)) % 360:03d}")
    search_pattern_offset_range_entry.set_text(f"{offset_range:.1f}")
    search_pattern_status_label.set_text(f"{status_prefix} {latlon_to_navigraph(snapped_lat, snapped_lon)}")


def apply_typed_search_datum():
    lat_text = search_pattern_datum_lat_entry.get_text().strip()
    lon_text = search_pattern_datum_lon_entry.get_text().strip()

    if lon_text == "":
        parsed = parse_navigraph_waypoints(lat_text)
        if parsed:
            lat_value, lon_value = pix_to_latlong(parsed[0].x, parsed[0].y)
            set_search_anchor_from_latlon(lat_value, lon_value, "Typed")
            generate_search_pattern()
            return

    try:
        lat_value = float(lat_text)
        lon_value = float(lon_text)
    except ValueError:
        search_pattern_status_label.set_text("Enter decimal lat/lon or one Navigraph point.")
        return

    if not (-90 <= lat_value <= 90 and -180 <= lon_value <= 180):
        search_pattern_status_label.set_text("Datum outside valid lat/lon range.")
        return

    set_search_anchor_from_latlon(lat_value, lon_value, "Typed")
    generate_search_pattern()


def apply_search_offset_from_aircraft():
    bearing_deg = search_pattern_float(search_pattern_offset_bearing_entry, 0.0, 0.0, 359.9)
    range_nm = search_pattern_float(search_pattern_offset_range_entry, 0.0, 0.0, 500.0)
    range_nm = round(range_nm * 2) / 2
    search_pattern_offset_range_entry.set_text(f"{range_nm:.1f}")
    own_lat, own_lon = current_aircraft_latlon_for_search()
    datum_lat, datum_lon = destination_from_bearing(own_lat, own_lon, bearing_deg, range_nm)
    set_search_anchor_from_latlon(datum_lat, datum_lon, "Offset")
    generate_search_pattern()


def search_pattern_settings():
    """What made the current search, so it can be opened again and changed."""
    return {
        "heading": search_pattern_heading_entry.get_text(), "length": search_pattern_length_entry.get_text(),
        "spacing": search_pattern_spacing_entry.get_text(), "count": search_pattern_count_entry.get_text(),
        "buoy_spacing": search_pattern_buoy_spacing_entry.get_text(), "mode": search_pattern_anchor_mode,
        "imported": search_pattern_imported,
    }


def save_search_pattern_reference():
    if not search_pattern_waypoints:
        search_pattern_status_label.set_text("No search to save.")
        return
    reference = {
        "anchor": pygame.Vector2(search_pattern_anchor_world) if search_pattern_anchor_world is not None else None,
        "waypoints": [pygame.Vector2(point) for point in search_pattern_waypoints],
        "buoy_points": [pygame.Vector2(point) for point in search_pattern_buoy_points],
        "settings": search_pattern_settings(),
    }
    if search_editing is not None and search_editing in search_pattern_saved_references:
        same_route = [tuple(p) for p in search_editing["waypoints"]] == [tuple(p) for p in reference["waypoints"]]
        if not same_route:
            search_editing["progress"] = {"next": 0}  # a different route starts again
        search_editing.update(reference)
        search_pattern_status_label.set_text(f"{search_editing['label']} changed.")
        stop_search_edit()
        return
    numbers = [int(ref["label"][4:]) for ref in search_pattern_saved_references if re.fullmatch(r"REF \d+", ref.get("label", ""))]
    reference.update(label=f"REF {max(numbers, default=0) + 1}", progress={"next": 0})
    search_pattern_saved_references.append(reference)
    search_pattern_status_label.set_text(f"Saved {reference['label']}. See it in SEARCHES.")


def clear_search_pattern_references():
    stop_search_edit()
    search_pattern_saved_references[:] = [ref for ref in search_pattern_saved_references if ref.get("shared")]
    search_pattern_status_label.set_text("Cleared saved search refs.")


def set_dropdown_choice(dropdown, value):
    dropdown.selected_option = (value, value) if isinstance(dropdown.selected_option, tuple) else value
    shown = getattr(getattr(dropdown, "current_state", None), "selected_option_button", None)
    if shown is not None:
        shown.set_text(value)


def stop_search_edit():
    global search_editing
    search_editing = None
    search_pattern_save_reference_button.set_text("SAVE REF")
    search_pattern_title.set_text("Search Pattern")


def edit_search_reference(reference):
    """Open a saved search in the search panel. SAVE CHANGES puts it back."""
    global search_pattern_anchor_world, search_pattern_waypoints, search_pattern_anchor_mode, search_pattern_imported, search_editing
    settings = reference.get("settings") or {}
    for entry, key in (
        (search_pattern_heading_entry, "heading"), (search_pattern_length_entry, "length"),
        (search_pattern_spacing_entry, "spacing"), (search_pattern_count_entry, "count"),
        (search_pattern_buoy_spacing_entry, "buoy_spacing"),
    ):
        if key in settings:
            entry.set_text(str(settings[key]))
    if settings.get("mode") in ("START", "CENTER"):
        search_pattern_anchor_mode = settings["mode"]
        set_dropdown_choice(search_pattern_anchor_mode_dropdown, search_pattern_anchor_mode)
    anchor = reference.get("anchor") or reference["waypoints"][0]
    search_pattern_anchor_world = pygame.Vector2(anchor)
    anchor_lat, anchor_lon = pix_to_latlong(anchor.x, anchor.y)
    search_pattern_datum_lat_entry.set_text(f"{anchor_lat:.5f}")
    search_pattern_datum_lon_entry.set_text(f"{anchor_lon:.5f}")
    set_search_pattern_panel_visible(True)
    if settings and not settings.get("imported"):
        generate_search_pattern()
    else:  # typed waypoints: keep them as they are
        search_pattern_waypoints = [pygame.Vector2(point) for point in reference["waypoints"]]
        search_pattern_imported = True
        update_search_pattern_output()
        refresh_search_pattern_buoy_points()
    search_editing = reference
    search_pattern_save_reference_button.set_text("SAVE CHANGES")
    search_pattern_title.set_text(f"Search Pattern - {reference['label']}")
    search_pattern_status_label.set_text(f"Editing {reference['label']}.")


def delete_search_reference(reference):
    if reference is search_editing:
        stop_search_edit()
    if reference in search_pattern_saved_references:
        search_pattern_saved_references.remove(reference)


def search_point_latlon(point):
    return pix_to_latlong(point.x, point.y)


def update_search_progress():
    """Move each saved search on as the aircraft flies over its waypoints, in order."""
    if not player_pos_known:
        return
    own_lat, own_lon = current_aircraft_latlon_for_search()
    for reference in search_pattern_saved_references:
        progress = reference.setdefault("progress", {"next": 0})
        waypoints = reference.get("waypoints", [])
        while progress["next"] < len(waypoints):
            if haversine(own_lat, own_lon, *search_point_latlon(waypoints[progress["next"]])) > SEARCH_REACHED_NM:
                break
            progress["next"] += 1


def search_buoys_laid(reference):
    """Buoy points of the search with a buoy in the water near them."""
    points = reference.get("buoy_points") or []
    buoys = [search_point_latlon(pygame.Vector2(buoy.x, buoy.y)) for buoy in list(sono_array) + list(active_sono_array)]
    laid = 0
    for point in points:
        point_lat, point_lon = search_point_latlon(point)
        if any(haversine(point_lat, point_lon, *buoy) <= SEARCH_REACHED_NM for buoy in buoys):
            laid += 1
    return laid, len(points)


def search_progress_text(reference):
    """Two lines: what the search is, and how far through it the aircraft is."""
    waypoints = reference.get("waypoints", [])
    settings = reference.get("settings") or {}
    if settings and not settings.get("imported"):
        about = (
            f"{settings.get('count', '?')} LEGS x {settings.get('length', '?')} NM, {settings.get('spacing', '?')} NM APART,"
            f" HDG {settings.get('heading', '?')}"
        )
    else:
        about = f"{len(waypoints)} WAYPOINTS"
    if reference.get("shared"):
        about += "  (HOST)"
    done = reference.get("progress", {}).get("next", 0)
    if not waypoints:
        return about, "NO ROUTE", TAC_DIM
    lengths = [
        haversine(*search_point_latlon(a), *search_point_latlon(b)) for a, b in zip(waypoints, waypoints[1:])
    ]
    total = sum(lengths) or 1.0
    own = current_aircraft_latlon_for_search() if player_pos_known else None
    if done >= len(waypoints):
        state, colour = "COMPLETE", TAC_GREEN
    elif done == 0:
        state, colour = "NOT STARTED", TAC_DIM
        if own:
            state += f"  START {haversine(*own, *search_point_latlon(waypoints[0])):.1f} NM"
    else:
        to_next = haversine(*own, *search_point_latlon(waypoints[done])) if own else lengths[done - 1]
        flown = sum(lengths[:done - 1]) + max(0.0, lengths[done - 1] - to_next)
        state = f"WP {done}/{len(waypoints)}  {100 * flown / total:.0f}%  NEXT WP{done + 1} {to_next:.1f} NM"
        colour = TAC_AMBER
    laid, buoys = search_buoys_laid(reference)
    if buoys:
        state += f"  BUOYS {laid}/{buoys}"
    return about, state, colour


def update_search_pattern_output():
    global search_pattern_output_string

    output_tokens = []
    for waypoint in search_pattern_waypoints:
        lat_value, lon_value = pix_to_latlong(waypoint.x, waypoint.y)
        output_tokens.append(latlon_to_navigraph(lat_value, lon_value))
    search_pattern_output_string = " ".join(output_tokens)
    search_pattern_output_entry.set_text(search_pattern_output_string)


def generate_buoy_points_for_search_pattern(spacing_nm):
    spacing_nm = max(0.1, float(spacing_nm or 0.1))
    points = []
    for index in range(0, len(search_pattern_waypoints) - 1, 2):
        start = pygame.Vector2(search_pattern_waypoints[index])
        end = pygame.Vector2(search_pattern_waypoints[index + 1])
        start_lat, start_lon = pix_to_latlong(start.x, start.y)
        end_lat, end_lon = pix_to_latlong(end.x, end.y)
        leg_nm = max(0.0, haversine(start_lat, start_lon, end_lat, end_lon))
        if leg_nm <= 0.01:
            continue
        steps = max(1, int(math.floor(leg_nm / spacing_nm)))
        for step in range(steps + 1):
            fraction = min(1.0, (step * spacing_nm) / leg_nm)
            point = start.lerp(end, fraction)
            if not points or pygame.Vector2(points[-1]).distance_to(point) > 1.0:
                points.append(point)
    return points


def refresh_search_pattern_buoy_points():
    global search_pattern_buoy_points
    spacing_nm = search_pattern_float(search_pattern_buoy_spacing_entry, 2.0, 0.1, 60.0)
    search_pattern_buoy_spacing_entry.set_text(f"{spacing_nm:.1f}")
    search_pattern_buoy_points = generate_buoy_points_for_search_pattern(spacing_nm)


def search_pattern_auto_buoy_selection():
    selection = str(sonobuoy_dropdown.selected_option)
    if selection in ("SSQ-53D(DIFAR)", "SSQ-62(DICASS)", "SSQ-36B(XBT)"):
        return selection
    return "SSQ-53D(DIFAR)"


def dispatch_search_pattern_launch_action(action):
    if multiplayer_role == "JOIN":
        sock = ensure_multiplayer_socket()
        if sock is None or multiplayer_host_seen is None:
            return False
        try:
            send_multiplayer_action_payload(sock, json.dumps(action).encode("utf-8"), "launch request")
            return True
        except OSError as exc:
            print(f"[MP] auto buoy launch request failed: {exc}")
            return False
    apply_multiplayer_launch_action(action)
    return True


def build_auto_buoy_pending_drops():
    refresh_search_pattern_buoy_points()
    selection = search_pattern_auto_buoy_selection()
    update_multiplayer_channel_assignments()
    update_launch_channel_pool()
    start_ch, end_ch = player_channel_range
    used_channels = deployed_sonobuoy_channels()
    available_channels = [channel for channel in range(start_ch, end_ch + 1) if channel not in used_channels]
    pending = []
    for point, channel in zip(search_pattern_buoy_points, available_channels):
        pending.append({
            "point": pygame.Vector2(point),
            "channel": int(channel),
            "selection": selection,
            "depth": float(depth),
            "dropped": False,
        })
    return pending


def set_auto_buoy_enabled(enabled):
    global auto_buoy_enabled, auto_buoy_pending_drops
    if enabled:
        if not search_pattern_waypoints:
            search_pattern_status_label.set_text("Generate a pattern first.")
            auto_buoy_enabled = False
            auto_buoy_pending_drops = []
        else:
            auto_buoy_pending_drops = build_auto_buoy_pending_drops()
            if not auto_buoy_pending_drops:
                search_pattern_status_label.set_text("No auto buoy points/channels.")
                auto_buoy_enabled = False
            else:
                auto_buoy_enabled = True
                search_pattern_status_label.set_text(f"Auto buoy armed: {len(auto_buoy_pending_drops)} pending.")
    else:
        auto_buoy_enabled = False
        auto_buoy_pending_drops = []
        search_pattern_status_label.set_text("Auto buoy off.")
    sync_auto_buoy_button_style()


def auto_drop_search_pattern_buoys():
    set_auto_buoy_enabled(not auto_buoy_enabled)


def launch_auto_buoy_drop(drop, launch_point=None):
    point = pygame.Vector2(launch_point if launch_point is not None else drop["point"])
    launch_lat, launch_lon = pix_to_latlong(point.x, point.y)
    action = {
        "kind": "vasw_mp",
        "action": "launch",
        "id": MULTIPLAYER_ID,
        "callsign": MULTIPLAYER_CALLSIGN,
        "selection": drop["selection"],
        "depth": float(drop["depth"]),
        "channel": int(drop["channel"]),
        "lat": float(launch_lat),
        "lon": float(launch_lon),
        "hdg": float(hdg or 0),
        "seeker_mode": selected_torpedo_mode,
        "target_frequency": selected_torpedo_frequency,
    }
    return dispatch_search_pattern_launch_action(action)


def update_auto_buoy_system():
    global auto_buoy_enabled, auto_buoy_last_drop_time
    if not auto_buoy_enabled or not auto_buoy_pending_drops or not player_pos_known:
        return
    now = time.time()
    if now - auto_buoy_last_drop_time < auto_buoy_min_drop_interval:
        return
    player_world = pygame.Vector2(latlong_to_pix(player_pos.x, player_pos.y))
    for drop in auto_buoy_pending_drops:
        if drop.get("dropped"):
            continue
        distance_nm = world_distance_nm(player_world, pygame.Vector2(drop["point"]))
        drop["distance_nm"] = distance_nm
        if distance_nm <= auto_buoy_trigger_nm:
            if launch_auto_buoy_drop(drop, player_world):
                drop["trigger_point"] = pygame.Vector2(drop["point"])
                drop["point"] = player_world.copy()
                drop["dropped"] = True
                auto_buoy_last_drop_time = now
                update_launch_channel_pool()
                for slot in spectrogram_slot_array:
                    slot.update_ui()
                print(f"AUTO BUOY dropped {drop['selection']} CH {drop['channel']} at aircraft position ({distance_nm:.2f} NM from point)")
            break
    if all(drop.get("dropped") for drop in auto_buoy_pending_drops):
        auto_buoy_enabled = False
        search_pattern_status_label.set_text("Auto buoy complete.")
    sync_auto_buoy_button_style()


def generate_parallel_sweep(anchor_lat, anchor_lon, heading_deg, leg_length_nm, spacing_nm, track_count):
    waypoints = []
    track_count = max(2, track_count)
    half_length = max(0.1, leg_length_nm) / 2
    spacing_nm = max(0.1, spacing_nm)
    cross_bearing = (heading_deg + 90) % 360

    for index in range(track_count):
        offset_nm = (index - (track_count - 1) / 2) * spacing_nm
        center_lat, center_lon = destination_from_bearing(anchor_lat, anchor_lon, cross_bearing, offset_nm)
        start_lat, start_lon = destination_from_bearing(center_lat, center_lon, (heading_deg + 180) % 360, half_length)
        end_lat, end_lon = destination_from_bearing(center_lat, center_lon, heading_deg, half_length)
        if index % 2:
            start_lat, start_lon, end_lat, end_lon = end_lat, end_lon, start_lat, start_lon
        waypoints.append(pygame.Vector2(latlong_to_pix(start_lat, start_lon)))
        waypoints.append(pygame.Vector2(latlong_to_pix(end_lat, end_lon)))

    return waypoints


def generate_parallel_sweep_from_start(start_lat, start_lon, heading_deg, leg_length_nm, spacing_nm, track_count):
    waypoints = []
    track_count = max(2, track_count)
    leg_length_nm = max(0.1, leg_length_nm)
    spacing_nm = max(0.1, spacing_nm)
    cross_bearing = (heading_deg + 90) % 360

    far_start_lat, far_start_lon = destination_from_bearing(start_lat, start_lon, heading_deg, leg_length_nm)
    for index in range(track_count):
        if index % 2 == 0:
            line_start_lat, line_start_lon = destination_from_bearing(start_lat, start_lon, cross_bearing, index * spacing_nm)
            line_end_lat, line_end_lon = destination_from_bearing(line_start_lat, line_start_lon, heading_deg, leg_length_nm)
        else:
            line_start_lat, line_start_lon = destination_from_bearing(far_start_lat, far_start_lon, cross_bearing, index * spacing_nm)
            line_end_lat, line_end_lon = destination_from_bearing(start_lat, start_lon, cross_bearing, index * spacing_nm)

        waypoints.append(pygame.Vector2(latlong_to_pix(line_start_lat, line_start_lon)))
        waypoints.append(pygame.Vector2(latlong_to_pix(line_end_lat, line_end_lon)))

    return waypoints


def generate_search_pattern():
    global search_pattern_waypoints

    if search_pattern_anchor_world is None:
        search_pattern_status_label.set_text("Place a datum with both mouse buttons first.")
        return

    anchor_lat, anchor_lon = pix_to_latlong(search_pattern_anchor_world.x, search_pattern_anchor_world.y)
    heading_deg = search_pattern_float(search_pattern_heading_entry, hdg, 0, 359.9)
    leg_length_nm = search_pattern_float(search_pattern_length_entry, 12.0, 0.1, 250.0)
    spacing_nm = search_pattern_float(search_pattern_spacing_entry, 2.0, 0.1, 60.0)
    count = search_pattern_int(search_pattern_count_entry, 6, 2, 60)

    globals()["search_pattern_imported"] = False
    if search_pattern_anchor_mode == "CENTER":
        search_pattern_waypoints = generate_parallel_sweep(anchor_lat, anchor_lon, heading_deg, leg_length_nm, spacing_nm, count)
    else:
        search_pattern_waypoints = generate_parallel_sweep_from_start(anchor_lat, anchor_lon, heading_deg, leg_length_nm, spacing_nm, count)

    update_search_pattern_output()
    refresh_search_pattern_buoy_points()
    search_pattern_status_label.set_text(f"{len(search_pattern_waypoints)} pts, {len(search_pattern_buoy_points)} buoys.")


def import_search_pattern_waypoints():
    global search_pattern_waypoints, search_pattern_anchor_world

    imported = parse_navigraph_waypoints(search_pattern_import_entry.get_text())
    if not imported:
        search_pattern_status_label.set_text("No valid Navigraph waypoints found.")
        return
    imported_lat, imported_lon = pix_to_latlong(imported[0].x, imported[0].y)
    set_search_anchor_from_latlon(imported_lat, imported_lon, "Imported")
    snap_delta = search_pattern_anchor_world - imported[0]
    search_pattern_waypoints = [pygame.Vector2(point) + snap_delta for point in imported]
    globals()["search_pattern_imported"] = True
    update_search_pattern_output()
    refresh_search_pattern_buoy_points()
    search_pattern_status_label.set_text(f"Imported {len(imported)} pts, {len(search_pattern_buoy_points)} buoys.")


def copy_search_pattern_waypoints():
    if not search_pattern_output_string:
        search_pattern_status_label.set_text("No waypoints to copy.")
        return
    try:
        if hasattr(pygame.scrap, "get_init") and not pygame.scrap.get_init():
            pygame.scrap.init()
        pygame.scrap.put(pygame.SCRAP_TEXT, search_pattern_output_string.encode("utf-8"))
        search_pattern_status_label.set_text("Copied waypoints.")
    except Exception:
        search_pattern_status_label.set_text("Copy failed; select the waypoint text.")


def copy_latlon_at_screen_pos(screen_pos):
    if in_menu:
        return False

    internal_pos = internal_mouse_pos(screen_pos)
    world_pos = right_display_pos_to_world(internal_pos)
    if world_pos is None:
        return False

    lat_value, lon_value = pix_to_latlong(world_pos.x, world_pos.y)
    decimal_text = f"{lat_value:.5f}, {lon_value:.5f}"
    nav_text = latlon_to_navigraph(lat_value, lon_value)
    clipboard_text = f"{decimal_text}\n{nav_text}"

    try:
        if hasattr(pygame.scrap, "get_init") and not pygame.scrap.get_init():
            pygame.scrap.init()
        pygame.scrap.put(pygame.SCRAP_TEXT, clipboard_text.encode("utf-8"))
        print(f"Copied lat/lon: {decimal_text} ({nav_text})")
        if search_pattern_panel.visible:
            search_pattern_status_label.set_text(f"Copied {nav_text}")
        return True
    except Exception as exc:
        print(f"Copy lat/lon failed: {exc}")
        return False


def open_search_pattern_panel(world_pos):
    stop_search_edit()
    anchor_lat, anchor_lon = pix_to_latlong(world_pos.x, world_pos.y)
    set_search_anchor_from_latlon(anchor_lat, anchor_lon, "Datum")
    search_pattern_heading_entry.set_text(f"{int(round(hdg)) % 360:03d}")
    set_search_pattern_panel_visible(True)
    generate_search_pattern()


def draw_search_pattern_buoy_points(surface, buoy_points, colour=(120, 255, 160), label_prefix="B"):
    for index, point in enumerate(buoy_points):
        screen_pos = world_to_right_display_pos(point)
        if screen_pos is None:
            continue
        screen_pos = pygame.Vector2(screen_pos)
        pygame.draw.circle(surface, colour, screen_pos, 4, 1)
        pygame.draw.line(surface, colour, (screen_pos.x - 5, screen_pos.y), (screen_pos.x + 5, screen_pos.y), 1)
        pygame.draw.line(surface, colour, (screen_pos.x, screen_pos.y - 5), (screen_pos.x, screen_pos.y + 5), 1)
        label = font.render(f"{label_prefix}{index + 1}", False, colour)
        surface.blit(label, (screen_pos.x + 6, screen_pos.y + 4))


def draw_search_pattern_route(surface, waypoints, anchor_world=None, colour=(130, 220, 230), dim_colour=(70, 120, 125), label_prefix=""):
    screen_points = []
    for waypoint in waypoints:
        screen_pos = world_to_right_display_pos(waypoint)
        if screen_pos is None:
            screen_points.append(None)
        else:
            screen_points.append(pygame.Vector2(screen_pos))

    for index in range(1, len(screen_points)):
        if screen_points[index - 1] is None or screen_points[index] is None:
            continue
        draw_dotted_line(surface, colour, screen_points[index - 1], screen_points[index], 2, dash_length=8, gap_length=5)

    for index, screen_pos in enumerate(screen_points):
        if screen_pos is None:
            continue
        pygame.draw.circle(surface, colour, screen_pos, 5, 1)
        label = font.render(f"{label_prefix}{index + 1}", False, colour)
        surface.blit(label, (screen_pos.x + 7, screen_pos.y - 7))

    if anchor_world is not None:
        anchor_screen = world_to_right_display_pos(anchor_world)
        if anchor_screen is not None:
            pygame.draw.circle(surface, dim_colour, anchor_screen, 11, 1)
            pygame.draw.line(surface, dim_colour, (anchor_screen[0] - 14, anchor_screen[1]), (anchor_screen[0] + 14, anchor_screen[1]), 1)
            pygame.draw.line(surface, dim_colour, (anchor_screen[0], anchor_screen[1] - 14), (anchor_screen[0], anchor_screen[1] + 14), 1)


def draw_search_pattern(surface):
    for reference in search_pattern_saved_references:
        if reference is search_editing:
            continue  # the panel's copy is drawn instead
        draw_search_pattern_route(
            surface,
            reference["waypoints"],
            reference.get("anchor"),
            colour=(230, 210, 120),
            dim_colour=(140, 120, 70),
            label_prefix=""
        )
        draw_search_pattern_buoy_points(surface, reference.get("buoy_points", []), colour=(180, 220, 120), label_prefix="R")

    if search_pattern_waypoints:
        draw_search_pattern_route(surface, search_pattern_waypoints, search_pattern_anchor_world)
        draw_search_pattern_buoy_points(surface, search_pattern_buoy_points)
    if auto_buoy_pending_drops:
        pending_points = [drop["point"] for drop in auto_buoy_pending_drops if not drop.get("dropped")]
        dropped_points = [drop["point"] for drop in auto_buoy_pending_drops if drop.get("dropped")]
        draw_search_pattern_buoy_points(surface, dropped_points, colour=(80, 120, 80), label_prefix="D")
        draw_search_pattern_buoy_points(surface, pending_points, colour=(255, 230, 90), label_prefix="A")


def draw_scale_bar(surface, map_layer):

    surf_width, surf_height = surface.get_size()

    start_x = 30
    start_y = surf_height - 30 - TAC_STATUS_H
    pixel_length = 100

    # --- Convert screen → world manually ---
    def screen_to_world(screen_pos):
        sx, sy = screen_pos

        world_x = ((sx - surf_width/2) / map_layer.zoom) + map_centre_x
        world_y = ((sy - surf_height/2) / map_layer.zoom) + map_centre_y

        return world_x, world_y

    world1 = screen_to_world((start_x, start_y))
    world2 = screen_to_world((start_x + pixel_length, start_y))

    lat1, lon1 = pix_to_latlong(*world1)
    lat2, lon2 = pix_to_latlong(*world2)

    distance_nm = haversine(lat1, lon1, lat2, lon2)

    nice_values = [0.1, 0.25, 0.5, 1, 2, 5, 10, 20, 50]
    display_nm = min(nice_values, key=lambda x: abs(x - distance_nm))

    scale_pixels = pixel_length * (display_nm / distance_nm)

    end_x = start_x + scale_pixels

    pygame.draw.line(surface, (255,255,255), (start_x, start_y), (end_x, start_y), 3)
    pygame.draw.line(surface, (255,255,255), (start_x, start_y-6), (start_x, start_y+6), 2)
    pygame.draw.line(surface, (255,255,255), (end_x, start_y-6), (end_x, start_y+6), 2)

    font_small = cached_sys_font(TAC_FONT, scaled_font_size(20))
    label = font_small.render(f"{display_nm} NM", True, (255,255,255))
    surface.blit(label, (start_x, start_y - 22))


def radar_point_from_world(world_pos, ownship_world_pos, center, pixels_per_nm, rotation_deg):
    target_lat, target_lon = pix_to_latlong(world_pos.x, world_pos.y)
    own_lat, own_lon = pix_to_latlong(ownship_world_pos.x, ownship_world_pos.y)
    return radar_point_from_latlon(target_lat, target_lon, own_lat, own_lon, center, pixels_per_nm, rotation_deg)


# --- Multiplayer through the website (docs/website_multiplayer.md) ---
MULTIPLAYER_RELAY_DEFAULT_URL = "https://modvirtual.net/api/mp/exchange"
multiplayer_relay_problem = ""  # why the website isn't used this session


def multiplayer_relay_settings():
    cfg = globals().get("config", {})
    section = cfg.get("multiplayer", {}) if isinstance(cfg, dict) else {}
    if not isinstance(section, dict):
        section = {}
    transport = str(os.environ.get("VASW_MP_TRANSPORT") or section.get("transport") or "website").strip().lower()
    room = str(os.environ.get("VASW_MP_ROOM") or section.get("room") or "MODV").strip().upper()
    room = re.sub(r"[^A-Z0-9_-]", "", room)[:24] or "MODV"
    return {
        # An address given with --server-host means the player wants the old direct link.
        "use": transport != "direct" and not MULTIPLAYER_SERVER_HOST,
        "url": str(os.environ.get("VASW_MP_RELAY_URL") or section.get("relay_url") or MULTIPLAYER_RELAY_DEFAULT_URL).strip(),
        "room": room,
        "token": website_subs_settings()["token"] or website_ships_settings()["token"],
    }


def multiplayer_relay_identity():
    """Read by the relay thread for every exchange."""
    return {"callsign": MULTIPLAYER_CALLSIGN, "role": multiplayer_role}


def multiplayer_on_website():
    return isinstance(multiplayer_socket, web_relay.WebRelaySocket)


def multiplayer_link_label():
    if multiplayer_on_website():
        return f"WEB ROOM {multiplayer_socket.room}" + ("" if multiplayer_socket.connected else " ...")
    return "DIRECT" if MULTIPLAYER_SERVER_HOST else "LOCAL NETWORK"


def multiplayer_relay_gave_up(reason):
    """Go back to the local network for the rest of this session."""
    global multiplayer_socket, multiplayer_relay_problem
    multiplayer_relay_problem = reason
    if multiplayer_socket is not None:
        multiplayer_socket.close()
    multiplayer_socket = None
    print(f"[MP] website relay not used: {reason}")
    if "notify" in globals():
        notify(f"Multiplayer: {reason}. Using the local network instead.", "warn", replaces="Multiplayer link")


def ensure_multiplayer_socket():
    global multiplayer_socket

    if multiplayer_socket is not None:
        return multiplayer_socket

    relay = multiplayer_relay_settings()
    if relay["use"] and not multiplayer_relay_problem:
        if not relay["token"]:
            multiplayer_relay_gave_up("no website token is set")
        else:
            try:
                multiplayer_socket = web_relay.WebRelaySocket(
                    relay["url"], relay["token"], relay["room"], MULTIPLAYER_ID,
                    multiplayer_relay_identity, APP_VERSION, https_context()
                )
                print(f"[MP] multiplayer through the website, room {relay['room']}, as {MULTIPLAYER_CALLSIGN}")
                return multiplayer_socket
            except ValueError as exc:
                multiplayer_relay_gave_up(str(exc))

    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.setblocking(False)
        sock.bind(("", MULTIPLAYER_PORT))
        multiplayer_socket = sock
        print(f"[MP] UDP multiplayer listening on port {MULTIPLAYER_PORT} as {MULTIPLAYER_CALLSIGN}")
    except OSError as exc:
        multiplayer_socket = None
        print(f"[MP] multiplayer socket failed: {exc}")

    return multiplayer_socket


def multiplayer_configured_server_addr():
    if not MULTIPLAYER_SERVER_HOST:
        return None
    return (MULTIPLAYER_SERVER_HOST, MULTIPLAYER_PORT)


def multiplayer_packet_targets(include_peers=False):
    targets = []
    direct_server = multiplayer_configured_server_addr()
    if direct_server and multiplayer_role == "JOIN":
        targets.append(direct_server)
    else:
        targets.append(("255.255.255.255", MULTIPLAYER_PORT))

    if include_peers and multiplayer_is_host_role():
        for peer in multiplayer_peers.values():
            addr = peer.get("addr")
            if addr:
                targets.append((addr, MULTIPLAYER_PORT))

    unique_targets = []
    seen = set()
    for target in targets:
        if target not in seen:
            seen.add(target)
            unique_targets.append(target)
    return unique_targets


MULTIPLAYER_ACTION_REPEATS = (0.4, 1.0)  # extra copies of an action, seconds after the first
multiplayer_action_resends = []  # [when, payload, description]
multiplayer_seen_actions = {}  # (sender, action id) -> when it arrived


def send_multiplayer_action_payload(sock, payload, description):
    """A player's order to the host. One lost UDP packet would lose the order, so a
    host that ignores repeats gets it three times."""
    if not (multiplayer_host_seen or {}).get("dedupe_actions"):
        return send_multiplayer_payload(sock, payload, description)
    packet = json.loads(payload.decode("utf-8"))
    packet["action_id"] = uuid.uuid4().hex[:12]
    payload = json.dumps(packet).encode("utf-8")
    now = time.time()
    multiplayer_action_resends.extend([now + delay, payload, description] for delay in MULTIPLAYER_ACTION_REPEATS)
    return send_multiplayer_payload(sock, payload, description)


def send_due_multiplayer_action_resends(sock):
    now = time.time()
    due = [item for item in multiplayer_action_resends if item[0] <= now]
    if not due:
        return
    multiplayer_action_resends[:] = [item for item in multiplayer_action_resends if item[0] > now]
    for _, payload, description in due:
        try:
            send_multiplayer_payload(sock, payload, description)
        except OSError:
            pass


def multiplayer_action_already_seen(packet, now):
    action_id = packet.get("action_id")
    if not action_id:
        return False
    key = (str(packet.get("id")), str(action_id))
    if key in multiplayer_seen_actions:
        return True
    multiplayer_seen_actions[key] = now
    if len(multiplayer_seen_actions) > 2000:
        for old_key, seen_at in list(multiplayer_seen_actions.items()):
            if now - seen_at > 60.0:
                multiplayer_seen_actions.pop(old_key, None)
    return False


def send_multiplayer_payload(sock, payload, description="packet", include_peers=False):
    sent = False
    last_error = None
    for target in multiplayer_packet_targets(include_peers=include_peers):
        try:
            sock.sendto(payload, target)
            sent = True
        except OSError as exc:
            last_error = exc
    if not sent and last_error is not None:
        print(f"[MP] {description} failed: {last_error}")
    return sent


def seed_direct_multiplayer_host():
    global multiplayer_host_seen
    if multiplayer_role != "JOIN" or not MULTIPLAYER_SERVER_HOST or multiplayer_host_seen is not None:
        return
    multiplayer_host_seen = {
        "id": "direct-server",
        "callsign": "SERVER",
        "aircraft_type": "ASW",
        "password_required": True,
        "addr": MULTIPLAYER_SERVER_HOST,
        "last_seen": time.time()
    }
    print(f"[MP] using direct host {MULTIPLAYER_SERVER_HOST}:{MULTIPLAYER_PORT}")



def multiplayer_host_packet():
    return {
        "kind": "vASW-host",
        "id": MULTIPLAYER_ID,
        "callsign": MULTIPLAYER_CALLSIGN,
        "aircraft_type": MULTIPLAYER_AIRCRAFT_TYPE,
        "role": multiplayer_role,
        "password_required": multiplayer_role == "SERVER",
        "dedupe_actions": True,  # this host ignores repeated actions, so joiners may resend them
        "timestamp": time.time()
    }


def tone_to_mp(tone):
    # Rounded: full-precision floats nearly doubled the size of the state packet.
    return {
        "freq": round(float(getattr(tone, "freq", 0.0)), 3),
        "db": round(float(getattr(tone, "db", 0.0)), 2),
        "label": str(getattr(tone, "label", "Tone")),
        "harmonics": int(getattr(tone, "harmonics", 1)),
        "harmonic_drop": round(float(getattr(tone, "harmonic_drop", 6.0)), 2)
    }


def contact_to_mp(contact):
    return {
        "track_number": int(getattr(contact, "track_number", 0) or 0),
        "name": str(getattr(contact, "name", "Contact")),
        "lat": round(float(getattr(contact, "contact_lat", 0.0)), 6),
        "lon": round(float(getattr(contact, "contact_long", 0.0)), 6),
        "speed": round(float(getattr(contact, "speed", 0.0)), 2),
        "depth": round(float(getattr(contact, "depth", 0.0)), 1),
        "bearing": round(float(getattr(contact, "bearing", 0.0)), 2),
        "detected": bool(getattr(contact, "detected", False)),
        "surfaced": bool(getattr(contact, "surfaced", False)),
        "broadcasting": bool(getattr(contact, "broadcasting", False)),
        "source": str(getattr(contact, "source", "") or ""),
        "host_civilian_owner": str(getattr(contact, "host_civilian_owner", "") or ""),
        "internal_type": str(getattr(contact, "internal_type", "Unknown")),
        "internal_class": str(getattr(contact, "internal_class", "Unknown")),
        "classification_type": str(getattr(contact, "classification_type", "Unknown")),
        "classification_class": str(getattr(contact, "classification_class", "Unknown")),
        "identity_status": str(getattr(contact, "identity_status", "P")),
        "operator_classified": bool(getattr(contact, "operator_classified", False)),
        "route": ship_route_config_from_contact(contact),
        "route_index": int(getattr(contact, "route_index", 0) or 0),
        "route_active": bool(getattr(contact, "route_active", False)),
        "route_status": str(getattr(contact, "route_status", "No route")),
        "commanded_heading": round(float(getattr(contact, "commanded_heading", getattr(contact, "bearing", 0.0)) or 0.0), 2),
        "commanded_speed": round(float(getattr(contact, "commanded_speed", getattr(contact, "speed", 0.0)) or 0.0), 2),
        "tones": [tone_to_mp(tone) for tone in getattr(contact, "tones", [])],
        "mp_source_id": str(getattr(contact, "mp_source_id", "")),
        "mp_source_track": int(getattr(contact, "mp_source_track", getattr(contact, "track_number", 0)) or 0),
        # So every player's sim shows the same model for this ship.
        "model": str(getattr(contact, "gaist_model_title", "") or ""),
        "model_library": str(getattr(contact, "model_library", "") or ""),
        "team": str(getattr(contact, "team", "") or ""),
        "country": str(getattr(contact, "country", "") or "")
    }


def contact_from_mp_item(item, preserve_track=True):
    tones = [
        Tone(
            freq=float(tone.get("freq", 0.0)),
            db=float(tone.get("db", 0.0)),
            label=str(tone.get("label", "Tone")),
            harmonics=int(tone.get("harmonics", 1)),
            harmonic_drop=float(tone.get("harmonic_drop", 6.0))
        )
        for tone in item.get("tones", [])
    ]
    contact = Contact(
        name=str(item.get("name", "Contact")),
        tones=tones,
        contact_lat=float(item.get("lat", 0.0)),
        contact_long=float(item.get("lon", 0.0)),
        speed=float(item.get("speed", 0.0)),
        depth=float(item.get("depth", 0.0)),
        bearing=float(item.get("bearing", 0.0))
    )
    if preserve_track:
        contact.track_number = int(item.get("track_number", contact.track_number))
    contact.detected = bool(item.get("detected", False))
    contact.broadcasting = bool(item.get("broadcasting", False))
    contact.source = str(item.get("source", getattr(contact, "source", "")) or "")
    contact.host_civilian_owner = str(item.get("host_civilian_owner", getattr(contact, "host_civilian_owner", "")) or "")
    contact.internal_type = str(item.get("internal_type", "Unknown"))
    contact.internal_class = str(item.get("internal_class", "Unknown"))
    contact.classification_type = str(item.get("classification_type", "Unknown"))
    contact.classification_class = str(item.get("classification_class", "Unknown"))
    contact.identity_status = str(item.get("identity_status", "P"))
    contact.operator_classified = bool(item.get("operator_classified", False))
    contact.mp_source_id = str(item.get("mp_source_id", ""))
    contact.mp_source_track = int(item.get("mp_source_track", item.get("track_number", contact.track_number)) or 0)
    route_config = item.get("route")
    if route_config is not None and configure_ship_route(contact, route_config, now=float(item.get("timestamp", time.time()) or time.time())):
        contact.route_index = int(item.get("route_index", getattr(contact, "route_index", 0)) or 0)
        contact.route_active = bool(item.get("route_active", getattr(contact, "route_active", False)))
        contact.route_status = str(item.get("route_status", getattr(contact, "route_status", "No route")))
    return contact


multiplayer_known_models = {"time": -1e9, "titles": set()}


def multiplayer_model_usable(title):
    """Does this computer know the model the host picked? Refreshed once a minute."""
    now = time.time()
    if now - multiplayer_known_models["time"] > 60.0:
        multiplayer_known_models["time"] = now
        titles = set()
        try:
            titles.update(model_titles_for_library(MODEL_LIBRARY_ALL))
        except Exception as exc:
            print(f"[MP] model list failed: {exc}")
        titles.update(title for title, _ in installed_sim_objects)
        multiplayer_known_models["titles"] = titles
    return title in multiplayer_known_models["titles"] or resolve_gaist_model_title(title) in multiplayer_known_models["titles"]


def contact_from_state_item(item, previous=None):
    """A contact from the host's state. `previous` is this player's copy of it, if any."""
    if not isinstance(item, dict):
        raise TypeError("contact is not an object")
    contact = contact_from_mp_item(item)
    contact.mp_from_server = True
    contact.surfaced = bool(item.get("surfaced", False))
    contact.team = str(item.get("team") or getattr(previous, "team", "") or "Neutral")
    contact.country = str(item.get("country") or getattr(previous, "country", "") or "Unknown")
    contact.model_library = normalize_model_library(item.get("model_library") or MODEL_LIBRARY_AUTO)
    if "commanded_heading" in item:
        contact.commanded_heading = contact.desired_bearing = float(item["commanded_heading"]) % 360.0
        contact.commanded_speed = contact.target_speed = max(0.0, float(item.get("commanded_speed", contact.speed)))
    model = str(item.get("model") or "")
    if model and multiplayer_model_usable(model):
        contact.gaist_model_title = model
    elif previous is not None:
        contact.gaist_model_title = getattr(previous, "gaist_model_title", "")
    if previous is not None:
        # Things this player set on their own copy.
        contact.bearing_lines_hidden = getattr(previous, "bearing_lines_hidden", False)
    return contact


def mp_contact_key(contact):
    """Track number and name: a track number alone can belong to two contacts."""
    return (int(getattr(contact, "track_number", 0) or 0), str(getattr(contact, "name", "Contact")))


def repoint_multiplayer_selection(new_by_key):
    """Joiners rebuild contacts from each state; keep the selection on the same contact."""
    global selected_contact, torpedo_designated_contact
    if selected_contact is not None and selected_contact not in contacts:
        replacement = new_by_key.get(mp_contact_key(selected_contact))
        if replacement is not None:
            selected_contact = replacement
    if torpedo_designated_contact is not None and torpedo_designated_contact not in contacts:
        torpedo_designated_contact = new_by_key.get(mp_contact_key(torpedo_designated_contact))


def local_contacts_for_contribution():
    return [
        contact for contact in contacts
        if hasattr(contact, "tones")
        and not is_dicass_ping_contact(contact)
        and not getattr(contact, "mp_from_server", False)
    ]


def contact_contribution_item(contact):
    """A contact for the host, with its noise before speed is counted: the host works that out."""
    item = dict(contact_to_mp(contact), mp_source_id=MULTIPLAYER_ID, mp_source_track=int(getattr(contact, "track_number", 0) or 0))
    base_dbs = getattr(contact, "base_tone_dbs", None)
    if base_dbs is not None and len(base_dbs) == len(item["tones"]):
        for tone, base_db in zip(item["tones"], base_dbs):
            tone["db"] = round(float(base_db), 2)
    return item


def multiplayer_contact_contribution_packet():
    return {
        "kind": "vASW-action",
        "id": MULTIPLAYER_ID,
        "action": "contacts",
        "password": multiplayer_contact_password,
        "callsign": MULTIPLAYER_CALLSIGN,
        "timestamp": time.time(),
        "contacts": [
            contact_contribution_item(contact)
            for contact in local_contacts_for_contribution()
        ]
    }


def apply_multiplayer_contact_contribution(packet):
    global multiplayer_last_state_broadcast
    if not multiplayer_contact_password_ok(packet.get("password", "")):
        print(f"[MP] contact contribution rejected from {packet.get('callsign', packet.get('id', 'MP'))}: bad password")
        return

    source_id = str(packet.get("id", ""))
    if not source_id:
        return
    multiplayer_recently_lost_peers.pop(source_id, None)
    updated = 0
    created = 0
    for item in packet.get("contacts", []):
        try:
            contact = contact_from_mp_item(item, preserve_track=False)
            contact.mp_source_id = source_id
            contact.mp_source_track = int(item.get("track_number", item.get("mp_source_track", 0)) or 0)
            contact.mp_contributed = True
            contact.mp_from_server = False
        except (TypeError, ValueError):
            continue
        if contact.internal_type == "Surface-Ship" and website_ship_source_active():
            continue  # only website ships while Ship Source is WEBSITE
        if contact.internal_type == "Sub-surface" and website_subs_active():
            continue

        existing = next(
            (
                candidate for candidate in contacts
                if str(getattr(candidate, "mp_source_id", "")) == source_id
                and int(getattr(candidate, "mp_source_track", -1) or -1) == contact.mp_source_track
            ),
            None
        )
        if existing is None:
            contacts.append(contact)
            created += 1
        else:
            contact.track_number = existing.track_number
            contacts[contacts.index(existing)] = contact
            updated += 1

    if created or updated:
        multiplayer_last_state_broadcast = 0.0
        print(f"[MP] accepted contact contribution from {packet.get('callsign', source_id)}: +{created}, updated {updated}")


def prune_stale_multiplayer_contributed_contacts(now=None):
    global multiplayer_last_state_broadcast
    if now is None:
        now = time.time()
    cleanup_recently_lost_multiplayer_peers(now)
    retained_source_ids = {MULTIPLAYER_ID}
    retained_source_ids.update(str(peer_id) for peer_id in multiplayer_peers.keys())
    retained_source_ids.update(str(peer_id) for peer_id in multiplayer_recently_lost_peers.keys())

    before_count = len(contacts)
    contacts[:] = [
        contact for contact in contacts
        if not getattr(contact, "mp_contributed", False) or
        not str(getattr(contact, "mp_source_id", "") or "") or
        str(getattr(contact, "mp_source_id", "") or "") in retained_source_ids
    ]
    removed = before_count - len(contacts)
    if removed:
        multiplayer_last_state_broadcast = 0.0
        print(f"[MP] removed {removed} stale contributed contacts")
    return removed

def send_multiplayer_contact_contribution():
    if multiplayer_role != "JOIN" or multiplayer_host_seen is None or not multiplayer_contact_password_ok():
        return False
    if not local_contacts_for_contribution():
        return False
    sock = ensure_multiplayer_socket()
    if sock is None:
        return False
    try:
        send_multiplayer_payload(sock, json.dumps(multiplayer_contact_contribution_packet()).encode("utf-8"), "contact contribution")
        return True
    except OSError as exc:
        print(f"[MP] contact contribution failed: {exc}")
        return False

def buoy_to_mp(buoy, kind):
    data = {
        "kind": kind,
        "x": float(getattr(buoy, "x", 0.0)),
        "y": float(getattr(buoy, "y", 0.0)),
        "depth": float(getattr(buoy, "depth", 0.0) or 0.0),
        "channel": int(getattr(buoy, "channel", 0) or 0),
        "range_circle": bool(getattr(buoy, "range_circle", True)),
        "bearing_lines_visible": bool(getattr(buoy, "bearing_lines_visible", True))
    }
    if kind == "DICASS":
        data.update({
            "start_khz": float(getattr(buoy, "start_khz", 2.0)),
            "end_khz": float(getattr(buoy, "end_khz", 3.0)),
            "sweep_time": float(getattr(buoy, "sweep_time", 7.0)),
            "source_db": float(getattr(buoy, "source_db", 200.0))
        })
        if isinstance(buoy, DippingSonar):
            data.update({"sonar": "2069", "owner": buoy.owner, "winch": buoy.winch, "sonar_name": buoy.sonar_name, "mode": buoy.mode})
    return data


def torpedo_to_mp(torpedo):
    return {
        "x": float(getattr(torpedo, "pos", pygame.Vector2()).x),
        "y": float(getattr(torpedo, "pos", pygame.Vector2()).y),
        "target_frequency": float(getattr(torpedo, "target_frequency", 0.0)),
        "heading": float(getattr(torpedo, "heading", 0.0)),
        "display_heading": float(getattr(torpedo, "display_heading", 0.0)),
        "seeker_mode": str(getattr(torpedo, "seeker_mode", "PASSIVE")),
        "finished": bool(getattr(torpedo, "finished", False)),
        "detonated": bool(getattr(torpedo, "detonated", False)),
        "age": max(0.0, time.time() - float(getattr(torpedo, "launch_time", time.time())))
    }


def search_reference_to_mp(reference):
    return {
        "label": str(reference.get("label", "REF")),
        "anchor": [float(reference["anchor"].x), float(reference["anchor"].y)] if reference.get("anchor") is not None else None,
        "waypoints": [[float(point.x), float(point.y)] for point in reference.get("waypoints", [])]
    }


MULTIPLAYER_STATE_MAX_BYTES = 60000  # UDP can't carry more than 65507; old versions need one packet
MULTIPLAYER_STATE_PART_BYTES = 16000
multiplayer_state_seq = 0


def multiplayer_state_payloads():
    """The state as one packet, or split into parts when it's too big for one."""
    global multiplayer_state_seq
    packet = multiplayer_state_packet()
    whole = json.dumps(packet).encode("utf-8")
    if len(whole) <= MULTIPLAYER_STATE_MAX_BYTES:
        return [whole]
    items = packet["contacts"]
    chunks, chunk, size = [], [], 0
    for item in items:
        item_size = len(json.dumps(item)) + 2
        if chunk and size + item_size > MULTIPLAYER_STATE_PART_BYTES:
            chunks.append(chunk)
            chunk, size = [], 0
        chunk.append(item)
        size += item_size
    chunks.append(chunk)
    multiplayer_state_seq += 1
    packet["contacts"] = chunks[0]
    packet["contact_tracks"] = [item["track_number"] for item in items]
    packet["state_seq"] = multiplayer_state_seq
    payloads = [json.dumps(packet).encode("utf-8")]
    for index, chunk in enumerate(chunks[1:], 1):
        payloads.append(json.dumps({
            "kind": "vASW-state-part", "id": MULTIPLAYER_ID, "state_seq": multiplayer_state_seq,
            "part": index, "parts": len(chunks), "contacts": chunk, "timestamp": time.time()
        }).encode("utf-8"))
    return payloads


def multiplayer_players_for_state():
    now = time.time()
    return [
        {key: peer.get(key) for key in ("id", "callsign", "aircraft_type", "player_type", "team", "lat", "lon", "hdg", "alt", "depth", "speed")}
        | {"age": round(max(0.0, now - float(peer.get("last_seen", now))), 1)}
        for peer in multiplayer_peers.values()
    ]


def apply_multiplayer_state_players(packet):
    """Other players the host can see. Over a server address that's the only way to see them."""
    players = packet.get("players")
    if not isinstance(players, list):
        return
    now = time.time()
    for item in players:
        try:
            peer_id = str(item["id"])
            if peer_id == MULTIPLAYER_ID:
                continue
            existing = multiplayer_peers.get(peer_id)
            if existing is not None and not existing.get("via_host") and now - existing.get("last_seen", 0) < 2.0:
                continue  # we hear this player directly, which is fresher
            peer = {
                "id": peer_id,
                "callsign": str(item.get("callsign", "MP"))[:16],
                "aircraft_type": str(item.get("aircraft_type", "ASW"))[:8],
                "player_type": str(item.get("player_type", "Aircraft"))[:12],
                "team": str(item.get("team", "BLUFOR"))[:12],
                "lat": float(item["lat"]), "lon": float(item["lon"]),
                "hdg": float(item.get("hdg", 0) or 0), "alt": float(item.get("alt", 0) or 0),
                "depth": float(item.get("depth", 0) or 0), "speed": float(item.get("speed", 0) or 0),
                "addr": "", "via_host": True,
                "last_seen": now - min(5.0, max(0.0, float(item.get("age", 0) or 0))),
            }
        except (KeyError, TypeError, ValueError, AttributeError):
            continue
        if not (math.isfinite(peer["lat"]) and math.isfinite(peer["lon"]) and -90 <= peer["lat"] <= 90 and -180 <= peer["lon"] <= 180
                and all(math.isfinite(peer[key]) for key in ("hdg", "alt", "depth", "speed"))):
            continue
        if peer_id not in multiplayer_peers:
            print(f"[MP] saw {peer['player_type'].lower()} {peer['callsign']} through the host")
        multiplayer_recently_lost_peers.pop(peer_id, None)
        multiplayer_peers[peer_id] = peer


def multiplayer_state_packet():
    update_multiplayer_channel_assignments()
    return {
        "kind": "vASW-state",
        "id": MULTIPLAYER_ID,
        "callsign": MULTIPLAYER_CALLSIGN,
        "timestamp": time.time(),
        "channel_assignments": multiplayer_channel_assignments,
        "contacts": [
            contact_to_mp(contact) for contact in contacts
            if hasattr(contact, "tones") and not is_dicass_ping_contact(contact)
        ],
        "sonobuoys": [buoy_to_mp(buoy, "DIFAR") for buoy in sono_array],
        "usv_hits": [hit for hit in usv_hits if time.time() - hit["time"] < 30.0],
        "players": multiplayer_players_for_state(),
        "active_sonobuoys": [buoy_to_mp(buoy, "DICASS") for buoy in active_sono_array],
        "torpedoes": [torpedo_to_mp(torpedo) for torpedo in torp_array],
        "search_references": [
            search_reference_to_mp(reference) for reference in search_pattern_saved_references if not reference.get("shared")
        ],
        "possubs": possubs_for_state(),
        # Only the newest, to keep the network packet small.
        "hf": hf_shared_transmissions(),
        "hf_orders": [[item["id"], item["status"]] for item in hf_order_queue[-30:]],
        "vlf": [[item["id"], item["status"]] for item in vlf_queue[-30:]]
    }


def deployed_sonobuoy_channels():
    channels = set()
    for buoy in list(sono_array) + list(active_sono_array):
        if is_numeric_channel(getattr(buoy, "channel", None)):
            channels.add(int(buoy.channel))
    for label in xbt_profiles.keys():
        match = re.fullmatch(r"CH\s+(\d+)", str(label).strip(), re.IGNORECASE)
        if match:
            channels.add(int(match.group(1)))
    return channels


def update_channel_range_label():
    start_ch, end_ch = player_channel_range
    channel_range_label.set_text(f"Range: {start_ch}-{end_ch}")


def update_launch_channel_pool():
    global channel_array, channel_names, displayed_channel

    start_ch, end_ch = player_channel_range
    used_channels = deployed_sonobuoy_channels()
    available = [
        channel for channel in range(start_ch, end_ch + 1)
        if channel not in used_channels
    ]
    channel_array = [Channel(channel) for channel in available]
    channel_names = [str(channel) for channel in available]

    if displayed_channel not in available:
        displayed_channel = available[0] if available else 0

    current_channel_label.set_text(f"Channel: {displayed_channel}")
    update_channel_range_label()


def channel_range_for_player(player_id):
    assignment = multiplayer_channel_assignments.get(str(player_id))
    if not assignment:
        return (1, 99)
    try:
        return int(assignment["start"]), int(assignment["end"])
    except (KeyError, TypeError, ValueError):
        return (1, 99)


def first_available_channel_in_range(channel_range):
    start_ch, end_ch = channel_range
    used_channels = deployed_sonobuoy_channels()
    for channel in range(start_ch, end_ch + 1):
        if channel not in used_channels:
            return channel
    return None


def update_multiplayer_channel_assignments():
    global multiplayer_channel_assignments, player_channel_range

    if multiplayer_role == "OFF":
        multiplayer_channel_assignments = {
            MULTIPLAYER_ID: {
                "callsign": MULTIPLAYER_CALLSIGN,
                "start": 1,
                "end": 99
            }
        }
        player_channel_range = (1, 99)
        update_launch_channel_pool()
        return

    if multiplayer_is_host_role():
        participants = [{
            "id": MULTIPLAYER_ID,
            "callsign": MULTIPLAYER_CALLSIGN
        }]
        for peer in multiplayer_peers.values():
            participants.append({
                "id": str(peer.get("id")),
                "callsign": str(peer.get("callsign", "MP"))
            })
        participants.sort(key=lambda item: (item["callsign"].upper(), item["id"]))

        count = max(1, len(participants))
        base = 99 // count
        remainder = 99 % count
        assignments = {}
        next_channel = 1
        for index, participant in enumerate(participants):
            span = base + (1 if index < remainder else 0)
            start_ch = next_channel
            end_ch = min(99, next_channel + span - 1)
            assignments[participant["id"]] = {
                "callsign": participant["callsign"],
                "start": start_ch,
                "end": end_ch
            }
            next_channel = end_ch + 1

        if assignments != multiplayer_channel_assignments:
            multiplayer_channel_assignments = assignments
        player_channel_range = channel_range_for_player(MULTIPLAYER_ID)
        update_launch_channel_pool()
        return

    if multiplayer_role == "JOIN":
        player_channel_range = channel_range_for_player(MULTIPLAYER_ID)
        update_launch_channel_pool()


def ensure_sono_channel_option(channel):
    channel_text = str(channel)
    if "None" not in sono_channel_array:
        sono_channel_array.insert(0, "None")
    if channel_text not in sono_channel_array:
        sono_channel_array.append(channel_text)
    sono_channel_array.sort(key=lambda value: -1 if value == "None" else int(value) if str(value).isdigit() else 9999)


def reserve_sono_channel(channel):
    global channel_array, channel_names, displayed_channel
    try:
        channel_number = int(channel)
    except (TypeError, ValueError):
        return
    channel_array = [ch for ch in channel_array if ch.channel_number != channel_number]
    channel_names = [f"{ch.channel_number}" for ch in channel_array]
    if displayed_channel == channel_number:
        displayed_channel = channel_array[0].channel_number if channel_array else 0
    current_channel_label.set_text(f"Channel: {displayed_channel}")
    update_channel_range_label()


def advance_displayed_channel_after_launch(channel):
    global channel_array, channel_names, displayed_channel
    reserve_sono_channel(channel)
    if channel_array:
        displayed_channel = channel_array[0].channel_number
    else:
        displayed_channel = 0
    current_channel_label.set_text(f"Channel: {displayed_channel}")


def apply_multiplayer_launch_action(action):
    global xbt_counter, latest_xbt_profile, xbt_exists, xbt_panel_selected_label, multiplayer_last_state_broadcast

    try:
        selection = str(action.get("selection", ""))
        launch_depth = float(action.get("depth", depth))
        channel = int(action.get("channel", displayed_channel or 0))
        launch_lat = float(action.get("lat"))
        launch_lon = float(action.get("lon"))
    except (TypeError, ValueError):
        return

    if multiplayer_is_host_role() and selection in ("SSQ-53D(DIFAR)", "SSQ-62(DICASS)", "SSQ-36B(XBT)"):
        update_multiplayer_channel_assignments()
        requester_range = channel_range_for_player(str(action.get("id", "")))
        used_channels = deployed_sonobuoy_channels()
        if (
            channel < requester_range[0] or
            channel > requester_range[1] or
            channel in used_channels
        ):
            replacement = first_available_channel_in_range(requester_range)
            if replacement is None:
                print(f"[MP] launch rejected: no channels free in {requester_range[0]}-{requester_range[1]}")
                return
            print(f"[MP] remapped requested CH {channel} to CH {replacement} for assigned range {requester_range[0]}-{requester_range[1]}")
            channel = replacement

    world_pos = latlong_to_pix(launch_lat, launch_lon)
    spawn_splash(world_pos)
    spawn_msfs_splash(launch_lat, launch_lon)

    if selection == "SSQ-53D(DIFAR)":
        buoy = Sonobuoy(world_pos, launch_depth, sonoD_surface, len(sono_array), channel)
        buoy.depth = launch_depth
        sono_array.append(buoy)
        spectro_array.append(SpectrogramUI(buoy))
        ensure_sono_channel_option(channel)
        reserve_sono_channel(channel)
    elif selection == "SSQ-62(DICASS)":
        buoy = Active_Sonobuoy(world_pos, launch_depth, sonoS_surface, len(active_sono_array), channel, 2, 3, 7, 200)
        active_sono_array.append(buoy)
        ensure_sono_channel_option(channel)
        reserve_sono_channel(channel)
    elif selection == "STINGRAY(TORPEDO)":
        torp_array.append(Torpedo(
            world_pos,
            float(action.get("target_frequency", selected_torpedo_frequency)),
            float(action.get("hdg", hdg or 0)),
            torpedo_surface,
            str(action.get("seeker_mode", selected_torpedo_mode))
        ))
    elif selection == "SSQ-36B(XBT)":
        xbt_counter += 1
        xbt_label = f"CH {channel}"
        xbt_pos = pygame.Vector2(world_pos)
        xbt_profile = XBT(launch_lat, launch_lon, seabed_depth, position=xbt_pos, label=xbt_label)
        xbt_profile.update()
        latest_xbt_profile = xbt_profile
        xbt_profiles[xbt_label] = xbt_profile
        xbt_array.append(xbt_pos)
        xbt_exists = True
        xbt_panel_selected_label = xbt_label
        update_xbt_panel_selector()
        reserve_sono_channel(channel)

    for slot in spectrogram_slot_array:
        slot.update_ui()
    multiplayer_last_state_broadcast = 0.0
    print(f"[MP] applied launch request: {selection} CH {channel} at {launch_lat:.5f}, {launch_lon:.5f}")


def current_player_lat_lon_for_mp():
    if player_pos_known:
        return float(player_pos.x), float(player_pos.y)
    if lat is not None and long is not None:
        return float(lat), float(long)
    return None


def contact_by_track_number(track_number):
    try:
        track_number = int(track_number)
    except (TypeError, ValueError):
        return None
    for contact in contacts:
        if int(getattr(contact, "track_number", -1) or -1) == track_number:
            return contact
    return None


def apply_contact_command_to_contact(contact, command, payload):
    global multiplayer_last_state_broadcast
    if contact is None:
        return False
    command = str(command or "")
    if contact_is_datalink(contact) and command in (
        "ship_stop", "ship_heading", "ship_speed", "ship_resume_route", "ship_route_speed", "ship_route", "delete"
    ):
        return False  # only the website steers or removes its ships

    if command == "classify":
        contact.operator_classified = True
        if "classification_type" in payload:
            contact.classification_type = str(payload.get("classification_type", "Unknown"))
        if "classification_class" in payload:
            contact.classification_class = str(payload.get("classification_class", "Unknown"))
    elif command == "identity":
        contact.operator_classified = True
        contact.identity_status = str(payload.get("identity_status", getattr(contact, "identity_status", "P")))
    elif command == "country":
        contact.operator_classified = True
        contact.country = str(payload.get("country", getattr(contact, "country", "Unknown")))
    elif command == "lines":
        contact.bearing_lines_hidden = bool(payload.get("bearing_lines_hidden", getattr(contact, "bearing_lines_hidden", False)))
    elif command == "ship_stop":
        request_ship_stop(contact)
    elif command == "ship_heading":
        request_ship_heading(contact, float(payload.get("heading", getattr(contact, "bearing", 0.0)) or 0.0))
    elif command == "ship_speed":
        request_ship_speed(contact, payload.get("speed", getattr(contact, "speed", 0.0)))
    elif command == "ship_resume_route":
        resume_ship_route(contact)
    elif command == "ship_route_speed":
        set_ship_route_speed(contact, payload.get("speed", getattr(contact, "route_speed_kts", getattr(contact, "speed", 0.0))))
    elif command == "ship_route":
        assign_ship_route_from_text(contact, str(payload.get("route_text", "")))
    elif command == "delete":
        return delete_contact(contact)
    elif command == "deck_lock":
        if selected_contact is contact:
            toggle_ship_deck_lock(contact)
        else:
            ensure_ship_command_state(contact)
            contact.manual_deck_lock_active = not bool(getattr(contact, "manual_deck_lock_active", False))
    else:
        return False

    multiplayer_last_state_broadcast = 0.0
    return True


def send_multiplayer_contact_command(command, contact=None, **payload):
    contact = contact or selected_contact
    if multiplayer_role != "JOIN" or multiplayer_host_seen is None or contact is None:
        return False
    sock = ensure_multiplayer_socket()
    if sock is None:
        return False
    packet = {
        "kind": "vASW-action",
        "id": MULTIPLAYER_ID,
        "action": "contact_command",
        "track_number": int(getattr(contact, "track_number", 0) or 0),
        "command": command,
        "payload": payload,
        "timestamp": time.time()
    }
    if multiplayer_contact_password:
        packet["password"] = multiplayer_contact_password
    try:
        send_multiplayer_action_payload(sock, json.dumps(packet).encode("utf-8"), "contact command")
        return True
    except OSError as exc:
        print(f"[MP] contact command failed: {exc}")
        return False


def apply_multiplayer_contact_command(packet):
    command = str(packet.get("command") or "")
    if command in PROTECTED_CONTACT_COMMANDS and not multiplayer_contact_password_ok(packet.get("password", "")):
        print(f"[MP] rejected protected contact command {command}: bad password")
        return
    contact = contact_by_track_number(packet.get("track_number"))
    payload = packet.get("payload", {})
    if not isinstance(payload, dict):
        payload = {}
    if apply_contact_command_to_contact(contact, command, payload):
        print(f"[MP] applied contact command {packet.get('command')} for track {packet.get('track_number')}")

def send_multiplayer_launch_request():
    if multiplayer_role != "JOIN" or multiplayer_host_seen is None or not multiplayer_can_join_server():
        return False
    launch_latlon = current_player_lat_lon_for_mp()
    if launch_latlon is None:
        return False
    launch_lat, launch_lon = launch_latlon
    sock = ensure_multiplayer_socket()
    if sock is None:
        return False
    action = {
        "kind": "vASW-action",
        "id": MULTIPLAYER_ID,
        "action": "launch",
        "selection": sono_selection,
        "depth": float(depth),
        "channel": int(displayed_channel or 0),
        "lat": launch_lat,
        "lon": launch_lon,
        "hdg": float(hdg or 0),
        "seeker_mode": selected_torpedo_mode,
        "target_frequency": float(selected_torpedo_frequency),
        "password": multiplayer_contact_password,
        "timestamp": time.time()
    }
    try:
        send_multiplayer_action_payload(sock, json.dumps(action).encode("utf-8"), "launch request")
        print(f"[MP] requested host launch: {sono_selection}")
        return True
    except OSError as exc:
        print(f"[MP] launch request failed: {exc}")
        return False


def apply_multiplayer_state(packet):
    global contacts, sono_array, active_sono_array, torp_array, sono_channel_array, spectro_array
    global multiplayer_channel_assignments, player_channel_range

    old_channel_array = list(sono_channel_array)
    show_remote_usv_hits(packet)
    apply_multiplayer_state_players(packet)
    assignments = packet.get("channel_assignments", {})
    if isinstance(assignments, dict):
        cleaned_assignments = {}
        for player_id, assignment in assignments.items():
            try:
                cleaned_assignments[str(player_id)] = {
                    "callsign": str(assignment.get("callsign", "MP")),
                    "start": int(assignment.get("start", 1)),
                    "end": int(assignment.get("end", 99))
                }
            except (AttributeError, TypeError, ValueError):
                continue
        if cleaned_assignments:
            multiplayer_channel_assignments = cleaned_assignments
            player_channel_range = channel_range_for_player(MULTIPLAYER_ID)
    existing_sonos = {
        int(sono.channel): sono for sono in sono_array
        if is_numeric_channel(getattr(sono, "channel", None))
    }
    existing_spectros = {
        int(spectro.sono.channel): spectro for spectro in spectro_array
        if is_numeric_channel(getattr(spectro.sono, "channel", None))
    }
    existing_active_sonos = {
        int(active_sono.channel): active_sono for active_sono in active_sono_array
        if is_numeric_channel(getattr(active_sono, "channel", None))
    }
    old_by_key = {mp_contact_key(contact): contact for contact in contacts}
    rebuilt_contacts = []
    for item in packet.get("contacts", []) if isinstance(packet.get("contacts"), list) else []:
        try:
            previous = old_by_key.get((int(item.get("track_number", 0) or 0), str(item.get("name", "Contact")))) if isinstance(item, dict) else None
            rebuilt_contacts.append(contact_from_state_item(item, previous))
        except (AttributeError, TypeError, ValueError):
            continue
    # A big state comes in parts: the main packet lists every track, and the
    # contacts that didn't fit follow in "vASW-state-part" packets.
    global multiplayer_state_tracks
    tracks = packet.get("contact_tracks")
    if isinstance(tracks, list):
        order = {}
        for index, track in enumerate(tracks):
            try:
                order.setdefault(int(track), index)
            except (TypeError, ValueError):
                continue
        multiplayer_state_tracks = order
        have = {mp_contact_key(contact) for contact in rebuilt_contacts}
        rebuilt_contacts += [contact for key, contact in old_by_key.items() if key[0] in order and key not in have]
        rebuilt_contacts.sort(key=lambda contact: order.get(int(getattr(contact, "track_number", 0) or 0), 1 << 30))
    else:
        multiplayer_state_tracks = None
    contacts = rebuilt_contacts
    repoint_multiplayer_selection({mp_contact_key(contact): contact for contact in contacts})
    for key, status_list in (("hf_orders", hf_order_status), ("vlf", vlf_status)):
        order_states = packet.get(key, [])
        for pair in order_states if isinstance(order_states, list) else []:
            if isinstance(pair, list) and len(pair) == 2:
                for item in status_list:
                    if item["id"] == pair[0]:
                        item["status"] = str(pair[1])
    hf_items = packet.get("hf", [])
    for item in hf_items if isinstance(hf_items, list) else []:
        if isinstance(item, dict):
            hf_receive(item, item.get("age"))

    sono_array = []
    spectro_array = []
    active_sono_array = []
    synced_channels = set()
    for index, item in enumerate(packet.get("sonobuoys", [])):
        try:
            channel = int(item.get("channel", 0))
            if channel in existing_sonos:
                buoy = existing_sonos[channel]
                buoy.x = float(item.get("x", 0.0))
                buoy.y = float(item.get("y", 0.0))
                buoy.rect.x = buoy.x
                buoy.rect.y = buoy.y
            else:
                buoy = Sonobuoy(
                    (float(item.get("x", 0.0)), float(item.get("y", 0.0))),
                    float(item.get("depth", 0.0)),
                    sonoD_surface,
                    index,
                    channel
                )
            buoy.depth = float(item.get("depth", 0.0))
            buoy.range_circle = bool(item.get("range_circle", False))
            buoy.bearing_lines_visible = bool(item.get("bearing_lines_visible", True))
            sono_array.append(buoy)
            if channel in existing_spectros:
                existing_spectros[channel].sono = buoy
                spectro_array.append(existing_spectros[channel])
            else:
                spectro_array.append(SpectrogramUI(buoy))
            synced_channels.add(str(channel))
        except (TypeError, ValueError):
            continue

    for index, item in enumerate(packet.get("active_sonobuoys", [])):
        try:
            channel = int(item.get("channel", 0))
            is_dipper = item.get("sonar") == "2069"
            if is_dipper and item.get("owner") == MULTIPLAYER_ID:
                # This player's own: it is moved here, and the host only picks its channel.
                if own_dipper is not None:
                    if own_dipper.channel != channel:
                        own_dipper.set_channel(channel)
                continue
            if isinstance(existing_active_sonos.get(channel), DippingSonar) != is_dipper:
                existing_active_sonos.pop(channel, None)  # the channel was used again for something else
            if is_dipper:
                buoy = existing_active_sonos.get(channel) or DippingSonar((0, 0), sonoS_surface, index, channel)
                buoy.owner = str(item.get("owner", ""))
                buoy.winch = str(item.get("winch", ""))
                buoy.mode = "PASSIVE" if item.get("mode") == "PASSIVE" else "ACTIVE"
                buoy.sonar_name = item.get("sonar_name") if item.get("sonar_name") in DIPPER_NAMES else DIPPER_NAMES[0]
                buoy.x = buoy.rect.x = float(item.get("x", 0.0))
                buoy.y = buoy.rect.y = float(item.get("y", 0.0))
            elif channel in existing_active_sonos:
                buoy = existing_active_sonos[channel]
                buoy.x = float(item.get("x", 0.0))
                buoy.y = float(item.get("y", 0.0))
                buoy.rect.x = buoy.x
                buoy.rect.y = buoy.y
                buoy.start_khz = float(item.get("start_khz", buoy.start_khz))
                buoy.end_khz = float(item.get("end_khz", buoy.end_khz))
                buoy.sweep_time = float(item.get("sweep_time", buoy.sweep_time))
                buoy.source_db = float(item.get("source_db", buoy.source_db))
                buoy.bandwidth = buoy.end_khz - buoy.start_khz
            else:
                buoy = Active_Sonobuoy(
                    (float(item.get("x", 0.0)), float(item.get("y", 0.0))),
                    float(item.get("depth", 0.0)),
                    sonoS_surface,
                    index,
                    channel,
                    float(item.get("start_khz", 2.0)),
                    float(item.get("end_khz", 3.0)),
                    float(item.get("sweep_time", 7.0)),
                    float(item.get("source_db", 200.0))
                )
            buoy.depth = float(item.get("depth", 0.0))
            active_sono_array.append(buoy)
            synced_channels.add(str(channel))
        except (TypeError, ValueError):
            continue

    if own_dipper is not None:
        active_sono_array.append(own_dipper)
        synced_channels.add(str(own_dipper.channel))

    torp_array = []
    for item in packet.get("torpedoes", []):
        try:
            torpedo = Torpedo(
                (float(item.get("x", 0.0)), float(item.get("y", 0.0))),
                float(item.get("target_frequency", 0.0)),
                float(item.get("heading", 0.0)),
                torpedo_surface,
                str(item.get("seeker_mode", "PASSIVE"))
            )
            torpedo.heading = float(item.get("heading", torpedo.heading))
            torpedo.display_heading = float(item.get("display_heading", torpedo.heading))
            torpedo.finished = bool(item.get("finished", False))
            torpedo.detonated = bool(item.get("detonated", False))
            torpedo.launch_time = time.time() - float(item.get("age", 0.0))
            torp_array.append(torpedo)
        except (TypeError, ValueError):
            continue

    receive_possubs(packet.get("possubs"))
    old_progress = {ref["label"]: ref.get("progress") for ref in search_pattern_saved_references if ref.get("shared")}
    search_pattern_saved_references[:] = [ref for ref in search_pattern_saved_references if not ref.get("shared")]
    for item in packet.get("search_references", []):
        try:
            anchor = item.get("anchor")
            label = str(item.get("label", "REF"))
            search_pattern_saved_references.append({
                "label": label, "shared": True, "progress": old_progress.get(label) or {"next": 0},
                "anchor": pygame.Vector2(anchor[0], anchor[1]) if anchor else None,
                "waypoints": [pygame.Vector2(point[0], point[1]) for point in item.get("waypoints", [])]
            })
        except (TypeError, ValueError, IndexError):
            continue

    new_channel_array = ["None"] + sorted(synced_channels, key=lambda value: int(value) if value.isdigit() else -1)
    if new_channel_array != old_channel_array:
        sono_channel_array = new_channel_array
        for slot in spectrogram_slot_array:
            slot.update_ui()
    else:
        sono_channel_array = new_channel_array
    update_multiplayer_channel_assignments()


multiplayer_state_tracks = None  # track -> order, from the host's last state; None when it isn't split


def apply_multiplayer_state_part(packet):
    """Contacts that didn't fit in the main state packet."""
    global contacts
    if multiplayer_state_tracks is None:
        return
    items = packet.get("contacts")
    if not isinstance(items, list):
        return
    by_key = {mp_contact_key(contact): contact for contact in contacts}
    for item in items:
        try:
            key = (int(item.get("track_number", 0) or 0), str(item.get("name", "Contact")))
            if key[0] not in multiplayer_state_tracks:
                continue
            by_key[key] = contact_from_state_item(item, by_key.get(key))
        except (AttributeError, TypeError, ValueError):
            continue
    contacts = sorted(by_key.values(), key=lambda contact: multiplayer_state_tracks.get(int(getattr(contact, "track_number", 0) or 0), 1 << 30))
    repoint_multiplayer_selection(by_key)


def multiplayer_altitude_label(altitude_ft):
    try:
        altitude_ft = float(altitude_ft)
    except (TypeError, ValueError):
        return "0FT"
    if abs(altitude_ft) >= 1000:
        return f"{altitude_ft / 1000:.1f}KFT"
    return f"{altitude_ft:.0f}FT"


def multiplayer_team_colour(team):
    team = str(team or "").upper()
    if team == "REDFOR":
        return (255, 90, 90)
    if team == "NEUTRAL":
        return (240, 230, 120)
    return (90, 170, 255)


def multiplayer_aircraft_tag(peer):
    callsign = str(peer.get("callsign", "MP")).strip() or "MP"
    player_type = str(peer.get("player_type", "Aircraft"))
    aircraft_type = str(peer.get("aircraft_type", "")).strip()
    parts = [callsign]
    if player_type == "Aircraft":
        if aircraft_type and aircraft_type.lower() not in callsign.lower():
            parts.append(aircraft_type)
        parts.append(multiplayer_altitude_label(peer.get("alt", 0)))
    else:
        parts.append(player_type.upper())
        parts.append(str(peer.get("team", "BLUFOR")).upper())
        parts.append(f"{float(peer.get('speed', 0) or 0):.0f}KT")
        if player_type == "Submarine":
            parts.append(f"D{float(peer.get('depth', 0) or 0):.0f}")
    return " ".join(parts)


def close_multiplayer_socket():
    global multiplayer_socket
    if multiplayer_socket is not None:
        try:
            multiplayer_socket.close()
        except OSError:
            pass
    multiplayer_socket = None


def multiplayer_packet():
    return {
        "kind": "vASW-peer",
        "id": MULTIPLAYER_ID,
        "role": multiplayer_role,
        "callsign": MULTIPLAYER_CALLSIGN,
        "aircraft_type": MULTIPLAYER_AIRCRAFT_TYPE,
        "player_type": MULTIPLAYER_PLAYER_TYPE,
        "team": MULTIPLAYER_TEAM,
        "lat": float(player_pos.x),
        "lon": float(player_pos.y),
        "hdg": float(hdg or 0),
        "alt": float(alt or 0),
        "depth": float(ownship_current_depth if player_is_submarine() else 0.0),
        "speed": float(ownship_current_speed if player_is_ship_or_sub() else aircraft_groundspeed_kt),
        "password": multiplayer_contact_password,
        "timestamp": time.time()
    }


def update_multiplayer():
    global multiplayer_last_broadcast, multiplayer_last_host_broadcast, multiplayer_last_state_broadcast, multiplayer_host_seen, multiplayer_last_contact_contribution

    if not multiplayer_enabled:
        return

    sock = ensure_multiplayer_socket()
    if sock is None:
        return
    if isinstance(sock, web_relay.WebRelaySocket):
        if sock.failed:
            multiplayer_relay_gave_up(sock.failed)
            sock = ensure_multiplayer_socket()
            if sock is None:
                return
        elif sock.host_taken and multiplayer_role == "HOST":
            other = sock.host_taken
            sock.host_taken = None
            notify(f"{other} already hosts room {sock.room}. You've joined their game.", "warn", replaces="Multiplayer link")
            set_multiplayer_role("JOIN")
            return

    now = time.time()
    send_due_multiplayer_action_resends(sock)
    seed_direct_multiplayer_host()
    if multiplayer_is_host_role() and now - multiplayer_last_host_broadcast >= MULTIPLAYER_BROADCAST_INTERVAL:
        multiplayer_last_host_broadcast = now
        try:
            payload = json.dumps(multiplayer_host_packet()).encode("utf-8")
            send_multiplayer_payload(sock, payload, "multiplayer packet", include_peers=True)
        except OSError as exc:
            print(f"[MP] host beacon failed: {exc}")

    can_send_aircraft = player_pos_known
    if multiplayer_role == "JOIN" and (multiplayer_host_seen is None or not multiplayer_can_join_server()):
        can_send_aircraft = False

    if can_send_aircraft and now - multiplayer_last_broadcast >= MULTIPLAYER_BROADCAST_INTERVAL:
        multiplayer_last_broadcast = now
        try:
            payload = json.dumps(multiplayer_packet()).encode("utf-8")
            send_multiplayer_payload(sock, payload, "multiplayer packet", include_peers=True)
        except OSError as exc:
            print(f"[MP] broadcast failed: {exc}")

    if multiplayer_role == "JOIN" and multiplayer_can_join_server() and now - multiplayer_last_contact_contribution >= MULTIPLAYER_CONTACT_CONTRIBUTION_INTERVAL:
        multiplayer_last_contact_contribution = now
        send_multiplayer_contact_contribution()

    if multiplayer_is_host_role() and now - multiplayer_last_state_broadcast >= MULTIPLAYER_STATE_BROADCAST_INTERVAL:
        multiplayer_last_state_broadcast = now
        try:
            for payload in multiplayer_state_payloads():
                send_multiplayer_payload(sock, payload, "multiplayer packet", include_peers=True)
        except OSError as exc:
            print(f"[MP] state sync failed: {exc}")

    while True:
        try:
            data, addr = sock.recvfrom(65535)
        except BlockingIOError:
            break
        except OSError as exc:
            print(f"[MP] receive failed: {exc}")
            break

        try:
            packet = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            continue
        if not isinstance(packet, dict) or packet.get("id") == MULTIPLAYER_ID:
            continue
        try:
            handle_multiplayer_packet(packet, addr, now)
        except Exception as exc:
            # A bad packet (or one from a different version) must not stop the game.
            if multiplayer_bad_packets.get(str(packet.get("kind")), 0) < 3:
                print(f"[MP] ignored a bad {packet.get('kind')} packet from {addr[0]}: {exc!r}")
            multiplayer_bad_packets[str(packet.get("kind"))] = multiplayer_bad_packets.get(str(packet.get("kind")), 0) + 1

    finish_multiplayer_update(now)


multiplayer_bad_packets = {}
multiplayer_rival_hosts = set()


def handle_multiplayer_packet(packet, addr, now):
    global multiplayer_host_seen, multiplayer_last_state_broadcast
    if packet.get("kind") == "vASW-action":
        if multiplayer_action_already_seen(packet, now):
            return
        if multiplayer_is_host_role() and packet.get("action") == "launch":
            apply_multiplayer_launch_action(packet)
        elif multiplayer_is_host_role() and packet.get("action") == "dip":
            apply_multiplayer_dip(packet)
        elif multiplayer_is_host_role() and packet.get("action") == "contacts":
            apply_multiplayer_contact_contribution(packet)
        elif multiplayer_is_host_role() and packet.get("action") == "hf_order":
            apply_multiplayer_hf_order(packet)
        elif multiplayer_is_host_role() and packet.get("action") == "vlf":
            apply_multiplayer_vlf(packet)
        elif multiplayer_is_host_role() and packet.get("action") == "contact_command":
            apply_multiplayer_contact_command(packet)
        return

    if packet.get("kind") == "vASW-host" or packet.get("role") == "HOST":
        host = {
            "id": str(packet.get("id")),
            "callsign": str(packet.get("callsign", "HOST")),
            "aircraft_type": str(packet.get("aircraft_type", "ASW")),
            "password_required": bool(packet.get("password_required", packet.get("role") == "SERVER")),
            # The host's own position packets don't say it; keep what its beacon said.
            "dedupe_actions": bool(packet.get("dedupe_actions") or (
                multiplayer_host_seen is not None and multiplayer_host_seen.get("id") == str(packet.get("id"))
                and multiplayer_host_seen.get("dedupe_actions")
            )),
            "addr": addr[0],
            "last_seen": now
        }
        first_host_seen = multiplayer_host_seen is None or multiplayer_host_seen.get("id") != host["id"]
        rival = False
        if multiplayer_is_host_role():
            # Two hosts on one network make two games; say so once.
            rival = True
            if host["id"] not in multiplayer_rival_hosts:
                multiplayer_rival_hosts.add(host["id"])
                notify(f"{host['callsign']} is also hosting on this network. Players will only join one of you.", "warn")
        elif (
            first_host_seen and multiplayer_host_seen is not None
            and multiplayer_host_seen.get("id") != "direct-server"  # the stand-in until the real host answers
            and now - multiplayer_host_seen.get("last_seen", 0) < MULTIPLAYER_STALE_SECONDS
        ):
            # Stay with the host we found first while it's alive, so the game can't flip between two.
            rival = True
            if host["id"] not in multiplayer_rival_hosts:
                multiplayer_rival_hosts.add(host["id"])
                print(f"[MP] ignoring a second host {host['callsign']}: still joined to {multiplayer_host_seen.get('callsign')}")
        if not rival:
            multiplayer_host_seen = host
        if not rival and first_host_seen and multiplayer_role == "JOIN":
            print(f"[MP] host available: {host['callsign']} from {host['addr']}")
        sync_multiplayer_menu_status()

    if packet.get("kind") not in ("vASW-aircraft", "vASW-peer"):
        if (
            packet.get("kind") == "vASW-state" and
            multiplayer_role == "JOIN" and
            multiplayer_host_seen is not None and
            str(packet.get("id")) == str(multiplayer_host_seen.get("id")) and
            multiplayer_can_join_server()
        ):
            apply_multiplayer_state(packet)
        elif (
            packet.get("kind") == "vASW-state-part" and
            multiplayer_role == "JOIN" and
            multiplayer_host_seen is not None and
            str(packet.get("id")) == str(multiplayer_host_seen.get("id"))
        ):
            apply_multiplayer_state_part(packet)
        return

    try:
        peer = {
            "id": str(packet.get("id")),
            "callsign": str(packet.get("callsign", "MP")),
            "aircraft_type": str(packet.get("aircraft_type", "ASW")),
            "player_type": str(packet.get("player_type", "Aircraft")),
            "team": str(packet.get("team", "BLUFOR")),
            "lat": float(packet["lat"]),
            "lon": float(packet["lon"]),
            "hdg": float(packet.get("hdg", 0)),
            "alt": float(packet.get("alt", 0)),
            "depth": float(packet.get("depth", 0)),
            "speed": float(packet.get("speed", 0)),
            "addr": addr[0],
            "last_seen": now
        }
    except (KeyError, TypeError, ValueError):
        return
    if not (math.isfinite(peer["lat"]) and math.isfinite(peer["lon"]) and -90 <= peer["lat"] <= 90 and -180 <= peer["lon"] <= 180
            and all(math.isfinite(peer[key]) for key in ("hdg", "alt", "depth", "speed"))):
        return

    multiplayer_recently_lost_peers.pop(peer["id"], None)
    first_seen = peer["id"] not in multiplayer_peers
    multiplayer_peers[peer["id"]] = peer
    if first_seen:
        print(f"[MP] saw {peer.get('player_type', 'Aircraft').lower()} {peer['callsign']} from {peer['addr']}")
        if multiplayer_is_host_role():
            update_multiplayer_channel_assignments()
            multiplayer_last_state_broadcast = 0.0


def finish_multiplayer_update(now):
    global multiplayer_host_seen, multiplayer_last_state_broadcast
    for peer_id, peer in list(multiplayer_peers.items()):
        if now - peer.get("last_seen", 0) > MULTIPLAYER_STALE_SECONDS:
            print(f"[MP] lost aircraft {peer.get('callsign', peer_id)}")
            lost_peer = dict(peer)
            lost_peer["lost_at"] = float(peer.get("last_seen", now) or now)
            multiplayer_recently_lost_peers[peer_id] = lost_peer
            multiplayer_peers.pop(peer_id, None)
            if multiplayer_is_host_role():
                update_multiplayer_channel_assignments()
                multiplayer_last_state_broadcast = 0.0


    if multiplayer_is_host_role():
        prune_stale_multiplayer_contributed_contacts(now)

    if multiplayer_host_seen and now - multiplayer_host_seen.get("last_seen", 0) > MULTIPLAYER_STALE_SECONDS:
        if multiplayer_role == "JOIN":
            print(f"[MP] lost host {multiplayer_host_seen.get('callsign', 'HOST')}")
        multiplayer_host_seen = None

    if in_menu:
        sync_multiplayer_menu_status()


def draw_remote_aircraft_map(surface):
    if not multiplayer_enabled:
        return

    for peer in multiplayer_peers.values():
        peer_world = pygame.Vector2(latlong_to_pix(peer["lat"], peer["lon"]))
        peer_screen = map_layer.translate_point(peer_world)
        pygame.draw.circle(surface, (255, 190, 80), peer_screen, 9, 1)
        draw_heading_line(surface, peer_screen, peer["hdg"] - 90, 22 * map_layer.zoom, (255, 190, 80), 2)
        label = font.render(multiplayer_aircraft_tag(peer), False, (255, 190, 80))
        surface.blit(label, (peer_screen[0] + 10, peer_screen[1] - 12))


def draw_remote_aircraft_radar(surface, player_world, center, radar_radius, pixels_per_nm, rotation_deg):
    if not multiplayer_enabled:
        return

    for peer in multiplayer_peers.values():
        peer_world = pygame.Vector2(latlong_to_pix(peer["lat"], peer["lon"]))
        peer_screen = radar_point_from_world(peer_world, player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(peer_screen) > radar_radius:
            continue
        pygame.draw.circle(surface, (255, 190, 80), peer_screen, 8, 1)
        display_hdg = (peer["hdg"] - rotation_deg) % 360
        pointer_end = (
            peer_screen.x + math.sin(math.radians(display_hdg)) * 20,
            peer_screen.y - math.cos(math.radians(display_hdg)) * 20
        )
        pygame.draw.line(surface, (255, 190, 80), peer_screen, pointer_end, 2)
        label = font.render(multiplayer_aircraft_tag(peer), False, (255, 190, 80))
        surface.blit(label, (peer_screen.x + 9, peer_screen.y - 10))


def radar_point_from_latlon(target_lat, target_lon, own_lat, own_lon, center, pixels_per_nm, rotation_deg):
    distance_nm = haversine(own_lat, own_lon, target_lat, target_lon)
    bearing = haversine_bearing(own_lat, own_lon, target_lat, target_lon)
    display_bearing = (bearing - rotation_deg) % 360

    return pygame.Vector2(
        center[0] + math.sin(math.radians(display_bearing)) * distance_nm * pixels_per_nm,
        center[1] - math.cos(math.radians(display_bearing)) * distance_nm * pixels_per_nm
    )


def line_bounds_near_radar(bounds, own_lat, own_lon, radar_range_nm):
    min_lat, max_lat, min_lon, max_lon = bounds
    lat_margin = radar_range_nm / 60 + 0.25
    lon_scale = max(0.2, math.cos(math.radians(own_lat)))
    lon_margin = radar_range_nm / (60 * lon_scale) + 0.25

    return (
        max_lat >= own_lat - lat_margin and
        min_lat <= own_lat + lat_margin and
        max_lon >= own_lon - lon_margin and
        min_lon <= own_lon + lon_margin
    )


def interpolate_latlon_points(start, end, spacing_nm):
    start_lat, start_lon = start
    end_lat, end_lon = end
    segment_nm = haversine(start_lat, start_lon, end_lat, end_lon)
    steps = max(1, min(24, int(segment_nm / spacing_nm)))

    for step in range(1, steps + 1):
        t = step / steps
        yield (
            start_lat + (end_lat - start_lat) * t,
            start_lon + (end_lon - start_lon) * t
        )


def radar_terrain_cache_key(size, own_lat, own_lon, radar_range_nm, rotation_deg):
    position_precision = 0.01 if radar_range_nm <= 5 else 0.02 if radar_range_nm <= 20 else 0.04 if radar_range_nm <= 60 else 0.08
    heading_precision = 30

    return (
        size,
        radar_range_nm,
        round(own_lat / position_precision),
        round(own_lon / position_precision),
        round(rotation_deg / heading_precision)
    )


def draw_cached_radar_terrain(surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg):
    global radar_terrain_cache

    key = (radar_terrain_cache_key(surface.get_size(), own_lat, own_lon, radar_range_nm, rotation_deg), depth_lines_visible, depth_labels_visible)
    if radar_terrain_cache["key"] != key or radar_terrain_cache["surface"] is None:
        terrain_surface = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
        draw_radar_depth_lines(terrain_surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg)
        draw_radar_coastline(terrain_surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg)
        radar_terrain_cache = {
            "key": key,
            "surface": terrain_surface
        }

    surface.blit(radar_terrain_cache["surface"], (0, 0))


def draw_radar_land(surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg):
    if land_raster_surface is None:
        return

    raster_width, raster_height = land_raster_surface.get_size()
    lat_margin = (radar_range_nm / 60) * 1.42
    lon_scale = max(0.2, math.cos(math.radians(own_lat)))
    lon_margin = (radar_range_nm / (60 * lon_scale)) * 1.42

    min_lat = max(-90, own_lat - lat_margin)
    max_lat = min(90, own_lat + lat_margin)
    min_lon = max(-180, own_lon - lon_margin)
    max_lon = min(180, own_lon + lon_margin)

    left = max(0, min(raster_width - 1, lon_to_raster_x(min_lon, raster_width)))
    right = max(0, min(raster_width, lon_to_raster_x(max_lon, raster_width)))
    top = max(0, min(raster_height - 1, lat_to_raster_y(max_lat, raster_height)))
    bottom = max(0, min(raster_height, lat_to_raster_y(min_lat, raster_height)))

    if right <= left or bottom <= top:
        return

    crop = land_raster_surface.subsurface(pygame.Rect(left, top, right - left, bottom - top)).copy()
    terrain_size = max(1, int(radar_radius * 2))
    terrain_surface = pygame.transform.scale(crop, (terrain_size, terrain_size))

    if rotation_deg:
        terrain_surface = pygame.transform.rotate(terrain_surface, rotation_deg)

    mask_surface = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
    pygame.draw.circle(mask_surface, (255, 255, 255, 255), center, int(radar_radius))
    terrain_layer = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
    terrain_rect = terrain_surface.get_rect(center=(int(center.x), int(center.y)))
    terrain_layer.blit(terrain_surface, terrain_rect)
    terrain_layer.blit(mask_surface, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)
    surface.blit(terrain_layer, (0, 0))


def draw_radar_coastline(surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg):
    if not coastline_polylines:
        return

    coastline_colour = TAC_COAST
    max_distance_nm = radar_range_nm * 1.08
    min_pixel_step = 1.2

    for coastline in query_terrain_index(coastline_index, own_lat, own_lon, radar_range_nm):
        if not line_bounds_near_radar(coastline["bounds"], own_lat, own_lon, radar_range_nm):
            continue

        visible_segment = []
        last_point = None

        for lat, lon in coastline["points"]:
            distance_nm = haversine(own_lat, own_lon, lat, lon)
            if distance_nm <= max_distance_nm:
                point = radar_point_from_latlon(lat, lon, own_lat, own_lon, center, pixels_per_nm, rotation_deg)
                if center.distance_to(point) <= radar_radius + 2:
                    if last_point is None or last_point.distance_to(point) >= min_pixel_step:
                        visible_segment.append(point)
                        last_point = point
                    continue

            if len(visible_segment) >= 2:
                pygame.draw.lines(surface, coastline_colour, False, visible_segment, 1)
            visible_segment = []
            last_point = None

        if len(visible_segment) >= 2:
            pygame.draw.lines(surface, coastline_colour, False, visible_segment, 1)


def contact_domain(contact):
    classification_type = getattr(contact, "classification_type", "Unknown")
    if getattr(contact, "internal_type", "") == "Surface-Ship":
        classification_type = "Surface-Ship"
    if classification_type == "Air":
        return "A"
    if classification_type == "Surface-Ship":
        return "SU"
    if classification_type in ("Biological", "Submarine"):
        return "SS"
    if classification_type == "Land":
        return "L"
    return "SS"


def contact_is_civilian_surface(contact):
    return (
        getattr(contact, "internal_type", "") == "Surface-Ship" and
        getattr(contact, "internal_class", "") == "Civilian"
    )


def contact_is_surface_ship(contact):
    return getattr(contact, "internal_type", "") == "Surface-Ship"


SURFACED_SUB_RADAR_NM = 40.0


def contact_is_secret(contact):
    """A website sub this person may not be told about. It can still be found by sonar."""
    return getattr(contact, "source", "") == "WebSub" and not getattr(contact, "web_viewer", False)


def contact_is_shown_to_viewer(contact):
    return getattr(contact, "source", "") == "WebSub" and bool(getattr(contact, "web_viewer", False))


def contact_is_radar_visible(contact):
    if is_dicass_ping_contact(contact):
        return False
    if contact_is_shown_to_viewer(contact):
        return True
    if getattr(contact, "surfaced", False) and lat is not None and long is not None:
        if haversine(float(lat), float(long), contact.contact_lat, contact.contact_long) <= SURFACED_SUB_RADAR_NM:
            return True
    if getattr(contact, "broadcasting", False):
        return True
    return bool(getattr(contact, "detected", False))


def radar_contact_tag(contact):
    track_number = getattr(contact, "track_number", "")
    speed = float(getattr(contact, "speed", 0) or 0)
    contact_class = getattr(contact, "classification_class", "Unknown")
    if contact_is_shown_to_viewer(contact):
        contact_class = getattr(contact, "internal_class", "Unknown")
    if contact_is_civilian_surface(contact):
        contact_class = "Civilian"

    heading = float(getattr(contact, "bearing", 0) or 0) % 360
    parts = [str(track_number)]
    parts.append("UNK" if not contact_class or contact_class == "Unknown" else str(contact_class)[:3].upper())
    return " ".join(parts) + f"\n{heading:03.0f} {speed:.0f}KT"


def build_track_quality_matrix():
    columns = ["P", "U", "F", "?F", "N", "S", "H"]
    rows = ["A", "SU", "SS", "L"]
    colours = {row: {column: (0, 0, 0) for column in columns} for row in rows}

    for contact in contacts:
        if is_dicass_ping_contact(contact):
            continue

        row = contact_domain(contact)
        status = getattr(contact, "identity_status", "P")
        if status not in columns:
            status = "P"
        colours[row][status] = contact_identity_colours.get(status, (90, 210, 245))

    return rows, columns, colours


def draw_track_quality_matrix(surface):
    rows, columns, colours = build_track_quality_matrix()
    cell = 20
    label_w = 26
    label_h = 18
    gap = 2
    panel_w = label_w + len(columns) * (cell + gap) + 8
    panel_h = label_h + len(rows) * (cell + gap) + 8
    x0 = surface.get_width() - panel_w - 18
    y0 = surface.get_height() - panel_h - 18 - TAC_STATUS_H
    border_colour = TAC_LINE
    text_colour = TAC_TEXT
    matrix_font = scaled_sys_font(12, bold=True)

    pygame.draw.rect(surface, TAC_PANEL, pygame.Rect(x0, y0, panel_w, panel_h))
    pygame.draw.rect(surface, border_colour, pygame.Rect(x0, y0, panel_w, panel_h), 1)

    for col_index, column in enumerate(columns):
        label = matrix_font.render(column, False, text_colour)
        x = x0 + label_w + col_index * (cell + gap)
        surface.blit(label, (x + (cell - label.get_width()) / 2, y0 + 2))

    for row_index, row in enumerate(rows):
        y = y0 + label_h + row_index * (cell + gap)
        row_label = matrix_font.render(row, False, text_colour)
        surface.blit(row_label, (x0 + 4, y + (cell - row_label.get_height()) / 2))

        for col_index, column in enumerate(columns):
            x = x0 + label_w + col_index * (cell + gap)
            rect = pygame.Rect(x, y, cell, cell)
            pygame.draw.rect(surface, colours[row][column], rect)
            pygame.draw.rect(surface, border_colour, rect, 1)


def draw_radar_trail(surface, trail, ownship_world_pos, center, pixels_per_nm, rotation_deg, colour):
    def translate(point):
        return radar_point_from_world(point, ownship_world_pos, center, pixels_per_nm, rotation_deg)

    draw_fading_trail(surface, trail, translate, colour, 2)


def blit_radar_icon(surface, image, center_pos, size):
    if image.get_bitsize() not in (24, 32):
        image = image.convert_alpha()
    icon = pygame.transform.scale(image, (size, size))
    rect = icon.get_rect(center=(int(center_pos.x), int(center_pos.y)))
    surface.blit(icon, rect)


def tinted_icon(image, colour, size):
    icon = pygame.transform.scale(image.convert_alpha(), (size, size))
    mask = pygame.mask.from_surface(icon)
    return mask.to_surface(setcolor=(*colour, 255), unsetcolor=(0, 0, 0, 0)).convert_alpha()


def blit_contact_icon(surface, contact, center_pos, size):
    """Draw a track symbol: shape shows who it is, which half shows where it is.

    Friendly is a circle, hostile a diamond, neutral a square and anything else
    a clover-like box. Air tracks show the top half, submarines the bottom half.
    """
    colour = contact_display_colour(contact)
    identity = str(getattr(contact, "identity_status", "P") or "P")
    domain = contact_domain(contact)
    if getattr(contact, "classification_type", "Unknown") == "Unknown" and domain == "SS":
        domain = "?"  # not classified yet: never give away that it is a submarine
    r = max(7, min(13, int(size * 0.36)))
    cx, cy = int(center_pos.x), int(center_pos.y)
    if identity in ("F", "?F"):
        points = [(cx + r * math.cos(math.radians(d)), cy + r * math.sin(math.radians(d))) for d in range(0, 360, 15)]
    elif identity in ("H", "S"):
        points = [(cx + r + 1, cy), (cx, cy + r + 1), (cx - r - 1, cy), (cx, cy - r - 1)]
    elif identity == "N":
        points = [(cx + r, cy), (cx + r, cy + r), (cx - r, cy + r), (cx - r, cy), (cx - r, cy - r), (cx + r, cy - r)]
    else:
        k = r * 0.45
        points = [(cx + r, cy), (cx + r, cy + k), (cx + k, cy + r), (cx - k, cy + r), (cx - r, cy + k), (cx - r, cy),
                  (cx - r, cy - k), (cx - k, cy - r), (cx + k, cy - r), (cx + r, cy - k)]
    if domain == "A":
        half = [(cx - r, cy)] + [p for p in points if p[1] < cy - 0.01 or p == (cx - r, cy)] + [(cx + r, cy)]
        half = sorted(set(half), key=lambda p: math.atan2(-(p[1] - cy) if p[1] < cy else 0, p[0] - cx))
        pygame.draw.lines(surface, colour, False, half, 2)
    elif domain == "SS":
        half = [(cx - r, cy)] + [p for p in points if p[1] > cy + 0.01] + [(cx + r, cy)]
        half = sorted(set(half), key=lambda p: math.atan2(p[1] - cy if p[1] > cy else 0, p[0] - cx))
        pygame.draw.lines(surface, colour, False, half, 2)
    else:
        pygame.draw.polygon(surface, colour, points, 2)
    pygame.draw.circle(surface, colour, (cx, cy), 2)
    return pygame.Rect(cx - r - 3, cy - r - 3, 2 * r + 6, 2 * r + 6)


def draw_contact_data_block(surface, contact, screen_pos, colour):
    """Two-line label with a thin line joining it to the track symbol."""
    x, y = int(screen_pos[0]), int(screen_pos[1])
    pygame.draw.line(surface, colour, (x + 10, y - 10), (x + 22, y - 20), 1)
    lines = radar_contact_tag(contact).split("\n")
    for index, line in enumerate(lines):
        surface.blit(font.render(line, True, colour), (x + 25, y - 34 + index * 14))


def draw_circle_inside_radar(surface, colour, circle_center, circle_radius, radar_center, radar_radius, width=1):
    clipped_surface = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
    pygame.draw.circle(clipped_surface, colour, circle_center, circle_radius, width)

    radar_mask = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
    pygame.draw.circle(radar_mask, (255, 255, 255, 255), radar_center, int(radar_radius))
    clipped_surface.blit(radar_mask, (0, 0), special_flags=pygame.BLEND_RGBA_MULT)
    surface.blit(clipped_surface, (0, 0))


def draw_radar_bearing_detection(surface, sono_screen, bearing_deg, uncertainty_deg, rotation_deg, radar_radius, colour=(255, 80, 80)):
    centre_bearing = (bearing_deg - rotation_deg) % 360

    def endpoint(display_bearing, length_scale=1.0):
        length = radar_radius * length_scale
        return pygame.Vector2(
            sono_screen.x + math.sin(math.radians(display_bearing)) * length,
            sono_screen.y - math.cos(math.radians(display_bearing)) * length
        )

    if uncertainty_deg <= 1.0:
        pygame.draw.line(surface, colour, sono_screen, endpoint(centre_bearing), 1)
        return

    uncertainty_deg = min(85.0, max(2.0, uncertainty_deg))
    left = endpoint(centre_bearing - uncertainty_deg)
    right = endpoint(centre_bearing + uncertainty_deg)
    centre = endpoint(centre_bearing, 0.88)
    wedge_overlay = pygame.Surface(surface.get_size(), pygame.SRCALPHA)
    pygame.draw.polygon(wedge_overlay, (*colour, 16), [sono_screen, left, right])
    surface.blit(wedge_overlay, (0, 0))
    pygame.draw.line(surface, colour, sono_screen, left, 1)
    pygame.draw.line(surface, colour, sono_screen, right, 1)
    pygame.draw.line(surface, colour, left, right, 1)
    pygame.draw.line(surface, (255, 135, 135), sono_screen, centre, 1)


def draw_radar_display(surface):
    surface.fill(TAC_SEA)

    width, height = surface.get_size()
    center = pygame.Vector2(width / 2, height / 2)
    radar_radius = min(width, height) * 0.43
    radar_range_nm = radar_range_options[radar_range_index]
    pixels_per_nm = radar_radius / radar_range_nm
    rotation_deg = hdg if radar_orientation == "TRACK" else 0
    player_world = pygame.Vector2(latlong_to_pix(player_pos.x, player_pos.y))
    own_lat, own_lon = pix_to_latlong(player_world.x, player_world.y)
    radar_line_colour = TAC_LINE
    radar_text_colour = TAC_DIM

    draw_cached_radar_terrain(surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg)
    draw_radar_danger_areas(surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg)
    draw_radar_possubs(surface, own_lat, own_lon, center, radar_radius, pixels_per_nm, rotation_deg)

    for ring in (0.25, 0.5, 0.75, 1.0):
        ring_radius = int(radar_radius * ring)
        pygame.draw.circle(surface, radar_line_colour, center, ring_radius, 1)
        range_label = font.render(f"{radar_range_nm * ring:g}", False, radar_text_colour)
        surface.blit(range_label, (center.x + ring_radius + 4, center.y - 8))

    for bearing_mark in range(0, 360, 30):
        display_bearing = (bearing_mark - rotation_deg) % 360
        outer = pygame.Vector2(
            center.x + math.sin(math.radians(display_bearing)) * radar_radius,
            center.y - math.cos(math.radians(display_bearing)) * radar_radius
        )
        inner = pygame.Vector2(
            center.x + math.sin(math.radians(display_bearing)) * (radar_radius - 10),
            center.y - math.cos(math.radians(display_bearing)) * (radar_radius - 10)
        )
        pygame.draw.line(surface, radar_line_colour, inner, outer, 1)

        label_pos = pygame.Vector2(
            center.x + math.sin(math.radians(display_bearing)) * (radar_radius + 18),
            center.y - math.cos(math.radians(display_bearing)) * (radar_radius + 18)
        )
        bearing_label = font.render(f"{bearing_mark:03d}", False, radar_text_colour)
        surface.blit(
            bearing_label,
            (label_pos.x - bearing_label.get_width() / 2, label_pos.y - bearing_label.get_height() / 2)
        )

    heading_label = "TRACK UP" if radar_orientation == "TRACK" else "NORTH UP"
    mode_label = font.render(f"RADAR {heading_label} RANGE {radar_range_nm:g}NM", False, radar_text_colour)
    surface.blit(mode_label, (12, 46))
    pygame.draw.line(surface, radar_line_colour, center - pygame.Vector2(radar_radius, 0), center + pygame.Vector2(radar_radius, 0), 1)
    pygame.draw.line(surface, radar_line_colour, center - pygame.Vector2(0, radar_radius), center + pygame.Vector2(0, radar_radius), 1)

    blit_radar_icon(surface, sonoT_surface, center, 28)
    ownship_heading = -90 if radar_orientation == "TRACK" else hdg - 90
    draw_heading_line(surface, center, ownship_heading, 40, TAC_BLUE, 1)
    draw_remote_aircraft_radar(surface, player_world, center, radar_radius, pixels_per_nm, rotation_deg)
    draw_contact_creation_range_circles_radar(
        surface, player_world, center, radar_radius, pixels_per_nm, rotation_deg
    )

    for contact in contacts:
        if not hasattr(contact, "contact_lat") or not hasattr(contact, "contact_long"):
            continue
        if not contact_is_radar_visible(contact):
            continue

        contact_world = pygame.Vector2(latlong_to_pix(contact.contact_lat, contact.contact_long))
        contact_screen = radar_point_from_world(contact_world, player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(contact_screen) > radar_radius:
            continue

        contact_colour = contact_display_colour(contact)
        draw_radar_trail(surface, getattr(contact, "trail", []), player_world, center, pixels_per_nm, rotation_deg, contact_colour)
        draw_contact_direction_line(surface, contact_screen, getattr(contact, "bearing", 0), rotation_deg, length=44, colour=contact_colour, width=1)
        blit_contact_icon(surface, contact, contact_screen, 22)
        if torpedo_designated_contact is contact:
            pygame.draw.circle(surface, (255, 230, 90), contact_screen, 18, 2)
            target_label = font.render("TGT", False, (255, 230, 90))
            surface.blit(target_label, (contact_screen.x + 8, contact_screen.y + 8))
        draw_contact_data_block(surface, contact, contact_screen, contact_colour)

    for sono in sono_array:
        sono_screen = radar_point_from_world(pygame.Vector2(sono.x, sono.y), player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(sono_screen) <= radar_radius:
            blit_radar_icon(surface, sonoD_surface, sono_screen, 22)
            channel_label = font.render(f"D{sono.channel}", False, pygame.Color(sono.colour))
            surface.blit(channel_label, (sono_screen.x + 7, sono_screen.y - 9))

            if getattr(sono, "range_circle", False):
                range_ring_radius = int(min(radar_radius, DIFAR_REFERENCE_RANGE_NM * pixels_per_nm))
                draw_circle_inside_radar(surface, (0, 255, 0), sono_screen, range_ring_radius, center, radar_radius, 1)

            if bearing_lines_visible and getattr(sono, "bearing_lines_visible", True):
                for detection in getattr(sono, "detections", []):
                    if getattr(detection.get("contact"), "bearing_lines_hidden", False):
                        continue
                    draw_radar_bearing_detection(
                        surface,
                        sono_screen,
                        detection["bearing"],
                        detection.get("uncert", 0),
                        rotation_deg,
                        radar_radius
                    )

    draw_manual_azigram_bearing_lines_radar(surface, center, radar_radius, rotation_deg)

    for active_sono in active_sono_array:
        active_screen = radar_point_from_world(pygame.Vector2(active_sono.x, active_sono.y), player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(active_screen) <= radar_radius:
            blit_radar_icon(surface, sonoS_surface, active_screen, 22)
            channel_label = font.render(f"S{active_sono.channel}", False, radar_text_colour)
            surface.blit(channel_label, (active_screen.x + 7, active_screen.y - 9))

    for xbt_pos, label in iter_xbt_positions():
        xbt_screen = radar_point_from_world(xbt_pos, player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(xbt_screen) <= radar_radius:
            blit_radar_icon(surface, sonoB_surface, xbt_screen, 22)
            surface.blit(font.render(str(label), False, (0, 220, 235)), (xbt_screen.x + 7, xbt_screen.y - 9))

    for torpedo in torp_array:
        draw_radar_trail(surface, torpedo.trail, player_world, center, pixels_per_nm, rotation_deg, (120, 210, 255))
        torp_screen = radar_point_from_world(torpedo.pos, player_world, center, pixels_per_nm, rotation_deg)
        if center.distance_to(torp_screen) <= radar_radius:
            blit_radar_icon(surface, torpedo_surface, torp_screen, 24)
            torp_display_heading = getattr(torpedo, "display_heading", torpedo.heading)
            torp_bearing = (torp_display_heading - rotation_deg) % 360
            pointer_end = (
                torp_screen.x + math.sin(math.radians(torp_bearing)) * 18,
                torp_screen.y - math.cos(math.radians(torp_bearing)) * 18
            )
            pygame.draw.line(surface, (255, 230, 120), torp_screen, pointer_end, 2)
            if torpedo.target is not None:
                target_world = pygame.Vector2(latlong_to_pix(torpedo.target.contact_lat, torpedo.target.contact_long))
                target_screen = radar_point_from_world(target_world, player_world, center, pixels_per_nm, rotation_deg)
                if center.distance_to(target_screen) <= radar_radius:
                    draw_dotted_line(surface, (255, 230, 120), torp_screen, target_screen, 1)

    draw_track_quality_matrix(surface)


def draw_ship_routes(surface):
    route_font = scaled_sys_font(11, bold=True)
    for contact in contacts:
        if getattr(contact, "internal_type", "") != "Surface-Ship":
            continue
        waypoints = getattr(contact, "route_waypoints", []) or []
        if len(waypoints) < 2:
            continue

        points = []
        for waypoint in waypoints:
            try:
                points.append(pygame.Vector2(map_layer.translate_point(waypoint)))
            except Exception:
                continue
        if len(points) < 2:
            continue

        active = bool(getattr(contact, "route_active", False))
        colour = (120, 230, 170) if active else (90, 125, 120)
        dim_colour = (45, 80, 75)
        pygame.draw.lines(surface, dim_colour, False, points, 5)
        pygame.draw.lines(surface, colour, False, points, 2)

        route_index = max(0, min(int(getattr(contact, "route_index", 0) or 0), len(points) - 1))
        for index, point in enumerate(points):
            radius = 5 if index == route_index and active else 3
            pygame.draw.circle(surface, colour, point, radius, 1)
            if index == route_index and active:
                pygame.draw.circle(surface, (255, 235, 120), point, radius + 4, 1)
                label = route_font.render(f"RTE {getattr(contact, 'track_number', '?')}", False, (255, 235, 120))
                surface.blit(label, (point.x + 8, point.y - 8))

def draw_contact_map_trails(surface):
    for contact in contacts:
        if not contact_is_radar_visible(contact):
            continue
        if not hasattr(contact, "trail") or len(contact.trail) < 2:
            continue
        draw_fading_trail(surface, contact.trail, map_layer.translate_point, contact_display_colour(contact), 2)


def draw_visible_contacts_on_map(surface):
    surface_rect = surface.get_rect()
    for contact in contacts:
        if not hasattr(contact, "contact_lat") or not hasattr(contact, "contact_long"):
            continue
        if not contact_is_radar_visible(contact):
            continue

        screen_pos = map_layer.translate_point(
            latlong_to_pix(contact.contact_lat, contact.contact_long)
        )
        if not surface_rect.inflate(120, 120).collidepoint(screen_pos):
            continue

        contact.contact_rect = draw_map_contact_marker(
            surface,
            contact,
            screen_pos,
            map_layer.zoom
        )
        draw_contact_data_block(surface, contact, screen_pos, contact_display_colour(contact))


def draw_contact_creation_range_circles(surface):
    surface_rect = surface.get_rect().inflate(160, 160)

    for row in contact_define_row_array:
        if row.internal_type_entered == "Surface-Ship" and website_ship_source_active():
            continue
        if row.internal_type_entered == "Sub-surface" and website_subs_active():
            continue
        try:
            center_lat = float(getattr(row, "lat_entered", None))
            center_lon = float(getattr(row, "long_entered", None))
            range_nm = float(getattr(row, "range_entered", 0) or 0)
        except (TypeError, ValueError):
            continue
        if range_nm <= 0:
            continue

        live_contact = contact_by_name(getattr(row, "name_entered", ""))
        team = str(getattr(live_contact, "team", getattr(row, "team_entered", "Neutral")) or "Neutral").upper()
        if team not in CONTACT_TEAM_OPTIONS:
            team = "Neutral"
        circle_colour = multiplayer_team_colour(team)
        label_colour = tuple(min(255, channel + 35) for channel in circle_colour)

        center_world = pygame.Vector2(latlong_to_pix(center_lat, center_lon))
        center_screen = pygame.Vector2(map_layer.translate_point(center_world))
        pixels_per_nm_east, pixels_per_nm_north = pixels_per_nm_axes_at(center_world)
        radius_x = range_nm * pixels_per_nm_east * map_layer.zoom
        radius_y = range_nm * pixels_per_nm_north * map_layer.zoom
        if max(radius_x, radius_y) <= 1:
            continue
        if not surface_rect.colliderect(pygame.Rect(
            center_screen.x - radius_x,
            center_screen.y - radius_y,
            radius_x * 2,
            radius_y * 2,
        )):
            continue

        draw_dotted_ellipse(surface, circle_colour, center_screen, radius_x, radius_y, 1)
        pygame.draw.circle(surface, circle_colour, center_screen, 3, 1)
        label = font.render(f"{team} {range_nm:g} NM", False, label_colour)
        surface.blit(label, (center_screen.x + 6, center_screen.y + 5))


def draw_contact_creation_range_circles_radar(surface, player_world, center, radar_radius, pixels_per_nm, rotation_deg):
    """Show the same team-coloured expected-contact areas on radar."""
    for row in contact_define_row_array:
        if row.internal_type_entered == "Surface-Ship" and website_ship_source_active():
            continue
        if row.internal_type_entered == "Sub-surface" and website_subs_active():
            continue
        try:
            center_lat = float(getattr(row, "lat_entered", None))
            center_lon = float(getattr(row, "long_entered", None))
            range_nm = float(getattr(row, "range_entered", 0) or 0)
        except (TypeError, ValueError):
            continue
        if range_nm <= 0:
            continue

        live_contact = contact_by_name(getattr(row, "name_entered", ""))
        team = str(getattr(live_contact, "team", getattr(row, "team_entered", "Neutral")) or "Neutral").upper()
        if team not in CONTACT_TEAM_OPTIONS:
            team = "Neutral"
        circle_colour = multiplayer_team_colour(team)
        center_world = pygame.Vector2(latlong_to_pix(center_lat, center_lon))
        center_screen = radar_point_from_world(center_world, player_world, center, pixels_per_nm, rotation_deg)
        radius_px = range_nm * pixels_per_nm
        if center.distance_to(center_screen) > radar_radius + radius_px:
            continue
        draw_circle_inside_radar(surface, circle_colour, center_screen, radius_px, center, radar_radius, 1)
        if center.distance_to(center_screen) <= radar_radius:
            label = font.render(f"{team} {range_nm:g}NM", False, circle_colour)
            surface.blit(label, (center_screen.x + 6, center_screen.y + 5))


class Sprite(pygame.sprite.Sprite):
    """
    Simple Sprite class for on-screen things
    
    """
    def __init__(self, surface) -> None:
        pygame.sprite.Sprite.__init__(self)
        self.image = surface
        self.rect = surface.get_rect()

class Bullet(pygame.sprite.Sprite):
    def __init__(self):
        super().__init__() #adding super call to make Bullet a pygame Sprite
        self.image = pygame.Surface([4, 10])
        self.image.fill((255,255,255))
        self.rect = self.image.get_rect()
    def update(self):
        self.rect.y -= 3


def lerp(a: float, b: float, t: float) -> float:
    """Linear interpolate on the scale given by a to b, using t as the point on that scale.
    Examples
    --------
        50 == lerp(0, 100, 0.5)
        4.2 == lerp(1, 5, 0.8)
    """
    return (1 - t) * a + t * b

zoom_timer = 0
zoom_duration = 10
zooming = False

submitted = 0
map_centre_x = 0
map_centre_y = 0


time_elapsed = False 
sono_reached_surface = False




zoom_threshold = [4,10,20]




map_group.center((8000/2,4000/2))

torpedo_surface = pygame.image.load("assets/torpedo.png").convert_alpha()
player_sprite = Sprite(torpedo_surface)
""" 
map_group.add(player_sprite) """
alt = None
if alt is not None:
    sono_timer = Timer(2) # SHOULD BE alt/10
else:
    sono_timer = Timer(1)

#100ft/per sec
def move_submarine_pix(x, y, speed_knots, bearing_deg, dt_seconds=1/60, nm_per_pix=2.6):
    """
    Move submarine in pixels given speed in knots and bearing.
    
    x, y: current pixel coordinates
    speed_knots: submarine speed in knots
    bearing_deg: 0 = north, clockwise
    dt_seconds: timestep in seconds (default 1/60)
    nm_per_pix: map scale (default 2.6 NM per pixel)
    """
    # Convert speed to pixels per frame
    pix_per_frame = (speed_knots / nm_per_pix) * (dt_seconds / 3600.0)
    
    # Compute delta x/y
    dx = math.sin(math.radians(bearing_deg)) * pix_per_frame
    dy = -math.cos(math.radians(bearing_deg)) * pix_per_frame  # negative for screen y
    
    # Update position
    x_new = x + dx
    y_new = y + dy
    return pygame.Vector2(x_new, y_new)
map_centre_x = 3830
map_centre_y = 700




offset = 0

def clamp_camera(vec):


    w, h = map_layer.map_rect.size
    vec.x = max(0, min(vec.x, w))
    vec.y = max(0, min(vec.y, h))
    return 

base_path = getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__)))
config_path = os.path.join(base_path, 'config.json')

with open(config_path, 'r') as f:
    config = json.load(f)



for sub_conf in config["submarines"]:  # note plural "submarines"
    contact_acoustic_class = sub_conf.get("class", "Akula")
    internal_type = sub_conf.get("internal_type", "Sub-surface")
    internal_class = sub_conf.get("internal_class", contact_acoustic_class if internal_type == "Sub-surface" else "Unknown")
    if internal_type == "Sub-surface" and (internal_class == "Random" or contact_acoustic_class == "Random"):
        internal_class = resolve_submarine_class_selection("Random")
        contact_acoustic_class = internal_class
    broadcasting = bool(sub_conf.get("broadcasting", internal_type == "Surface-Ship"))
    selected_model_library = normalize_model_library(sub_conf.get("model_library", MODEL_LIBRARY_AUTO))
    selected_model = str(sub_conf.get("model", "Auto") or "Auto")
    contact_team = sub_conf.get("team", "Neutral")
    if contact_team not in CONTACT_TEAM_OPTIONS:
        contact_team = "Neutral"
    if internal_type == "Sub-surface":
        SubClass = sub_classes.get(contact_acoustic_class, AkulaSubmarine)  # get the correct subclass
        submarine = SubClass(
            name=sub_conf["name"],
            contact_lat=sub_conf["latitude"],
            contact_long=sub_conf["longitude"],
            speed=sub_conf["speed"],
            depth=sub_conf["depth"],
            bearing=sub_conf["bearing"]
        )
    elif internal_type == "Surface-Ship" and internal_class == "Civilian":
        submarine = make_civilian_surface_contact(
            name=sub_conf["name"],
            contact_lat=sub_conf["latitude"],
            contact_long=sub_conf["longitude"],
            speed=sub_conf["speed"],
            bearing=sub_conf["bearing"]
        )
        submarine.depth = sub_conf["depth"]
    elif internal_type == "Surface-Ship":
        submarine = Contact(
            name=sub_conf["name"],
            tones=[],
            contact_lat=sub_conf["latitude"],
            contact_long=sub_conf["longitude"],
            speed=sub_conf["speed"],
            depth=sub_conf["depth"],
            bearing=sub_conf["bearing"]
        )
        submarine.internal_type = internal_type
        submarine.internal_class = internal_class
    elif internal_type == "Biological":
        if internal_class == "Whale":
            submarine = make_whale_contact(
                name=sub_conf["name"],
                contact_lat=sub_conf["latitude"],
                contact_long=sub_conf["longitude"],
                speed=sub_conf["speed"],
                bearing=sub_conf["bearing"]
            )
            submarine.depth = sub_conf["depth"]
        else:
            submarine = Contact(
                name=sub_conf["name"],
                tones=[],
                contact_lat=sub_conf["latitude"],
                contact_long=sub_conf["longitude"],
                speed=sub_conf["speed"],
                depth=sub_conf["depth"],
                bearing=sub_conf["bearing"]
            )
    else:
        submarine = Contact(
            name=sub_conf["name"],
            tones=[],
            contact_lat=sub_conf["latitude"],
            contact_long=sub_conf["longitude"],
            speed=sub_conf["speed"],
            depth=sub_conf["depth"],
            bearing=sub_conf["bearing"]
        )
    submarine.name = sub_conf["name"]
    submarine.internal_type = internal_type
    submarine.internal_class = internal_class
    submarine.model_library = selected_model_library
    if selected_model != "Auto":
        submarine.gaist_model_title = selected_model
    elif internal_type == "Surface-Ship":
        submarine.gaist_model_title = ""
        gaist_model_title_for_contact(submarine)
    if internal_type == "Surface-Ship":
        apply_surface_ship_acoustic_profile(submarine)
    submarine.broadcasting = broadcasting
    submarine.team = contact_team
    route_config = ship_route_config_from_saved_config(sub_conf)
    if route_config is not None and configure_ship_route(submarine, route_config):
        apply_ship_route_elapsed_position(submarine)
    apply_saved_contact_state(submarine, sub_conf)
    apply_player_team_identity(submarine)
    if getattr(submarine, "source", "") == "HostCivilian" and getattr(submarine, "host_civilian_owner", ""):
        host_civilian_traffic_generated_origins.add(str(submarine.host_civilian_owner))
    contacts.append(submarine)

update_all_contact_shadow_following()

# Now `contacts` contains all submarines from the config
# Example access:




if DEDICATED_HOST_MODE:
    multiplayer_role = "SERVER"
    multiplayer_enabled = True
    multiplayer_contact_password = MULTIPLAYER_CONTACT_PASSWORD
    if not MULTIPLAYER_CONTACT_PASSWORD:
        print("[SERVER] VASW_CONTACT_PASSWORD is not set; contact contributions and deletes will be rejected.")
    MULTIPLAYER_CALLSIGN = os.environ.get("VASW_HOST_CALLSIGN", "VASW-SERVER")[:12]
    MULTIPLAYER_PLAYER_TYPE = "Aircraft"
    MULTIPLAYER_TEAM = "Neutral"
    ensure_multiplayer_socket()
    try:
        pygame.display.set_caption("vASW Server")
    except Exception:
        pass
    print(f"[SERVER] Dedicated vASW server running as {MULTIPLAYER_CALLSIGN} on UDP {MULTIPLAYER_PORT}")
    start_server_console_thread()

# ---------------------------------------------------------------------------
# Submarine HF messages
# ---------------------------------------------------------------------------
# Subs come up to periscope depth on a timer and send an encrypted message on
# HF. Aircraft in range pick it up (RECEIVERS tab) and can read it with the
# cypher key (HF DECRYPT tab). The website controls the timer, frequencies,
# text and keys; see docs/website_hf_messages.md.
HF_DEFAULT_URL = "https://modvirtual.net/api/map/hf"
HF_FETCH_SECONDS = 15.0
HF_DEPTH_RATE_MPS = 2.0
HF_RETRY_SECONDS = 120.0
HF_MODES = ("RECEIVERS", "HF", "ORDERS", "DOWNLINK", "DIPPER")
hf_results = Queue()
hf_fetch_running = False
hf_last_fetch = 0.0
hf_rejected_token = [None]  # a token the website refused; not retried until it changes
hf_website_settings = {}
hf_last_error = ""
hf_serial = random.randint(0, 899)
hf_transmissions = []  # sent this session, newest last (shared by the host)
hf_received = []  # what this aircraft picked up, newest first
hf_selected_id = None
hf_scroll = 0
hf_unread = 0
hf_buttons = []
hf_output = ""
hf_output_error = ""
hf_controls_state = None


def hf_config():
    cfg = globals().get("config", {})
    section = cfg.get("hf", {}) if isinstance(cfg, dict) else {}
    return section if isinstance(section, dict) else {}


def hf_settings():
    return hf_comms.build_settings(hf_config(), hf_website_settings)


def hf_url():
    return str(os.environ.get("VASW_HF_URL") or hf_config().get("url") or HF_DEFAULT_URL).strip()


def hf_token():
    """The HF token, or the submarine token if there isn't a separate one.

    The submarine token is only reused on the website it belongs to.
    """
    own = website_token("hf", "VASW_HF_TOKEN", hf_config())
    if own:
        return own
    subs = website_subs_settings()
    if urllib.parse.urlsplit(hf_url())[:2] == urllib.parse.urlsplit(subs["url"])[:2]:
        return subs["token"]
    return ""


def reset_hf_website():
    """A token changed: forget the old settings and ask again now."""
    global hf_website_settings, hf_last_error, hf_last_fetch
    hf_website_settings = {}
    hf_last_error = ""
    hf_last_fetch = 0.0


def save_tokens():
    for name, entry in token_entries.items():
        value = entry.get_text().strip()
        if not value:
            continue  # an empty box keeps the saved token
        if not secret_store.is_valid(value):
            notify(f"That {'HF ' if name == 'hf' else ''}token doesn't look right. Paste it again with no spaces.", "warn")
            continue
        store_token(name, value)
        entry.set_text("")


def store_token(name, value):
    try:
        secret_store.put(name, value)
        notify(f"{'HF token' if name == 'hf' else 'Token'} {'saved' if value else 'removed'}", "ok")
    except OSError as exc:
        notify(f"{'HF token' if name == 'hf' else 'Token'} works until vASW closes, but was not saved: {exc}", "warn")
    reset_hf_website()  # HF may be using the submarine token
    if name != "hf":
        clear_website_subs()


def token_status_text():
    if multiplayer_role == "JOIN":
        return "Only the host needs these"
    if not hf_token():
        hf = "NOT SET"
    elif "token" in hf_last_error:
        hf = "WRONG"
    elif hf_last_error:
        hf = "ERROR"
    else:
        hf = "OK" if hf_website_settings else "..."
    if not website_ship_source_active():
        subs = "OFF"
    elif "without a token" in website_subs_error:
        subs = "NEEDS TOKEN"
    elif "token" in website_subs_error:
        subs = "WRONG"
    elif website_subs_error:
        subs = "ERROR"
    else:
        subs = "OK" if website_subs_connected else "..."
    return f"HF {hf}  SUB {subs}"


token_status_shown = None


def sync_token_status():
    global token_status_shown
    if not settings_panel_visible:
        return
    text = token_status_text()
    if text != token_status_shown:
        token_status_shown = text
        token_status_label.set_text(text)


def _hf_fetch(url, token):
    try:
        headers = {"Accept": "application/json", "User-Agent": f"vASW/{APP_VERSION}"}
        if token:
            require_https(url)
            headers["Authorization"] = f"Bearer {token}"
        request = urllib.request.Request(url, headers=headers)
        with urllib.request.urlopen(request, timeout=10, context=https_context()) as response:
            payload = json.loads(response.read().decode("utf-8"))
        if not isinstance(payload, dict):
            raise ValueError("the reply is not a JSON object")
        website_host_ok()
        hf_results.put((payload, ""))
    except urllib.error.HTTPError as exc:
        if exc.code == 429:
            wait = note_website_rate_limit(exc)
            hf_results.put((None, f"the website is busy (too many requests), retrying in {int(wait)}s"))
            return
        if exc.code in (401, 403):
            hf_rejected_token[0] = token
        reasons = {401: "wrong or missing HF token", 403: "wrong or missing HF token", 404: "the website has no HF page yet"}
        hf_results.put((None, reasons.get(exc.code, f"the website returned HTTP {exc.code}")))
    except Exception as exc:
        hf_results.put((None, f"can't load HF settings ({exc})"))


def update_hf_settings():
    """Fetch the website's HF settings in the background. Keeps the last good ones."""
    global hf_fetch_running, hf_last_fetch, hf_website_settings, hf_last_error
    while not hf_results.empty():
        payload, error = hf_results.get()
        hf_fetch_running = False
        if error and error != hf_last_error and hf_token():
            notify(f"Website HF: {error}", "warn", replaces="Website HF")
        hf_last_error = error
        if payload is not None:
            hf_website_settings = payload
    section = hf_config()
    if hf_fetch_running or multiplayer_role == "JOIN" or section.get("useWebsite", True) is False:
        return
    if time.time() - hf_last_fetch < HF_FETCH_SECONDS or website_host_paused():
        return
    url = hf_url()
    token = hf_token()
    if hf_rejected_token[0] is not None and token == hf_rejected_token[0]:
        return
    hf_last_fetch = time.time()
    hf_fetch_running = True
    Thread(target=_hf_fetch, args=(url, token), daemon=True).start()


def hf_transmit(contact, settings, text=None):
    """Start sending one encrypted message from this sub."""
    global hf_serial, multiplayer_last_state_broadcast
    hf_serial += 1
    if text is None:
        text = hf_comms.fill_message(random.choice(settings["messages"]), contact.name, hf_serial)
    transmission = {
        "id": uuid.uuid4().hex,
        "time": time.time(),
        "duration": float(settings["transmitSeconds"]),
        "stop": None,  # seconds in, if the sub breaks off early
        "frequency": random.choice(settings["frequencyKhz"]),
        "cipher": hf_comms.encrypt(text, settings["key"]),
        "lat": float(contact.contact_lat),
        "lon": float(contact.contact_long),
        "rangeNm": settings["rangeNm"],
    }
    hf_transmissions.append(transmission)
    del hf_transmissions[:-50]
    contact.hf_transmission = transmission
    multiplayer_last_state_broadcast = 0.0


def hf_stop_transmission(contact):
    """The sub broke off: only what was already sent can be received."""
    global multiplayer_last_state_broadcast
    transmission = getattr(contact, "hf_transmission", None)
    if transmission is not None and transmission["stop"] is None:
        elapsed = time.time() - transmission["time"]
        if elapsed < transmission["duration"]:
            transmission["stop"] = elapsed
            multiplayer_last_state_broadcast = 0.0


def hf_shared_transmissions():
    """What the host sends other players. Age, not clock time: clocks differ."""
    now = time.time()
    recent = [t for t in hf_transmissions if now - t["time"] < t["duration"] + 30.0]
    return [dict(t, age=now - t["time"]) for t in recent[-5:]]


def hf_receive(transmission, age=None):
    """Start (or update) receiving a signal if this aircraft is in range."""
    global hf_unread
    try:
        message_id = str(transmission["id"])
        now = time.time()
        elapsed = float(age) if age is not None else now - float(transmission["time"])
        duration = max(1.0, float(transmission["duration"]))
        stop = transmission.get("stop")
        stop = None if stop is None else float(stop)
        existing = next((item for item in hf_received if item["id"] == message_id), None)
        if existing is not None:
            existing["stop"] = stop
            return False
        if elapsed >= (duration if stop is None else min(duration, stop)):
            return False  # already over
        if float(transmission["frequency"]) < HF_TUNE_LIMITS[0] and not player_is_submarine():
            return False  # no VLF aerial
        position = current_player_lat_lon_for_mp()
        if position is None:
            return False
        distance = haversine(position[0], position[1], float(transmission["lat"]), float(transmission["lon"]))
        max_range = max(1.0, float(transmission["rangeNm"]))
        if distance > max_range:
            return False  # may still fly into range before it ends
        cipher = str(transmission["cipher"])
        hf_received.insert(0, {
            "id": message_id,
            "start": now - elapsed,
            "duration": duration,
            "stop": stop,
            "frequency": float(transmission["frequency"]),
            "signal": max(1, min(5, 5 - int(5 * distance / max_range))),
            "cipher": cipher,
            "own": transmission.get("origin") == MULTIPLAYER_ID,
            # Anything sent before we came into range was missed.
            "missed": hf_audio.characters_sent(len(cipher), elapsed, duration),
        })
    except (KeyError, TypeError, ValueError):
        return False
    del hf_received[200:]
    if transmission.get("origin") == MULTIPLAYER_ID:
        hf_received[0]["missed"] = 0
        return True  # our own order going out
    if transmission.get("quiet"):
        return True  # a repeat of one already announced
    if display_mode != "RECEIVERS":
        hf_unread += 1
    play_alert(hf_alert_sound)
    notify(f"{'VLF' if float(transmission['frequency']) < 300 else 'HF'} signal on {float(transmission['frequency']):.1f} kHz", "info")
    return True


def hf_state_of(item):
    """(elapsed, label, colour) for one received signal."""
    elapsed = time.time() - item["start"]
    if item["stop"] is not None and elapsed >= item["stop"]:
        return item["stop"], "CUT OFF", TAC_AMBER
    if elapsed >= item["duration"]:
        return item["duration"], "INCOMPLETE" if item["missed"] else "COMPLETE", TAC_AMBER if item["missed"] else TAC_DIM
    return elapsed, "RECEIVING", TAC_GREEN


def hf_text(item):
    """The message as received so far. Dashes mark letters that were missed."""
    sent = hf_audio.characters_sent(len(item["cipher"]), hf_state_of(item)[0], item["duration"])
    text = item["cipher"][:sent]
    missed = min(item["missed"], sent)
    return "".join(c if c == " " else "-" for c in text[:missed]) + text[missed:]


# --- Tuning and live audio ---
HF_TUNE_LIMITS = (3000.0, 3000000.0)  # HF to UHF
VLF_TUNE_MIN = 10.0  # only submarines have a VLF aerial
HF_CHUNK_SECONDS = 0.2
hf_tuned_khz = 8520.0
hf_listening = False
hf_receiver = hf_audio.Receiver(ALERT_RATE)
hf_audio_clock = 0.0
hf_audio_channel = None
if pygame.mixer.get_init() and not DEDICATED_HOST_MODE:
    pygame.mixer.set_num_channels(max(16, pygame.mixer.get_num_channels()))
    hf_audio_channel = pygame.mixer.Channel(15)


def hf_tune(khz):
    global hf_tuned_khz
    lowest = VLF_TUNE_MIN if player_is_submarine() else HF_TUNE_LIMITS[0]
    hf_tuned_khz = round(max(lowest, min(HF_TUNE_LIMITS[1], float(khz))), 1)
    hf_tune_entry.set_text(f"{hf_tuned_khz:.1f}")


def hf_tune_to(item):
    """Tune to a signal and start listening to it."""
    hf_tune(item["frequency"])
    hf_select(item["id"])
    set_hf_listening(True)


def stop_hf_audio():
    # Stopping starts the queued sound, so stop until nothing is left.
    for _ in range(3):
        if hf_audio_channel is None or not hf_audio_channel.get_busy():
            return
        hf_audio_channel.stop()


def set_hf_listening(on):
    global hf_listening
    hf_listening = bool(on)
    if not hf_listening:
        stop_hf_audio()


def update_hf_radio():
    """Receive new signals, and keep the live audio and viewer fed."""
    global hf_audio_clock
    for transmission in hf_transmissions[-10:]:
        hf_receive(transmission)
    if in_menu:
        stop_hf_audio()
        return
    if not hf_listening and display_mode != "RECEIVERS":
        return
    now = time.time()
    if abs(hf_audio_clock - now) > 1.0:
        hf_audio_clock = now
    # Stay about two chunks ahead, so a slow frame does not break the sound.
    made = 0
    while made < 3:
        playing = hf_listening and hf_audio_channel is not None
        if playing and hf_audio_channel.get_busy():
            if hf_audio_channel.get_queue() is not None:
                break
        elif hf_audio_clock > now + HF_CHUNK_SECONDS:
            break
        chunk = hf_receiver.chunk(hf_tuned_khz, hf_received[:20], hf_audio_clock, HF_CHUNK_SECONDS)
        hf_audio_clock += HF_CHUNK_SECONDS
        made += 1
        if playing:
            sound = pygame.sndarray.make_sound(audio_to_mixer(chunk * 0.6 * master_sound_level))
            if hf_audio_channel.get_busy():
                hf_audio_channel.queue(sound)
            else:
                hf_audio_channel.play(sound)


# --- Orders to submarines ---
# An order waits with the host until the submarine it is for is up and listening.
# The host finds that out by trying each submarine's own key, as the sub would.
HF_LISTEN_SECONDS = 15.0
HF_ORDER_SECONDS = 20.0
HF_ORDER_LIFE_SECONDS = 7200.0
HF_ORDER_LIMIT = 40
hf_order_queue = []  # host only
hf_order_status = []  # for the ORDERS screen: newest first


def hf_queue_order(order):
    """Host: check and hold one order."""
    try:
        cipher = str(order["cipher"])
        entry = {
            "id": str(order["id"])[:64],
            "origin": str(order.get("origin", ""))[:64],
            "cipher": cipher,
            "frequency": float(order["frequency"]),
            "lat": float(order["lat"]),
            "lon": float(order["lon"]),
            "created": time.time(),
            "status": "WAITING",
        }
    except (KeyError, TypeError, ValueError):
        return False
    if not re.fullmatch(r"[A-Z ]{15,4000}", cipher) or not 3000 <= entry["frequency"] <= 30000:
        return False
    if not (-90 <= entry["lat"] <= 90 and -180 <= entry["lon"] <= 180):
        return False
    if any(item["id"] == entry["id"] for item in hf_order_queue):
        return False
    hf_order_queue.append(entry)
    waiting = [item for item in hf_order_queue if item["status"] == "WAITING"]
    if len(waiting) > HF_ORDER_LIMIT:
        hf_order_queue.remove(waiting[0])
    return True


def hf_cancel_order(order_id, origin):
    for item in hf_order_queue:
        if item["id"] == order_id and item["origin"] == origin and item["status"] == "WAITING":
            item["status"] = "CANCELLED"
            return True
    return False


def apply_multiplayer_hf_order(packet):
    origin = str(packet.get("id", ""))
    if packet.get("cancel"):
        hf_cancel_order(str(packet["cancel"]), origin)
    elif isinstance(packet.get("order"), dict):
        hf_queue_order(dict(packet["order"], origin=origin))


def hf_send_order_packet(action="hf_order", **content):
    if multiplayer_role != "JOIN":
        return False
    sock = ensure_multiplayer_socket()
    if sock is None or multiplayer_host_seen is None:
        return False
    packet = dict({"kind": "vASW-action", "id": MULTIPLAYER_ID, "action": action}, **content)
    try:
        return bool(send_multiplayer_action_payload(sock, json.dumps(packet).encode("utf-8"), "HF order"))
    except OSError:
        return False


def hf_expire_orders():
    now = time.time()
    for item in hf_order_queue:
        if item["status"] == "WAITING" and now - item["created"] > HF_ORDER_LIFE_SECONDS:
            item["status"] = "EXPIRED"
    hf_order_queue[:] = [i for i in hf_order_queue if i["status"] in ("WAITING", "SENDING") or now - i["created"] < HF_ORDER_LIFE_SECONDS + 600][-100:]


def hf_order_for(contact, sub):
    """The oldest waiting order this sub can hear, decrypt and is named in."""
    for item in hf_order_queue:
        if item["status"] != "WAITING" or contact.hf_orders_tried.get(item["id"]):
            continue
        if not any(abs(item["frequency"] - frequency) <= 0.2 for frequency in sub["frequencyKhz"]):
            continue
        if haversine(item["lat"], item["lon"], contact.contact_lat, contact.contact_long) > sub["rangeNm"]:
            continue
        try:
            orders = hf_orders.parse_message(hf_comms.decrypt(item["cipher"], sub["key"]), contact.name)
        except ValueError:
            orders = None
        if orders is None:
            contact.hf_orders_tried[item["id"]] = True
            continue
        return item, orders
    return None


def hf_start_receiving(contact, sub, now):
    """If an order is waiting for this sub, send it now. True if it started."""
    global multiplayer_last_state_broadcast
    if not hasattr(contact, "hf_orders_tried"):
        contact.hf_orders_tried = {}
    found = hf_order_for(contact, sub)
    if found is None:
        return False
    item, orders = found
    item["status"] = "SENDING"
    transmission = {
        "id": uuid.uuid4().hex, "time": now, "duration": HF_ORDER_SECONDS, "stop": None,
        "frequency": item["frequency"], "cipher": item["cipher"], "origin": item["origin"],
        "lat": item["lat"], "lon": item["lon"], "rangeNm": sub["rangeNm"],
    }
    hf_transmissions.append(transmission)
    del hf_transmissions[:-50]
    contact.hf_transmission = transmission
    contact.hf_receiving = (item, orders)
    contact.hf_receive_until = now + HF_ORDER_SECONDS
    contact.hf_state = "RECEIVING"
    multiplayer_last_state_broadcast = 0.0
    return True


def hf_obey(contact, sub, orders):
    """Carry out received orders."""
    if any(key in orders for key in ("course", "proceed", "base", "speed")):
        contact.website_plan = None  # ordered away from the website's timing
        contact.website_left = True
    if "course" in orders or "proceed" in orders or "base" in orders or orders.get("speed") == 0.0:
        contact.website_route = []
        contact.sea_route_request = None
    if "course" in orders:
        contact.desired_bearing = float(orders["course"])
    if "proceed" in orders:
        contact.website_route = [orders["proceed"]]
        contact.website_route_index = 0
        contact.website_route_loop = False
        request_sea_route(contact, [orders["proceed"]])
    if "base" in orders:
        request_sea_route(contact, vlf_base(contact))
    if "proceed" in orders or "base" in orders:
        if float(getattr(contact, "original_speed", 0.0) or 0.0) < 1.0 and "speed" not in orders:
            contact.original_speed = contact.target_speed = 5.0
    if "speed" in orders:
        contact.original_speed = contact.target_speed = float(orders["speed"])
    if "depthChange" in orders:
        # Counted from where the sub was told to be, or from before it came up to use HF.
        start = getattr(contact, "vlf_depth", None)
        if start is None:
            start = contact.depth if getattr(contact, "hf_state", "IDLE") == "IDLE" else contact.hf_home_depth
        start = float(start or 0.0)
        shallowest = min(start, sub["periscopeDepthM"])
        orders = dict(orders, depth=max(shallowest, min(600.0, start + orders["depthChange"])))
    if "depth" in orders:
        depth = sub["periscopeDepthM"] if orders["depth"] == "periscope" else float(orders["depth"])
        contact.hf_home_depth = depth
        contact.hf_ordered_depth = depth
        contact.vlf_depth = depth
    if "silent" in orders:
        contact.hf_silent = bool(orders["silent"])
    if "reportMinutes" in orders:
        contact.hf_report_minutes = float(orders["reportMinutes"]) or None
        contact.hf_last_at = time.time()  # count the new spacing from now


# --- VLF broadcasts (DOWNLINK) ---
# An aircraft sends an encrypted request to a ground station on HF. The station
# answers on HF, then broadcasts the message several times on VLF, which a sub
# can hear without coming up. Everything here runs on the host.
vlf_queue = []
vlf_status = []  # this aircraft's requests, newest first
vlf_serial = random.randint(0, 899)
VLF_HF_RANGE_NM = 1500.0  # big ground aerials
VLF_LIMIT = 20
VLF_ACTIVE = ("UPLINK", "QUEUED", "ON AIR")
sea_route_results = Queue()


def vlf_hf_range():
    return max(VLF_HF_RANGE_NM, hf_settings()["rangeNm"])


def vlf_transmit(station_name, now, duration, cipher, frequency, range_nm, position=None, **extra):
    """Put one transmission on the air, from the station unless a position is given."""
    global multiplayer_last_state_broadcast
    station = vlf_comms.STATIONS[station_name]
    lat, lon = position or (station["lat"], station["lon"])
    hf_transmissions.append(dict({
        "id": uuid.uuid4().hex, "time": now, "duration": duration, "stop": None, "frequency": frequency,
        "cipher": cipher, "lat": lat, "lon": lon, "rangeNm": range_nm,
    }, **extra))
    del hf_transmissions[:-50]
    multiplayer_last_state_broadcast = 0.0


def vlf_request(request):
    """Host: an aircraft starts sending a request to a ground station."""
    try:
        entry = {
            "id": str(request["id"])[:64], "origin": str(request.get("origin", ""))[:64],
            "station": str(request["station"]), "cipher": str(request["cipher"]),
            "lat": float(request["lat"]), "lon": float(request["lon"]),
        }
    except (KeyError, TypeError, ValueError):
        return False
    station = vlf_comms.STATIONS.get(entry["station"])
    if station is None or not re.fullmatch(r"[A-Z ]{15,4000}", entry["cipher"]):
        return False
    if not (-90 <= entry["lat"] <= 90 and -180 <= entry["lon"] <= 180):
        return False
    if haversine(entry["lat"], entry["lon"], station["lat"], station["lon"]) > vlf_hf_range():
        return False
    busy = [item for item in vlf_queue if item["state"] in VLF_ACTIVE]
    if len(busy) >= VLF_LIMIT or any(item["id"] == entry["id"] for item in vlf_queue):
        return False
    now = time.time()
    entry.update(
        state="UPLINK", status="UPLINK", next_at=now + vlf_comms.UPLINK_SECONDS, count=0, listeners=[],
        key=None, sub="", serial="", heard=False, air_id=None
    )
    finished = [item for item in vlf_queue if item["state"] not in VLF_ACTIVE]
    for item in finished[:-20]:
        vlf_queue.remove(item)
    vlf_queue.append(entry)
    vlf_transmit(
        entry["station"], now, vlf_comms.UPLINK_SECONDS, entry["cipher"], station["hfKhz"], vlf_hf_range(),
        (entry["lat"], entry["lon"]), origin=entry["origin"]
    )
    entry["air_id"] = hf_transmissions[-1]["id"]
    return True


def vlf_set_state(entry, state, status=None):
    global multiplayer_last_state_broadcast
    entry["state"] = state
    entry["status"] = status or state
    multiplayer_last_state_broadcast = 0.0


def vlf_reply(entry, now, *lines):
    """The station answers the aircraft on HF. It comes up in RECEIVERS."""
    key = entry["key"] or hf_settings()["key"]
    text = vlf_comms.station_reply(entry["station"], entry["serial"], entry["sub"], lines)
    station = vlf_comms.STATIONS[entry["station"]]
    vlf_transmit(entry["station"], now, vlf_comms.REPLY_SECONDS, hf_comms.encrypt(text, key), station["hfKhz"], vlf_hf_range())


def vlf_read_request(entry):
    """The station tries the keys it holds. True if it can read the request."""
    settings = hf_settings()
    keys = [settings["key"]] + [hf_comms.settings_for_sub(settings, name)["key"] for name in settings["submarines"]]
    for key in dict.fromkeys(keys):
        try:
            message = vlf_comms.read_message(hf_comms.decrypt(entry["cipher"], key))
        except ValueError:
            continue
        if message is not None and message[0] == entry["station"]:
            entry.update(key=key, serial=message[1], sub=message[2])
            return True
    return False


def vlf_cancel(request_id, origin):
    now = time.time()
    for entry in vlf_queue:
        if entry["id"] != request_id or entry["origin"] != origin or entry["state"] not in VLF_ACTIVE:
            continue
        before = entry["state"]
        on_air = next((t for t in hf_transmissions if t["id"] == entry["air_id"]), None)
        if before != "QUEUED" and on_air is not None and now - on_air["time"] < on_air["duration"]:
            on_air["stop"] = now - on_air["time"]
        vlf_set_state(entry, "CANCELLED")
        if before != "UPLINK":  # otherwise the station never got all of it, so it does not answer
            finished = entry["count"] - (before == "ON AIR")
            vlf_reply(entry, now, "CANCELLED.", f"BROADCAST {finished} TIMES.")
        return True
    return False


def apply_multiplayer_vlf(packet):
    origin = str(packet.get("id", ""))
    if packet.get("cancel"):
        vlf_cancel(str(packet["cancel"]), origin)
    elif isinstance(packet.get("request"), dict):
        vlf_request(dict(packet["request"], origin=origin))


def vlf_can_hear(contact, station):
    if not contact_is_submarine(contact) or (player_is_submarine() and contact.track_number == ownship_control_contact_track):
        return False
    return vlf_comms.can_hear(
        float(contact.depth or 0.0), float(contact.speed or 0.0),
        haversine(contact.contact_lat, contact.contact_long, station["lat"], station["lon"]),
        getattr(contact, "behaviour_state", "NORMAL") == "EVADING"
    )


def vlf_deliver(entry):
    """A whole broadcast went out: subs that heard all of it act on it, once."""
    settings = hf_settings()
    for contact in entry["listeners"]:
        if not hasattr(contact, "vlf_done"):
            contact.vlf_done = set()
        if entry["id"] in contact.vlf_done:
            continue
        sub = hf_comms.settings_for_sub(settings, contact.name)
        try:
            orders = vlf_comms.parse_message(hf_comms.decrypt(entry["cipher"], sub["key"]), contact.name)
        except ValueError:
            orders = None
        if orders is None:
            continue
        contact.vlf_done.add(entry["id"])
        hf_obey(contact, sub, orders)
        if orders.get("acknowledge") or orders.get("report"):
            contact.hf_reply = orders


def update_vlf(now):
    for entry in vlf_queue:
        if entry["state"] not in VLF_ACTIVE:
            continue
        station = vlf_comms.STATIONS[entry["station"]]
        if entry["state"] == "ON AIR":
            entry["listeners"] = [c for c in entry["listeners"] if c in contacts and vlf_can_hear(c, station)]
        if now < entry["next_at"]:
            continue
        if entry["state"] == "UPLINK":
            # A short pause while the station reads it, then the answer.
            if not entry["heard"]:
                entry["heard"] = True
                entry["next_at"] = now + 3.0
            elif vlf_read_request(entry):
                ahead = sum(1 for item in vlf_queue if item["station"] == entry["station"] and item["state"] in ("QUEUED", "ON AIR"))
                entry["next_at"] = now + vlf_comms.REPLY_SECONDS + 5.0
                start = datetime.datetime.fromtimestamp(entry["next_at"], datetime.timezone.utc)
                vlf_set_state(entry, "QUEUED")
                lines = ["RECEIVED.", f"WILL BROADCAST {vlf_comms.BROADCASTS} TIMES ON {station['vlfKhz']:.1f} KHZ FROM {start:%H%M}Z."]
                if ahead:
                    lines.append(f"{ahead} OTHER MESSAGES BEING SENT.")
                vlf_reply(entry, now, *lines)
            else:
                vlf_set_state(entry, "NOT READABLE")
                vlf_reply(entry, now, "NOT READABLE.", "CHECK KEY AND SEND AGAIN.")
        elif entry["state"] == "QUEUED":
            if any(item["state"] == "ON AIR" and item["station"] == entry["station"] for item in vlf_queue):
                continue
            entry["count"] += 1
            entry["next_at"] = now + vlf_comms.BROADCAST_SECONDS
            entry["listeners"] = [c for c in contacts if vlf_can_hear(c, station)]
            vlf_set_state(entry, "ON AIR", f"ON AIR {entry['count']}/{vlf_comms.BROADCASTS}")
            vlf_transmit(
                entry["station"], now, vlf_comms.BROADCAST_SECONDS, entry["cipher"], station["vlfKhz"],
                vlf_comms.VLF_RANGE_NM, quiet=entry["count"] > 1
            )
            entry["air_id"] = hf_transmissions[-1]["id"]
        else:
            vlf_deliver(entry)
            entry["listeners"] = []
            if entry["count"] >= vlf_comms.BROADCASTS:
                vlf_set_state(entry, "SENT")
                vlf_reply(entry, now, "COMPLETE.", f"BROADCAST {entry['count']} TIMES ON {station['vlfKhz']:.1f} KHZ.")
            else:
                entry["next_at"] = now + vlf_comms.BROADCAST_GAP_SECONDS
                vlf_set_state(entry, "QUEUED", f"SENT {entry['count']}/{vlf_comms.BROADCASTS}")


def vlf_base(contact):
    """Points leading into this sub's base."""
    cfg = globals().get("config", {})
    section = cfg.get("vlf", {}) if isinstance(cfg, dict) else {}
    custom = section.get("bases", {}) if isinstance(section, dict) else {}
    bases = dict(vlf_comms.BASES)
    for name, points in custom.items() if isinstance(custom, dict) else ():
        try:
            points = [(float(point[0]), float(point[1])) for point in points]
        except (TypeError, ValueError, IndexError, KeyError):
            continue
        if points and all(-85 <= a <= 85 and -180 <= b <= 180 for a, b in points):
            bases[str(name).upper()] = points
    team = str(getattr(contact, "team", "") or "").upper()
    if team in bases:
        return bases[team]
    return min(bases.values(), key=lambda points: haversine(contact.contact_lat, contact.contact_long, *points[0]))


def request_sea_route(contact, points):
    """Find a way round land in the background, then follow it."""
    request = contact.sea_route_request = uuid.uuid4().hex
    start = (float(contact.contact_lat), float(contact.contact_long))

    def work():
        try:
            route = sea_route.find_route(start, points[0], land_polygons)
        except Exception as exc:
            print(f"Sea route failed: {exc}")
            route = None
        sea_route_results.put((contact, request, route and route + list(points[1:])))

    Thread(target=work, daemon=True).start()


def apply_sea_routes():
    while not sea_route_results.empty():
        contact, request, route = sea_route_results.get()
        if getattr(contact, "sea_route_request", None) != request:
            continue  # ordered elsewhere since
        contact.sea_route_request = None
        if route:
            contact.website_route = route
            contact.website_route_index = 0
            contact.website_route_loop = False
        else:
            print(f"{contact.name}: no way there by sea was found")


def update_hf_submarines(dt_seconds):
    """Bring subs up to periscope depth to transmit, then take them back down."""
    if multiplayer_role == "JOIN" or (in_menu and not multiplayer_is_host_role()):
        return
    settings = hf_settings()
    now = time.time()
    hf_expire_orders()
    update_vlf(now)
    apply_sea_routes()
    for contact in contacts:
        if not contact_is_submarine(contact):
            continue
        if getattr(contact, "surfaced", False) and float(contact.depth or 0.0) > 3.0:
            contact.surfaced = False
        elif float(contact.depth or 0.0) <= 1.0 and getattr(contact, "hf_ordered_depth", None) == 0.0:
            contact.surfaced = True
        if player_is_submarine() and contact.track_number == ownship_control_contact_track:
            continue  # the player drives this one
        sub = hf_comms.settings_for_sub(settings, contact.name)
        state = getattr(contact, "hf_state", "IDLE")
        interval = (getattr(contact, "hf_report_minutes", None) or sub["intervalMinutes"]) * 60.0
        if not hasattr(contact, "hf_last_at"):
            # Spread the first messages out so subs don't all come up together.
            contact.hf_last_at = now - interval * random.uniform(0.0, 0.9)
        threatened = getattr(contact, "behaviour_state", "NORMAL") in ("EVADING", "SILENT")

        replying = getattr(contact, "hf_reply", None) is not None and sub["enabled"]
        if state == "IDLE" and not threatened and getattr(contact, "vlf_depth", None) is not None and not replying:
            contact.hf_home_depth = contact.vlf_depth
            contact.hf_state = state = "DIVING"  # or rising: go to the ordered depth

        if state == "IDLE":
            if not sub["enabled"] or threatened or now < getattr(contact, "hf_retry_at", 0.0):
                continue
            if replying or now - contact.hf_last_at >= interval:
                if not replying:
                    contact.hf_last_at = now
                contact.hf_home_depth = float(getattr(contact, "hf_ordered_depth", None) if getattr(contact, "hf_ordered_depth", None) is not None else max(float(contact.depth or 0.0), sub["periscopeDepthM"]))
                contact.hf_state = state = "RISING"
            elif float(contact.depth or 0.0) <= sub["periscopeDepthM"] + 2.0:
                # Already shallow enough to hear: take an order at any time.
                contact.hf_home_depth = float(contact.depth or 0.0)
                if not hf_start_receiving(contact, sub, now):
                    continue
                state = "RECEIVING"
            else:
                continue

        if state in ("RISING", "TRANSMITTING", "LISTENING", "RECEIVING") and (threatened or not sub["enabled"]):
            # Detected or switched off: break off and go back down.
            hf_stop_transmission(contact)
            if state == "RECEIVING":
                contact.hf_receiving[0]["status"] = "WAITING"  # try again next time it is up
            contact.hf_state = state = "DIVING"
            contact.hf_retry_at = now + HF_RETRY_SECONDS
            if threatened:
                contact.hf_last_at = now - interval  # try again once it is safe

        # A sub already ordered shallower than periscope depth stays there.
        goal = contact.hf_home_depth if state == "DIVING" else min(sub["periscopeDepthM"], contact.hf_home_depth)
        limit = getattr(contact, "depth_limit", None)
        if limit is not None and goal > limit:
            if state == "DIVING":  # carry on down once the water is deep enough
                contact.wanted_depth = max(float(getattr(contact, "wanted_depth", None) or 0.0), goal)
            goal = limit
        if state == "DIVING" and threatened:
            # Escape manoeuvres control the depth; just make sure it is heading down.
            contact.target_depth = max(float(getattr(contact, "target_depth", 0.0) or 0.0), goal)
            contact.hf_state = "IDLE"
            continue
        contact.depth = approach_value(float(contact.depth or 0.0), goal, HF_DEPTH_RATE_MPS * max(0.0, dt_seconds))
        contact.target_depth = contact.depth
        if state == "RISING" and abs(contact.depth - goal) < 0.5:
            if replying:
                reply, contact.hf_reply = contact.hf_reply, None
                contact.hf_state = "TRANSMITTING"
                contact.hf_transmit_until = now + sub["transmitSeconds"]
                hf_transmit(contact, sub, hf_orders.build_reply(
                    contact.name, reply, (contact.contact_lat, contact.contact_long),
                    float(contact.bearing) % 360, float(contact.speed), float(contact.depth), hf_serial + 1
                ))
            elif getattr(contact, "hf_silent", False):
                contact.hf_state = "LISTENING"
                contact.hf_listen_until = now + HF_LISTEN_SECONDS
            else:
                contact.hf_state = "TRANSMITTING"
                contact.hf_transmit_until = now + sub["transmitSeconds"]
                hf_transmit(contact, sub)
        elif state == "TRANSMITTING" and now >= contact.hf_transmit_until:
            contact.hf_state = "LISTENING"
            contact.hf_listen_until = now + HF_LISTEN_SECONDS
        elif state == "LISTENING":
            if not hf_start_receiving(contact, sub, now) and now >= contact.hf_listen_until:
                contact.hf_state = "DIVING"
        elif state == "RECEIVING" and now >= contact.hf_receive_until:
            item, orders = contact.hf_receiving
            item["status"] = "SENT"
            contact.hf_orders_tried[item["id"]] = True
            hf_obey(contact, sub, orders)
            if orders.get("acknowledge") or orders.get("report"):
                reply = hf_orders.build_reply(
                    contact.name, orders, (contact.contact_lat, contact.contact_long),
                    float(contact.bearing) % 360, float(contact.speed), float(contact.depth), hf_serial + 1
                )
                contact.hf_state = "TRANSMITTING"
                contact.hf_transmit_until = now + sub["transmitSeconds"]
                hf_transmit(contact, sub, reply)
            else:
                contact.hf_state = "LISTENING"
                contact.hf_listen_until = now + HF_LISTEN_SECONDS
        elif state == "DIVING" and abs(contact.depth - goal) < 0.5:
            contact.hf_state = "IDLE"
            contact.vlf_depth = None


# --- Tabs ---

hf_receivers_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1640, 10), (104, 28)), text="RECEIVERS", manager=manager
)
hf_decrypt_mode_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1750, 10), (104, 28)), text="HF DECRYPT", manager=manager
)
hf_cipher_entry = pygame_gui.elements.UITextEntryBox(
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 24, 122), (INTERNAL_WIDTH - LEFT_PANEL_WIDTH - 48, 220)),
    initial_text="", manager=manager
)
hf_key_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 24, 384), (360, 34)), manager=manager
)
hf_decrypt_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 400, 384), (140, 34)), text="DECRYPT", manager=manager
)
hf_clear_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 556, 384), (110, 34)), text="CLEAR", manager=manager
)
hf_tune_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 86, 88), (96, 30)), manager=manager
)
hf_tune_entry.set_allowed_characters(list("0123456789."))
hf_tune_entry.set_text(f"{hf_tuned_khz:.1f}")
hf_orders_mode_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1560, 10), (72, 28)), text="ORDERS", manager=manager
)


def _order_entry(x, width, text=""):
    entry = pygame_gui.elements.UITextEntryLine(
        relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + x, 106), (width, 30)), manager=manager
    )
    entry.set_text(text)
    return entry


order_to_entry = _order_entry(24, 190)
order_from_entry = _order_entry(226, 160, MULTIPLAYER_CALLSIGN)
order_precedence_dropdown = force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
    options_list=list(hf_orders.PRECEDENCE), starting_option="IMMEDIATE",
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 398, 106), (150, 30)), manager=manager, expansion_height_limit=220
))
order_frequency_entry = _order_entry(560, 100, f"{hf_tuned_khz:.1f}")
order_key_entry = _order_entry(672, 190)
order_type_dropdown = force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
    options_list=hf_orders.MENU, starting_option="SURFACE",
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 24, 174), (290, 30)), manager=manager, expansion_height_limit=460
), 460)
order_value_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 326, 174), (400, 30)), manager=manager
)
order_widgets = (
    order_to_entry, order_from_entry, order_precedence_dropdown, order_frequency_entry,
    order_key_entry, order_type_dropdown, order_value_entry
)
vlf_mode_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1470, 10), (84, 28)), text="DOWNLINK", manager=manager
)
dipper_mode_button = pygame_gui.elements.UIButton(
    relative_rect=pygame.Rect((1400, 10), (64, 28)), text="DIPPER", manager=manager
)
vlf_station_dropdown = force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
    options_list=list(vlf_comms.STATIONS), starting_option="ANTHORN",
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 24, 106), (170, 30)), manager=manager, expansion_height_limit=220
))
vlf_to_entry = _order_entry(206, 220)
vlf_key_entry = _order_entry(438, 220)
vlf_word_dropdown = force_dropdown_down(pygame_gui.elements.UIDropDownMenu(
    options_list=vlf_comms.MENU, starting_option=vlf_comms.MENU[0],
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 24, 174), (290, 30)), manager=manager, expansion_height_limit=460
), 460)
vlf_value_entry = pygame_gui.elements.UITextEntryLine(
    relative_rect=pygame.Rect((LEFT_PANEL_WIDTH + 326, 174), (400, 30)), manager=manager
)
vlf_widgets = (vlf_station_dropdown, vlf_to_entry, vlf_key_entry, vlf_word_dropdown, vlf_value_entry)
hf_tab_buttons = (hf_receivers_button, hf_decrypt_mode_button, hf_orders_mode_button, vlf_mode_button, dipper_mode_button)
hf_decrypt_widgets = (hf_cipher_entry, hf_key_entry, hf_decrypt_button, hf_clear_button)
for _hf_widget in hf_tab_buttons + hf_decrypt_widgets + (hf_tune_entry,) + order_widgets + vlf_widgets:
    _hf_widget.hide()
    register_ui_element(_hf_widget, _hf_widget.relative_rect)


def sync_hf_controls():
    """Show the tab buttons in game, and the decrypt fields only on that tab."""
    global hf_controls_state
    state = (in_menu, display_mode, canvas_width, hf_unread, MULTIPLAYER_PLAYER_TYPE)
    if state == hf_controls_state:
        return
    hf_controls_state = state
    hf_receivers_button.set_text(f"RECEIVERS ({hf_unread})" if hf_unread else "RECEIVERS")
    for element in hf_tab_buttons:
        element.hide() if in_menu else element.show()
    cipher_width = canvas_width - LEFT_PANEL_WIDTH - 48
    if hf_cipher_entry.relative_rect.width != cipher_width:
        hf_cipher_entry.set_dimensions((cipher_width, 220))
    for element in hf_decrypt_widgets:
        element.show() if not in_menu and display_mode == "HF" else element.hide()
    hf_tune_entry.show() if not in_menu and display_mode == "RECEIVERS" else hf_tune_entry.hide()
    for element in order_widgets:
        element.show() if not in_menu and display_mode == "ORDERS" else element.hide()
    for element in vlf_widgets:
        element.show() if not in_menu and display_mode == "DOWNLINK" else element.hide()
    update_nav_control_visibility()


def open_hf_tab(mode):
    global display_mode, hf_unread, hf_scroll, selected_contact, contact_context_user_closed
    display_mode = mode
    if mode == "RECEIVERS":
        hf_unread = 0
        hf_scroll = 0
    selected_contact = None
    contact_context_user_closed = True
    hide_contact_context_controls()
    update_nav_control_visibility()
    sync_display_mode_control_visibility()


def hf_run_decrypt():
    global hf_output, hf_output_error
    try:
        hf_output = hf_comms.decrypt(hf_cipher_entry.get_text(), hf_key_entry.get_text())
        hf_output_error = ""
    except ValueError as exc:
        hf_output, hf_output_error = "", str(exc)


def hf_clear():
    global hf_output, hf_output_error
    hf_cipher_entry.set_text("")
    hf_key_entry.set_text("")
    hf_output = hf_output_error = ""


def hf_selected_message():
    return next((item for item in hf_received if item["id"] == hf_selected_id), None)


def hf_copy(text, label):
    try:
        pygame.scrap.put_text(text)
        notify(f"{label} copied", "ok")
    except Exception as exc:
        notify(f"Could not copy: {exc}", "warn")


def hf_send_to_decrypt(message):
    global hf_output, hf_output_error
    hf_cipher_entry.set_text(hf_text(message))
    hf_output = hf_output_error = ""
    open_hf_tab("HF")


def hf_select(message_id):
    global hf_selected_id
    hf_selected_id = message_id


def handle_hf_tab_event(event):
    """Clicks and scrolling on the HF tabs, so they never reach the map."""
    global hf_scroll
    if display_mode in ("ORDERS", "DOWNLINK") and event.type in (pygame.MOUSEBUTTONDOWN, pygame.MOUSEBUTTONUP, pygame.MOUSEWHEEL):
        # An open list belongs to pygame_gui, and must not click what is under it.
        if any(menu.current_state is menu.menu_states["expanded"] for menu in (order_precedence_dropdown, order_type_dropdown, vlf_station_dropdown, vlf_word_dropdown)):
            manager.process_events(ui_event_for_internal_canvas(event))
            return True
    if event.type == pygame.MOUSEWHEEL:
        if internal_pos_on_right_display(internal_mouse_pos(pygame.mouse.get_pos())):
            if point_over_visible_ui(pygame.mouse.get_pos()):
                return False
            position = internal_mouse_pos(pygame.mouse.get_pos())
            if display_mode == "RECEIVERS" and hf_view_rect.collidepoint(position.x - LEFT_PANEL_WIDTH, position.y):
                hf_tune(hf_tuned_khz + event.y * 0.1)
            elif display_mode == "DIPPER":
                zoom_dipper_view(event.y, position.x - LEFT_PANEL_WIDTH, position.y)
            else:
                hf_scroll -= event.y * 40
            return True
        return False
    if event.type != pygame.MOUSEBUTTONDOWN:
        return False
    position = internal_mouse_pos(event.pos)
    if not internal_pos_on_right_display(position) or point_over_visible_ui(event.pos):
        return False
    for rect, action in hf_buttons:
        if event.button == 1 and rect.collidepoint(position):
            action()
            break
    hf_cipher_entry.unfocus()
    hf_key_entry.unfocus()
    hf_tune_entry.unfocus()
    for entry in order_widgets + vlf_widgets:
        if isinstance(entry, pygame_gui.elements.UITextEntryLine):
            entry.unfocus()
    return True


def hf_wrap(text, text_font, width):
    """Wrap to the width, keeping the message's own line breaks."""
    lines = []
    for source_line in text.split("\n"):
        line = ""
        for word in source_line.split(" "):
            candidate = f"{line} {word}" if line else word
            if line and text_font.size(candidate)[0] > width:
                lines.append(line)
                line = word
            else:
                line = candidate
        lines.append(line)
    return lines


def hf_draw_button(surface, rect, label, action):
    position = internal_mouse_pos(pygame.mouse.get_pos()) - pygame.Vector2(LEFT_PANEL_WIDTH, 0)
    hovered = rect.collidepoint(position)
    pygame.draw.rect(surface, TAC_LINE if hovered else TAC_BAR, rect)
    pygame.draw.rect(surface, TAC_BLUE if hovered else TAC_LINE, rect, width=1)
    text = cached_sys_font(TAC_FONT, 13).render(label, True, TAC_TEXT)
    surface.blit(text, text.get_rect(center=rect.center))
    hf_buttons.append((rect.move(LEFT_PANEL_WIDTH, 0), action))


hf_view_rect = pygame.Rect(24, 134, 900, 200)


def draw_hf_viewer(surface, rect):
    """Live picture of what the radio hears: sound wave on top, waterfall below."""
    wave = pygame.Rect(rect.x, rect.y, rect.width, 46)
    fall = pygame.Rect(rect.x, rect.y + 50, rect.width, rect.height - 66)
    small = cached_sys_font(TAC_FONT, 12)
    pygame.draw.rect(surface, TAC_PANEL, rect)
    trace = hf_receiver.trace
    xs = np.linspace(wave.left, wave.right - 1, len(trace))
    ys = wave.centery - np.clip(trace * 1.8, -1, 1) * (wave.height / 2 - 2)
    pygame.draw.lines(surface, TAC_GREEN if hf_listening else TAC_DIM, False, np.column_stack((xs, ys)), 1)
    image = pygame.surfarray.make_surface(hf_audio.waterfall_rgb(hf_receiver.rows))
    surface.blit(pygame.transform.scale(image, fall.size), fall)
    for hz in range(0, 4001, 1000):
        x = fall.x + fall.width * hz / hf_audio.VIEW_MAX_HZ
        pygame.draw.line(surface, TAC_LINE, (x, fall.y), (x, fall.bottom))
        label = small.render(f"{hz} Hz", True, TAC_DIM)
        surface.blit(label, (min(x + 3, fall.right - label.get_width()), fall.bottom + 1))
    # Where a correctly tuned signal sits.
    x = fall.x + fall.width * ((hf_audio.MARK_HZ + hf_audio.SPACE_HZ) / 2) / hf_audio.VIEW_MAX_HZ
    pygame.draw.polygon(surface, TAC_AMBER, [(x - 5, fall.y - 5), (x + 5, fall.y - 5), (x, fall.y + 3)])
    pygame.draw.rect(surface, TAC_LINE, rect, 1)


def draw_hf_receivers(surface):
    global hf_scroll
    hf_buttons.clear()
    surface.fill(TAC_BG)
    width, height = surface.get_size()
    mono = cached_sys_font(TAC_FONT, 16)
    label_font = cached_sys_font(TAC_FONT, 13)
    surface.blit(cached_sys_font(TAC_FONT, 20, True).render("RECEIVERS", True, TAC_TEXT), (24, 52))

    # Tuning row
    surface.blit(label_font.render("TUNED", True, TAC_DIM), (24, 96))
    surface.blit(label_font.render("kHz", True, TAC_DIM), (190, 96))
    x = 226
    for label, step in (("-1", -1.0), ("-0.1", -0.1), ("+0.1", 0.1), ("+1", 1.0)):
        hf_draw_button(surface, pygame.Rect(x, 88, 54, 30), label, lambda d=step: hf_tune(hf_tuned_khz + d))
        x += 60
    listen_rect = pygame.Rect(x + 10, 88, 130, 30)
    hf_draw_button(surface, listen_rect, "LISTEN ON" if hf_listening else "LISTEN OFF", lambda: set_hf_listening(not hf_listening))
    pygame.draw.rect(surface, TAC_GREEN if hf_listening else TAC_RED, listen_rect, 1)
    near = next((
        item for item in hf_received
        if hf_state_of(item)[1] == "RECEIVING" and abs(item["frequency"] - hf_tuned_khz) <= 1.5
    ), None)
    if near is None:
        status, colour = "NO SIGNAL", TAC_DIM
    elif abs(near["frequency"] - hf_tuned_khz) <= 0.15:
        status, colour = "ON FREQUENCY", TAC_GREEN
    else:
        status, colour = "SIGNAL " + ("ABOVE" if near["frequency"] > hf_tuned_khz else "BELOW"), TAC_AMBER
    surface.blit(label_font.render(status, True, colour), (listen_rect.right + 18, 96))
    hf_view_rect.update(24, 134, width - 48, 200)
    draw_hf_viewer(surface, hf_view_rect)

    # Signal list
    list_rect = pygame.Rect(24, 374, width - 48, max(140, int(height * 0.24)))
    columns = (("TIME", 12), ("FREQUENCY", 150), ("SIGNAL", 290), ("STATUS", 380), ("GROUPS", 510), ("FIRST GROUPS", 600))
    for label, column_x in columns:
        surface.blit(cached_sys_font(TAC_FONT, 12).render(label, True, TAC_DIM), (list_rect.x + column_x, 352))
    pygame.draw.rect(surface, TAC_PANEL, list_rect)
    row_h = 34
    hf_scroll = max(0, min(hf_scroll, max(0, len(hf_received) * row_h - list_rect.height)))
    surface.set_clip(list_rect)
    if not hf_received:
        surface.blit(label_font.render("Nothing received yet.", True, TAC_DIM), (list_rect.x + 12, list_rect.y + 10))
    for index, item in enumerate(hf_received):
        row = pygame.Rect(list_rect.x, list_rect.y + index * row_h - hf_scroll, list_rect.width, row_h)
        if not row.colliderect(list_rect):
            continue
        if item["id"] == hf_selected_id:
            pygame.draw.rect(surface, (36, 56, 78), row)
        when = datetime.datetime.fromtimestamp(item["start"], datetime.timezone.utc)
        _, status, colour = hf_state_of(item)
        if item.get("own") and status != "CUT OFF":
            status, colour = "SENDING" if status == "RECEIVING" else "SENT BY YOU", TAC_BLUE
        groups = hf_text(item).split()
        for text, column_x, text_colour in (
            (when.strftime("%d%H%MZ %b").upper(), 12, TAC_TEXT), (f"{item['frequency']:.1f} kHz", 150, TAC_TEXT),
            (f"{item['signal']}/5", 290, TAC_TEXT), (status, 380, colour), (str(len(groups)), 510, TAC_TEXT),
            (" ".join(groups[:4]), 600, TAC_TEXT)
        ):
            surface.blit(mono.render(text, True, text_colour), (row.x + column_x, row.y + 8))
        hf_buttons.append((row.clip(list_rect).move(LEFT_PANEL_WIDTH, 0), lambda i=item["id"]: hf_select(i)))
    surface.set_clip(None)

    detail_y = list_rect.bottom + 16
    message = hf_selected_message()
    if message is None:
        hint = "Click a signal to see its message." if hf_received else "A tone sounds when a signal in range starts."
        surface.blit(label_font.render(hint, True, TAC_DIM), (24, detail_y))
        return
    hf_draw_button(surface, pygame.Rect(24, detail_y, 120, 34), "TUNE IN", lambda: hf_tune_to(message))
    hf_draw_button(surface, pygame.Rect(156, detail_y, 190, 34), "SEND TO HF DECRYPT", lambda: hf_send_to_decrypt(message))
    hf_draw_button(surface, pygame.Rect(358, detail_y, 120, 34), "COPY", lambda: hf_copy(hf_text(message), "Message"))
    if message.get("own"):
        surface.blit(label_font.render("SENT BY YOU", True, TAC_BLUE), (494, detail_y + 10))
    y = detail_y + 48
    for line in hf_wrap(hf_text(message), mono, width - 48):
        if y > height - 24 - TAC_STATUS_H:
            surface.blit(mono.render("...", True, TAC_DIM), (24, y))
            break
        surface.blit(mono.render(line, True, TAC_BLUE), (24, y))
        y += 22


order_lines_added = []  # each entry: list of message lines from one menu choice
order_message = ""  # what the last button press did
order_message_colour = TAC_DIM


def order_note(text, colour=None):
    global order_message, order_message_colour
    order_message = text
    order_message_colour = colour or TAC_AMBER


def order_reply():
    """Start orders to whoever sent the message just decrypted."""
    order_to_entry.set_text(hf_orders.header(hf_output, "FM")[:32])
    order_key_entry.set_text(hf_key_entry.get_text())
    open_hf_tab("ORDERS")


def order_add():
    choice = dropdown_value(order_type_dropdown.selected_option)
    try:
        lines = hf_orders.order_lines(choice, order_value_entry.get_text())
    except ValueError as exc:
        order_note(str(exc))
        return
    if len(order_lines_added) >= hf_orders.MAX_ORDERS:
        order_note(f"Up to {hf_orders.MAX_ORDERS} orders in one message.")
        return
    order_lines_added.append((choice, lines))
    order_value_entry.set_text("")
    order_note("")


def order_remove(index):
    if index < len(order_lines_added):
        del order_lines_added[index]


def order_move(index, step):
    if 0 <= index + step < len(order_lines_added):
        order_lines_added.insert(index + step, order_lines_added.pop(index))


def order_clear():
    order_lines_added.clear()
    order_note("")


def order_text():
    return hf_orders.build_message(
        order_to_entry.get_text(), order_from_entry.get_text(),
        dropdown_value(order_precedence_dropdown.selected_option),
        [line for _, lines in order_lines_added for line in lines], hf_serial + 1
    )


def order_send():
    global hf_serial
    try:
        text = order_text()
        cipher = hf_comms.encrypt(text, order_key_entry.get_text())
        try:
            frequency = round(float(order_frequency_entry.get_text()), 1)
        except ValueError:
            frequency = 0.0
        if not 3000.0 <= frequency <= 30000.0:
            raise ValueError("Frequency: enter 3000 to 30000 kHz.")
        if len(text) >= hf_comms.MAX_MESSAGE_CHARS:
            raise ValueError("That message is too long.")
    except ValueError as exc:
        order_note(str(exc)[0].upper() + str(exc)[1:])
        return
    position = current_player_lat_lon_for_mp()
    if position is None:
        order_note("vASW doesn't know where your aircraft is yet.")
        return
    order = {
        "id": uuid.uuid4().hex, "origin": MULTIPLAYER_ID, "cipher": cipher, "frequency": frequency,
        "lat": position[0], "lon": position[1],
    }
    if multiplayer_role == "JOIN":
        sent = hf_send_order_packet(order=order)
    else:
        sent = hf_queue_order(order)
    if not sent:
        order_note("The order could not be sent.")
        return
    hf_serial += 1
    hf_order_status.insert(0, {"id": order["id"], "to": order_to_entry.get_text().upper()[:20], "time": time.time(), "status": "WAITING"})
    del hf_order_status[20:]
    order_lines_added.clear()
    order_note("Order ready. It goes out when the sub is up and listening.", TAC_GREEN)


def order_cancel(order_id):
    if multiplayer_role == "JOIN":
        hf_send_order_packet(cancel=order_id)
    else:
        hf_cancel_order(order_id, MULTIPLAYER_ID)


def draw_hf_orders(surface):
    hf_buttons.clear()
    surface.fill(TAC_BG)
    width, height = surface.get_size()
    label_font = cached_sys_font(TAC_FONT, 13)
    mono = cached_sys_font(TAC_FONT, 15)
    if multiplayer_role != "JOIN":
        for item in hf_order_status:
            live = next((order for order in hf_order_queue if order["id"] == item["id"]), None)
            if live is not None:
                item["status"] = live["status"]
    surface.blit(cached_sys_font(TAC_FONT, 20, True).render("HF ORDERS", True, TAC_TEXT), (24, 52))
    for text, x in (("TO (SUB NAME)", 24), ("FROM", 226), ("PRECEDENCE", 398), ("FREQ kHz", 560), ("CYPHER KEY", 672)):
        surface.blit(label_font.render(text, True, TAC_DIM), (x, 88))
    choice = dropdown_value(order_type_dropdown.selected_option)
    hint = hf_orders.ORDER_TYPES[choice][0] if choice in hf_orders.ORDER_TYPES else "Several orders at once"
    surface.blit(label_font.render("ORDER", True, TAC_DIM), (24, 156))
    surface.blit(label_font.render(hint or "No value needed", True, TAC_DIM), (326, 156))
    hf_draw_button(surface, pygame.Rect(738, 174, 124, 30), "ADD ORDER", order_add)

    list_rect = pygame.Rect(24, 216, width - 48, hf_orders.MAX_ORDERS * 30)
    pygame.draw.rect(surface, TAC_PANEL, list_rect)
    if not order_lines_added:
        surface.blit(label_font.render("No orders yet. Pick one above and press ADD ORDER.", True, TAC_DIM), (36, 224))
    for index, (_, lines) in enumerate(order_lines_added):
        y = list_rect.y + index * 30
        text = " ".join(lines)
        limit = max(10, (list_rect.width - 220) // mono.size("M")[0])
        text = text if len(text) <= limit else text[:limit - 3] + "..."
        surface.blit(mono.render(f"{index + 1}  {text}", True, TAC_TEXT), (36, y + 6))
        x = list_rect.right - 154
        for label, action in (("UP", lambda i=index: order_move(i, -1)), ("DN", lambda i=index: order_move(i, 1)), ("DEL", lambda i=index: order_remove(i))):
            hf_draw_button(surface, pygame.Rect(x, y + 3, 46, 24), label, action)
            x += 50

    y = list_rect.bottom + 12
    hf_draw_button(surface, pygame.Rect(24, y, 140, 34), "SEND ORDER", order_send)
    hf_draw_button(surface, pygame.Rect(176, y, 120, 34), "CLEAR ALL", order_clear)
    try:
        preview, preview_colour = order_text(), TAC_GREEN
        hf_draw_button(surface, pygame.Rect(308, y, 120, 34), "COPY", lambda: hf_copy(preview, "Plaindress order"))
    except ValueError as exc:
        preview, preview_colour = str(exc), TAC_DIM
    surface.blit(label_font.render(order_message, True, order_message_colour), (444, y + 10))

    top = y + 70
    split = 24 + int((width - 60) * 0.6)
    surface.blit(label_font.render("PLAINDRESS PREVIEW", True, TAC_DIM), (24, top - 20))
    box = pygame.Rect(24, top, split - 24, height - top - 16 - TAC_STATUS_H)
    pygame.draw.rect(surface, TAC_PANEL, box)
    line_y = box.y + 10
    for line in hf_wrap(preview, mono, box.width - 24):
        if line_y > box.bottom - 20:
            break
        surface.blit(mono.render(line, True, preview_colour), (box.x + 12, line_y))
        line_y += 20
    side = pygame.Rect(split + 12, top, width - 24 - split - 12, box.height)
    surface.blit(label_font.render("YOUR ORDERS", True, TAC_DIM), (side.x, top - 20))
    pygame.draw.rect(surface, TAC_PANEL, side)
    colours = {"WAITING": TAC_AMBER, "SENDING": TAC_BLUE, "SENT": TAC_GREEN}
    for index, item in enumerate(hf_order_status):
        row_y = side.y + 8 + index * 46
        if row_y > side.bottom - 46:
            break
        when = datetime.datetime.fromtimestamp(item["time"], datetime.timezone.utc).strftime("%H%MZ")
        surface.blit(mono.render(f"{when} {item['to']}", True, TAC_TEXT), (side.x + 10, row_y))
        surface.blit(label_font.render(item["status"], True, colours.get(item["status"], TAC_DIM)), (side.x + 10, row_y + 20))
        if item["status"] == "WAITING":
            hf_draw_button(surface, pygame.Rect(side.right - 86, row_y + 8, 76, 26), "CANCEL", lambda i=item["id"]: order_cancel(i))


vlf_lines_added = []
vlf_cipher_cache = None
vlf_message = ("", TAC_DIM)  # what the last button press did


def vlf_note(text, colour=None):
    global vlf_message
    vlf_message = (text, colour or TAC_AMBER)


def vlf_add():
    if len(vlf_lines_added) >= vlf_comms.MAX_WORDS:
        vlf_note(f"Up to {vlf_comms.MAX_WORDS} words in one message.")
        return
    try:
        vlf_lines_added.append(vlf_comms.word_line(dropdown_value(vlf_word_dropdown.selected_option), vlf_value_entry.get_text()))
    except ValueError as exc:
        vlf_note(str(exc))
        return
    vlf_value_entry.set_text("")
    vlf_note("")


def vlf_remove(index):
    if index < len(vlf_lines_added):
        del vlf_lines_added[index]


def vlf_move(index, step):
    if 0 <= index + step < len(vlf_lines_added):
        vlf_lines_added.insert(index + step, vlf_lines_added.pop(index))


def vlf_clear():
    vlf_lines_added.clear()
    vlf_note("")


def vlf_station():
    return dropdown_value(vlf_station_dropdown.selected_option)


def vlf_text():
    return vlf_comms.build_message(vlf_station(), vlf_to_entry.get_text(), vlf_lines_added, vlf_serial + 1)


def vlf_cipher():
    """The encrypted message. Kept until something changes, so what is shown is what is sent."""
    global vlf_cipher_cache
    wanted = (vlf_text(), vlf_key_entry.get_text())
    if vlf_cipher_cache is None or vlf_cipher_cache[0] != wanted:
        vlf_cipher_cache = (wanted, hf_comms.encrypt(*wanted))
    return vlf_cipher_cache[1]


def vlf_distance(position):
    """Nautical miles to the chosen station, or None."""
    if position is None:
        return None
    station = vlf_comms.STATIONS[vlf_station()]
    return haversine(position[0], position[1], station["lat"], station["lon"])


def vlf_press_send():
    global vlf_serial
    try:
        cipher = vlf_cipher()
    except ValueError as exc:
        vlf_note(str(exc)[0].upper() + str(exc)[1:])
        return
    position = current_player_lat_lon_for_mp()
    distance = vlf_distance(position)
    if distance is None:
        vlf_note("vASW doesn't know where your aircraft is yet.")
        return
    if distance > vlf_hf_range():
        vlf_note(f"Too far from {vlf_station()} for HF.")
        return
    request = {
        "id": uuid.uuid4().hex, "origin": MULTIPLAYER_ID, "station": vlf_station(), "cipher": cipher,
        "lat": position[0], "lon": position[1],
    }
    if multiplayer_role == "JOIN":
        sent = hf_send_order_packet("vlf", request=request)
    else:
        sent = vlf_request(request)
    if not sent:
        vlf_note("The request could not be sent.")
        return
    vlf_serial += 1
    vlf_status.insert(0, {
        "id": request["id"], "to": vlf_comms.clean_name(vlf_to_entry.get_text())[:20], "serial": f"{vlf_serial % 1000:03d}",
        "station": vlf_station(), "time": time.time(), "status": "UPLINK",
    })
    del vlf_status[20:]
    vlf_lines_added.clear()
    vlf_note("Sending on HF. The station answers in RECEIVERS.", TAC_GREEN)


def vlf_press_cancel(request_id):
    if multiplayer_role == "JOIN":
        hf_send_order_packet("vlf", cancel=request_id)
    else:
        vlf_cancel(request_id, MULTIPLAYER_ID)


def draw_downlink(surface):
    hf_buttons.clear()
    surface.fill(TAC_BG)
    width, height = surface.get_size()
    label_font = cached_sys_font(TAC_FONT, 13)
    mono = cached_sys_font(TAC_FONT, 15)
    if multiplayer_role != "JOIN":
        for item in vlf_status:
            live = next((entry for entry in vlf_queue if entry["id"] == item["id"]), None)
            if live is not None:
                item["status"] = live["status"]
    surface.blit(cached_sys_font(TAC_FONT, 20, True).render("VLF DOWNLINK", True, TAC_TEXT), (24, 52))
    station = vlf_comms.STATIONS[vlf_station()]
    distance = vlf_distance(current_player_lat_lon_for_mp())
    reachable = distance is not None and distance <= vlf_hf_range()
    info = f"{station['callsign']}   HF {station['hfKhz']:.1f} kHz   VLF {station['vlfKhz']:.1f} kHz   "
    info += "NO POSITION" if distance is None else f"{distance:.0f} NM   {'IN HF RANGE' if reachable else 'OUT OF HF RANGE'}"
    surface.blit(label_font.render(info, True, TAC_TEXT if reachable else TAC_AMBER), (206, 59))
    for text, x in (("STATION", 24), ("TO (SUB NAME)", 206), ("CYPHER KEY", 438)):
        surface.blit(label_font.render(text, True, TAC_DIM), (x, 88))
    word = dropdown_value(vlf_word_dropdown.selected_option)[:3]
    surface.blit(label_font.render("WORD", True, TAC_DIM), (24, 156))
    surface.blit(label_font.render(vlf_comms.WORDS[word][1] or "No value needed", True, TAC_DIM), (326, 156))
    hf_draw_button(surface, pygame.Rect(738, 174, 124, 30), "ADD WORD", vlf_add)

    list_rect = pygame.Rect(24, 216, width - 48, vlf_comms.MAX_WORDS * 30)
    pygame.draw.rect(surface, TAC_PANEL, list_rect)
    if not vlf_lines_added:
        surface.blit(label_font.render("No words yet. Pick one above and press ADD WORD.", True, TAC_DIM), (36, 224))
    for index, line in enumerate(vlf_lines_added):
        y = list_rect.y + index * 30
        surface.blit(mono.render(f"{index + 1}  {line}", True, TAC_TEXT), (36, y + 6))
        surface.blit(label_font.render(vlf_comms.WORDS[line[:3]][0], True, TAC_DIM), (330, y + 7))
        x = list_rect.right - 154
        for label, action in (("UP", lambda i=index: vlf_move(i, -1)), ("DN", lambda i=index: vlf_move(i, 1)), ("DEL", lambda i=index: vlf_remove(i))):
            hf_draw_button(surface, pygame.Rect(x, y + 3, 46, 24), label, action)
            x += 50

    y = list_rect.bottom + 12
    hf_draw_button(surface, pygame.Rect(24, y, 140, 34), "SEND REQUEST", vlf_press_send)
    hf_draw_button(surface, pygame.Rect(176, y, 120, 34), "CLEAR ALL", vlf_clear)
    surface.blit(label_font.render(vlf_message[0], True, vlf_message[1]), (312, y + 10))

    top = y + 70
    bottom = height - 16 - TAC_STATUS_H
    split = 24 + int((width - 60) * 0.55)
    try:
        plain, colour = vlf_text(), TAC_GREEN
    except ValueError as exc:
        plain, colour = str(exc), TAC_DIM
    cipher, cipher_colour = "", TAC_BLUE
    if colour == TAC_GREEN:
        try:
            cipher = vlf_cipher()
        except ValueError as exc:
            cipher, cipher_colour = str(exc), TAC_DIM
    middle = top + (bottom - top) * 55 // 100
    for title, box, text, text_colour in (
        ("MESSAGE", pygame.Rect(24, top, split - 24, middle - top - 30), plain, colour),
        ("ENCRYPTED", pygame.Rect(24, middle, split - 24, bottom - middle), cipher, cipher_colour),
    ):
        surface.blit(label_font.render(title, True, TAC_DIM), (24, box.y - 20))
        pygame.draw.rect(surface, TAC_PANEL, box)
        line_y = box.y + 8
        for line in hf_wrap(text, mono, box.width - 24):
            if line_y > box.bottom - 18:
                break
            surface.blit(mono.render(line, True, text_colour), (box.x + 12, line_y))
            line_y += 19
    side = pygame.Rect(split + 12, top, width - 24 - split - 12, bottom - top)
    surface.blit(label_font.render("YOUR REQUESTS", True, TAC_DIM), (side.x, top - 20))
    pygame.draw.rect(surface, TAC_PANEL, side)
    for index, item in enumerate(vlf_status):
        row_y = side.y + 8 + index * 46
        if row_y > side.bottom - 46:
            break
        when = datetime.datetime.fromtimestamp(item["time"], datetime.timezone.utc).strftime("%H%MZ")
        status = item["status"]
        active = status.startswith(VLF_ACTIVE + ("SENT ",))
        if status == "SENT":
            status_colour = TAC_GREEN
        elif status.startswith("ON AIR"):
            status_colour = TAC_BLUE
        else:
            status_colour = TAC_AMBER if active or status == "NOT READABLE" else TAC_DIM
        surface.blit(mono.render(f"{when} {item['serial']} {item['to']}", True, TAC_TEXT), (side.x + 10, row_y))
        surface.blit(label_font.render(f"{item['station']}  {status}", True, status_colour), (side.x + 10, row_y + 20))
        if active:
            hf_draw_button(surface, pygame.Rect(side.right - 86, row_y + 8, 76, 26), "CANCEL", lambda i=item["id"]: vlf_press_cancel(i))


def draw_hf_decrypt(surface):
    hf_buttons.clear()
    surface.fill(TAC_BG)
    width, height = surface.get_size()
    mono = cached_sys_font("consolas,couriernew", 18)
    surface.blit(cached_sys_font(TAC_FONT, 20, True).render("HF DECRYPT", True, TAC_TEXT), (24, 56))
    surface.blit(cached_sys_font(TAC_FONT, 13).render("ENCRYPTED MESSAGE", True, TAC_DIM), (24, 98))
    surface.blit(cached_sys_font(TAC_FONT, 13).render("CYPHER KEY", True, TAC_DIM), (24, 360))
    surface.blit(cached_sys_font(TAC_FONT, 13).render("PLAINDRESS MESSAGE", True, TAC_DIM), (24, 440))
    box = pygame.Rect(24, 464, width - 48, height - 488 - TAC_STATUS_H)
    pygame.draw.rect(surface, TAC_PANEL, box)
    pygame.draw.rect(surface, TAC_LINE, box, width=1)
    if hf_output_error:
        surface.blit(cached_sys_font(TAC_FONT, 14).render(hf_output_error, True, TAC_AMBER), (box.x + 16, box.y + 14))
        return
    if not hf_output:
        hint = "Paste a message (or send one from RECEIVERS), enter the key, then press DECRYPT."
        surface.blit(cached_sys_font(TAC_FONT, 13).render(hint, True, TAC_DIM), (box.x + 16, box.y + 14))
        return
    hf_draw_button(surface, pygame.Rect(width - 144, 432, 120, 28), "COPY", lambda: hf_copy(hf_output, "Plaindress message"))
    if hf_orders.header(hf_output, "FM"):
        hf_draw_button(surface, pygame.Rect(width - 276, 432, 120, 28), "SEND ORDERS", order_reply)
    y = box.y + 14
    for line in hf_wrap(hf_output, mono, box.width - 32):
        if y > box.bottom - 24:
            break
        surface.blit(mono.render(line, True, TAC_GREEN), (box.x + 16, y))
        y += 24


# ---------------------------------------------------------------------------
# In-game bars and map outlines
# ---------------------------------------------------------------------------
def build_coast_level(tolerance):
    """Coast outlines with detail finer than `tolerance` world pixels left out."""
    chunks = []
    for coast in coastline_polylines:
        points = np.array([latlong_to_pix(p[0], p[1]) for p in coast["points"]], dtype=float)
        if tolerance > 0:
            if np.max(np.ptp(points, axis=0)) < tolerance:
                continue  # too small to see at this zoom
            cells = np.floor(points / tolerance)
            keep = np.ones(len(points), dtype=bool)
            keep[1:-1] = np.any(cells[1:-1] != cells[:-2], axis=1)
            points = points[keep]
        for start in range(0, len(points) - 1, 100):
            chunk = points[start:start + 101]
            chunks.append(chunk)
    low = np.array([chunk.min(axis=0) for chunk in chunks]) if chunks else np.zeros((0, 2))
    high = np.array([chunk.max(axis=0) for chunk in chunks]) if chunks else np.zeros((0, 2))
    return chunks, low, high


# (use up to this zoom, outlines): less detail when zoomed out keeps it fast.
coast_levels = [
    (limit, build_coast_level(tolerance))
    for limit, tolerance in ((2.0, 0.8), (6.0, 0.25), (20.0, 0.08), (float("inf"), 0.0))
]
coast_cache = {"key": None, "surface": None}


# --- UK danger areas (openAIP) ---
AREA_LINE = (138, 62, 58)
danger_area_list = danger_areas.load()


danger_area_names_visible = True
# MAP OPT: a small menu at the top right of the map and radar. (label, setting)
depth_lines_visible = True
depth_labels_visible = True
MAP_OPTIONS = (
    ("DANGER AREAS", "danger_areas_visible"), ("AREA NAMES", "danger_area_names_visible"),
    ("DEPTH LINES", "depth_lines_visible"), ("DEPTH NUMBERS", "depth_labels_visible"),
    ("POSSUB AREAS", "possub_visible"),
)
map_options_open = False
searches_open = False
SEARCH_ROW_H = 50
map_options_hits = []  # (rect, action) rebuilt every frame

# POSSUB: yellow areas where a submarine could be, from pasted coordinates.
POSSUB_YELLOW = (255, 221, 51)
POSSUB_ROW_H = 44
possub_visible = True
possub_open = False
possub_panel_bottom = 0
possub_message = ("", TAC_DIM)
possub_areas = possub.load(config.get("possubs") if isinstance(config, dict) else None)  # own; saved with the scenario
possub_shared = []  # the host's, when joined
possub_revision = 0  # changes when the map must be drawn again
possub_entry = pygame_gui.elements.UITextEntryBox(
    relative_rect=pygame.Rect((canvas_width - 500, 130), (476, 110)), initial_text="", manager=manager
)
possub_entry.hide()
register_ui_element(possub_entry, possub_entry.relative_rect)


def map_options_shown():
    return (
        not in_menu and display_mode in ("MAP", "RADAR") and sim_object_track is None and not search_pattern_panel.visible
    )


def searches_button_rect():
    return map_options_button_rect().move(-96 - 6, 0)


def draw_small_button(surface, rect, label, action, mouse, lit=False):
    hovered = rect.collidepoint(mouse) or lit
    pygame.draw.rect(surface, TAC_LINE if hovered else TAC_BAR, rect)
    pygame.draw.rect(surface, TAC_BLUE if hovered else TAC_LINE, rect, width=1)
    text = cached_sys_font(TAC_FONT, 13).render(label, True, TAC_TEXT)
    surface.blit(text, text.get_rect(center=rect.center))
    map_options_hits.append((rect, action))


def possub_shown_areas():
    return possub_areas + host_possubs() if possub_visible else []


def host_possubs():
    return possub_shared if multiplayer_role == "JOIN" else []


def changed_possubs():
    global possub_revision, multiplayer_last_state_broadcast
    possub_revision += 1
    multiplayer_last_state_broadcast = 0.0


def possubs_for_state():
    """The newest areas, as many as leave room for the contacts in a network packet."""
    sent, points = [], 0
    for area in reversed(possub_areas):
        points += len(area["points"]) + 4
        if points > 400:
            break
        sent.append({**area, "points": [[round(value, 5) for value in point] for point in area["points"]]})
    return sent[::-1]


def receive_possubs(items):
    """The host's areas. A player in a submarine doesn't get to see where it is being looked for."""
    received = [] if player_is_submarine() else possub.load(items)
    if received != possub_shared:
        possub_shared[:] = received
        changed_possubs()


def add_possub(text):
    """DRAW AREA: turn the text into a yellow area, or say what is wrong with it."""
    global possub_message, possub_visible
    try:
        corners, sorted_out = possub.polygon(possub.parse(text))
    except possub.BadCoordinates as exc:
        possub_message = (str(exc), TAC_AMBER)
        return None
    if len(possub_areas) >= 50:
        possub_message = ("50 areas is the most there can be. Delete one first.", TAC_AMBER)
        return None
    numbers = [int(area["label"][7:]) for area in possub_areas if re.fullmatch(r"POSSUB \d+", area["label"])]
    area = {
        "label": f"POSSUB {max(numbers, default=0) + 1}", "points": corners,
        "time": datetime.datetime.now(datetime.timezone.utc).strftime("%H%MZ"),
    }
    possub_areas.append(area)
    possub_visible = True
    text = f"{area['label']} drawn from {len(corners)} points."
    possub_message = (text + (" The sides crossed, so the points were put in order." if sorted_out else ""), TAC_GREEN)
    possub_entry.set_text("")
    changed_possubs()
    return area


def delete_possub(area):
    possub_areas[:] = [item for item in possub_areas if item is not area]
    changed_possubs()


def show_possub(area):
    """Centre the map on it, with some sea around it."""
    global map_centre_x, map_centre_y, display_mode, possub_visible
    world = np.array([latlong_to_pix(*point) for point in area["points"]])
    low, high = world.min(axis=0), world.max(axis=0)
    width, height = map_surf.get_size()
    map_centre_x, map_centre_y = (float(value) for value in (low + high) / 2)
    size = np.maximum(high - low, 1e-6)
    map_layer.zoom = float(max(1.0, min(500.0, 0.5 * width / size[0], 0.5 * height / size[1])))
    map_group.center((map_centre_x, map_centre_y))
    possub_visible = True
    if display_mode != "MAP":
        display_mode = "MAP"
        update_nav_control_visibility()
        sync_display_mode_control_visibility()


def paste_possub():
    global possub_message
    try:
        text = pygame.scrap.get_text()
    except Exception as exc:
        possub_message = (f"Could not read the clipboard: {exc}"[:70], TAC_AMBER)
        return
    possub_entry.set_text(text[:4000])
    possub_message = ("", TAC_DIM)


def toggle_possub_panel():
    globals().update(possub_open=not possub_open, searches_open=False, map_options_open=False, possub_message=("", TAC_DIM))


def possub_button_rect():
    return map_options_button_rect().move(-2 * (96 + 6), 0)


def sync_possub_entry():
    """The text box is only there while the panel is."""
    shown = possub_open and map_options_shown()
    if bool(possub_entry.visible) != shown:
        if shown:
            possub_entry.show()
            manager.set_focus_set({possub_entry})
        else:
            possub_entry.unfocus()
            possub_entry.hide()


def draw_possub_panel(surface, mouse):
    """POSSUB: a box for coordinates, and the areas drawn so far."""
    global possub_panel_bottom
    button = possub_button_rect()
    draw_small_button(surface, button, "POSSUB", toggle_possub_panel, mouse, possub_open)
    if not possub_open:
        return
    small = cached_sys_font(TAC_FONT, 13)
    rows = [(area, True) for area in possub_areas] + [(area, False) for area in host_possubs()]
    panel = pygame.Rect(0, button.bottom + 4, 500, 0)
    panel.right = map_options_button_rect().right
    fit = max(1, (canvas_height - TAC_STATUS_H - panel.y - 240) // POSSUB_ROW_H)
    panel.height = 224 + POSSUB_ROW_H * min(len(rows), fit)
    possub_panel_bottom = panel.bottom
    entry = pygame.Rect(panel.x + 12, panel.y + 34, panel.width - 24, 110)
    if possub_entry.relative_rect != entry:
        possub_entry.set_relative_position(entry.topleft)
        possub_entry.set_dimensions(entry.size)
    # The box is already on the screen: paint round it.
    for part in (
        (panel.x, panel.y, panel.width, entry.y - panel.y), (panel.x, entry.y, entry.x - panel.x, entry.height),
        (entry.right, entry.y, panel.right - entry.right, entry.height),
        (panel.x, entry.bottom, panel.width, panel.bottom - entry.bottom)
    ):
        pygame.draw.rect(surface, TAC_PANEL, part)
    pygame.draw.rect(surface, TAC_LINE, panel, width=1)
    map_options_hits.append((panel, lambda: None))
    surface.blit(small.render("COORDINATES, LAT THEN LONG, 3 OR MORE POINTS", True, TAC_DIM), (panel.x + 12, panel.y + 11))
    y = entry.bottom + 8
    draw_small_button(surface, pygame.Rect(entry.x, y, 100, 26), "DRAW AREA", lambda: add_possub(possub_entry.get_text()), mouse)
    draw_small_button(surface, pygame.Rect(entry.x + 106, y, 70, 26), "PASTE", paste_possub, mouse)
    draw_small_button(surface, pygame.Rect(entry.x + 182, y, 70, 26), "CLEAR", lambda: (possub_entry.set_text(""), globals().update(possub_message=("", TAC_DIM))), mouse)
    text, colour = possub_message if possub_message[0] else ("54.2, -5.1   54.2N 5.1W   5412N 00506W", TAC_DIM)
    for index, line in enumerate(hf_wrap(text, small, entry.width)[:2]):
        surface.blit(small.render(line, True, colour), (entry.x, y + 32 + index * 14))
    for index, (area, own) in enumerate(rows[:fit]):
        row = pygame.Rect(panel.x + 4, panel.y + 220 + index * POSSUB_ROW_H, panel.width - 8, POSSUB_ROW_H)
        pygame.draw.line(surface, TAC_BAR, (row.x + 8, row.y), (row.right - 8, row.y))
        surface.blit(cached_sys_font(TAC_FONT, 14, True).render(area["label"], True, POSSUB_YELLOW), (row.x + 8, row.y + 5))
        about = f"{area['time']}   {len(area['points'])} POINTS   {possub.area_nm2(area['points']):,.0f} SQ NM" + ("" if own else "   FROM HOST")
        surface.blit(small.render(about, True, TAC_DIM), (row.x + 8, row.y + 24))
        x = row.right - 60
        if own:
            draw_small_button(surface, pygame.Rect(x, row.y + 10, 52, 24), "DEL", lambda a=area: delete_possub(a), mouse)
            x -= 58
        draw_small_button(surface, pygame.Rect(x, row.y + 10, 52, 24), "SHOW", lambda a=area: show_possub(a), mouse)
    if len(rows) > fit:
        more = small.render(f"+{len(rows) - fit} MORE", True, TAC_DIM)
        surface.blit(more, (panel.right - more.get_width() - 12, y + 6))


def draw_possub_label(surface, area, centre):
    font_used = cached_sys_font(TAC_FONT, 14, True)
    for index, line in enumerate((area["label"], area["time"])):
        text = font_used.render(line, True, POSSUB_YELLOW)
        surface.blit(text, text.get_rect(center=(centre[0], centre[1] - 8 + 16 * index)))


def draw_map_possubs(surface, zoom, half, centre):
    width, height = surface.get_size()
    for area in possub_shown_areas():
        world = np.array([latlong_to_pix(*point) for point in area["points"]])
        corners = [tuple(point) for point in ((world - centre) * zoom + half).tolist()]
        seen = possub.clip(corners, width, height)
        if len(seen) < 3:
            continue
        fill = pygame.Surface((width, height), pygame.SRCALPHA)
        pygame.draw.polygon(fill, POSSUB_YELLOW + (60,), seen)
        surface.blit(fill, (0, 0))
        for start, end in zip(corners, corners[1:] + corners[:1]):
            line = surface.get_rect().inflate(8, 8).clipline(start, end)
            if line:
                pygame.draw.line(surface, POSSUB_YELLOW, *line, 2)
        middle = np.mean(corners, axis=0)
        draw_possub_label(surface, area, (max(50, min(width - 50, middle[0])), max(TAC_BAR_H + 50, min(height - 50, middle[1]))))


def draw_radar_possubs(surface, own_lat, own_lon, center, radar_radius, pixels_per_nm, rotation_deg):
    turn = math.radians(rotation_deg)
    matrix = np.array(((math.cos(turn), -math.sin(turn)), (-math.sin(turn), -math.cos(turn)))) * pixels_per_nm
    middle = np.array((center[0], center[1]))
    for area in possub_shown_areas():
        ring = np.array([(lon, lat) for lat, lon in area["points"] + area["points"][:1]])
        points = danger_areas.radar_points(ring, own_lat, own_lon) @ matrix.T
        starts, ends = danger_areas.clip_to_circle(points, radar_radius)
        for start, end in zip((starts + middle).tolist(), (ends + middle).tolist()):
            pygame.draw.line(surface, POSSUB_YELLOW, start, end, 2)
        label = points[:-1].mean(axis=0)
        if math.hypot(*label) < radar_radius - 40:
            draw_possub_label(surface, area, label + middle)


def draw_searches(surface, mouse):
    """SEARCHES: each saved search, how far through it you are, and EDIT."""
    button = searches_button_rect()
    draw_small_button(
        surface, button, "SEARCHES", lambda: globals().update(searches_open=not searches_open, map_options_open=False, possub_open=False),
        mouse, searches_open
    )
    if not searches_open:
        return
    small = cached_sys_font(TAC_FONT, 13)
    rows = search_pattern_saved_references
    fit = max(1, (canvas_height - TAC_STATUS_H - button.bottom - 60) // SEARCH_ROW_H)
    panel = pygame.Rect(0, button.bottom + 4, 600, 34 + SEARCH_ROW_H * max(1, min(len(rows), fit)))
    panel.right = map_options_button_rect().right
    pygame.draw.rect(surface, TAC_PANEL, panel)
    pygame.draw.rect(surface, TAC_LINE, panel, width=1)
    map_options_hits.append((panel, lambda: None))
    surface.blit(small.render("SAVED SEARCHES", True, TAC_DIM), (panel.x + 12, panel.y + 9))
    if not rows:
        surface.blit(small.render("None yet. Make a search, then press SAVE REF.", True, TAC_DIM), (panel.x + 12, panel.y + 40))
        return
    for index, reference in enumerate(rows[:fit]):
        row = pygame.Rect(panel.x + 4, panel.y + 30 + index * SEARCH_ROW_H, panel.width - 8, SEARCH_ROW_H)
        if index:
            pygame.draw.line(surface, TAC_BAR, (row.x + 8, row.y), (row.right - 8, row.y))
        about, state, colour = search_progress_text(reference)
        surface.blit(cached_sys_font(TAC_FONT, 14, True).render(reference.get("label", "REF"), True, TAC_TEXT), (row.x + 8, row.y + 7))
        surface.blit(small.render(about, True, TAC_DIM), (row.x + 80, row.y + 8))
        surface.blit(small.render(state, True, colour), (row.x + 80, row.y + 27))
        x = row.right - 8
        buttons = [("DEL", lambda ref=reference: delete_search_reference(ref)),
                   ("RESET", lambda ref=reference: ref.update(progress={"next": 0}))]
        if not reference.get("shared"):
            buttons.append(("EDIT", lambda ref=reference: (globals().update(searches_open=False), edit_search_reference(ref))))
        for label, action in buttons:
            rect = pygame.Rect(0, row.y + 6, 52, 22)
            rect.right = x
            x = rect.x - 4
            draw_small_button(surface, rect, label, action, mouse)
    if len(rows) > fit:
        more = small.render(f"+{len(rows) - fit} MORE", True, TAC_DIM)
        surface.blit(more, (panel.right - more.get_width() - 12, panel.y + 9))


def map_options_button_rect():
    return pygame.Rect(canvas_width - 12 - 96, TAC_BAR_H + 8, 96, 26)


def toggle_map_option(name):
    globals()[name] = not globals()[name]


def draw_map_options(surface):
    global map_options_open, searches_open, possub_open
    map_options_hits.clear()
    sync_possub_entry()
    if not map_options_shown():
        map_options_open = searches_open = possub_open = False
        return
    mouse = internal_mouse_pos(pygame.mouse.get_pos())
    small = cached_sys_font(TAC_FONT, 13)
    button = map_options_button_rect()
    hovered = button.collidepoint(mouse) or map_options_open
    pygame.draw.rect(surface, TAC_LINE if hovered else TAC_BAR, button)
    pygame.draw.rect(surface, TAC_BLUE if hovered else TAC_LINE, button, width=1)
    text = small.render("MAP OPT", True, TAC_TEXT)
    surface.blit(text, text.get_rect(center=button.center))
    map_options_hits.append((button, lambda: globals().update(map_options_open=not map_options_open, searches_open=False, possub_open=False)))
    draw_searches(surface, mouse)
    draw_possub_panel(surface, mouse)
    if not map_options_open:
        return
    panel = pygame.Rect(0, button.bottom + 4, 200, 8 + 28 * len(MAP_OPTIONS))
    panel.right = button.right
    pygame.draw.rect(surface, TAC_PANEL, panel)
    pygame.draw.rect(surface, TAC_LINE, panel, width=1)
    map_options_hits.append((panel, lambda: None))  # a click on the panel's edge does nothing
    for index, (label, name) in enumerate(MAP_OPTIONS):
        row = pygame.Rect(panel.x + 4, panel.y + 4 + index * 28, panel.width - 8, 28)
        if row.collidepoint(mouse):
            pygame.draw.rect(surface, TAC_BAR, row)
        box = pygame.Rect(row.x + 8, row.centery - 7, 14, 14)
        pygame.draw.rect(surface, TAC_DIM, box, width=1)
        on = globals()[name]
        if on:
            pygame.draw.rect(surface, TAC_GREEN, box.inflate(-6, -6))
        surface.blit(small.render(label, True, TAC_TEXT if on else TAC_DIM), (box.right + 10, row.centery - 8))
        map_options_hits.append((row, lambda n=name: toggle_map_option(n)))


def map_options_hit(position):
    return any(rect.collidepoint(position) for rect, _ in map_options_hits)


def handle_map_options_event(event):
    """Clicks on MAP OPT and its menu. A click anywhere else closes the menu."""
    global map_options_open, searches_open, possub_open
    if event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE and (map_options_open or searches_open or possub_open):
        map_options_open = searches_open = possub_open = False
        return True
    if event.type != pygame.MOUSEBUTTONDOWN or event.button not in (1, 3):
        return False
    position = internal_mouse_pos(event.pos)
    if possub_open and possub_entry.visible and possub_entry.rect.collidepoint(position):
        return False  # the text box handles its own clicks
    for rect, action in reversed(map_options_hits):
        if rect.collidepoint(position):
            if event.button == 1:
                action()
            return True
    if map_options_open or searches_open or possub_open:
        map_options_open = searches_open = possub_open = False
        return True
    return False


# --- Depth lines (NOAA ETOPO1, around the UK) ---
DEPTH_FILE = os.path.join("assets", "uk_depth_contours.json")
DEPTH_LINE = (30, 54, 96)
DEPTH_TEXT = (84, 112, 158)


def load_depth_lines():
    try:
        with open(DEPTH_FILE, encoding="utf-8") as f:
            groups = json.load(f)["lines"]
        lines = []
        for depth, group in groups.items():
            for points in group:
                points = np.array(points, dtype=float)
                if points.ndim != 2 or len(points) < 2:
                    continue
                world = np.column_stack(((points[:, 0] + 180) / 360 * 8000, (90 - points[:, 1]) / 180 * 4000))
                lines.append({
                    "depth": int(depth), "points": points, "world": world,
                    "low": points.min(axis=0), "high": points.max(axis=0),
                    "world_low": world.min(axis=0), "world_high": world.max(axis=0),
                })
        return lines
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"Depth lines were not loaded: {exc}")
        return []


depth_line_list = load_depth_lines()


def draw_depth_labels(surface, spots, keep_out=None):
    """Depth in metres on each line, left out where it would overlap another."""
    label_font = cached_sys_font(TAC_FONT, 11)
    placed = []
    for depth, (x, y) in spots:
        text = label_font.render(f"{depth}", True, DEPTH_TEXT)
        rect = text.get_rect(center=(int(x), int(y))).inflate(4, 0)
        if rect.collidelist(placed) >= 0 or (keep_out is not None and not keep_out(rect)):
            continue
        placed.append(rect.inflate(60, 30))
        pygame.draw.rect(surface, TAC_SEA, rect)
        surface.blit(text, (rect.x + 2, rect.y))


def draw_map_depth_lines(surface, zoom, half, centre):
    view = surface.get_rect()
    spots = []
    for line in depth_line_list:
        low = (line["world_low"] - centre) * zoom + half
        high = (line["world_high"] - centre) * zoom + half
        if high[0] < 0 or high[1] < 0 or low[0] > view.width or low[1] > view.height:
            continue
        if max(high - low) < 4:
            continue  # too small to see at this zoom
        points = np.rint((line["world"] - centre) * zoom + half)
        pygame.draw.lines(surface, DEPTH_LINE, False, points, 1)
        if depth_labels_visible and max(high - low) > 120:
            inside = np.nonzero((points[:, 0] > 20) & (points[:, 0] < view.width - 20) & (points[:, 1] > 20) & (points[:, 1] < view.height - 20))[0]
            if len(inside):
                spots.append((line["depth"], points[inside[len(inside) // 2]]))
    draw_depth_labels(surface, spots)


def draw_radar_depth_lines(surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg):
    if not depth_lines_visible or not depth_line_list:
        return
    near = [
        line for line in depth_line_list
        if line_bounds_near_radar((line["low"][1], line["high"][1], line["low"][0], line["high"][0]), own_lat, own_lon, radar_range_nm)
    ]
    if not near:
        return
    turn = math.radians(rotation_deg)
    matrix = np.array(((math.cos(turn), -math.sin(turn)), (-math.sin(turn), -math.cos(turn)))) * pixels_per_nm
    middle = np.array((center[0], center[1]))
    sizes = [len(line["points"]) for line in near]
    points = danger_areas.radar_points(np.vstack([line["points"] for line in near]), own_lat, own_lon) @ matrix.T
    joins = np.cumsum(sizes)[:-1] - 1
    starts, ends = danger_areas.clip_to_circle(points, radar_radius, joins)
    for start, end in zip((starts + middle).tolist(), (ends + middle).tolist()):
        pygame.draw.line(surface, DEPTH_LINE, start, end, 1)
    if not depth_labels_visible:
        return
    spots = []
    first = 0
    for line, size in zip(near, sizes):
        part = points[first:first + size]
        first += size
        inside = np.nonzero((part ** 2).sum(axis=1) < (radar_radius - 20) ** 2)[0]
        if len(inside) > 2:
            spots.append((line["depth"], part[inside[len(inside) // 2]] + middle))
    draw_depth_labels(surface, spots)


def draw_area_labels(surface, labels):
    """Name and heights, left out where they would not fit or would overlap."""
    label_font = cached_sys_font(TAC_FONT, 12)
    if not danger_area_names_visible:
        return
    placed = []
    for area, box in labels:
        if box.width < 40 or box.height < 28:
            continue
        lines = [area["name"], area["limits"] + (" NOTAM" if area["notam"] else "")]
        width = max(label_font.size(line)[0] for line in lines)
        rect = pygame.Rect(0, 0, width, 28)
        rect.center = box.center
        if box.width < width or box.height < 28 or rect.collidelist(placed) >= 0:
            continue
        placed.append(rect)
        for index, line in enumerate(lines):
            surface.blit(label_font.render(line, True, TAC_RED), (rect.x, rect.y + index * 14))


def draw_map_danger_areas(surface, zoom, half, centre):
    view = surface.get_rect()
    labels = []
    for area in danger_area_list:
        x0, y0 = latlong_to_pix(area["high"][1], area["low"][0])
        x1, y1 = latlong_to_pix(area["low"][1], area["high"][0])
        left, top = (x0 - centre[0]) * zoom + half[0], (y0 - centre[1]) * zoom + half[1]
        right, bottom = (x1 - centre[0]) * zoom + half[0], (y1 - centre[1]) * zoom + half[1]
        if right < 0 or bottom < 0 or left > view.width or top > view.height or max(right - left, bottom - top) < 3:
            continue
        if "world" not in area:
            area["world"] = np.array([latlong_to_pix(p[1], p[0]) for p in area["points"]])
        pygame.draw.lines(surface, AREA_LINE, False, np.rint((area["world"] - centre) * zoom + half), 1)
        labels.append((area, pygame.Rect(left, top, right - left, bottom - top).clip(view)))
    draw_area_labels(surface, labels)


def draw_radar_danger_areas(surface, own_lat, own_lon, center, radar_radius, radar_range_nm, pixels_per_nm, rotation_deg):
    if not danger_areas_visible:
        return
    labels = []
    turn = math.radians(rotation_deg)
    matrix = np.array(((math.cos(turn), -math.sin(turn)), (-math.sin(turn), -math.cos(turn)))) * pixels_per_nm
    middle = np.array((center[0], center[1]))
    near = []
    for area in danger_area_list:
        lon = own_lon + 360 if area["high"][0] > 180 and own_lon < 0 else own_lon
        bounds = (area["low"][1], area["high"][1], area["low"][0], area["high"][0])
        if line_bounds_near_radar(bounds, own_lat, lon, radar_range_nm):
            near.append(area)
    if not near:
        return
    # All the areas at once: much quicker than one at a time.
    sizes = [len(area["points"]) for area in near]
    points = danger_areas.radar_points(np.vstack([area["points"] for area in near]), own_lat, own_lon) @ matrix.T
    joins = np.cumsum(sizes)[:-1] - 1  # from one area to the next: not a real line
    starts, ends = danger_areas.clip_to_circle(points, radar_radius, joins)
    for start, end in zip((starts + middle).tolist(), (ends + middle).tolist()):
        pygame.draw.line(surface, AREA_LINE, start, end, 1)
    first = np.concatenate(([0], joins + 1))
    far = np.maximum.reduceat((points ** 2).sum(axis=1), first)
    low, high = np.minimum.reduceat(points, first) + middle, np.maximum.reduceat(points, first) + middle
    for index in np.nonzero(far <= radar_radius ** 2)[0]:  # all of it is on the scope
        corner, size = low[index], high[index] - low[index]
        labels.append((near[index], pygame.Rect(corner[0], corner[1], size[0], size[1])))
    draw_area_labels(surface, labels)


def draw_map_background(surface):
    """Coast outlines only, placed by the same calculation as every symbol."""
    zoom = float(map_layer.zoom)
    size = surface.get_size()
    key = (size, zoom, map_centre_x, map_centre_y, danger_areas_visible, danger_area_names_visible, depth_lines_visible, depth_labels_visible, possub_visible, possub_revision, multiplayer_role)
    if coast_cache["key"] != key:
        if coast_cache["surface"] is None or coast_cache["surface"].get_size() != size:
            coast_cache["surface"] = pygame.Surface(size).convert()
        layer = coast_cache["surface"]
        layer.fill(TAC_SEA)
        half = np.array(size, dtype=float) / 2
        centre = np.array((map_centre_x, map_centre_y), dtype=float)
        if depth_lines_visible:
            draw_map_depth_lines(layer, zoom, half, centre)
        chunks, low, high = next(level for limit, level in coast_levels if zoom <= limit)
        visible = np.all((high >= centre - half / zoom) & (low <= centre + half / zoom), axis=1)
        for index in np.nonzero(visible)[0]:
            pygame.draw.lines(layer, TAC_COAST, False, np.rint((chunks[index] - centre) * zoom + half), 1)
        if danger_areas_visible:
            draw_map_danger_areas(layer, zoom, half, centre)
        draw_map_possubs(layer, zoom, half, centre)
        coast_cache["key"] = key
    surface.blit(coast_cache["surface"], (0, 0))


# --- Dipping sonar page ---
# PASSIVE: frequency across, newest sound at the bottom. ACTIVE: range across,
# newest ping at the bottom. Both are worked out from sound. PASSIVE uses the
# buoy spectrograms' sound, in longer pieces, so lines two hertz apart are still
# separate. ACTIVE builds the sound that comes back, and measures
# range, bearing and strength from it.
DIPPER_CHUNK_SECONDS = 1.5
DIPPER_ROW_SECONDS = 0.2
DIPPER_ROWS = 1000
DIPPER_BINS = int(fs * DIPPER_CHUNK_SECONDS) // 2
DIPPER_BIN_HZ = 1.0 / DIPPER_CHUNK_SECONDS
DIPPER_MAX_HZ = DIPPER_BINS * DIPPER_BIN_HZ
DIPPER_PINGS = 150
DIPPER_RANGE_BINS = 1600
DIPPER_SAMPLES_PER_NM = 2.0 * 1852.0 / SOUND_SPEED_MPS * fs
DIPPER_PULSE_HZ = (1400.0, 1600.0)  # the 9.3-9.5 kHz sweep, shifted down to where it can be heard
DIPPER_PROCESSING_DB = 10.0  # what matching with the pulse adds
DIPPER_ECHO_EXCESS_DB = 3.0  # over the clutter, as for a contact on the map
dipper_gram = np.zeros((DIPPER_ROWS, DIPPER_BINS), dtype=np.uint8)
dipper_pings = np.zeros((DIPPER_PINGS, DIPPER_RANGE_BINS), dtype=np.uint8)
dipper_window = np.hanning(int(fs * DIPPER_CHUNK_SECONDS)).astype(np.float32)
dipper_colours = np.stack([
    np.interp(np.arange(256), (0, 70, 150, 215, 255), levels)
    for levels in ((4, 8, 40, 210, 255), (9, 62, 170, 235, 255), (14, 52, 84, 120, 235))
], axis=1).astype(np.uint8)
dipper_history_version = 0
dipper_last_row = 0.0
dipper_last_echoes = []  # (range, bearing, dB over the clutter) measured in the last ping
dipper_view = [0.0, DIPPER_MAX_HZ]
dipper_marker_hz = None
dipper_plot_rect = pygame.Rect(24, 170, 900, 700)
dipper_plot_cache = {"key": None, "surface": None}
dipper_history_owner = None


class DipperListener:
    """Stands in for a display slot, so LISTEN can play the dipping sonar."""

    @property
    def selected(self):
        return own_dipper.channel if own_dipper is not None else None

    def get_passive_sonobuoy_for_slot(self):
        return own_dipper.ear() if own_dipper is not None and own_dipper.mode == "PASSIVE" else None


dipper_listener = DipperListener()


def note_dipper_echo(contact, range_nm, bearing, excess_db):
    """The strongest return from each contact while the pulse is out."""
    best = own_dipper.ping_echoes.get(contact)
    if best is None or excess_db > best[2]:
        own_dipper.ping_echoes[contact] = (range_nm, bearing, excess_db)


def dipper_pulse():
    """The transmitted sweep, faded in and out."""
    t = np.arange(fs) / fs
    low, high = DIPPER_PULSE_HZ
    return np.hanning(len(t)) * np.sin(2 * np.pi * (low * t + (high - low) * t ** 2 / 2))


def dipper_ping_sound(returns):
    """What comes back after one ping, on three channels: all round, north-south and
    east-west, as in a DIFAR. Sea noise, reverberation and the echoes."""
    pulse = dipper_pulse()
    length = int(DIPPER_RANGE_NM * DIPPER_SAMPLES_PER_NM) + len(pulse)
    ranges = np.arange(length) / DIPPER_SAMPLES_PER_NM
    sound = np.random.normal(0.0, 1.0, (3, length)) * (1.0 + 6.0 * np.exp(-ranges / 0.25))
    unit = math.sqrt(2.0 / float(np.sum(pulse ** 2)))  # an echo this loud ends up level with the noise
    for range_nm, bearing, excess_db in returns:
        start = int(range_nm * DIPPER_SAMPLES_PER_NM)
        angle = math.radians(bearing)
        echo = unit * 10 ** ((excess_db + DIPPER_PROCESSING_DB) / 20) * pulse
        for channel, share in enumerate((1.0, math.cos(angle), math.sin(angle))):
            sound[channel, start:start + len(pulse)] += share * echo
    return sound


def match_dipper_pulse(sound):
    """Squeeze each one second echo to a few metres. Complex, one value per sample of delay."""
    size = 2 ** math.ceil(math.log2(sound.shape[1] + fs))
    spectrum = np.fft.fft(sound, size) * np.conj(np.fft.fft(dipper_pulse(), size))
    spectrum[:, size // 2:] = 0
    return np.fft.ifft(spectrum)[:, :sound.shape[1] - fs]


def measure_dipper_echoes(matched, level):
    """Find the echoes in the sound and measure them: range, bearing, dB over the clutter."""
    block = int(0.25 * DIPPER_SAMPLES_PER_NM)
    count = len(level) // block
    local = np.median(level[:count * block].reshape(count, block), axis=1)
    noise = np.interp(np.arange(len(level)), (np.arange(count) + 0.5) * block, local) + 1.6  # median to mean power
    excess = level - noise - DIPPER_PROCESSING_DB
    found = []
    gap = int(0.05 * DIPPER_SAMPLES_PER_NM)
    while len(found) < DIFAR_MAX_DETECTIONS_PER_BUOY:
        peak = int(np.argmax(excess))
        if excess[peak] < DIPPER_ECHO_EXCESS_DB:
            break
        all_round = np.conj(matched[0, peak])
        north, east = ((matched[channel, peak] * all_round).real for channel in (1, 2))
        found.append((peak / DIPPER_SAMPLES_PER_NM, math.degrees(math.atan2(east, north)) % 360, float(excess[peak])))
        excess[max(0, peak - gap):peak + gap] = -999.0
    return sorted(found)


def add_dipper_ping(dipper, returns):
    """Turn the sound of the finished ping into one line of the range display. Runs in its own thread."""
    global dipper_last_echoes, dipper_history_version
    matched = match_dipper_pulse(dipper_ping_sound(returns))
    level = 20.0 * np.log10(np.abs(matched[0]) + 1e-6)
    echoes = measure_dipper_echoes(matched, level)
    row = np.maximum.reduceat(level, np.linspace(0, len(level), DIPPER_RANGE_BINS, endpoint=False).astype(int))
    if own_dipper is not dipper:
        return
    dipper_last_echoes = echoes
    dipper_pings[:-1] = dipper_pings[1:]
    dipper_pings[-1] = np.clip((row - np.median(row) + 2.0) * 7.0, 1, 255)
    dipper_history_version += 1


def add_dipper_sound():
    """One line of the passive waterfall, or a blank one while the winch runs."""
    global dipper_history_version
    row = 0
    if own_dipper.listening():
        signal = generate_signal_chunk(
            fs, DIPPER_CHUNK_SECONDS, contacts, random.randint(60, 85), (1, min(3499, fs / 2 - 1)), own_dipper.channel
        )
        level = 20.0 * np.log10(np.abs(np.fft.rfft(signal[:len(dipper_window)] * dipper_window))[:DIPPER_BINS] + 1e-6)
        row = np.clip((level - np.median(level) - 4.0) * 6.5, 0, 255)
    dipper_gram[:-1] = dipper_gram[1:]
    dipper_gram[-1] = row
    dipper_history_version += 1


def update_dipper_page_history():
    """Record the player's own sonar, also while another page is open."""
    global dipper_last_row, dipper_history_owner, dipper_last_echoes, dipper_history_version
    dipper = own_dipper
    if dipper is None:
        return
    if dipper is not dipper_history_owner:  # a new dip starts with clean displays
        dipper_history_owner = dipper
        dipper_gram.fill(0)
        dipper_pings.fill(0)
        dipper_last_echoes = []
        dipper_history_version += 1
    if not dipper.listening():
        dipper.ear().detections = []
        for contact in contacts:
            for tone in getattr(contact, "tones", None) or ():
                tone.received_db.pop(str(dipper.channel), None)
    if dipper.mode == "ACTIVE":
        pinging = getattr(dipper, "current_transmitting", False)
        if getattr(dipper, "was_pinging", False) and not pinging:
            returns, dipper.ping_echoes = list(dipper.ping_echoes.values()), {}
            if not dipper.winch:  # else it was cut short
                Thread(target=add_dipper_ping, args=(dipper, returns), daemon=True).start()
        dipper.was_pinging = pinging
    elif time.time() - dipper_last_row >= DIPPER_ROW_SECONDS:
        dipper_last_row = time.time()
        add_dipper_sound()


def set_dipper_mode(mode):
    global dipper_mode, dipper_last_send, multiplayer_last_state_broadcast
    dipper_mode = mode
    if own_dipper is None or own_dipper.mode == mode:
        return
    own_dipper.mode = mode
    own_dipper.ping_echoes = {}
    own_dipper.was_pinging = False
    own_dipper.sweep_start_time = time.time()
    dipper_last_send = multiplayer_last_state_broadcast = 0.0


def set_ordered_depth(value_ft):
    """Same as typing it in the launch bar."""
    global depth
    depth = max(BUOY_MIN_DEPTH_FT, min(BUOY_MAX_DEPTH_FT, int(value_ft)))
    depth_entry.set_text(str(depth))


def toggle_dipper_listen():
    global listening_spectrogram_slot
    with listen_audio_lock:
        if listening_spectrogram_slot is dipper_listener:
            listening_spectrogram_slot = None
        elif dipper_listener.get_passive_sonobuoy_for_slot() is not None:
            listening_spectrogram_slot = dipper_listener
        else:
            notify("Lower the sonar and set it to PASSIVE to listen.", "warn")
    for slot in spectrogram_slot_array:
        slot.sync_listen_button_style()


def set_dipper_view(low, high):
    width = max(50.0, min(DIPPER_MAX_HZ, high - low))
    low = max(0.0, min(DIPPER_MAX_HZ - width, low))
    dipper_view[:] = [low, low + width]


def zoom_dipper_view(steps, x, y):
    if dipper_mode != "PASSIVE" or not dipper_plot_rect.collidepoint(x, y):
        return
    low, high = dipper_view
    part = (x - dipper_plot_rect.x) / dipper_plot_rect.width
    pointed = low + part * (high - low)
    width = max(50.0, min(DIPPER_MAX_HZ, (high - low) * 0.8 ** steps))
    set_dipper_view(pointed - part * width, pointed + (1.0 - part) * width)


def pan_dipper_view(direction):
    step = (dipper_view[1] - dipper_view[0]) * 0.25 * direction
    set_dipper_view(dipper_view[0] + step, dipper_view[1] + step)


def mark_dipper_frequency():
    """Click the waterfall to mark a line and its harmonics; click the mark to clear it."""
    global dipper_marker_hz
    if dipper_mode != "PASSIVE":
        return
    low, high = dipper_view
    x = internal_mouse_pos(pygame.mouse.get_pos()).x - LEFT_PANEL_WIDTH - dipper_plot_rect.x
    hz = low + (high - low) * x / dipper_plot_rect.width
    near = (high - low) * 5 / dipper_plot_rect.width
    dipper_marker_hz = None if dipper_marker_hz is not None and abs(hz - dipper_marker_hz) <= near else hz


def dipper_waterfall_surface(size, passive):
    """The visible part of the history. Lines narrower than a pixel keep their strength."""
    key = (dipper_history_version, tuple(dipper_view), size, passive)
    if dipper_plot_cache["key"] != key:
        width, height = size
        if passive:
            rows = dipper_gram[-height:]
            low, high = (hz / DIPPER_BIN_HZ for hz in dipper_view)
        else:
            shown = dipper_pings[-max(1, height // 5):]
            rows = np.repeat(shown, 5, axis=0)
            low, high = 0.0, float(DIPPER_RANGE_BINS)
        first = np.minimum(np.linspace(low, high, width, endpoint=False).astype(int), rows.shape[1] - 1)
        last = max(first[-1] + 1, min(rows.shape[1], int(math.ceil(high))))
        picture = np.maximum.reduceat(rows[:, first[0]:last], first - first[0], axis=1)
        image = pygame.surfarray.make_surface(dipper_colours[picture].swapaxes(0, 1))
        surface = pygame.Surface(size)
        surface.fill(tuple(int(value) for value in dipper_colours[0]))
        surface.blit(image, (0, height - image.get_height()))
        dipper_plot_cache.update(key=key, surface=surface)
    return dipper_plot_cache["surface"]


def axis_step(span, most=8):
    """A round spacing that gives at most this many divisions."""
    rough = span / most
    size = 10.0 ** math.floor(math.log10(rough))
    return next(size * factor for factor in (1, 2, 5, 10) if size * factor >= rough)


def draw_dipper_page(surface):
    hf_buttons.clear()
    surface.fill(TAC_BG)
    width, height = surface.get_size()
    label_font = cached_sys_font(TAC_FONT, 13)
    mono = cached_sys_font(TAC_FONT, 15)
    dipper = own_dipper
    selection = aircraft_dipper_selection()
    passive = dipper_mode == "PASSIVE"

    title = cached_sys_font(TAC_FONT, 20, True).render("DIPPING SONAR", True, TAC_TEXT)
    surface.blit(title, (24, 50))
    if dipper is not None:
        state = "RAISING TO STOW" if dipper.recovering else dipper.winch or ("LISTENING" if passive else "PINGING")
        text = f"{dipper.sonar_name}  CH {dipper.channel}  {dipper.depth:.0f} FT  {state}"
        colour = TAC_AMBER if dipper.winch or dipper.recovering else TAC_GREEN
    elif selection is not None:
        text, colour = f"{DIPPER_SONARS[selection][0]}  ABOARD", TAC_DIM
    else:
        text, colour = "NONE ON THIS AIRCRAFT. SET AIRCRAFT TO SK HAS5, SK HAS6 OR EH10 IN THE MENU", TAC_AMBER
    surface.blit(label_font.render(text, True, colour), (title.get_width() + 44, 56))

    def button(x, y, w, label, action, lit=None):
        rect = pygame.Rect(x, y, w, 30)
        hf_draw_button(surface, rect, label, action)
        if lit:
            pygame.draw.rect(surface, lit, rect, 2)
        return rect.right + 6

    x = button(24, 84, 84, "ACTIVE", lambda: set_dipper_mode("ACTIVE"), None if passive else TAC_RED)
    x = button(x, 84, 84, "PASSIVE", lambda: set_dipper_mode("PASSIVE"), TAC_GREEN if passive else None)
    if dipper is not None or selection is not None:
        label = "LOWER" if dipper is None or dipper.recovering else "RAISE"
        x = button(x + 14, 84, 84, label, lambda: toggle_dipping_sonar(selection or next(iter(DIPPER_SONARS))))
    x += 14
    for step in (-50, -10):
        x = button(x, 84, 46, str(step), lambda d=step: set_ordered_depth(depth + d))
    ordered = mono.render(f"{depth} FT", True, TAC_TEXT)
    surface.blit(ordered, ordered.get_rect(center=(x + 34, 99)))
    x += 74
    for step in (10, 50):
        x = button(x, 84, 46, f"+{step}", lambda d=step: set_ordered_depth(depth + d))
    listening = listening_spectrogram_slot is dipper_listener
    button(x + 14, 84, 104, "LISTEN ON" if listening else "LISTEN OFF", toggle_dipper_listen, TAC_GREEN if listening else None)

    list_height = 34 + 22 * DIFAR_MAX_DETECTIONS_PER_BUOY
    plot = dipper_plot_rect
    plot.update(24, 160, width - 48, max(200, height - TAC_STATUS_H - list_height - 24 - 160))
    low, high = dipper_view if passive else (0.0, DIPPER_RANGE_NM)
    if passive:
        x = button(24, 122, 64, "FULL", lambda: set_dipper_view(0.0, DIPPER_MAX_HZ))
        x = button(x, 122, 40, "<", lambda: pan_dipper_view(-1))
        x = button(x, 122, 40, ">", lambda: pan_dipper_view(1))
    else:
        x = 24
    surface.blit(dipper_waterfall_surface(plot.size, passive), plot)

    position = internal_mouse_pos(pygame.mouse.get_pos()) - pygame.Vector2(LEFT_PANEL_WIDTH, 0)
    pointed = low + (high - low) * (position.x - plot.x) / plot.width if plot.collidepoint(position) else None
    if passive:
        text = "WHEEL: ZOOM   CLICK: MARK A LINE AND ITS HARMONICS" if pointed is None else f"{pointed:.1f} HZ   {(plot.bottom - position.y) * DIPPER_ROW_SECONDS:.0f} S AGO"
        if dipper_marker_hz is not None:
            text += f"   MARK {dipper_marker_hz:.1f} HZ"
    else:
        text = "RANGE OF EACH ECHO, NEWEST PING AT THE BOTTOM" if pointed is None else f"{pointed:.2f} NM"
    surface.blit(label_font.render(text, True, TAC_DIM), (x + 8 if passive else x, 130))

    step = axis_step(high - low)
    value = math.ceil(low / step) * step
    while value <= high + step * 0.001:
        tick = plot.x + plot.width * (value - low) / (high - low)
        pygame.draw.line(surface, TAC_LINE, (tick, plot.bottom), (tick, plot.bottom + 4))
        label = label_font.render(f"{value:g} {'Hz' if passive else 'NM'}", True, TAC_DIM)
        surface.blit(label, (max(plot.x, min(tick - label.get_width() / 2, plot.right - label.get_width())), plot.bottom + 5))
        value += step
    if passive and dipper_marker_hz:
        for harmonic in range(1, int(high / dipper_marker_hz) + 1 if high / dipper_marker_hz < 40 else 2):
            hz = dipper_marker_hz * harmonic
            if low <= hz <= high:
                mark = plot.x + plot.width * (hz - low) / (high - low)
                draw_dotted_line(surface, TAC_AMBER, (mark, plot.y), (mark, plot.bottom), 1, 4, 8)
                surface.blit(label_font.render(f"{harmonic}", True, TAC_AMBER), (mark + 3, plot.y + 2))
    if dipper is None:
        label = mono.render("SONAR ABOARD", True, TAC_DIM)
        surface.blit(label, label.get_rect(center=plot.center))
    pygame.draw.rect(surface, TAC_LINE, plot, 1)
    hf_buttons.append((plot.move(LEFT_PANEL_WIDTH, 0), mark_dipper_frequency))

    # What it hears now
    y = plot.bottom + 30
    if passive:
        columns = (("BEARING", 24), ("ACCURACY", 140), ("STRONGEST LINE", 260), ("OVER NOISE", 430))
        found = sorted(dipper.ear().detections, key=lambda item: item["bearing"]) if dipper is not None and dipper.listening() else []
        rows = [(
            f"{item['bearing'] % 360:03.0f}", f"+/-{item['uncert']:.0f}", f"{item['freq']:.1f} Hz", f"{item['snr']:.0f} dB"
        ) for item in found]
    else:
        columns = (("RANGE", 24), ("BEARING", 140), ("OVER CLUTTER", 260))
        rows = [(f"{item[0]:.2f} NM", f"{item[1] % 360:03.0f}", f"{item[2]:.0f} dB") for item in (dipper_last_echoes if dipper is not None else [])]
    for label, column_x in columns:
        surface.blit(label_font.render(label, True, TAC_DIM), (column_x, y))
    if not rows:
        surface.blit(mono.render("Nothing heard." if passive else "No echoes.", True, TAC_DIM), (24, y + 20))
    for index, row in enumerate(rows[:DIFAR_MAX_DETECTIONS_PER_BUOY]):
        for text, (_, column_x) in zip(row, columns):
            surface.blit(mono.render(text, True, TAC_TEXT), (column_x, y + 20 + index * 22))


TOP_BAR_BUTTONS = (
    (radar_orientation_button, 88), (radar_range_button, 72),
    (map_mode_button, 54), (radar_mode_button, 64),
    (hf_receivers_button, 112), (hf_decrypt_mode_button, 100), (hf_orders_mode_button, 68), (vlf_mode_button, 84), (dipper_mode_button, 66),
    (bearing_lines_button, 88), (ship_inject_button, 124), (settings_button, 48),
)
TOP_BAR_CLOCK_W = 112
settings_base_rects = [(element, element.relative_rect.copy()) for element in settings_elements]
settings_button.set_text("SET")


def layout_game_bars():
    """Right-align the top bar buttons and keep the settings panel under them."""
    x = canvas_width - TOP_BAR_CLOCK_W
    for button, width in reversed(TOP_BAR_BUTTONS):
        x -= width + 5
        set_registered_ui_base_rect(button, pygame.Rect((x, 5), (width, TAC_BAR_H - 10)))
    for element, base in settings_base_rects:
        set_registered_ui_base_rect(element, base.move(canvas_width - INTERNAL_WIDTH, 0))
    for button, sync in (
        (bearing_lines_button, sync_bearing_lines_button_style), (ship_inject_button, sync_ship_inject_button_style)
    ):
        sync()


def point_over_game_bars(position):
    if in_menu:
        return False
    return position.y < TAC_BAR_H or (position.x >= LEFT_PANEL_WIDTH and position.y >= canvas_height - TAC_STATUS_H)


def sim_link_status():
    if xplane == 1:
        return ("X-PLANE LINKED", TAC_GREEN) if last_xplane_data is not None else ("X-PLANE NOT LINKED", TAC_RED)
    linked = globals().get("sm") is not None and not getattr(globals().get("sm"), "quit", 0)
    return ("MSFS LINKED", TAC_GREEN) if linked else ("MSFS NOT LINKED", TAC_RED)


def draw_game_bars(surface):
    """Top bar: what is connected. Bottom strip: own position and the cursor."""
    bar_font = cached_sys_font(TAC_FONT, 14)
    bold = cached_sys_font(TAC_FONT, 15, True)
    pygame.draw.rect(surface, TAC_BAR, (0, 0, canvas_width, TAC_BAR_H))
    pygame.draw.line(surface, TAC_LINE, (0, TAC_BAR_H - 1), (canvas_width, TAC_BAR_H - 1))
    title = bold.render("vASW", True, TAC_TEXT)
    surface.blit(title, (12, 9))
    items = [(f"{MULTIPLAYER_CALLSIGN} {multiplayer_platform_label()}", TAC_DIM), sim_link_status()]
    if multiplayer_role == "OFF":
        items.append(("SOLO", TAC_DIM))
    else:
        items.append((f"{multiplayer_role} {len(multiplayer_peers) + 1}", TAC_BLUE))
    if multiplayer_role != "JOIN":
        if not website_ships_settings()["enabled"]:
            items.append(("SHIPS LOCAL", TAC_DIM))
        elif website_ships_feed_live():
            count = sum(1 for contact in contacts if getattr(contact, "source", "") == "Website")
            items.append((f"WEB DATALINK {count}", TAC_GREEN))
        else:
            items.append(("WEB DATALINK LOST" if website_ships_last_error else "WEB DATALINK ...", TAC_AMBER))
    items.append((f"TRACKS {sum(1 for c in contacts if contact_is_radar_visible(c))}", TAC_DIM))
    items.append((f"BUOYS {len(sono_array) + len(active_sono_array)}", TAC_DIM))
    limit = min(button.relative_rect.x for button, _ in TOP_BAR_BUTTONS if button.visible) - 10
    x = 12 + title.get_width() + 22
    for text, colour in items:
        rendered = bar_font.render(text, True, colour)
        if x + rendered.get_width() > limit:
            break
        surface.blit(rendered, (x, 10))
        x += rendered.get_width() + 22
    clock_text = bold.render(datetime.datetime.now(datetime.timezone.utc).strftime("%H:%M:%SZ"), True, TAC_GREEN)
    surface.blit(clock_text, (canvas_width - clock_text.get_width() - 14, 9))

    strip = pygame.Rect(LEFT_PANEL_WIDTH, canvas_height - TAC_STATUS_H, canvas_width - LEFT_PANEL_WIDTH, TAC_STATUS_H)
    pygame.draw.rect(surface, TAC_BAR, strip)
    pygame.draw.line(surface, TAC_LINE, strip.topleft, strip.topright)
    pygame.draw.line(surface, TAC_LINE, (LEFT_PANEL_WIDTH, TAC_BAR_H), (LEFT_PANEL_WIDTH, canvas_height))
    parts = ["DIPPING SONAR" if display_mode == "DIPPER" else "HF DECRYPT" if display_mode == "HF" else "HF ORDERS" if display_mode == "ORDERS" else display_mode]
    if lat is not None and long is not None:
        parts.append(f"OWN {float(lat):.3f} {float(long):.3f}")
        parts.append(f"HDG {float(hdg or 0) % 360:03.0f}")
        if player_is_ship_or_sub():
            parts.append(f"SPD {ownship_current_speed:.1f}KT")
        if player_is_submarine():
            text = f"DEPTH {ownship_current_depth:.0f}"
            if ownship_depth_limit is not None and ownship_commanded_depth > ownship_depth_limit:
                text += f" (SEABED: MAX {ownship_depth_limit:.0f})"
            parts.append(text)
        if not player_is_ship_or_sub():
            parts.append(f"ALT {float(alt or 0):.0f}")
    cursor = internal_mouse_pos(pygame.mouse.get_pos())
    if display_mode in ("MAP", "RADAR") and internal_pos_on_right_display(cursor) and not point_over_game_bars(cursor):
        world = right_display_pos_to_world(cursor)
        if world is not None:
            cur_lat, cur_lon = pix_to_latlong(world.x, world.y)
            text = f"CUR {cur_lat:.3f} {cur_lon:.3f}"
            water = sea_depth_at(cur_lat, cur_lon)
            if water:
                text += f"  SEA {water:.0f}M"
            if lat is not None and long is not None:
                text += (
                    f"  BRG {haversine_bearing(float(lat), float(long), cur_lat, cur_lon) % 360:03.0f}"
                    f"  RNG {haversine(float(lat), float(long), cur_lat, cur_lon):.1f}NM"
                )
            parts.append(text)
            if danger_areas_visible:
                inside = danger_areas.areas_at(danger_area_list, cur_lat, cur_lon)
                lines = [danger_areas.describe(area) for area in inside[:4]]
                if len(inside) > 4:
                    lines.append(f"+{len(inside) - 4} AREAS")
                for index, line in enumerate(reversed(lines)):
                    rendered = bar_font.render(line, True, TAC_RED)
                    surface.blit(rendered, (strip.right - rendered.get_width() - 12, strip.y - 18 * (index + 1)))
    room = strip.width - 24
    if display_mode in ("MAP", "RADAR") and danger_areas_visible and danger_area_list:
        credit = bar_font.render("AREAS: openAIP", True, TAC_DIM)  # openAIP asks to be named
        surface.blit(credit, (strip.right - credit.get_width() - 12, strip.y + 5))
        room -= credit.get_width() + 20
    surface.blit(bar_font.render("   ".join(parts), True, TAC_DIM), (strip.x + 12, strip.y + 5), (0, 0, room, strip.height))


layout_game_bars()

# --- SIM OBJECT picker: which installed model a ship uses in your own simulator ---
SIM_OBJECT_ROW_H = 28
SIM_OBJECT_PACKS = ("ALL", "GAIST", "SEAFRONT", "MILTECH", "OTHER")
sim_object_track = None  # the ship being changed; None means the picker is closed
sim_object_query = ""
sim_object_pack = "ALL"
sim_object_scroll = 0
sim_object_hits = []  # (rect, action) rebuilt every frame
sim_object_shown = (None, [])


def open_sim_object_picker(contact):
    global sim_object_track, sim_object_query, sim_object_pack, sim_object_scroll
    if xplane != 0:
        notify("SIM OBJECT is only for MSFS.", "warn")
        return
    sim_object_track = contact.track_number
    sim_object_query, sim_object_pack, sim_object_scroll = "", "ALL", 0
    sim_object_hits.clear()
    start_sim_object_scan()


def close_sim_object_picker():
    global sim_object_track
    sim_object_track = None


def sim_object_contact():
    return next((contact for contact in contacts if contact.track_number == sim_object_track), None)


def sim_object_pack_of(package):
    name = package.lower()
    for pack, words in (("GAIST", ("gaist",)), ("SEAFRONT", ("seafront",)), ("MILTECH", ("miltech",))):
        if any(word in name for word in words):
            return pack
    return "OTHER"


def sim_object_matches():
    global sim_object_shown
    key = (id(installed_sim_objects), sim_object_query, sim_object_pack)
    if sim_object_shown[0] != key:
        words = sim_object_query.casefold().split()
        sim_object_shown = (key, [
            (title, package) for title, package in installed_sim_objects
            if sim_object_pack in ("ALL", sim_object_pack_of(package))
            and all(word in title.casefold() for word in words)
        ])
    return sim_object_shown[1]


def pick_sim_object(title):
    contact = sim_object_contact()
    close_sim_object_picker()
    if contact is None:
        return
    try:
        set_ship_model_override(contact, title)
    except OSError as exc:
        notify(f"Model changed, but it could not be saved: {exc}", "warn")


def set_sim_object_pack(pack):
    global sim_object_pack, sim_object_scroll
    sim_object_pack, sim_object_scroll = pack, 0


def draw_sim_object_picker(surface):
    global sim_object_scroll
    if sim_object_track is None:
        return
    contact = sim_object_contact()
    if contact is None or in_menu:
        close_sim_object_picker()
        return
    sim_object_hits.clear()
    mouse = internal_mouse_pos(pygame.mouse.get_pos())
    small, body = cached_sys_font(TAC_FONT, 13), cached_sys_font(TAC_FONT, 15)
    panel = pygame.Rect(0, 0, 760, 720)
    panel.center = surface.get_rect().center
    pygame.draw.rect(surface, TAC_PANEL, panel)
    pygame.draw.rect(surface, TAC_LINE, panel, width=1)

    def button(rect, label, action, selected=False):
        hovered = rect.collidepoint(mouse)
        pygame.draw.rect(surface, TAC_LINE if hovered else TAC_BAR, rect)
        pygame.draw.rect(surface, TAC_BLUE if hovered or selected else TAC_LINE, rect, width=1)
        text = small.render(label, True, TAC_BLUE if selected else TAC_TEXT)
        surface.blit(text, text.get_rect(center=rect.center))
        sim_object_hits.append((rect, action))

    x, y, width = panel.x + 20, panel.y, panel.width - 40
    surface.blit(cached_sys_font(TAC_FONT, 19, True).render(f"SIM OBJECT  TRACK {contact.track_number}", True, TAC_TEXT), (x, y + 14))
    button(pygame.Rect(panel.right - 90, y + 12, 70, 28), "CLOSE", close_sim_object_picker)
    current = ship_model_pick(contact)
    surface.blit(small.render(fit_text(small, f"Now: {current or 'Auto'}. Only changes your simulator.", width), True, TAC_DIM), (x, y + 48))
    for index, pack in enumerate(SIM_OBJECT_PACKS):
        button(pygame.Rect(x + index * 108, y + 76, 100, 28), pack, lambda p=pack: set_sim_object_pack(p), pack == sim_object_pack)
    button(pygame.Rect(panel.right - 150, y + 76, 130, 28), "USE AUTO", lambda: pick_sim_object("Auto"), not current)
    box = pygame.Rect(x, y + 114, width, 30)
    pygame.draw.rect(surface, TAC_BG, box)
    pygame.draw.rect(surface, TAC_LINE, box, width=1)
    search = body.render(fit_text(body, sim_object_query or "Type to search", width - 20), True, TAC_TEXT if sim_object_query else TAC_DIM)
    surface.blit(search, (box.x + 10, box.centery - search.get_height() // 2))

    matches = sim_object_matches()
    area = pygame.Rect(x, y + 154, width, panel.height - 154 - 46)
    visible = area.height // SIM_OBJECT_ROW_H
    sim_object_scroll = max(0, min(sim_object_scroll, len(matches) - visible))
    if not matches:
        if installed_sim_objects_scanning and not installed_sim_objects:
            empty = "Reading your Community folder..."
        else:
            empty = "Nothing found." if installed_sim_objects else "No boats found in your MSFS Community folder."
        surface.blit(body.render(empty, True, TAC_DIM), (area.x, area.y + 6))
    for index, (title, package) in enumerate(matches[sim_object_scroll:sim_object_scroll + visible]):
        row = pygame.Rect(area.x, area.y + index * SIM_OBJECT_ROW_H, area.width, SIM_OBJECT_ROW_H)
        if row.collidepoint(mouse):
            pygame.draw.rect(surface, TAC_LINE, row)
        colour = TAC_BLUE if title == current else TAC_TEXT
        surface.blit(body.render(fit_text(body, title, 410), True, colour), (row.x + 8, row.y + 5))
        surface.blit(small.render(fit_text(small, package, 280), True, TAC_DIM), (row.x + 432, row.y + 6))
        sim_object_hits.append((row, lambda t=title: pick_sim_object(t)))
    if matches:
        footer = f"{sim_object_scroll + 1}-{min(len(matches), sim_object_scroll + visible)} of {len(matches)}. Scroll for more."
        surface.blit(small.render(footer, True, TAC_DIM), (x, panel.bottom - 30))
    if not ship_injection_enabled:
        note = small.render("SHIPS is off. Turn it on to see ships in MSFS.", True, TAC_AMBER)
        surface.blit(note, (panel.right - 20 - note.get_width(), panel.bottom - 30))


def handle_sim_object_event(event):
    """Keys and clicks while the picker is open, so they reach nothing under it."""
    global sim_object_query, sim_object_scroll
    if event.type == pygame.KEYDOWN:
        if event.key == pygame.K_ESCAPE:
            close_sim_object_picker()
        elif event.key == pygame.K_BACKSPACE:
            sim_object_query, sim_object_scroll = sim_object_query[:-1], 0
        elif event.key in (pygame.K_PAGEDOWN, pygame.K_PAGEUP):
            sim_object_scroll += 18 if event.key == pygame.K_PAGEDOWN else -18
        elif event.unicode and event.unicode.isprintable():
            sim_object_query, sim_object_scroll = (sim_object_query + event.unicode)[:60], 0
    elif event.type == pygame.MOUSEWHEEL:
        sim_object_scroll -= event.y * 3
    elif event.type == pygame.MOUSEBUTTONDOWN:
        position = internal_mouse_pos(event.pos)
        for rect, action in reversed(sim_object_hits):
            if event.button == 1 and rect.collidepoint(position):
                action()
                break
    else:
        return event.type == pygame.TEXTINPUT
    return True


# ---------------------------------------------------------------------------
# Ship injector: a small window that only puts ships into the simulator
# ---------------------------------------------------------------------------
INJECTOR_SIZE = (640, 720)
INJECTOR_MIN_SIZE = (560, 420)
INJECTOR_ROW_H = 78
INJECTOR_PICK_ROW_H = 30
INJECTOR_RECONNECT_SECONDS = 5.0
next_msfs_connect = 0.0


def injector_ships():
    return [
        contact for contact in contacts
        if getattr(contact, "internal_type", "") == "Surface-Ship"
        and not is_dicass_ping_contact(contact) and injector_allows(contact)
    ]


def injector_ship_status(contact):
    """(text, colour) describing whether this ship is in the simulator."""
    if not gaist_model_title_for_contact(contact):
        return "No model: pick one", MENU_WARN
    if not ship_injection_enabled:
        return "Off", MENU_MUTED_TEXT
    if xplane == 1:
        return "Sent to X-Plane", MENU_OK
    if sm is None:
        return "Waiting for MSFS", MENU_WARN
    injection = ship_injections.get(contact.track_number)
    if injection is None:
        return "Waiting", MENU_MUTED_TEXT
    if injection.get("failed"):
        return "Failed: click to retry", NOTIFY_COLOURS["error"][0]
    return ("In MSFS", MENU_OK) if injection.get("object_id") is not None else ("Adding...", MENU_MUTED_TEXT)


def injector_lose_msfs():
    """The simulator closed: forget it and its objects, then reconnect later."""
    global sm, aq
    sm = None
    aq = None
    ship_injections.clear()


def injector_fit(text, text_font, width):
    if text_font.size(text)[0] <= width:
        return text
    while text and text_font.size(text + "...")[0] > width:
        text = text[:-1]
    return text + "..."


def run_ship_injector():
    """Run the small client until the user goes back or closes the window."""
    global running, screen, screen_width, screen_height, injector_source
    global ship_injection_enabled, msfs_connection_error_logged, dt
    if multiplayer_role != "OFF":
        notify("Set Multiplayer mode to OFF before opening the ship injector.", "warn")
        return

    old_size = (screen_width, screen_height)
    old_injection = ship_injection_enabled
    injector_source = "WEBSITE" if website_ships_settings()["enabled"] else "CONFIG"
    ship_injection_enabled = True
    set_settings_panel_visible(False)
    screen = pygame.display.set_mode(INJECTOR_SIZE, pygame.RESIZABLE)
    pygame.display.set_caption("vASW Ship Injector")

    picking = None  # the ship whose model is being changed
    query = ""
    scroll = 0
    next_connect = 0.0
    buttons = []  # (rect, action) rebuilt every frame
    active = True

    def button(rect, label, action, selected=False, colour=None):
        hovered = rect.collidepoint(pygame.mouse.get_pos())
        fill = colour or ((31, 74, 90) if selected else (31, 38, 64) if hovered else (21, 26, 43))
        pygame.draw.rect(screen, fill, rect)
        pygame.draw.rect(screen, MENU_ACCENT if selected or hovered else MENU_PANEL_BORDER, rect, width=1)
        text = menu_font(13).render(injector_fit(label, menu_font(13), rect.width - 10), True, MENU_TITLE_TEXT)
        screen.blit(text, text.get_rect(center=rect.center))
        buttons.append((rect, action))

    def choose_source(source):
        global injector_source
        injector_source = source
        set_website_ship_source(source == "WEBSITE")

    def toggle_injection():
        global ship_injection_enabled
        ship_injection_enabled = not ship_injection_enabled
        if not ship_injection_enabled:
            if sm is not None:
                remove_all_injected_ships()
            clear_xplane_ship_export()

    def start_picking(ship):
        nonlocal picking, query, scroll
        picking, query, scroll = ship, "", 0

    def stop_picking():
        nonlocal picking, query, scroll
        picking, query, scroll = None, "", 0

    def pick_model(title):
        try:
            set_ship_model_override(picking, title)
        except OSError as exc:
            notify(f"Model changed, but it could not be saved: {exc}", "warn")
        stop_picking()

    def retry(ship):
        ship_injections.pop(ship.track_number, None)

    def leave():
        nonlocal active
        active = False

    while active and running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.VIDEORESIZE:
                screen = pygame.display.get_surface()
                size = (max(INJECTOR_MIN_SIZE[0], event.w), max(INJECTOR_MIN_SIZE[1], event.h))
                if screen.get_size() != size:
                    screen = pygame.display.set_mode(size, pygame.RESIZABLE)
            elif event.type == pygame.MOUSEWHEEL:
                scroll -= event.y * 60
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                for rect, action in reversed(buttons):
                    if rect.collidepoint(event.pos):
                        action()
                        break
            elif event.type == pygame.KEYDOWN and picking is not None:
                if event.key == pygame.K_ESCAPE:
                    stop_picking()
                elif event.key == pygame.K_BACKSPACE:
                    query, scroll = query[:-1], 0
                elif event.unicode and event.unicode.isprintable():
                    query, scroll = query + event.unicode, 0

        # Ships: fetch from the website, keep them moving, send them to the sim.
        dt = clock.tick(20) / 1000
        update_website_ships()
        update_website_subs()
        apply_ship_source_filter()
        remove_spent_usvs()
        for contact in contacts:
            if getattr(contact, "internal_type", "") != "Surface-Ship":
                continue
            if not update_contact_shadow_following(contact, dt):
                update_ship_route_following(contact)
                apply_ship_command_dynamics(contact, dt)
                if getattr(contact, "speed", 0) != 0:
                    contact.move(dt)
        try:
            if xplane == 1:
                update_ship_injections()
            elif ship_injection_enabled:
                if sm is not None and getattr(sm, "quit", 0):
                    injector_lose_msfs()
                if sm is None and time.time() >= next_connect:
                    next_connect = time.time() + INJECTOR_RECONNECT_SECONDS
                    msfs_connection_error_logged = True  # the window shows this already
                    ensure_msfs_connection()
                if sm is not None:
                    update_ship_injections()
        except OSError as exc:
            print(f"[Injector] lost the simulator: {exc}")
            injector_lose_msfs()

        # Draw
        buttons = []
        width, height = screen.get_size()
        screen.fill(MENU_BG)
        ships = injector_ships()
        if picking is not None and picking not in contacts:
            stop_picking()

        if picking is None:
            screen.blit(menu_font(20, bold=True).render("Ship Injector", True, MENU_TITLE_TEXT), (16, 10))
            button(pygame.Rect(width - 136, 12, 120, 30), "BACK TO vASW", leave)
            third = (width - 48) // 3
            button(pygame.Rect(16, 54, third, 30), "WEBSITE", lambda: choose_source("WEBSITE"), injector_source == "WEBSITE")
            button(pygame.Rect(24 + third, 54, third, 30), "CONFIG FILE", lambda: choose_source("CONFIG"), injector_source == "CONFIG")
            button(
                pygame.Rect(32 + 2 * third, 54, third, 30), "MSFS" if xplane == 0 else "X-Plane",
                lambda: set_simulator_mode("X-Plane" if xplane == 0 else "MSFS")
            )
            button(
                pygame.Rect(16, 92, width - 32, 30),
                "INJECTION ON" if ship_injection_enabled else "INJECTION OFF", toggle_injection,
                colour=(47, 122, 75) if ship_injection_enabled else (177, 59, 59)
            )
            if injector_source == "WEBSITE":
                line, line_colour = website_ship_feed_status()
            else:
                line = f"{len(ships)} ship{'s' if len(ships) != 1 else ''} from your config file"
                line_colour = MENU_MUTED_TEXT
            screen.blit(menu_font(12).render(injector_fit(line, menu_font(12), width - 32), True, line_colour), (16, 130))

            area = pygame.Rect(16, 154, width - 32, height - 170)
            scroll = max(0, min(scroll, max(0, len(ships) * INJECTOR_ROW_H - area.height)))
            screen.set_clip(area)
            if not ships:
                empty = "No ships yet. Add some on the website map." if injector_source == "WEBSITE" else "No ships in the config file."
                screen.blit(menu_font(14).render(empty, True, MENU_MUTED_TEXT), (area.x, area.y + 8))
            for index, ship in enumerate(ships):
                row = pygame.Rect(area.x, area.y + index * INJECTOR_ROW_H - scroll, area.width, INJECTOR_ROW_H - 8)
                if not row.colliderect(area):
                    continue
                pygame.draw.rect(screen, MENU_PANEL_BG, row)
                pygame.draw.rect(screen, MENU_PANEL_BORDER, row, width=1)
                text_w = row.width - 180
                model = gaist_model_title_for_contact(ship) or "none"
                picked = bool(ship_model_pick(ship))
                lines = (
                    (menu_font(14, bold=True), str(ship.name), MENU_TITLE_TEXT),
                    (menu_font(12), f"{ship.internal_class}  ·  {float(ship.speed):.0f} kt  ·  {float(ship.bearing) % 360:03.0f}°", MENU_MUTED_TEXT),
                    (menu_font(12), f"Model: {model}{' (your pick)' if picked else ''}", MENU_ACCENT if picked else MENU_MUTED_TEXT),
                )
                for line_index, (line_font, line_text, line_colour) in enumerate(lines):
                    rendered = line_font.render(injector_fit(line_text, line_font, text_w), True, line_colour)
                    screen.blit(rendered, (row.x + 12, row.y + 6 + line_index * 20))
                status, status_colour = injector_ship_status(ship)
                rendered = menu_font(12).render(status, True, status_colour)
                status_rect = rendered.get_rect(topright=(row.right - 12, row.y + 8))
                screen.blit(rendered, status_rect)
                # Only the part of a row inside the list can be clicked.
                if status.startswith("Failed"):
                    buttons.append((status_rect.inflate(8, 8).clip(area), lambda s=ship: retry(s)))
                button(pygame.Rect(row.right - 148, row.y + 34, 136, 28), "CHANGE MODEL", lambda s=ship: start_picking(s))
                buttons[-1] = (buttons[-1][0].clip(area), buttons[-1][1])
            screen.set_clip(None)
        else:
            title = injector_fit(f"Model for {picking.name}", menu_font(18, bold=True), width - 150)
            screen.blit(menu_font(18, bold=True).render(title, True, MENU_TITLE_TEXT), (16, 12))
            button(pygame.Rect(width - 116, 12, 100, 30), "CANCEL", stop_picking)
            box = pygame.Rect(16, 54, width - 32, 32)
            pygame.draw.rect(screen, (10, 10, 20), box)
            pygame.draw.rect(screen, MENU_ACCENT, box, width=1)
            search = query if query else "Type to search..."
            screen.blit(
                menu_font(14).render(injector_fit(search, menu_font(14), box.width - 20), True, MENU_TITLE_TEXT if query else MENU_MUTED_TEXT),
                (box.x + 10, box.y + 6)
            )
            titles = [
                name for name in model_options_for_contact(picking.internal_type, picking.internal_class, MODEL_LIBRARY_ALL)
                if query.casefold() in name.casefold()
            ]
            count = f"{len(titles)} model{'s' if len(titles) != 1 else ''}. Auto lets vASW choose."
            screen.blit(menu_font(12).render(count, True, MENU_MUTED_TEXT), (16, 94))
            area = pygame.Rect(16, 118, width - 32, height - 134)
            scroll = max(0, min(scroll, max(0, len(titles) * INJECTOR_PICK_ROW_H - area.height)))
            current = ship_model_pick(picking) or "Auto"
            screen.set_clip(area)
            first = scroll // INJECTOR_PICK_ROW_H
            for index in range(first, min(len(titles), first + area.height // INJECTOR_PICK_ROW_H + 2)):
                row = pygame.Rect(area.x, area.y + index * INJECTOR_PICK_ROW_H - scroll, area.width, INJECTOR_PICK_ROW_H - 4)
                button(row, titles[index], lambda t=titles[index]: pick_model(t), titles[index] == current)
                buttons[-1] = (row.clip(area), buttons[-1][1])
            screen.set_clip(None)
        pygame.display.update()

    # Leave the simulator as it was before the injector opened.
    if not old_injection:
        if sm is not None:
            try:
                remove_all_injected_ships()
            except OSError:
                injector_lose_msfs()
        clear_xplane_ship_export()
    ship_injection_enabled = old_injection
    injector_source = None
    sync_ship_inject_button_style()
    if running:
        screen_width, screen_height = old_size
        flags = pygame.FULLSCREEN if settings_window_mode == "Fullscreen" else pygame.RESIZABLE
        screen = pygame.display.set_mode(old_size, flags)
        pygame.display.set_caption("vASW")
        pygame.event.clear(pygame.VIDEORESIZE)
        update_display_viewport()
        radar_terrain_cache["key"] = None


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
# Order of work each frame:
#   1. refresh aircraft position
#   2. process pygame/pygame_gui events
#   3. update sonar/contact state
#   4. draw map, overlays, spectrograms, and UI
set_menu_visible(True)
if any(arg.lower() == "--injector" for arg in sys.argv[1:]):
    run_ship_injector()  # start straight in the small client
while running:
    process_server_commands()
    maybe_server_contact_autosave()
    maybe_write_crash_recovery_snapshot()
    if state == STATE_MENU:
        draw_menu()


    

    if lat is not None and long is not None:

        x, y = latlong_to_pix(lat, long)
        player_sprite.rect.x = x
        player_sprite.rect.y = y




    if not player_is_ship_or_sub():
        # Refresh the live aircraft position. X-Plane writes a JSON file, so throttle
        # disk reads to avoid doing file I/O 60 times per second.
        if xplane == 1:
            now = time.time()
            if now - last_xplane_read_time >= xplane_read_interval:
                last_xplane_read_time = now
                try:
                    if os.path.getsize(json_path) > 0:
                        with open(json_path, 'r') as f:
                            last_xplane_data = json.load(f)
                except (OSError, json.JSONDecodeError):
                    # The simulator may be writing the file at this exact moment.
                    # Keep using the last good position instead of stalling the UI.
                    pass

            if last_xplane_data is not None:
                lat = last_xplane_data["latitude"]
                long = last_xplane_data["longitude"]
                alt = last_xplane_data["altitude_ft"]
                hdg = last_xplane_data["heading_true"]
        else:
            # The simulator may be started after vASW.
            if aq is None and not in_menu and time.time() >= next_msfs_connect:
                next_msfs_connect = time.time() + INJECTOR_RECONNECT_SECONDS
                ensure_msfs_connection()
            if aq:
                sim_lat = aq.get("PLANE_LATITUDE")
                sim_long = aq.get("PLANE_LONGITUDE")
                sim_hdg = aq.get("PLANE_HEADING_DEGREES_TRUE")
                sim_alt = aq.get("INDICATED_ALTITUDE")
                sim_plane_alt = aq.get("PLANE_ALTITUDE")
                sim_groundspeed = aq.get("GROUND_VELOCITY")
                if sim_lat is not None and sim_long is not None:
                    lat = sim_lat
                    long = sim_long
                if sim_alt is not None:
                    alt = sim_alt
                if sim_plane_alt is not None:
                    plane_altitude_ft = sim_plane_alt
                if sim_groundspeed is not None:
                    aircraft_groundspeed_kt = sim_groundspeed
                if sim_hdg is not None:
                    hdg = math.degrees(sim_hdg)











    else:
        update_ship_sub_ownship(dt)

    if not update_check_started and time.time() >= update_check_start_time:
        start_background_update_check()
    maybe_show_update_popup()
    show_update_progress()

    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        elif model_browser_visible and handle_native_model_browser_event(event):
            continue
        elif sim_object_track is not None and handle_sim_object_event(event):
            continue
        elif not in_menu and display_mode in ("MAP", "RADAR") and handle_map_options_event(event):
            continue
        elif not in_menu and display_mode in HF_MODES and handle_hf_tab_event(event):
            continue
        elif event.type == pygame.VIDEORESIZE:
            if settings_window_mode == "Fullscreen":
                continue
            # Do not shrink below the readable menu size (or the smallest
            # monitor's available work area, if that is smaller).
            screen_width, screen_height = max(MIN_WINDOW_WIDTH, event.w), max(MIN_WINDOW_HEIGHT, event.h)
            windowed_screen_size = (screen_width, screen_height)
            # SDL has already resized the display surface; set_mode is only
            # needed to enforce the minimum size, and it flickers while dragging.
            screen = pygame.display.get_surface()
            if screen.get_size() != (screen_width, screen_height):
                screen = pygame.display.set_mode((screen_width, screen_height), pygame.RESIZABLE)
            update_display_viewport()
        elif event.type == pygame.KEYDOWN:
            if model_browser_panel.visible:
                if event.key == pygame.K_ESCAPE:
                    close_model_browser()
                elif event.key == pygame.K_RETURN:
                    select_model_browser_result()
                elif event.key == pygame.K_DOWN and model_browser_matches:
                    model_browser_selection_index = min(
                        len(model_browser_matches) - 1, model_browser_selection_index + 1
                    )
                    refresh_model_browser_results(reset_selection=False)
                elif event.key == pygame.K_UP and model_browser_matches:
                    model_browser_selection_index = max(0, model_browser_selection_index - 1)
                    refresh_model_browser_results(reset_selection=False)
            typing = any(isinstance(element, (pygame_gui.elements.UITextEntryLine, pygame_gui.elements.UITextEntryBox)) for element in (manager.focused_set or ()))
            if event.key == pygame.K_c and not typing and display_mode not in HF_MODES and not point_over_visible_ui(pygame.mouse.get_pos()):
                copy_latlon_at_screen_pos(pygame.mouse.get_pos())


        if event.type == pygame.MOUSEWHEEL:
            mouse_pos = pygame.mouse.get_pos()
            if not scroll_contact_define_container(event.y, mouse_pos) and not point_over_visible_ui(mouse_pos):
                if event.y > 0:
                    map_layer.zoom = min(500, map_layer.zoom * 1.3)
                elif event.y < 0:
                    map_layer.zoom = max(1, map_layer.zoom / 1.3)
                map_group.center((map_centre_x, map_centre_y))

        if event.type == pygame.MOUSEBUTTONDOWN:
            handled_search_pattern_chord = False
            if event.button == 1 and not in_menu:
                for slot in spectrogram_slot_array:
                    if slot.handle_narrowband_drag_start(event.pos):
                        handled_search_pattern_chord = True
                        break
            if event.button == 3:
                for slot in spectrogram_slot_array:
                    if slot.handle_azigram_right_click(event.pos):
                        handled_search_pattern_chord = True
                        break
            if event.button == 3 and getattr(radar_range_button, "visible", True) and radar_range_button.rect.collidepoint(event.pos):
                step_radar_range(-1)
                handled_search_pattern_chord = True
            if event.button in (1, 3) and not in_menu and not point_over_visible_ui(event.pos):
                pressed_buttons = pygame.mouse.get_pressed(3)
                both_primary_buttons = (
                    (event.button == 1 and pressed_buttons[2]) or
                    (event.button == 3 and pressed_buttons[0])
                )
                if both_primary_buttons:
                    pattern_world = right_display_pos_to_world(internal_mouse_pos(event.pos))
                    if pattern_world is not None:
                        open_search_pattern_panel(pattern_world)
                        measure_dragging = False
                        measure_drag_start_world = None
                        measure_drag_current_world = None
                        mouse_down = False
                        handled_search_pattern_chord = True

            if not handled_search_pattern_chord and event.button == 1 and not in_menu and not point_over_visible_ui(event.pos):
                click_internal = internal_mouse_pos(event.pos)
                if ray_trace_mode != "OFF":
                    click_world_raw = right_display_pos_to_world(click_internal)
                    if click_world_raw is not None and handle_ray_trace_click(click_world_raw):
                        handled_search_pattern_chord = True
                if not handled_search_pattern_chord:
                    click_world = snapped_right_display_pos_to_world(click_internal)
                else:
                    click_world = None
                if click_world is not None:
                    now = time.time()
                    double_click = (
                        measure_last_click_pos is not None and
                        now - measure_last_click_time <= 0.35 and
                        pygame.Vector2(event.pos).distance_to(measure_last_click_pos) <= 8
                    )
                    if double_click:
                        ownship_world = pygame.Vector2(latlong_to_pix(player_pos.x, player_pos.y))
                        measure_locked = {"start": ownship_world, "end": click_world}
                        measure_dragging = False
                        measure_drag_start_world = None
                        measure_drag_current_world = None
                        measure_last_click_time = 0.0
                        measure_last_click_pos = None
                    else:
                        measure_locked = None
                        measure_dragging = True
                        measure_drag_start_world = click_world
                        measure_drag_current_world = click_world
                        measure_last_click_time = now
                        measure_last_click_pos = pygame.Vector2(event.pos)

            if not handled_search_pattern_chord and event.button == 3 and not point_over_game_bars(internal_mouse_pos(event.pos)):
                org_mouse_x, org_mouse_y = pygame.mouse.get_pos()
                clicked_contact = find_contact_at_internal_pos(internal_mouse_pos((org_mouse_x, org_mouse_y)))
                if clicked_contact is not None:
                    set_selected_contact(clicked_contact)
                    mouse_down = False
                elif internal_mouse_pos((org_mouse_x, org_mouse_y)).x > LEFT_PANEL_WIDTH:
                    mouse_down = True
                    map_pos_x = map_centre_x
                    map_pos_y = map_centre_y

            if event.button in (4, 5) and scroll_contact_define_container(1 if event.button == 4 else -1, event.pos):
                pass
            elif event.button == 4:  # scroll up
                map_layer.zoom = min(500,map_layer.zoom*1.3)
                map_group.center((map_centre_x,map_centre_y))

            elif event.button == 5:  # scroll down
                map_layer.zoom = max(1,map_layer.zoom/1.3)
                map_group.center((map_centre_x,map_centre_y))

        if event.type == pygame.MOUSEBUTTONUP:
            if event.button == 1:
                for slot in spectrogram_slot_array:
                    if slot.handle_narrowband_drag_end(event.pos):
                        measure_dragging = False
                        measure_drag_start_world = None
                        measure_drag_current_world = None
                        break
            if event.button == 1 and measure_dragging:
                release_world = snapped_right_display_pos_to_world(internal_mouse_pos(event.pos))
                if release_world is not None and measure_drag_start_world is not None:
                    if pygame.Vector2(measure_drag_start_world).distance_to(release_world) > 2:
                        measure_locked = {"start": measure_drag_start_world, "end": release_world}
                measure_dragging = False
                measure_drag_start_world = None
                measure_drag_current_world = None
            if event.button == 3:
                mouse_down = False





        if event.type == pygame.MOUSEMOTION:
            for slot in spectrogram_slot_array:
                slot.handle_narrowband_drag_motion(event.pos)

        if event.type == pygame.MOUSEMOTION and measure_dragging:
            current_world = snapped_right_display_pos_to_world(internal_mouse_pos(event.pos))
            if current_world is not None:
                measure_drag_current_world = current_world

        if event.type == pygame_gui.UI_TEXT_ENTRY_CHANGED:
           if event.ui_element == model_browser_search and model_browser_panel.visible:
                refresh_model_browser_results()
           for row in contact_define_row_array:
                row.clear_invalid_field(event.ui_element)
                if event.ui_element == row.contact_name_textbox:
                    text = row.contact_name_textbox.get_text()
                    row.name_entered = text
                    if row.contact_name_textbox.get_text():
                        row.contact_name_label.set_text(f'<font color="#99C979">Contact Name</font>')
                    else:
                        row.contact_name_label.set_text("Contact Name")

                if event.ui_element == row.sub_lat_textbox:
                    text = row.sub_lat_textbox.get_text()

                    if text == "":
                        row.sub_lat_label.set_text("Latitude")  # neutral
                    elif is_valid_lat(text):
                        row.lat_entered = float(text)
                        row.sub_lat_label.set_text('<font color="#99C979">Latitude</font>')
                    else:
                        row.sub_lat_label.set_text('<font color="#b13b3b">Latitude</font>')





                if event.ui_element == row.sub_long_textbox:
                    text = row.sub_long_textbox.get_text()

                    if text == "":
                        row.sub_long_label.set_text("Longitude")  # neutral
                    elif is_valid_lon(text):
                        row.long_entered = float(text)
                        row.sub_long_label.set_text('<font color="#99C979">Longitude</font>')
                    else:
                        row.sub_long_label.set_text('<font color="#b13b3b">Longitude</font>')



                if event.ui_element == row.sub_range_textbox:
                    text = row.sub_range_textbox.get_text()

                    if text == "":
                        row.sub_range_label.set_text("Range (NM)")  # neutral
                    elif float(text) <= 250:
                        row.range_entered = float(text)
                        row.sub_range_label.set_text('<font color="#99C979">Range (NM)</font>')
                    else:
                        row.sub_range_label.set_text('<font color="#b13b3b">Range (NM)</font>')

                if event.ui_element == row.sub_speed_textbox:
                    text = row.sub_speed_textbox.get_text()

                    if text == "":
                        row.sub_speed_label.set_text("Speed (KTS)")  # neutral
                    elif float(text) <= 50:
                        row.speed_entered = float(text)
                        row.sub_speed_label.set_text('<font color="#99C979">Speed (KTS)</font>')
                    else:
                        row.sub_speed_label.set_text('<font color="#b13b3b">Speed (KTS)</font>')



                if event.ui_element == row.sub_depth_textbox:

                    text = row.sub_depth_textbox.get_text()

                    if text == "":
                        row.sub_depth_label.set_text("Depth (M)")  # neutral
                    elif float(text) <= 10000:
                        row.depth_entered = float(text)
                        row.sub_depth_label.set_text('<font color="#99C979">Depth (M)</font>')
                    else:
                        row.sub_depth_label.set_text('<font color="#b13b3b">Depth (M)</font>')


                if event.ui_element == row.sub_bearing_textbox:
                    text = row.sub_bearing_textbox.get_text()

                    if text == "":
                        row.sub_bearing_label.set_text("Bearing (°)")  # neutral
                    elif 0 <= float(text) <= 360:
                        
                            row.bearing_entered = float(text)
                            row.sub_bearing_label.set_text('<font color="#99C979">Bearing (°)</font>')
                    else:
                        row.sub_bearing_label.set_text('<font color="#b13b3b">Bearing (°)</font>')





        if event.type in (pygame_gui.UI_TEXT_ENTRY_CHANGED, pygame_gui.UI_TEXT_ENTRY_FINISHED) and event.ui_element == depth_entry:
            depth = read_buoy_depth(depth_entry.get_text(), depth)
            if event.type == pygame_gui.UI_TEXT_ENTRY_FINISHED:
                depth_entry.set_text(str(depth))

        if hasattr(pygame_gui, "UI_TEXT_ENTRY_CHANGED") and event.type == pygame_gui.UI_TEXT_ENTRY_CHANGED:
            if event.ui_element in (nav_heading_entry, nav_speed_entry, nav_depth_entry):
                if event.ui_element == nav_heading_entry:
                    ownship_route_active = False
                    ownship_route_status = "Manual heading"
                    nav_route_status_label.set_text(ownship_route_status)
                apply_nav_command_entries(format_fields=False)

        if event.type == pygame_gui.UI_TEXT_ENTRY_FINISHED:
            if event.ui_element == hf_tune_entry:
                try:
                    hf_tune(hf_tune_entry.get_text())
                except ValueError:
                    hf_tune(hf_tuned_khz)
            for row in contact_define_row_array:

                # CONTACT NAME (no formatting needed)
                if event.ui_element == row.contact_name_textbox:
                    text = row.contact_name_textbox.get_text()
                    row.name_entered = text.strip()

                # LATITUDE
                if event.ui_element == row.sub_lat_textbox:
                    text = row.sub_lat_textbox.get_text()

                    try:
                        value = float(text)
                        if -90 <= value <= 90:
                            row.lat_entered = value
                            row.sub_lat_textbox.set_text(f"{value:.5f}")
                        else:
                            row.sub_lat_textbox.set_text("")
                    except:
                        row.sub_lat_textbox.set_text("")

                # LONGITUDE
                if event.ui_element == row.sub_long_textbox:
                    text = row.sub_long_textbox.get_text()

                    try:
                        value = float(text)
                        if -180 <= value <= 180:
                            row.long_entered = value
                            row.sub_long_textbox.set_text(f"{value:.5f}")
                        else:
                            row.sub_long_textbox.set_text("")
                    except:
                        row.sub_long_textbox.set_text("")

                # RANGE (NM)
                if event.ui_element == row.sub_range_textbox:
                    text = row.sub_range_textbox.get_text()

                    try:
                        value = float(text)
                        if 0 <= value <= 250:
                            row.range_entered = value
                            row.sub_range_textbox.set_text(f"{value:.1f}")
                        else:
                            row.sub_range_textbox.set_text("")
                    except:
                        row.sub_range_textbox.set_text("")

                # SPEED (knots)
                if event.ui_element == row.sub_speed_textbox:
                    text = row.sub_speed_textbox.get_text()

                    try:
                        value = float(text)
                        if 0 <= value <= 50:
                            row.speed_entered = value
                            row.sub_speed_textbox.set_text(f"{int(value)}")
                        else:
                            row.sub_speed_textbox.set_text("")
                    except:
                        row.sub_speed_textbox.set_text("")

                # DEPTH (m)
                if event.ui_element == row.sub_depth_textbox:
                    text = row.sub_depth_textbox.get_text()

                    try:
                        value = float(text)
                        if 0 <= value <= 10000:
                            row.depth_entered = value
                            row.sub_depth_textbox.set_text(f"{int(value)}")
                        else:
                            row.sub_depth_textbox.set_text("")
                    except:
                        row.sub_depth_textbox.set_text("")

                # BEARING (°)
                if event.ui_element == row.sub_bearing_textbox:
                    text = row.sub_bearing_textbox.get_text()

                    try:
                        value = float(text)
                        if 0 <= value <= 360:
                            row.bearing_entered = value
                            row.sub_bearing_textbox.set_text(f"{int(value):03d}")
                        else:
                            row.sub_bearing_textbox.set_text("")
                    except:
                        row.sub_bearing_textbox.set_text("")

                if event.ui_element == row.route_textbox:
                    row.route_text_entered = row.route_textbox.get_text().strip()
                if event.ui_element == row.shadow_target_textbox:
                    row.shadow_target_entered = row.shadow_target_textbox.get_text().strip()

            if event.ui_element in (search_pattern_datum_lat_entry, search_pattern_datum_lon_entry):
                apply_typed_search_datum()
            if event.ui_element in (
                search_pattern_heading_entry,
                search_pattern_length_entry,
                search_pattern_spacing_entry,
                search_pattern_buoy_spacing_entry,
                search_pattern_count_entry
            ):
                generate_search_pattern()
            if event.ui_element in (search_pattern_offset_bearing_entry, search_pattern_offset_range_entry):
                apply_search_offset_from_aircraft()
            if event.ui_element == search_pattern_import_entry:
                import_search_pattern_waypoints()
            if event.ui_element in (nav_heading_entry, nav_speed_entry, nav_depth_entry):
                if event.ui_element == nav_heading_entry:
                    ownship_route_active = False
                    ownship_route_status = "Manual heading"
                    nav_route_status_label.set_text(ownship_route_status)
                apply_nav_command_entries()
            if event.ui_element == ship_heading_entry and selected_contact_is_surface_ship():
                heading_text = ship_heading_entry.get_text().strip()
                requested_heading = float(heading_text) if heading_text else current_aircraft_heading_deg(getattr(selected_contact, "bearing", 0))
                request_ship_heading(selected_contact, requested_heading)
                send_multiplayer_contact_command("ship_heading", selected_contact, heading=requested_heading)
                sync_ship_command_controls(update_heading_text=True)
                update_contact_context_panel()
            if event.ui_element == ship_speed_entry and selected_contact_is_surface_ship():
                speed_text = ship_speed_entry.get_text().strip()
                request_ship_speed(selected_contact, speed_text)
                send_multiplayer_contact_command("ship_speed", selected_contact, speed=speed_text)
                sync_ship_command_controls(update_heading_text=True)
                update_contact_context_panel()
            if event.ui_element == ship_route_speed_entry and selected_contact_is_surface_ship():
                route_speed_text = ship_route_speed_entry.get_text().strip()
                set_ship_route_speed(selected_contact, route_speed_text)
                send_multiplayer_contact_command("ship_route_speed", selected_contact, speed=route_speed_text)
                sync_ship_command_controls(update_heading_text=True)
                update_contact_context_panel()
            if event.ui_element == contact_route_entry:
                if selected_contact_is_friendly_surface_ship():
                    route_text = contact_route_entry.get_text()
                    assign_ship_route_from_text(selected_contact, route_text)
                    send_multiplayer_contact_command("ship_route", selected_contact, route_text=route_text)
                    update_contact_context_panel()
            if event.ui_element == nav_route_entry:
                if selected_contact_is_surface_ship():
                    assign_ship_route_from_text(selected_contact, nav_route_entry.get_text())
                    update_contact_context_panel()
                else:
                    import_ownship_route_from_nav_entry()
            if event.ui_element == multiplayer_password_entry:
                update_multiplayer_settings_from_menu()
                sync_multiplayer_menu_status()
            if event.ui_element == multiplayer_callsign_entry:
                update_multiplayer_settings_from_menu()
                sync_multiplayer_menu_status()
                sync_settings_fields()
            if event.ui_element == settings_callsign_entry:
                MULTIPLAYER_CALLSIGN = sanitize_multiplayer_callsign(settings_callsign_entry.get_text())
                settings_callsign_entry.set_text(MULTIPLAYER_CALLSIGN)
                multiplayer_callsign_entry.set_text(MULTIPLAYER_CALLSIGN)
                sync_multiplayer_menu_status()
                sync_settings_fields()

        if event.type == pygame_gui.UI_DROP_DOWN_MENU_CHANGED:
            if event.ui_element == multiplayer_role_dropdown:
                set_multiplayer_role(dropdown_value(event.text))
                sync_settings_fields()
            if event.ui_element == multiplayer_aircraft_dropdown:
                MULTIPLAYER_AIRCRAFT_TYPE = dropdown_value(event.text)
                update_multiplayer_settings_from_menu()
                sync_multiplayer_menu_status()
                sync_settings_fields()
            if event.ui_element == multiplayer_player_type_dropdown:
                MULTIPLAYER_PLAYER_TYPE = dropdown_value(event.text)
                refresh_control_contact_dropdown("Auto")
                update_multiplayer_platform_selector_visibility()
                update_multiplayer_settings_from_menu()
                sync_multiplayer_menu_status()
                update_nav_control_visibility()
            if event.ui_element == multiplayer_team_dropdown:
                MULTIPLAYER_TEAM = dropdown_value(event.text)
                update_multiplayer_settings_from_menu()
                for team_contact in contacts:
                    apply_player_team_identity(team_contact)
                sync_multiplayer_menu_status()
            if event.ui_element == multiplayer_contact_dropdown:
                ownship_control_contact_key = dropdown_value(event.text)
                ownship_control_contact_track = selected_control_contact_track_from_label(ownship_control_contact_key)
                update_multiplayer_settings_from_menu()
                sync_multiplayer_menu_status()
            if event.ui_element == settings_resolution_dropdown:
                apply_resolution_option(event.text)
            if event.ui_element == settings_window_mode_dropdown:
                apply_window_mode(event.text)
            if event.ui_element == settings_sound_dropdown:
                apply_sound_level(event.text)
            if event.ui_element == settings_simulator_dropdown:
                set_simulator_mode(event.text)
                sync_settings_fields()
            if event.ui_element == settings_aircraft_dropdown:
                MULTIPLAYER_AIRCRAFT_TYPE = dropdown_value(event.text)
                multiplayer_aircraft_dropdown.selected_option = event.text
                sync_multiplayer_menu_status()
                sync_settings_fields()
            for row in contact_define_row_array:
                if event.ui_element == row.internal_type_dropdown:
                    row.set_internal_type(dropdown_value(event.text))
                if event.ui_element == row.internal_class_dropdown:
                    selected_class = dropdown_value(event.text)
                    row.internal_class_entered = selected_class
                    row.internal_class_label.set_text('<font color="#99C979">Class</font>')
                    if row.internal_type_entered == "Sub-surface":
                        row.class_entered = selected_class
                    else:
                        row.class_entered = ""
                    row.refresh_model_dropdown("Auto")
                    row.update_route_visibility()
                if event.ui_element == row.team_dropdown:
                    row.set_team(dropdown_value(event.text))

        if event.type == pygame_gui.UI_BUTTON_PRESSED:
            if event.ui_element == model_browser_close_button:
                close_model_browser()
            elif event.ui_element == model_browser_select_button:
                select_model_browser_result()
            elif event.ui_element == model_browser_previous_button and model_browser_matches:
                model_browser_selection_index = max(0, model_browser_selection_index - MODEL_BROWSER_PAGE_SIZE)
                refresh_model_browser_results(reset_selection=False)
            elif event.ui_element == model_browser_next_button and model_browser_matches:
                model_browser_selection_index = min(
                    len(model_browser_matches) - 1, model_browser_selection_index + MODEL_BROWSER_PAGE_SIZE
                )
                refresh_model_browser_results(reset_selection=False)
            if event.ui_element == settings_button:
                sync_settings_fields()
                set_settings_panel_visible(not settings_panel_visible)
            if event.ui_element == token_save_button:
                save_tokens()
            for token_name, token_button in token_clear_buttons.items():
                if event.ui_element == token_button:
                    token_entries[token_name].set_text("")
                    store_token(token_name, "")
            if event.ui_element in (settings_injector_button, menu_injector_button):
                run_ship_injector()
                break
            if event.ui_element == settings_close_button:
                set_settings_panel_visible(False)
            if event.ui_element == settings_update_button:
                check_and_install_update()
            if event.ui_element == update_popup_update_button:
                check_and_install_update()
            if event.ui_element == update_popup_later_button:
                cancel_update()
                set_update_popup_visible(False)
            if event.ui_element == duplicate_contact_cancel_button:
                set_duplicate_contact_popup_visible(False)
            if event.ui_element == duplicate_contact_override_button:
                if duplicate_contact_pending_row is not None:
                    define_contact_from_row(duplicate_contact_pending_row, override_duplicate=True)
                set_duplicate_contact_popup_visible(False)
            for row in list(contact_define_row_array):
                if event.ui_element == row.model_picker_button:
                    open_model_browser(row)
                if event.ui_element == row.broadcasting_checkbox:
                    row.set_broadcasting(not row.broadcasting_entered)
                if event.ui_element == row.delete_contact_button:
                    contact_name = row_contact_name(row)
                    target_contact = next((contact for contact in contacts if str(getattr(contact, "name", "")) == contact_name), None)
                    if multiplayer_role == "JOIN" and not multiplayer_contact_password_ok():
                        notify("Delete ignored: enter the contact password in the Multiplayer panel first.", "warn")
                        continue
                    if multiplayer_role == "JOIN" and target_contact is not None:
                        send_multiplayer_contact_command("delete", target_contact)
                    delete_contact_define_row(row, delete_live=True)
                    continue
                
                if event.ui_element == row.define_contact_button:
                    define_contact_from_row(row, prompt_duplicate=False)
                    continue

        if event.type == pygame_gui.UI_BUTTON_PRESSED: # menu simulator button
            if event.ui_element == hf_receivers_button:
                open_hf_tab("RECEIVERS")
            if event.ui_element == hf_decrypt_mode_button:
                open_hf_tab("HF")
            if event.ui_element == hf_orders_mode_button:
                open_hf_tab("ORDERS")
            if event.ui_element == vlf_mode_button:
                open_hf_tab("DOWNLINK")
            if event.ui_element == dipper_mode_button:
                open_hf_tab("DIPPER")
            if event.ui_element == hf_decrypt_button:
                hf_run_decrypt()
            if event.ui_element == hf_clear_button:
                hf_clear()
            if event.ui_element == map_mode_button:
                display_mode = "MAP"
                update_nav_control_visibility()
                sync_display_mode_control_visibility()
            if event.ui_element == radar_mode_button:
                display_mode = "RADAR"
                update_nav_control_visibility()
                sync_display_mode_control_visibility()
            if event.ui_element == radar_orientation_button:
                radar_orientation = "NORTH" if radar_orientation == "TRACK" else "TRACK"
                radar_orientation_button.set_text("NORTH UP" if radar_orientation == "NORTH" else "TRACK UP")
            if event.ui_element == radar_range_button:
                step_radar_range(1)
            if event.ui_element == bearing_lines_button:
                bearing_lines_visible = not bearing_lines_visible
                sync_bearing_lines_button_style()
            if event.ui_element == ship_inject_button:
                ship_injection_enabled = not ship_injection_enabled
                if not ship_injection_enabled:
                    remove_all_injected_ships()
                    clear_xplane_ship_export()
                sync_ship_inject_button_style()
            if event.ui_element == xbt_tab_button:
                open_xbt_panel()
            if event.ui_element == xbt_panel_close_button:
                xbt_panel_visible = False
                xbt_panel_selected_label = None
                xbt_panel_close_button.hide()
                xbt_raytrace_button.hide()
                xbt_raytrace_clear_button.hide()
                if xbt_panel_select_dropdown is not None:
                    xbt_panel_select_dropdown.hide()
                data_Surface.fill(TAC_PANEL, rect=pygame.Rect((8, 578), (930, 414)))
            if event.ui_element == xbt_raytrace_button:
                begin_ray_trace_selection()
            if event.ui_element == xbt_raytrace_clear_button:
                clear_ray_trace()
            if event.ui_element == contact_delete_button:
                if selected_contact is not None:
                    if multiplayer_role == "JOIN":
                        if multiplayer_contact_password_ok():
                            send_multiplayer_contact_command("delete", selected_contact)
                            delete_contact(selected_contact)
                        else:
                            notify("Delete ignored: enter the contact password in the Multiplayer panel first.", "warn")
                    else:
                        delete_contact(selected_contact)
                continue
            if event.ui_element == contact_context_close_button:
                contact_context_user_closed = True
                hide_contact_context_controls()
            if event.ui_element == search_pattern_generate_button:
                generate_search_pattern()
            if event.ui_element == search_pattern_auto_buoy_button:
                auto_drop_search_pattern_buoys()
            if event.ui_element == auto_buoy_button:
                auto_drop_search_pattern_buoys()
            if event.ui_element == search_pattern_copy_button:
                copy_search_pattern_waypoints()
            if event.ui_element == search_pattern_import_button:
                import_search_pattern_waypoints()
            if event.ui_element == nav_import_route_button:
                if selected_contact_is_surface_ship():
                    assign_ship_route_from_text(selected_contact, nav_route_entry.get_text())
                    update_contact_context_panel()
                else:
                    import_ownship_route_from_nav_entry()
            if event.ui_element == search_pattern_close_button:
                set_search_pattern_panel_visible(False)
            if event.ui_element == search_pattern_apply_datum_button:
                apply_typed_search_datum()
            if event.ui_element == search_pattern_apply_offset_button:
                apply_search_offset_from_aircraft()
            if event.ui_element == search_pattern_save_reference_button:
                save_search_pattern_reference()
            if event.ui_element == search_pattern_clear_reference_button:
                clear_search_pattern_references()

            if event.ui_element == save_button:
                saved_config = {
                    "description": "vASW config",
                    "xplane": xplane,
                    "submarines": [],
                    "possubs": possub_areas
                }
                if isinstance(config, dict) and "aishub" in config:
                    saved_config["aishub"] = config["aishub"]
                if isinstance(config, dict) and "hf" in config:
                    saved_config["hf"] = config["hf"]
                if isinstance(config, dict) and "website_subs" in config:
                    saved_config["website_subs"] = config["website_subs"]
                # Keep the Ship Source choice (and any feed URL/token) with the scenario.
                ship_feed_section = config.get("website_ships") if isinstance(config, dict) else None
                saved_config["website_ships"] = dict(ship_feed_section) if isinstance(ship_feed_section, dict) else {}
                saved_config["website_ships"]["enabled"] = bool(website_ships_settings()["enabled"])

                for row in contact_define_row_array:
                    row.update_from_textboxes()
                    # Only save rows with a valid name and class
                    if row.name_entered and row.internal_type_entered and row.internal_class_entered:
                        acoustic_class = row.internal_class_entered if row.internal_type_entered == "Sub-surface" else "Akula"
                        saved_contact = {
                            "name": row.name_entered,
                            "latitude": row.lat_entered,
                            "longitude": row.long_entered,
                            "range": normalized_range_nm(getattr(row, "range_entered", 0)),
                            "speed": row.speed_entered,
                            "depth": row.depth_entered,
                            "bearing": row.bearing_entered,
                            "class": acoustic_class,
                            "internal_type": row.internal_type_entered,
                            "internal_class": row.internal_class_entered,
                            "broadcasting": row.broadcasting_entered,
                            "team": row.team_entered,
                            "shadow_target": row.shadow_target_entered,
                            "shadow_distance_nm": 5.0,
                            "model_library": row.selected_model_library,
                            "model": row.selected_model
                        }
                        row.route_text_entered = row.route_textbox.get_text().strip()
                        row.shadow_target_entered = row.shadow_target_textbox.get_text().strip()
                        if row.shadow_target_entered:
                            saved_contact["shadow_target"] = row.shadow_target_entered
                            saved_contact["shadow_distance_nm"] = 5.0
                        else:
                            saved_contact.pop("shadow_target", None)
                            saved_contact.pop("shadow_distance_nm", None)
                        if row.is_route_enabled() and row.route_text_entered:
                            saved_contact["route_text"] = row.route_text_entered
                        live_contact = next((contact for contact in contacts_for_saving() if getattr(contact, "name", None) == row.name_entered), None)
                        merge_live_contact_state_into_saved(saved_contact, live_contact)
                        if row.shadow_target_entered:
                            saved_contact["shadow_target"] = row.shadow_target_entered
                            saved_contact["shadow_distance_nm"] = 5.0
                        else:
                            saved_contact.pop("shadow_target", None)
                            saved_contact.pop("shadow_distance_nm", None)
                        route_config = ship_route_config_from_contact(live_contact) if live_contact is not None else None
                        if route_config is not None:
                            saved_contact["route"] = route_config
                        elif row.is_route_enabled() and row.route_text_entered:
                            route_config = ship_route_config_from_saved_config(saved_contact)
                            if route_config is not None:
                                saved_contact["route"] = route_config
                        saved_config["submarines"].append(saved_contact)

                try:
                    with open("config.json", "w") as f:
                        json.dump(saved_config, f, indent=4)
                    saved_count = len(saved_config["submarines"])
                    notify(f"Scenario saved · {saved_count} contact{'s' if saved_count != 1 else ''}", "ok")
                except OSError as exc:
                    notify(f"Scenario not saved: {exc}", "error")
            if event.ui_element in (load_button, crash_recovery_button):
                restoring_crash_recovery = event.ui_element == crash_recovery_button

                if restoring_crash_recovery:
                    config_path = CRASH_RECOVERY_FILE
                else:
                    base_path = getattr(sys, '_MEIPASS', os.path.dirname(os.path.abspath(__file__)))
                    config_path = os.path.join(base_path, 'config.json')

                # LOAD FILE
                with open(config_path, "r") as f:
                    config = json.load(f)

                if restoring_crash_recovery:
                    runtime = config.get("runtime", {}) if isinstance(config, dict) else {}
                    xplane = int(config.get("xplane", xplane) or 0)
                    lat = runtime.get("latitude", lat)
                    long = runtime.get("longitude", long)
                    alt = runtime.get("altitude_ft", alt)
                    hdg = float(runtime.get("heading", hdg) or hdg)
                    display_mode = str(runtime.get("display_mode", display_mode) or "MAP")
                    if display_mode not in ("MAP", "RADAR"):
                        display_mode = "MAP"
                    apply_sound_level(f"{float(runtime.get('sound_level', master_sound_level) or master_sound_level) * 100:.0f}%")
                    MULTIPLAYER_PLAYER_TYPE = str(runtime.get("multiplayer_player_type", MULTIPLAYER_PLAYER_TYPE))
                    MULTIPLAYER_TEAM = str(runtime.get("multiplayer_team", MULTIPLAYER_TEAM))
                    multiplayer_role = str(runtime.get("multiplayer_role", multiplayer_role))
                    simulator_button.set_text("X-Plane" if xplane == 1 else "MSFS")

                possub_areas[:] = possub.load(config.get("possubs"))
                changed_possubs()
                clear_website_subs()
                contacts.clear()  # clear old contacts
                parked_local_ships.clear()

                # Clear old rows if you want a fresh start
                for row in contact_define_row_array:
                    row.row_panel.kill()
                contact_define_row_array.clear()

                # Create new rows as needed
                for i, sub_conf in enumerate(config["submarines"]):
                    # Rebuild both the simulation contact and its editable menu row.
                    contact_acoustic_class = sub_conf.get("class", "Akula")
                    internal_type = sub_conf.get("internal_type", "Sub-surface")
                    internal_class = sub_conf.get("internal_class", contact_acoustic_class if internal_type == "Sub-surface" else "Unknown")
                    if internal_type == "Sub-surface" and (internal_class == "Random" or contact_acoustic_class == "Random"):
                        internal_class = resolve_submarine_class_selection("Random")
                        contact_acoustic_class = internal_class
                    broadcasting = bool(sub_conf.get("broadcasting", internal_type == "Surface-Ship"))
                    contact_team = sub_conf.get("team", "Neutral")
                    if contact_team not in CONTACT_TEAM_OPTIONS:
                        contact_team = "Neutral"
                    shadow_target = shadow_target_name_from_saved_config(sub_conf)
                    shadow_distance_nm = shadow_distance_from_saved_config(sub_conf)
                    selected_model_library = normalize_model_library(sub_conf.get("model_library", MODEL_LIBRARY_AUTO))
                    selected_model = str(sub_conf.get("model", "Auto") or "Auto")
                    spawn_lat, spawn_lon = random_point_within_range_nm(
                        sub_conf["latitude"],
                        sub_conf["longitude"],
                        normalized_range_nm(sub_conf.get("range", 0))
                    )
                    if internal_type == "Sub-surface":
                        SubClass = sub_classes.get(contact_acoustic_class, AkulaSubmarine)
                        submarine = SubClass(
                            name=sub_conf["name"],
                            contact_lat=spawn_lat,
                            contact_long=spawn_lon,
                            speed=sub_conf["speed"],
                            depth=sub_conf["depth"],
                            bearing=sub_conf["bearing"]
                        )
                    elif internal_type == "Surface-Ship" and internal_class == "Civilian":
                        submarine = make_civilian_surface_contact(
                            name=sub_conf["name"],
                            contact_lat=spawn_lat,
                            contact_long=spawn_lon,
                            speed=sub_conf["speed"],
                            bearing=sub_conf["bearing"]
                        )
                        submarine.depth = sub_conf["depth"]
                    elif internal_type == "Surface-Ship":
                        submarine = Contact(
                            name=sub_conf["name"],
                            tones=[],
                            contact_lat=spawn_lat,
                            contact_long=spawn_lon,
                            speed=sub_conf["speed"],
                            depth=sub_conf["depth"],
                            bearing=sub_conf["bearing"]
                        )
                        submarine.internal_type = internal_type
                        submarine.internal_class = internal_class
                        gaist_model_title_for_contact(submarine)
                        apply_surface_ship_acoustic_profile(submarine)
                    elif internal_type == "Biological":
                        if internal_class == "Whale":
                            submarine = make_whale_contact(
                                name=sub_conf["name"],
                                contact_lat=spawn_lat,
                                contact_long=spawn_lon,
                                speed=sub_conf["speed"],
                                bearing=sub_conf["bearing"]
                            )
                            submarine.depth = sub_conf["depth"]
                        else:
                            submarine = Contact(
                                name=sub_conf["name"],
                                tones=[],
                                contact_lat=spawn_lat,
                                contact_long=spawn_lon,
                                speed=sub_conf["speed"],
                                depth=sub_conf["depth"],
                                bearing=sub_conf["bearing"]
                            )
                    else:
                        submarine = Contact(
                            name=sub_conf["name"],
                            tones=[],
                            contact_lat=spawn_lat,
                            contact_long=spawn_lon,
                            speed=sub_conf["speed"],
                            depth=sub_conf["depth"],
                            bearing=sub_conf["bearing"]
                        )
                    submarine.name = sub_conf["name"]
                    submarine.internal_type = internal_type
                    submarine.internal_class = internal_class
                    submarine.model_library = selected_model_library
                    if selected_model != "Auto":
                        submarine.gaist_model_title = selected_model
                    elif internal_type == "Surface-Ship":
                        submarine.gaist_model_title = ""
                        gaist_model_title_for_contact(submarine)
                        apply_surface_ship_acoustic_profile(submarine)
                    submarine.broadcasting = broadcasting
                    submarine.team = contact_team
                    submarine.shadow_target_name = shadow_target
                    submarine.shadow_distance_nm = shadow_distance_nm
                    route_config = ship_route_config_from_saved_config(sub_conf)
                    if route_config is not None and configure_ship_route(submarine, route_config):
                        apply_ship_route_elapsed_position(submarine)
                    apply_saved_contact_state(submarine, sub_conf)
                    apply_player_team_identity(submarine)
                    if getattr(submarine, "source", "") == "HostCivilian" and getattr(submarine, "host_civilian_owner", ""):
                        host_civilian_traffic_generated_origins.add(str(submarine.host_civilian_owner))
                    contacts.append(submarine)

                    if contact_define_row_array:
                        new_x = contact_define_row_array[-1].row_panel.rect.right + 10
                    else:
                        new_x = 5

                    new_row = ContactDefineRow(y=0, manager=manager, container=contact_define_container)
                    new_row.row_panel.set_relative_position((new_x, 10))  # position next to last row
                    contact_define_row_array.append(new_row)

                    # Populate the row's textboxes
                    new_row.contact_name_textbox.set_text(sub_conf["name"])
                    new_row.sub_lat_textbox.set_text(str(sub_conf["latitude"]))
                    new_row.sub_long_textbox.set_text(str(sub_conf["longitude"]))
                    new_row.sub_range_textbox.set_text(f"{normalized_range_nm(sub_conf.get('range', 0)):.1f}")
                    new_row.set_internal_type(internal_type, internal_class, selected_model, refresh_model=False)
                    new_row.set_model_library(selected_model_library, selected_model, full_model_options=False)
                    new_row.set_broadcasting(broadcasting)
                    new_row.set_team(contact_team)
                    new_row.shadow_target_textbox.set_text(shadow_target)
                    new_row.shadow_target_entered = shadow_target
                    new_row.shadow_distance_nm_entered = shadow_distance_nm
                    new_row.sub_speed_textbox.set_text(str(int(sub_conf["speed"])))
                    new_row.sub_bearing_textbox.set_text(str(int(sub_conf["bearing"])))
                    new_row.sub_depth_textbox.set_text(str(int(sub_conf["depth"])))
                    new_row.route_textbox.set_text(route_text_from_saved_config(sub_conf))
                    new_row.update_from_textboxes()
                    new_row.defined_contact_track = getattr(submarine, "track_number", None)
                    new_row.update_route_visibility()

                update_all_contact_shadow_following()
                update_contact_define_scroll_area()
                if restoring_crash_recovery:
                    state = STATE_GAME
                    in_menu = False
                    set_menu_visible(False)
                    update_nav_control_visibility()
                    sync_display_mode_control_visibility()
                    sync_settings_fields()
                    write_crash_recovery_snapshot("recovered session")
                    notify(f"Recovered last session · {len(contacts)} contacts", "ok")
                else:
                    loaded_count = len(config.get("submarines", []))
                    notify(f"Scenario loaded · {loaded_count} contact{'s' if loaded_count != 1 else ''}", "ok")

            if event.ui_element == start_button:
                duplicate_row, duplicate_name = first_duplicate_contact_row()
                if duplicate_row is not None:
                    set_duplicate_contact_popup_visible(True, duplicate_row, duplicate_name)
                    continue
                update_multiplayer_settings_from_menu()
                if multiplayer_role == "JOIN" and multiplayer_host_seen is None:
                    notify("Can't start as JOIN: no host found on the network. Start one copy of vASW as HOST first.", "warn")
                    sync_multiplayer_menu_status()
                    continue
                draw_start_loading_progress(0.08, "Checking multiplayer")
                if multiplayer_is_host_role():
                    draw_start_loading_progress(0.18, "Starting multiplayer server")
                    ensure_multiplayer_socket()
                total_contact_rows = max(1, len(contact_define_row_array))
                for row_index, row in enumerate(contact_define_row_array):
                    draw_start_loading_progress(0.24 + 0.18 * ((row_index + 1) / total_contact_rows), "Preparing contacts")
                    bearing_text = row.sub_bearing_textbox.get_text()
                    if bearing_text:
                        submarine_bearing = float( row.sub_bearing_textbox.get_text())
                    else:
                        submarine_bearing = random.randint(1,360)

                    speed_text =  row.sub_speed_textbox.get_text()
                    if speed_text:
                        submarine_speed = float(speed_text)
                    else:
                        submarine_speed = random.uniform(2.0, 25.0)   
                    class_text = row.internal_class_entered if row.internal_type_entered == "Sub-surface" else ""

                draw_start_loading_progress(0.44, "Resolving mission setup")

                # Resolve class
                if not class_text or str(class_text).lower() == "random":
                    submarine_class = resolve_submarine_class_selection("Random")
                else:
                    submarine_class = class_text

                # Get class data


                state = STATE_GAME
                start_game(draw_start_loading_progress)
                in_menu = False
                set_menu_visible(False)
                write_crash_recovery_snapshot("session start")
                draw_start_loading_progress(1.0, "Ready")

            if event.ui_element == civilian_traffic_button:
                generate_dynamic_civilian_traffic()

            if event.ui_element == ship_source_website_button:
                set_website_ship_source(True)
            if event.ui_element == ship_source_local_button:
                set_website_ship_source(False)

            if event.ui_element == whale_traffic_button:
                generate_random_whales()
                
            if event.ui_element == simulator_button:
                set_simulator_mode("MSFS" if xplane == 1 else "X-Plane")
                sync_settings_fields()
            


            
            for slot in spectrogram_slot_array:
                if event.ui_element == slot.toggle_range_circle_button:
                    if is_numeric_channel(slot.selected):
                        selected_channel = int(slot.selected)

                        # Find the matching sono
                        matching_sono = None
                        for sono in sono_array:
                            if sono.channel == selected_channel:
                                matching_sono = sono
                                break

                        if matching_sono is not None:
                            # Toggle the range circle
                            matching_sono.range_circle = not matching_sono.range_circle

                            sync_slot_range_circle_button_style(slot)
                if event.ui_element == slot.toggle_bearing_lines_button:
                    if slot.selected is not None:
                        matching_sono = slot.get_passive_sonobuoy_for_slot()
                        if matching_sono is not None:
                            matching_sono.bearing_lines_visible = not getattr(matching_sono, "bearing_lines_visible", True)
                            slot.bearing_lines_visible = matching_sono.bearing_lines_visible
                        else:
                            slot.bearing_lines_visible = not slot.bearing_lines_visible
                    else:
                        slot.bearing_lines_visible = not slot.bearing_lines_visible
                    slot.sync_bearing_lines_button_style()
                if event.ui_element == slot.difar_display_button:
                    slot.display_mode = "AZIGRAM" if slot.display_mode == "SPECTROGRAM" else "SPECTROGRAM"
                    slot.sync_difar_display_button_style()
                if event.ui_element == slot.band_mode_button:
                    slot.band_mode = "NARROWBAND" if slot.band_mode == "BROADBAND" else "BROADBAND"
                    slot.sync_band_mode_button_style()
                if event.ui_element == slot.listen_button:
                    with listen_audio_lock:
                        if listening_spectrogram_slot is slot:
                            listening_spectrogram_slot = None
                        elif slot.get_passive_sonobuoy_for_slot() is not None:
                            listening_spectrogram_slot = slot
                    for display_slot in spectrogram_slot_array:
                        display_slot.sync_listen_button_style()
                if event.ui_element == slot.scuttle_button:
                    if slot.selected != None:
                        with listen_audio_lock:
                            if listening_spectrogram_slot is slot:
                                listening_spectrogram_slot = None
                        if not is_numeric_channel(slot.selected):
                            selected_xbt_label = str(slot.selected)
                            removed_profile = xbt_profiles.pop(selected_xbt_label, None)
                            if selected_xbt_label in sono_channel_array:
                                sono_channel_array.remove(selected_xbt_label)
                            if removed_profile is not None and getattr(removed_profile, "position", None) is not None:
                                xbt_array = [
                                    item for item in xbt_array
                                    if not (
                                        isinstance(item, pygame.Vector2) and item.distance_to(removed_profile.position) < 1
                                    ) and not (
                                        isinstance(item, (tuple, list)) and len(item) >= 2 and
                                        pygame.Vector2(item[0], item[1]).distance_to(removed_profile.position) < 1
                                    )
                                ]
                            if not xbt_profiles:
                                xbt_exists = False
                                latest_xbt_profile = None
                                xbt_panel_selected_label = None
                            elif xbt_panel_selected_label == selected_xbt_label:
                                xbt_panel_selected_label = latest_xbt_label()
                            update_xbt_panel_selector()
                            slot.selected = None
                            for display_slot in spectrogram_slot_array:
                                if display_slot.selected == selected_xbt_label:
                                    display_slot.selected = None
                                display_slot.update_ui()
                                display_slot.sync_listen_button_style()
                            continue

                        channel_number_to_return = int(slot.selected)
                        if isinstance(slot.get_active_sonobuoy_for_slot(), DippingSonar):
                            # It's on a cable, so winch it in. Only its own aircraft can.
                            if own_dipper is not None and int(own_dipper.channel) == channel_number_to_return:
                                if not own_dipper.recovering:
                                    toggle_dipping_sonar()
                            else:
                                notify("That dipping sonar belongs to another player.", "warn")
                            continue
                        


                        #if str(channel_number_to_return) in channel_names:
                        channel_names.append(str(channel_number_to_return))
                        if str(channel_number_to_return) in sono_channel_array:
                            sono_channel_array.remove(str(channel_number_to_return))
                        channel_names.sort(key=int)

                        
                        sono_array = [s for s in sono_array if s.channel != channel_number_to_return]
                        active_sono_array = [s for s in active_sono_array if int(s.channel) != channel_number_to_return]
                        spectro_array = [ui for ui in spectro_array if ui.sono.channel != channel_number_to_return]

                        slot.selected = None
    
                        starting_option = "None"

                    
                        channel_names.sort(key=int)
                        sono_channel_array.sort(key=lambda x: int(x) if x.isdigit() else -1)
                        for display_slot in spectrogram_slot_array:
                            if display_slot.selected == channel_number_to_return:
                                display_slot.selected = None
                            display_slot.update_ui()
                            display_slot.sync_listen_button_style()




            if event.ui_element == launch_button:
                if sono_selection != None:
                    if not player_pos_known:
                        notify("No position from the simulator yet, so nothing can be launched.", "warn")
                        continue
                    if sono_selection in DIPPER_SONARS:
                        toggle_dipping_sonar()
                        continue
                    if not sonoArmed:
                        notify("Nothing launched: press ARM first.", "warn")
                        continue
                    if multiplayer_role == "JOIN":
                        if send_multiplayer_launch_request():
                            if sono_selection in ("SSQ-53D(DIFAR)", "SSQ-62(DICASS)", "SSQ-36B(XBT)"):
                                advance_displayed_channel_after_launch(displayed_channel)
                            sonoArmed = False
                            sync_arm_button_style()
                        else:
                            print("[MP] launch blocked: JOIN has no host link")
                        continue
                    
                    if sono_selection == "SSQ-53D(DIFAR)":
                        pending_sono_launch_channel = displayed_channel
                        launch_channel = displayed_channel
                        active_sonobuoy = False
                        launch_sonobuoy()
                        sonoArmed = False
                        sync_arm_button_style()
                        sono_timer_start = pygame.time.get_ticks()
                        
                        


                    elif sono_selection == "SSQ-36B(XBT)":
                        launch_xbt()
                        sonoArmed = False
                        sync_arm_button_style()
                    elif sono_selection == "STINGRAY(TORPEDO)":
                        launch_torp()
                        sonoArmed = False
                        sync_arm_button_style()
                    elif sono_selection == "SSQ-62(DICASS)":
                        pending_sono_launch_channel = displayed_channel
                        launch_channel = displayed_channel
                        launch_active_sonobuoy()
                        sonoArmed = False
                        sync_arm_button_style()
                        sono_timer_start = pygame.time.get_ticks()
            



            if event.ui_element == arm_button:
                arm_sonobuoy()
            if event.ui_element == torpedo_designate_button and selected_contact is not None:
                if torpedo_designated_contact is selected_contact:
                    torpedo_designated_contact = None
                else:
                    torpedo_designated_contact = selected_contact
                sync_torpedo_designate_button_style()
                update_contact_context_panel()
            if event.ui_element == contact_lines_button and selected_contact is not None:
                selected_contact.bearing_lines_hidden = not getattr(selected_contact, "bearing_lines_hidden", False)
                send_multiplayer_contact_command("lines", selected_contact, bearing_lines_hidden=selected_contact.bearing_lines_hidden)
                sync_contact_lines_button_style()
                update_contact_context_panel()
            if event.ui_element == ship_stop_button and selected_contact_is_surface_ship():
                request_ship_stop(selected_contact)
                send_multiplayer_contact_command("ship_stop", selected_contact)
                update_contact_context_panel()
            if event.ui_element == ship_heading_button and selected_contact_is_surface_ship():
                heading_text = ship_heading_entry.get_text().strip()
                requested_heading = float(heading_text) if heading_text else current_aircraft_heading_deg(getattr(selected_contact, "bearing", 0))
                request_ship_heading(selected_contact, requested_heading)
                send_multiplayer_contact_command("ship_heading", selected_contact, heading=requested_heading)
                sync_ship_command_controls(update_heading_text=True)
                update_contact_context_panel()
            if event.ui_element == ship_speed_button and selected_contact_is_surface_ship():
                speed_text = ship_speed_entry.get_text().strip()
                request_ship_speed(selected_contact, speed_text)
                send_multiplayer_contact_command("ship_speed", selected_contact, speed=speed_text)
                sync_ship_command_controls(update_heading_text=True)
                update_contact_context_panel()
            if event.ui_element == sim_object_button and selected_contact_is_surface_ship():
                open_sim_object_picker(selected_contact)
            if event.ui_element == ship_resume_route_button and selected_contact_is_surface_ship():
                resume_ship_route(selected_contact)
                send_multiplayer_contact_command("ship_resume_route", selected_contact)
                sync_ship_command_controls(update_heading_text=True)
                update_contact_context_panel()
            if event.ui_element == ship_route_speed_button and selected_contact_is_surface_ship():
                route_speed_text = ship_route_speed_entry.get_text().strip()
                set_ship_route_speed(selected_contact, route_speed_text)
                send_multiplayer_contact_command("ship_route_speed", selected_contact, speed=route_speed_text)
                sync_ship_command_controls(update_heading_text=True)
                update_contact_context_panel()
            if event.ui_element == contact_route_button:
                if selected_contact_is_friendly_surface_ship():
                    route_text = contact_route_entry.get_text()
                    assign_ship_route_from_text(selected_contact, route_text)
                    send_multiplayer_contact_command("ship_route", selected_contact, route_text=route_text)
                    update_contact_context_panel()
                else:
                    print("Route ignored: select a friendly surface ship contact first")
            if event.ui_element == ship_spawn_aft_button:
                if selected_contact_is_surface_ship():
                    spawn_aircraft_aft_of_ship(selected_contact)
                    update_contact_context_panel()
                else:
                    print("Ship aft spawn ignored: select a surface ship contact first")
            if event.ui_element == ship_deck_lock_button:
                if selected_contact_is_surface_ship():
                    toggle_ship_deck_lock(selected_contact)
                    send_multiplayer_contact_command("deck_lock", selected_contact)
                    sync_ship_command_controls(update_heading_text=True)
                    update_contact_context_panel()
                else:
                    print("Deck lock ignored: select a surface ship contact first")
        if event.type == pygame_gui.UI_DROP_DOWN_MENU_CHANGED:


            if not in_menu:
                if event.ui_element == search_pattern_type_dropdown:
                    search_pattern_selected_type = event.text
                    generate_search_pattern()
                if event.ui_element == search_pattern_anchor_mode_dropdown:
                    search_pattern_anchor_mode = event.text
                    generate_search_pattern()
                if xbt_panel_select_dropdown is not None and event.ui_element == xbt_panel_select_dropdown:
                    xbt_panel_selected_label = event.text if event.text in xbt_profiles else None
                if event.ui_element == sonobuoy_dropdown:
                    sono_selection = event.text
                    sync_torpedo_control_visibility()
                if event.ui_element == torpedo_mode_dropdown:
                    selected_torpedo_mode = event.text
                    sync_torpedo_control_visibility()
                if event.ui_element == torpedo_frequency_dropdown:
                    selected_torpedo_frequency = float(event.text)

                if event.ui_element == contact_type_dropdown and selected_contact is not None:
                    selected_contact.operator_classified = True
                    selected_contact.classification_type = event.text
                    class_options = contact_possible_type_list.get(event.text, contact_possible_type_list["Unknown"])
                    selected_contact.classification_class = class_options[0]
                    send_multiplayer_contact_command("classify", selected_contact, classification_type=selected_contact.classification_type, classification_class=selected_contact.classification_class)

                    contact_class_dropdown.kill()
                    contact_class_dropdown = pygame_gui.elements.UIDropDownMenu(
                        options_list=class_options,
                        starting_option=class_options[0],
                        relative_rect=contact_context_dropdown_rect("class"),
                        manager=manager,
                        expansion_height_limit=180
                    )
                    contact_class_dropdown.show()
                    update_contact_context_panel()

                if event.ui_element == contact_class_dropdown and selected_contact is not None:
                    selected_contact.operator_classified = True
                    selected_contact.classification_class = event.text
                    send_multiplayer_contact_command("classify", selected_contact, classification_type=selected_contact.classification_type, classification_class=selected_contact.classification_class)
                    update_contact_context_panel()

                if event.ui_element == contact_status_dropdown and selected_contact is not None:
                    selected_contact.operator_classified = True
                    selected_contact.identity_status = event.text.split(" - ")[0]
                    send_multiplayer_contact_command("identity", selected_contact, identity_status=selected_contact.identity_status)
                    update_contact_context_panel()

                if event.ui_element == contact_country_dropdown and selected_contact is not None:
                    selected_contact.operator_classified = True
                    selected_contact.country = event.text
                    send_multiplayer_contact_command("country", selected_contact, country=selected_contact.country)
                    update_contact_context_panel()
                
                for slot in spectrogram_slot_array:
                    if event.ui_element == slot.channel_dropdown:
                        if event.text == "None":
                            slot.selected = None
                        elif is_numeric_channel(event.text):
                            slot.selected = int(event.text)
                        else:
                            slot.selected = None
                        selected_sono = slot.get_passive_sonobuoy_for_slot()
                        if selected_sono is not None:
                            slot.bearing_lines_visible = getattr(selected_sono, "bearing_lines_visible", True)
                        slot.sync_bearing_lines_button_style()
                    if event.ui_element == slot.marker_type_dropdown:
                        slot.marker_type = event.text
                        marker_options = spectrogram_marker_class_list.get(slot.marker_type, ["None"])
                        slot.marker_class = marker_options[0]
                        slot.update_ui()
                        slot.disable_slot_ui()
                    if event.ui_element == slot.marker_class_dropdown:
                        slot.marker_class = event.text

            for contact in contacts:

                if event.ui_element == contact.type_dropdown:

                    selected_type = event.text
                    options = contact_possible_type_list[selected_type]

                    rect = contact.class_dropdown.relative_rect

                    contact.class_dropdown.kill()

                    contact.class_dropdown = pygame_gui.elements.UIDropDownMenu(
                        options,
                        options[0],
                        rect,
                        manager
                    )



                        


                

        

                
            
        manager.process_events(ui_event_for_internal_canvas(event))
        
    # fill the screen with a color to wipe away anything from last frame




    apply_pending_canvas_resize()
    map_surf.fill(TAC_BG)
    internal_surface.fill((5, 5, 10))
    current_time = pygame.time.get_ticks() / 1000  # convert ms to seconds
  

    


 
    keys = pygame.key.get_pressed()
    if lat is None or long is None:
        pass
    else:
        player_pos = pygame.Vector2(float(lat),float(long))
        player_pos_known = True
        update_auto_buoy_system()
        update_search_progress()
        update_permanent_ownship_sonar()
        update_manual_deck_lock()
        update_dipping_sonar(dt)

    drop_lost_dippers()
    update_multiplayer()
    update_host_civilian_traffic()
    update_website_ships()
    update_website_subs()
    apply_ship_source_filter()
    update_hf_settings()
    update_hf_radio()



    if mouse_down:

        mouse_x, mouse_y = pygame.mouse.get_pos()
        
        dx = org_mouse_x - mouse_x
        dy = org_mouse_y - mouse_y

        # Scale movement by zoom
        map_centre_x = map_pos_x + dx / map_layer.zoom
        map_centre_y = map_pos_y + dy / map_layer.zoom

        map_group.center((map_centre_x, map_centre_y))
                
        


    if sono_timer.check():
        sono_reached_surface = True

    if timer.check():
        time_elapsed = True

    if sono_reached_surface == True:
        if active_sonobuoy == True:
            sono_channel = pending_sono_launch_channel if pending_sono_launch_channel is not None else displayed_channel
            active_world_pos = latlong_to_pix(player_pos.x,player_pos.y)
            spawn_splash(active_world_pos)
            spawn_msfs_splash(player_pos.x, player_pos.y)
            active_sono = Active_Sonobuoy(active_world_pos,depth, sonoS_surface,len(sono_array),sono_channel,2,3,7,200)
            print(displayed_channel, sono_channel)
            active_sono_array.append(active_sono)
            announce_buoy_depth(active_sono)

            sonoArmed = False
            sync_arm_button_style()
            sono_reached_surface = False
            if str(sono_channel) not in sono_channel_array:
                sono_channel_array.append(str(sono_channel))
            sono_channel_array.sort(key=lambda x: int(x) if x.isdigit() else -1)
            for slot in spectrogram_slot_array:
                slot.update_ui()
            advance_displayed_channel_after_launch(sono_channel)
            pending_sono_launch_channel = None
        else:
            sono_channel = pending_sono_launch_channel if pending_sono_launch_channel is not None else displayed_channel
            sono_world_pos = latlong_to_pix(player_pos.x,player_pos.y)
            spawn_splash(sono_world_pos)
            spawn_msfs_splash(player_pos.x, player_pos.y)
            sono = Sonobuoy(sono_world_pos,depth, sonoD_surface,len(sono_array),sono_channel)
            spectrogram_ui = SpectrogramUI(sono)
            spectro_array.append(spectrogram_ui)
            sono_array.append(sono)
            announce_buoy_depth(sono)



            #sono_channel_array.append(str(len(sono_array)))
            if str(sono_channel) not in sono_channel_array:
                sono_channel_array.append(str(sono_channel))
            sono_channel_array.sort(key=lambda x: int(x) if x.isdigit() else -1)
            sonoArmed = False
            sync_arm_button_style()
            for slot in spectrogram_slot_array:
                slot.update_ui()
            sono_reached_surface = False
            advance_displayed_channel_after_launch(sono_channel)
            pending_sono_launch_channel = None



    for slot in spectrogram_slot_array:
        slot.disable_slot_ui()
    map_overlay_surface.fill((0,0,0,0))

    remove_spent_usvs()
    for contact in contacts:
        if not hasattr(contact, "pos") or not hasattr(contact, "tones"):
            continue
        if any(tone.label == "FMCW" for tone in contact.tones):
            continue
        if not update_contact_shadow_following(contact, dt):
            update_ship_route_following(contact)
            apply_ship_command_dynamics(contact, dt)
            if getattr(contact, "speed", 0) != 0:
                contact.move(dt)
        append_fading_trail(contact, contact.pos, max_points=120)

    update_website_sub_routes()
    update_submarine_reactions(dt)
    update_hf_submarines(dt)
    update_seabed_depths(dt)

    for torpedo in torp_array:
        torpedo.update(dt, contacts, draw_map=(display_mode == "MAP"))
    torp_array = [torpedo for torpedo in torp_array if not torpedo.finished]
    update_ship_injections()
    update_msfs_splashes()
    if display_mode == "MAP":
        draw_ship_routes(map_overlay_surface)
        draw_contact_map_trails(map_overlay_surface)
        draw_splash_effects(map_overlay_surface)

    # DICASS pings are represented as temporary synthetic contacts for passive
    # audio. Clear old ping contacts once, then append the current pings below.
    contacts = [
        c for c in contacts
        if not any(tone.label == "FMCW" for tone in c.tones)
    ]

    for i,active_sono in enumerate(active_sono_array):

        active_sono_latlong = pix_to_latlong(active_sono.x,active_sono.y)
        if display_mode == "MAP":
            active_sono.update()

        active_range = 20
        transmitting, current_freq_khz, source_db, progress = active_sono.generate_active_sonar_ping()
        active_sono.current_transmitting = transmitting
        active_sono.current_freq_hz = current_freq_khz
        active_sono.current_source_db = source_db
        active_sono.current_ping_progress = progress
        beat_khz = active_sono.beat_frequency(target_range_nm=active_range, relative_velocity_m_s=2)

        if transmitting:
            active_sono_contact = Contact(
                "DICASS",
                [
                    Tone(
                        freq=current_freq_khz,  # kHz → Hz
                        db=source_db,
                        label="FMCW"
                    )
                ],
                active_sono_latlong[0],
                active_sono_latlong[1],0,400,360
            )

            # Append the new active sonobuoy contact

        else:
            active_sono_contact = Contact(
                "DICASS",
                [
                    Tone(
                        freq=current_freq_khz,  # kHz → Hz
                        db=0,
                        label="FMCW"
                    )
                ],
                active_sono_latlong[0],
                active_sono_latlong[1],0,400,360
            )
        contacts.append(active_sono_contact)

        for contact in contacts:
            if is_dicass_ping_contact(contact):
                continue
            contact_latlong = contact.contact_lat,contact.contact_long
            dist = haversine(contact_latlong[0],contact_latlong[1],pix_to_latlong(active_sono.x,active_sono.y)[0],pix_to_latlong(active_sono.x,active_sono.y)[1])
            contact_depth = float(getattr(contact, "depth", 0) or 0)
            active_depth = buoy_depth_m(active_sono)
            active_lat, active_lon = pix_to_latlong(active_sono.x, active_sono.y)
            path = seabed_path(contact_latlong[0], contact_latlong[1], active_lat, active_lon)
            two_way_loss = 2.0 * (difar_transmission_loss(dist, current_freq_khz) + seabed_path_loss(path, dist, current_freq_khz, contact_depth, active_depth))
            layer_loss = environmental_acoustic_loss(dist, current_freq_khz, contact_depth, active_depth, path["mean"] if path else None)
            target_strength_db = 18.0 if contact_is_submarine(contact) else 10.0
            echo_db = source_db + target_strength_db - two_way_loss - layer_loss
            clutter_db = bottom_clutter_db(dist, active_depth, current_freq_khz, sea_depth_at(active_lat, active_lon) or None)
            contact.active_echo_db = echo_db
            contact.active_clutter_db = clutter_db
            if transmitting and active_sono is own_dipper and dist < active_sono.max_range_nm:
                note_dipper_echo(contact, dist, haversine_bearing(active_lat, active_lon, *contact_latlong), echo_db - clutter_db)
            if transmitting and dist < getattr(active_sono, "max_range_nm", 5.0) and echo_db >= clutter_db + 3.0:
                render_x,render_y = map_layer.translate_point(latlong_to_pix(contact_latlong[0],contact_latlong[1]))
                mark_contact_detected_unknown(contact)
                if display_mode == "MAP":
                    contact.contact_rect = draw_map_contact_marker(
                        map_overlay_surface,
                        contact,
                        (render_x, render_y),
                        map_layer.zoom
                    )
                contact.active_detected_until = max(getattr(contact, "active_detected_until", 0.0), time.time() + getattr(active_sono, "echo_hold_s", 1.0))
                


    for i,sono in enumerate(list(sono_array) + listening_dipper_ears()):
        if channel_is_selected_or_listened(sono.channel):
            sono_lat, sono_lon = pix_to_latlong(sono.x, sono.y)
            for contact in contacts:
                if is_dicass_ping_contact(contact) or not getattr(contact, "tones", None):
                    continue
                dist = haversine(contact.contact_lat, contact.contact_long, sono_lat, sono_lon)
                path = seabed_path(contact.contact_lat, contact.contact_long, sono_lat, sono_lon)
                for tone in contact.tones:
                    received_db = difar_received_db(
                        tone.db,
                        dist,
                        tone.freq,
                        getattr(contact, "depth", 0),
                        buoy_depth_m(sono),
                        path
                    )
                    received_snr = received_db - difar_background_noise_db(tone.freq)
                    if received_snr < DIFAR_MIN_SNR_DB:
                        tone.received_db.pop(str(sono.channel), None)
                        tone.received_freq.pop(str(sono.channel), None)
                        continue
                    received_freq = doppler_shifted_frequency(tone.freq, contact, sono_lat, sono_lon)
                    tone.set_received_db_and_freq(sono.channel, received_db, received_freq)

        sono.update(offset, draw_map=(display_mode == "MAP"))
      

    player_pos_pix = latlong_to_pix(player_pos.x, player_pos.y)
    screen_pos = map_layer.translate_point((player_pos_pix[0], player_pos_pix[1]))
    if display_mode == "MAP":
        draw_heading_line(map_overlay_surface, (screen_pos), hdg-90, min(120, 10*map_layer.zoom), TAC_BLUE, 1)

        player_rect = sonoT_surface.get_rect(center=screen_pos)
        map_overlay_surface.blit(sonoT_surface, player_rect)
        draw_xbt_map_icons(map_overlay_surface)
        draw_manual_azigram_bearing_lines_map(map_overlay_surface)
        draw_remote_aircraft_map(map_overlay_surface)


    for contact in contacts:
        if hasattr(contact, "detecting_buoys"):
            contact.detecting_buoys.clear()
        active_detected_until = getattr(contact, "active_detected_until", 0)
        if (
            not contact_is_surface_ship(contact) and
            not is_dicass_ping_contact(contact) and
            time.time() >= active_detected_until
        ):
            contact.detected = False

    detections_by_contact = {}
    for buoy in list(sono_array) + listening_dipper_ears():
        for detection in getattr(buoy, "detections", []):
            if not detection.get("contact_like", True):
                continue
            if detection["uncert"] > DIFAR_LOCALIZATION_MAX_UNCERT_DEG:
                continue
            detections_by_contact.setdefault(detection["contact"], []).append((buoy, detection))

    for contact, buoy_detections in detections_by_contact.items():
        if len(buoy_detections) < 2:
            continue

        has_crossing_bearings = False
        for i in range(len(buoy_detections)):
            for j in range(i + 1, len(buoy_detections)):
                bearing_a = buoy_detections[i][1]["bearing"]
                bearing_b = buoy_detections[j][1]["bearing"]
                bearing_diff = abs((bearing_a - bearing_b + 180) % 360 - 180)
                if bearing_diff > 7.5:
                    has_crossing_bearings = True
                    break
            if has_crossing_bearings:
                break

        if not has_crossing_bearings:
            continue

        for buoy, _ in buoy_detections:
            contact.detecting_buoys.add(buoy)

        render_x, render_y = map_layer.translate_point(
            latlong_to_pix(contact.contact_lat, contact.contact_long)
        )
        mark_contact_detected_unknown(contact)
        if display_mode == "MAP":
            contact.contact_rect = draw_map_contact_marker(
                map_overlay_surface,
                contact,
                (render_x, render_y),
                map_layer.zoom
            )
    if display_mode == "MAP":
        draw_visible_contacts_on_map(map_overlay_surface)
    current_time_sec = time.time()

    if current_time_sec - last_save_time >= SPECTROGRAM_UPDATE_INTERVAL_SEC:
        last_save_time = current_time_sec

        active_spectrogram_channels = set()
        for slot in spectrogram_slot_array:
            if is_numeric_channel(slot.selected):
                active_spectrogram_channels.add(int(slot.selected))
        with listen_audio_lock:
            listening_slot = listening_spectrogram_slot
        if listening_slot is not None and is_numeric_channel(listening_slot.selected):
            active_spectrogram_channels.add(int(listening_slot.selected))

        for spectrogram_ui in spectro_array:
            if spectrogram_ui.sono.channel not in active_spectrogram_channels:
                continue
            spectrogram_ui.update()
    update_dipper_page_history()
    update_spectrogram_listener()
    #draw_contact_menu()
    if display_mode == "MAP":
        draw_contact_creation_range_circles(map_overlay_surface)
        draw_scale_bar(map_overlay_surface, map_layer)
    if not in_menu:
        update_contact_context_panel()
    
    for slot in spectrogram_slot_array:
        slot.draw()
    draw_xbt_panel(data_Surface)
    
    # The menu is opaque and covers the whole canvas, so skip composing the
    # map and panels underneath it.
    if in_menu:
        internal_surface.blit(menu_surface, (0,0))
    else:
        if display_mode == "RADAR":
            draw_radar_display(map_surf)
        elif display_mode == "RECEIVERS":
            draw_hf_receivers(map_surf)
        elif display_mode == "HF":
            draw_hf_decrypt(map_surf)
        elif display_mode == "ORDERS":
            draw_hf_orders(map_surf)
        elif display_mode == "DOWNLINK":
            draw_downlink(map_surf)
        elif display_mode == "DIPPER":
            draw_dipper_page(map_surf)
        else:
            draw_map_background(map_surf)
        if display_mode not in HF_MODES:
            draw_search_pattern(map_surf)
            draw_ray_trace_overlay(map_surf)
            draw_measurements(map_surf)

        internal_surface.blit(map_surf,(LEFT_PANEL_WIDTH,0))
        if display_mode == "MAP":
            internal_surface.blit(map_overlay_surface,(LEFT_PANEL_WIDTH,0))
        internal_surface.blit(data_Surface,(0,0))
        draw_game_bars(internal_surface)


    if in_menu:
        draw_menu()

    dt = clock.tick(60) / 1000
    sync_hf_controls()
    sync_token_status()
    manager.update(dt)

    # Draw all GUI widgets in the same logical coordinate system as the game.
    # Scaling happens only after the full frame, including nested menu widgets,
    # has been composed.
    manager.draw_ui(internal_surface)
    draw_model_browser_overlay(internal_surface)
    draw_sim_object_picker(internal_surface)
    draw_notifications(internal_surface)
    draw_map_options(internal_surface)

    # In game the canvas fills the window; the menu may be letterboxed.
    view = display_viewport_rect.clip(screen.get_rect())
    if view.size != screen.get_size():
        screen.fill(MENU_BG)
    if internal_surface.get_size() == view.size:
        screen.blit(internal_surface, view.topleft)
    elif screen.get_bitsize() == internal_surface.get_bitsize() and view.size == display_viewport_rect.size:
        pygame.transform.smoothscale(internal_surface, view.size, screen.subsurface(view))
    else:
        screen.blit(pygame.transform.smoothscale(internal_surface, view.size), view.topleft)

 #selected_sonobuoy.hz,selected_sonobuoy.db
    if not in_menu and any(slot.display_mode == "AZIGRAM" for slot in spectrogram_slot_array):
        key_center = (
            display_viewport_rect.x + int(900 * display_scale),
            display_viewport_rect.y + int(1038 * display_scale)
        )
        key_radius = max(8, int(14 * display_scale))
        draw_azigram_colour_key(screen, key_center, key_radius)

    pygame.display.update()
 
stop_listen_audio()
close_multiplayer_socket()
clear_crash_recovery_snapshot()
pygame.quit()



