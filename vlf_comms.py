"""VLF broadcasts to submarines for vASW: stations, three-letter words and replies.

The cipher is the HF one (hf_comms). For the game only.
"""
import datetime
import re

import hf_comms
import hf_orders

STATIONS = {
    "ANTHORN": {"lat": 54.9114, "lon": -3.2786, "vlfKhz": 19.6, "hfKhz": 5420.0, "callsign": "GQD"},
    "SKELTON": {"lat": 54.7319, "lon": -2.8831, "vlfKhz": 22.1, "hfKhz": 6835.0, "callsign": "SKELTON"},
}
ROUTING = {"ANTHORN": "RNANTH", "SKELTON": "RNSKEL"}
VLF_RANGE_NM = 3000.0
UPLINK_SECONDS = 20.0
BROADCAST_SECONDS = 30.0
BROADCAST_GAP_SECONDS = 60.0
BROADCASTS = 5
REPLY_SECONDS = 20.0
MAX_WORDS = 8

# Which subs can hear VLF. Deeper than this they need a floating wire aerial,
# which only works slowly and not too deep.
SHALLOW_M = 30.0
WIRE_DEPTH_M = 300.0
FOOT_M = 0.3048
WIRE_SPEED_KT = 15.0

BASES = {
    # A sea route is found to the first point, then straight legs to the last.
    # BLUFOR ends off the Clyde, as far up as the map has water.
    "BLUFOR": [(55.30, -5.15), (55.60, -4.98)],
    "REDFOR": [(69.50, 33.60)],
}


def _whole(value, low, high, name):
    text = str(value).strip()
    if not re.fullmatch(r"\d{1,4}", text) or not low <= int(text) <= high:
        raise ValueError(f"{name}: enter a whole number from {low} to {high}.")
    return int(text)


def _optional_depth(value, word):
    return word if not str(value).strip() else f"{word} {_whole(value, 0, 600, word):03d}"


# word -> (meaning, hint for the value box or "", line builder)
WORDS = {
    "SFC": ("Surface", "", lambda v: "SFC"),
    "PER": ("Periscope depth", "", lambda v: "PER"),
    "DEC": ("Descend", "Depth in metres, or empty for 100 deeper", lambda v: _optional_depth(v, "DEC")),
    "ASC": ("Ascend", "Depth in metres, or empty for 50 shallower", lambda v: _optional_depth(v, "ASC")),
    "CRS": ("Course", "Degrees, 0 to 360", lambda v: f"CRS {_whole(v, 0, 360, 'CRS') % 360:03d}"),
    "SPD": ("Speed", "Knots, 0 to 30", lambda v: f"SPD {_whole(v, 0, 30, 'SPD'):03d}"),
    "STP": ("Stop", "", lambda v: "STP"),
    "QTE": ("Quiet: 4 knots, no HF", "", lambda v: "QTE"),
    "PRO": ("Proceed to", "55.5, -5.0 or 5530N 00500W", lambda v: f"PRO {hf_orders.format_latlon(*hf_orders.parse_latlon(v))}"),
    "RTB": ("Return to base", "", lambda v: "RTB"),
    "RPT": ("Report position on HF", "", lambda v: "RPT"),
    "ACK": ("Acknowledge on HF", "", lambda v: "ACK"),
    "SIL": ("HF silence", "", lambda v: "SIL"),
    "RES": ("Resume HF reports", "", lambda v: "RES"),
}
MENU = [f"{word} - {entry[0]}" for word, entry in WORDS.items()]


def value_hint(choice, feet=False):
    word = choice[:3]
    if feet and word in ("DEC", "ASC"):
        return f"Depth in feet, or empty for {'330 deeper' if word == 'DEC' else '160 shallower'}"
    return WORDS[word][1]


def word_line(choice, value="", feet=False):
    """The message line for one menu choice. Raises ValueError with a reason.

    feet: the depth was typed in feet. The message itself is always in metres.
    """
    word = choice[:3]
    if feet and word in ("DEC", "ASC") and str(value).strip():
        value = round(_whole(value, 0, int(600 / FOOT_M), word) * FOOT_M)
    return WORDS[word][2](value)


def clean_name(text):
    return " ".join(re.sub(r"[^A-Z0-9 -]", " ", str(text).upper()).split())[:32]


def build_message(station, sub, lines, serial, when=None):
    when = when or datetime.datetime.now(datetime.timezone.utc)
    sub = clean_name(sub)
    if not sub:
        raise ValueError("Enter the submarine's name.")
    if not lines:
        raise ValueError("Add at least one word.")
    return "\n".join([f"VLF {station} {serial % 1000:03d}", f"TO {sub}", hf_comms.dtg(when), "BT", *lines, "BT"])


MESSAGE = re.compile(r"VLF ([A-Z]+) (\d{3})\nTO ([A-Z0-9 -]{1,32})\n([^\n]{1,30})\nBT\n(.+)\nBT", re.DOTALL)


def read_message(text):
    """(station, serial, sub name, date-time, lines), or None if it isn't a VLF message."""
    match = MESSAGE.fullmatch(text)
    if not match or match.group(1) not in STATIONS:
        return None
    return match.group(1), match.group(2), match.group(3), match.group(4), match.group(5).split("\n")


def parse_message(text, sub_name):
    """Orders for this submarine, or None if it is not addressed to it."""
    message = read_message(text)
    if message is None or message[2] != clean_name(sub_name):
        return None
    orders = {"from": "COMCEN", "dtg": message[3]}
    for line in message[4]:
        word, _, value = line.strip().partition(" ")
        number = int(value) if re.fullmatch(r"\d{3}", value) else None
        # A later word replaces an earlier one it contradicts.
        if word in ("SFC", "PER", "DEC", "ASC"):
            orders.pop("depth", None)
            orders.pop("depthChange", None)
        if word in ("CRS", "PRO", "RTB", "STP"):
            for name in ("course", "proceed", "base"):
                orders.pop(name, None)
            if word in ("PRO", "RTB") and orders.get("speed") == 0.0:
                orders.pop("speed")
        if word == "SFC":
            orders["depth"] = 0.0
        elif word == "PER":
            orders["depth"] = "periscope"
        elif word in ("DEC", "ASC"):
            if number is not None:
                orders["depth"] = float(min(600, number))
            elif not value:
                orders["depthChange"] = 100.0 if word == "DEC" else -50.0
        elif word == "CRS" and number is not None:
            orders["course"] = number % 360
        elif word == "SPD" and number is not None:
            orders["speed"] = float(min(30, number))
        elif word == "STP":
            orders["speed"] = 0.0
        elif word == "QTE":
            orders["speed"] = 4.0
            orders["silent"] = True
        elif word == "PRO":
            try:
                orders["proceed"] = hf_orders.parse_latlon(value)
            except ValueError:
                pass
        elif word == "RTB":
            orders["base"] = True
        elif word == "RPT":
            orders["report"] = True
        elif word == "ACK":
            orders["acknowledge"] = True
        elif word == "SIL":
            orders["silent"] = True
        elif word == "RES":
            orders["silent"] = False
    return orders


def can_hear(depth_m, speed_kt, distance_nm, evading=False):
    if evading or distance_nm > VLF_RANGE_NM:
        return False
    return depth_m <= SHALLOW_M or (depth_m <= WIRE_DEPTH_M and speed_kt <= WIRE_SPEED_KT)


def station_reply(station, serial, sub, lines, when=None):
    """What the ground station tells the aircraft on HF."""
    when = when or datetime.datetime.now(datetime.timezone.utc)
    text = [f"YOUR REQUEST {serial}" + (f" FOR {sub}." if sub else "."), *lines]
    return hf_comms.clean_text(hf_comms.plaindress(
        "VLF", int(serial) if str(serial).isdigit() else 0, "P", "RNAIRC", ROUTING[station], f"{station} RADIO", "ALL AIRCRAFT", text, when
    ))
