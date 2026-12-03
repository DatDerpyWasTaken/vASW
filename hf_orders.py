"""HF orders for vASW: building the message, and reading it back on the submarine."""
import datetime
import re

import hf_comms

PRECEDENCE = {"FLASH": "Z", "IMMEDIATE": "O", "PRIORITY": "P", "ROUTINE": "R"}
MAX_ORDERS = 8
MAX_SPEED = 30.0
MAX_DEPTH = 600.0
MAX_REPORT_MINUTES = 1440
LATLON = re.compile(r"(\d{2})(\d{2})([NS])\s*(\d{3})(\d{2})([EW])")


def _number(value, low, high, name):
    try:
        number = float(str(value).strip())
    except ValueError:
        raise ValueError(f"{name}: enter a number from {low:g} to {high:g}.") from None
    if not low <= number <= high:  # also refuses nan
        raise ValueError(f"{name}: enter a number from {low:g} to {high:g}.")
    return number


def format_latlon(lat, lon):
    def part(value, width, positive, negative):
        minutes = round(abs(value) * 60)
        return f"{minutes // 60:0{width}d}{minutes % 60:02d}{positive if value >= 0 else negative}"
    return f"{part(lat, 2, 'N', 'S')} {part(lon, 3, 'E', 'W')}"


def parse_latlon(text):
    """55.5, -5.0 or 5530N 00500W."""
    text = str(text).strip().upper()
    match = LATLON.fullmatch(text)
    if match:
        a, am, ns, o, om, ew = match.groups()
        lat = (int(a) + int(am) / 60) * (1 if ns == "N" else -1)
        lon = (int(o) + int(om) / 60) * (1 if ew == "E" else -1)
        valid = int(am) < 60 and int(om) < 60
    else:
        match = re.fullmatch(r"(-?\d+(?:\.\d+)?)\s*[, ]\s*(-?\d+(?:\.\d+)?)", text)
        if not match:
            raise ValueError("Position: use 55.5, -5.0 or 5530N 00500W.")
        lat, lon = float(match.group(1)), float(match.group(2))
        valid = True
    if not valid or not -90 <= lat <= 90 or not -180 <= lon <= 180:
        raise ValueError("Position: that place is not on the map.")
    return lat, lon


def _report_interval(value):
    minutes = round(_number(value, 0, MAX_REPORT_MINUTES, "Report every"))
    if minutes == 0:
        return "REPORT AT NORMAL INTERVALS."
    return f"REPORT EVERY {minutes} MINUTE{'' if minutes == 1 else 'S'}."


def _free_text(value):
    text = " ".join(re.sub(r"[^A-Z0-9 .,/()?:'-]", " ", str(value).upper()).split())
    if not text:
        raise ValueError("Free text: type something first.")
    return text[:200]


# name -> (hint for the value box, or "" when there is no value; line builder)
ORDER_TYPES = {
    "SURFACE": ("", lambda v: "SURFACE."),
    "PERISCOPE DEPTH": ("", lambda v: "COME TO PERISCOPE DEPTH."),
    "DEPTH": ("Metres, 0 to 600", lambda v: f"DEPTH {_number(v, 0, MAX_DEPTH, 'Depth'):.0f} METRES."),
    "COURSE": ("Degrees, 0 to 360", lambda v: f"COURSE {round(_number(v, 0, 360, 'Course')) % 360:03d}."),
    "SPEED": ("Knots, 0 to 30", lambda v: f"SPEED {_number(v, 0, MAX_SPEED, 'Speed'):.0f} KNOTS."),
    "STOP": ("", lambda v: "STOP."),
    "PROCEED TO": ("55.5, -5.0 or 5530N 00500W", lambda v: f"PROCEED TO {format_latlon(*parse_latlon(v))}."),
    "REPORT POSITION": ("", lambda v: "REPORT POSITION IMMEDIATELY."),
    "REPORT EVERY": ("Minutes, 1 to 1440. 0 = normal", _report_interval),
    "RADIO SILENCE": ("", lambda v: "MAINTAIN RADIO SILENCE."),
    "RESUME REPORTS": ("", lambda v: "RESUME ROUTINE REPORTS."),
    "ACKNOWLEDGE": ("", lambda v: "ACKNOWLEDGE BY STATION TO STATION RECEIPT."),
    "FREE TEXT": ("Any message", lambda v: f"REMARKS {_free_text(v)}"),
}
PRESETS = {
    "PRESET: SURFACE AND REPORT": ("SURFACE", "REPORT POSITION", "ACKNOWLEDGE"),
    "PRESET: GO DEEP AND QUIET": (("DEPTH", "200"), ("SPEED", "4"), "RADIO SILENCE"),
    "PRESET: RETURN TO NORMAL": (("DEPTH", "100"), ("SPEED", "5"), "RESUME REPORTS", "ACKNOWLEDGE"),
}
MENU = list(ORDER_TYPES) + list(PRESETS)


def order_lines(choice, value=""):
    """The message lines for one menu choice. Raises ValueError with a reason."""
    if choice in PRESETS:
        steps = [step if isinstance(step, tuple) else (step, "") for step in PRESETS[choice]]
    else:
        steps = [(choice, value)]
    return [ORDER_TYPES[name][1](text) for name, text in steps]


def build_message(sub, sender, precedence, lines, serial, when=None):
    when = when or datetime.datetime.now(datetime.timezone.utc)
    letter = PRECEDENCE[precedence]
    clean = lambda text: " ".join(re.sub(r"[^A-Z0-9 -]", " ", str(text).upper()).split())[:32]
    sub, sender = clean(sub), clean(sender)
    if not sub:
        raise ValueError("Enter the submarine's name.")
    if not sender:
        raise ValueError("Enter who the message is from.")
    if not lines:
        raise ValueError("Add at least one order.")
    return "\n".join([
        f"VZCZCORD{100 + serial % 900:03d}",
        f"(FIGS)JJJJJSSSSS(LTRS){letter}{letter} RNSUBC",
        f"DE RNCOMCEN {serial % 1000:03d} {hf_comms.dtg(when - datetime.timedelta(minutes=5))}",
        "ZNR UUUUU",
        f"{letter} {hf_comms.dtg(when)}",
        f"FM {sender}",
        f"TO SUBMARINE {sub}",
        "BT",
        precedence,
        *lines,
        "BT",
        "NNNN",
    ])


def header(text, name):
    match = re.search(rf"^{name} (.+)$", text, re.MULTILINE)
    return match.group(1).strip() if match else ""


def parse_message(text, sub_name):
    """Orders for this submarine, or None if it is not an order addressed to it."""
    name = " ".join(re.sub(r"[^A-Z0-9 -]", " ", str(sub_name).upper()).split())[:32]
    if not text.startswith("VZCZCORD") or not name or header(text, "TO") != f"SUBMARINE {name}":
        return None
    body = re.search(r"^BT\n(.*?)\nBT$", text, re.MULTILINE | re.DOTALL)
    if not body:
        return None
    orders = {"from": header(text, "FM"), "dtg": header(text, "[ZOPR]")}
    for line in body.group(1).split("\n"):
        line = line.strip()
        depth = re.fullmatch(r"DEPTH (\d+) METRES\.", line)
        course = re.fullmatch(r"COURSE (\d{3})\.", line)
        speed = re.fullmatch(r"SPEED (\d+) KNOTS\.", line)
        every = re.fullmatch(r"REPORT EVERY (\d{1,4}) MINUTES?\.", line)
        proceed = re.fullmatch(r"PROCEED TO (.+)\.", line)
        # A later order replaces an earlier one it contradicts.
        if line == "SURFACE.":
            orders["depth"] = 0.0
        elif line == "COME TO PERISCOPE DEPTH.":
            orders["depth"] = "periscope"
        elif depth:
            orders["depth"] = min(MAX_DEPTH, float(depth.group(1)))
        elif course:
            orders["course"] = int(course.group(1)) % 360
            orders.pop("proceed", None)
        elif speed:
            orders["speed"] = min(MAX_SPEED, float(speed.group(1)))
        elif line == "STOP.":
            orders["speed"] = 0.0
            orders.pop("proceed", None)
        elif proceed:
            try:
                orders["proceed"] = parse_latlon(proceed.group(1))
                orders.pop("course", None)
                if orders.get("speed") == 0.0:
                    orders.pop("speed")
            except ValueError:
                pass
        elif line == "REPORT POSITION IMMEDIATELY.":
            orders["report"] = True
        elif every:
            orders["reportMinutes"] = max(1, min(MAX_REPORT_MINUTES, int(every.group(1))))
        elif line == "REPORT AT NORMAL INTERVALS.":
            orders["reportMinutes"] = 0  # back to the sub's usual setting
        elif line == "MAINTAIN RADIO SILENCE.":
            orders["silent"] = True
        elif line == "RESUME ROUTINE REPORTS.":
            orders["silent"] = False
        elif line.startswith("ACKNOWLEDGE BY STATION"):
            orders["acknowledge"] = True
    return orders


def build_reply(sub, orders, position, course, speed, depth, serial, when=None):
    """The submarine's answer: an acknowledgement, a report, or both."""
    when = when or datetime.datetime.now(datetime.timezone.utc)
    lines = []
    if orders.get("acknowledge"):
        lines.append(f"YOUR {orders['dtg']} RECEIVED. WILL COMPLY.")
    if orders.get("report"):
        lines += [f"POSITION {format_latlon(*position)}.", f"COURSE {course:03.0f} SPEED {speed:.0f} KNOTS DEPTH {depth:.0f} METRES."]
    return hf_comms.clean_text("\n".join([
        f"VZCZCSUB{100 + serial % 900:03d}",
        "(FIGS)JJJJJSSSSS(LTRS)OO RNCOMCEN",
        f"DE RNSUBC {serial % 1000:03d} {hf_comms.dtg(when)}",
        "ZNR UUUUU",
        f"O {hf_comms.dtg(when)}",
        f"FM {str(sub).upper()}",
        f"TO {orders['from']}",
        "BT",
        "IMMEDIATE",
        *lines,
        "BT",
        "NNNN",
    ]))
