"""Submarine HF messages for vASW: the training cipher, message text and settings.

The cipher is for the game only. Do not use it to protect real information.
"""
import datetime
import hashlib
import math
import re
import secrets
import textwrap

DEFAULT_MESSAGE = """VZCZCRNS{SERIAL}     
RR RNCOMCEN
DE RNSUBC {NR} {FILED}
ZNR UUUUU
R {DTG}
FM {SUB}
TO RNCOMCEN
BT
UNCLAS
ON PATROL.
ALL SYSTEMS NORMAL.
NEXT REPORT AS SCHEDULED.
BT
NNNN"""

# The one before that, from before messages followed ACP 127(G).
PREVIOUS_DEFAULT_MESSAGE = """VZCZCSUB{SERIAL}
(FIGS)JJJJJSSSSS(LTRS)RR RNCOMCEN
DE RNSUBC {NR} {FILED}
ZNR UUUUU
R {DTG}
FM {SUB}
TO RNCOMCEN
BT
ROUTINE
ON PATROL.
ALL SYSTEMS NORMAL.
NEXT REPORT AS SCHEDULED.
BT
NNNN"""

# The first default, which wrongly read as an order from the sub to itself.
# The website may still be sending it, so it is swapped for the one above.
OLD_DEFAULT_MESSAGE = """VZCZCSUB{SERIAL}
(FIGS)JJJJJSSSSS(LTRS)ZZ RNSUBC
DE RNCOMCEN {NR} {FILED}
ZNR UUUUU
Z {DTG}
FM {SUB}
TO SUBMARINE {SUB}
BT
FLASH
REPORT IMMEDIATELY ON RECEIPT.
SURFACE AT {TIME+120} AT PREVIOUSLY ASSIGNED
POSITION AND ESTABLISH SECURE COMMS.
ACKNOWLEDGE BY STATION TO STATION RECEIPT.
BT
NNNN"""

DEFAULT_SETTINGS = {
    "enabled": True,
    "intervalMinutes": 30.0,
    "frequencyKhz": [6390.0, 8520.0, 12840.0],
    "periscopeDepthM": 18.0,
    "transmitSeconds": 45.0,
    "rangeNm": 1500.0,
    "key": "TRAINING",
    "messages": [DEFAULT_MESSAGE],
    "submarines": {},
}
NUMBER_LIMITS = {
    "intervalMinutes": (1.0, 1440.0),
    "periscopeDepthM": (5.0, 40.0),
    "transmitSeconds": (5.0, 600.0),
    "rangeNm": (10.0, 12000.0),
}
MAX_MESSAGE_CHARS = 1500


# --- Cipher ---------------------------------------------------------------
# Each character becomes two letters, the letters are shifted by a key stream,
# and the result is sent in groups of five. The first group is a random
# indicator (so the same text never looks the same twice) and the last group is
# a check that tells the receiver whether the key was right.

def normalise_key(key):
    return re.sub(r"[^A-Z0-9]", "", str(key or "").upper())


def _key_stream(key, indicator, length):
    shifts = []
    block = 0
    while len(shifts) < length:
        shifts.extend(hashlib.sha256(f"{key}|{indicator}|{block}".encode("ascii")).digest())
        block += 1
    return [value % 26 for value in shifts[:length]]


def _letters(numbers):
    return "".join(chr(65 + number) for number in numbers)


def _check_group(text):
    return _letters(value % 26 for value in hashlib.sha256(text.encode("ascii")).digest()[:5])


def clean_text(text):
    text = str(text or "").replace("\r\n", "\n").replace("\r", "\n")
    return text.encode("ascii", "replace").decode("ascii")[:MAX_MESSAGE_CHARS]


def encrypt(text, key, indicator=None):
    key = normalise_key(key)
    if not key:
        raise ValueError("a cypher key is needed")
    text = clean_text(text)
    indicator = indicator or _letters(secrets.randbelow(26) for _ in range(5))
    plain = []
    for char in text:
        plain.extend(divmod(ord(char), 26))
    # Pad with Z so the body is whole groups; Z never starts a real pair.
    plain.extend([25] * (-len(plain) % 5))
    body = _letters((p + k) % 26 for p, k in zip(plain, _key_stream(key, indicator, len(plain))))
    everything = indicator + body + _check_group(text)
    return " ".join(everything[i:i + 5] for i in range(0, len(everything), 5))


def decrypt(cipher_text, key):
    """Return the message, or raise ValueError with a reason to show the user."""
    key = normalise_key(key)
    letters = re.sub(r"[^A-Z]", "", str(cipher_text or "").upper())
    if not letters:
        raise ValueError("Enter an encrypted message.")
    if not key:
        raise ValueError("Enter the cypher key.")
    if len(letters) < 15 or len(letters) % 5:
        raise ValueError("The message is incomplete. Every group must have 5 letters.")
    indicator, body, check = letters[:5], letters[5:-5], letters[-5:]
    numbers = [
        (ord(letter) - 65 - shift) % 26
        for letter, shift in zip(body, _key_stream(key, indicator, len(body)))
    ]
    chars = []
    for high, low in zip(numbers[0::2], numbers[1::2]):
        if high == 25:
            break
        code = high * 26 + low
        if code > 127:
            raise ValueError("Wrong key, or the message has a mistake in it.")
        chars.append(chr(code))
    text = "".join(chars)
    if _check_group(text) != check:
        raise ValueError("Wrong key, or the message has a mistake in it.")
    return text


# --- Message text -----------------------------------------------------------

def dtg(when):
    return when.strftime("%d%H%MZ %b %Y").upper()


def filing_time(when):
    return when.strftime("%d/%H%MZ")


# Plaindress messages follow ACP 127(G), Tape Relay Procedures. The paragraph is given for each rule.
LINE_LIMIT = 69  # 138.f
PAGE_LINES = 20  # 208
PAGE_BREAK = "\n" * 4  # 138.c


def plaindress(station, serial, precedence, called, calling, sender, addressee, text, when):
    """A complete plaindress message (paragraph 144 and Annex B).

    station: three letters for format line 1. precedence: Z, O, P or R.
    called, calling: routing indicators. text: lines, without the classification.
    """
    number = f"{serial % 1000:03d}"
    bell = "(FIGS)JJJJJSSSSS(LTRS)" if precedence == "Z" else ""  # only for FLASH, 151.b
    routing = [
        f"VZCZC{station}{100 + serial % 900:03d}" + " " * 5,  # 1: transmission identification, 202
        f"{bell}{precedence * 2} {called}",  # 2: precedence, doubled, and who is called
        f"DE {calling} {number} {filing_time(when)}",  # 3: who calls, station serial number, filing time
        "ZNR UUUUU",  # 4: security warning, 203.b
    ]
    body = [
        f"{precedence} {dtg(when)}",  # 5
        f"FM {sender}",  # 6
        f"TO {addressee}",  # 7
        "BT",  # 11
        "UNCLAS",  # 12: the classification comes first
    ]
    for line in text:
        body += textwrap.wrap(line, LINE_LIMIT, break_on_hyphens=False) or [""]
    body.append("BT")  # 13
    # Long messages go out in pages, each named after the first (208.c).
    pages = ["\n".join(body[i:i + PAGE_LINES]) for i in range(0, len(body), PAGE_LINES)]
    pages = [pages[0]] + [f"PAGE {n} {calling} {number} UNCLAS\n{page}" for n, page in enumerate(pages[1:], 2)]
    return "\n".join([*routing, PAGE_BREAK.join(pages), "NNNN"])  # 16


def join_pages(text):
    """The message without its page breaks, for reading by the program."""
    return re.sub(r"\n{4}PAGE \d+ [A-Z]+ \d{3} UNCLAS\n", "\n", text)


def fill_message(template, sub_name, serial, when=None):
    """Fill {SUB}, {SERIAL}, {NR}, {DTG}, {FILED}, {TIME} and {TIME+minutes}."""
    when = when or datetime.datetime.now(datetime.timezone.utc)
    values = {
        "SUB": str(sub_name).upper(),
        "SERIAL": f"{100 + serial % 900:03d}",
        "NR": f"{serial % 1000:03d}",
        "DTG": dtg(when),
        "FILED": filing_time(when),
    }

    def replace(match):
        name = match.group(1).upper()
        if name in values:
            return values[name]
        offset = re.fullmatch(r"TIME(?:\+(\d{1,4}))?", name)
        if offset:
            later = when + datetime.timedelta(minutes=int(offset.group(1) or 0))
            return later.strftime("%H%MZ")
        return match.group(0)

    return clean_text(re.sub(r"\{([A-Za-z+0-9]+)\}", replace, str(template)).upper())


# --- Settings ---------------------------------------------------------------

def _apply(target, data):
    """Copy the valid fields of `data` over `target`; bad values are ignored."""
    if isinstance(data.get("enabled"), bool):
        target["enabled"] = data["enabled"]
    for name, (low, high) in NUMBER_LIMITS.items():
        value = data.get(name)
        if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
            target[name] = max(low, min(high, float(value)))
    frequencies = data.get("frequencyKhz")
    if isinstance(frequencies, (int, float)) and not isinstance(frequencies, bool):
        frequencies = [frequencies]
    if isinstance(frequencies, list):
        frequencies = [
            float(f) for f in frequencies
            if isinstance(f, (int, float)) and not isinstance(f, bool) and 3000 <= f <= 30000
        ]
        if frequencies:
            target["frequencyKhz"] = frequencies
    if normalise_key(data.get("key")):
        target["key"] = normalise_key(data["key"])
    messages = data.get("messages")
    if isinstance(messages, list):
        messages = [
            str(m.get("text", "") if isinstance(m, dict) else m) for m in messages
        ]
        messages = [m for m in messages if m.strip()]
        messages = [DEFAULT_MESSAGE if m.split() in (OLD_DEFAULT_MESSAGE.split(), PREVIOUS_DEFAULT_MESSAGE.split()) else m for m in messages]
        if messages:
            target["messages"] = messages


def build_settings(*layers):
    """Merge defaults with each layer in turn (config file, then website)."""
    settings = dict(DEFAULT_SETTINGS, submarines={})
    for layer in layers:
        if not isinstance(layer, dict):
            continue
        _apply(settings, layer)
        subs = layer.get("submarines")
        if isinstance(subs, dict):
            for name, data in subs.items():
                if isinstance(data, dict):
                    settings["submarines"][str(name).strip().upper()] = data
    return settings


def settings_for_sub(settings, sub_name):
    result = dict(settings)
    override = settings["submarines"].get(str(sub_name).strip().upper())
    if override:
        _apply(result, override)
    return result
