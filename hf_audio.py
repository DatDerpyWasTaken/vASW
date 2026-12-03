"""Radio sound for vASW: HF signals, the live viewer's data, and alert tones.

Nothing here plays or draws anything; vASW.py does that.
"""
import numpy as np

LEAD_IN_MAX_SECONDS = 8.0
BITS_PER_CHAR = 7.5  # one start bit, five data bits, one and a half stop bits
MARK_HZ, SPACE_HZ = 2125.0, 2295.0
PASSBAND_HZ = (200.0, 3800.0)
VIEW_BINS = 200
VIEW_ROWS = 150
VIEW_MAX_HZ = 4000.0


def lead_in_seconds(duration):
    """Steady tone before the text, so there is time to tune in."""
    return min(LEAD_IN_MAX_SECONDS, duration * 0.25)


def characters_sent(total, elapsed, duration):
    """How many characters have been sent this long after the signal started."""
    lead = lead_in_seconds(duration)
    if elapsed <= lead:
        return 0
    return min(total, int(total * (elapsed - lead) / max(0.1, duration - lead)))


def _bit_table(text):
    """One row per character: 1 is the mark tone, 0 the space tone."""
    codes = np.array([ord(c) - 64 if "A" <= c <= "Z" else 0 for c in text], dtype=int)
    table = np.ones((len(codes), 8), dtype=np.int8)
    table[:, 0] = 0
    for bit in range(5):
        table[:, 1 + bit] = (codes >> bit) & 1
    return table


class Receiver:
    """Turns signals into sound and spectrum rows, one chunk at a time."""

    def __init__(self, rate):
        self.rate = int(rate)
        self.random = np.random.default_rng()
        self.phases = {}
        self.tables = {}
        self.rows = np.zeros((VIEW_ROWS, VIEW_BINS))  # newest row last
        self.trace = np.zeros(400)

    def chunk(self, tuned_khz, signals, start, seconds):
        """Mono audio in -1..1.

        Each signal needs id, frequency, start, duration, stop, cipher, signal (1-5).
        Times are in the same clock as `start`.
        """
        count = int(self.rate * seconds)
        times = start + np.arange(count) / self.rate
        audio = self.random.normal(0.0, 0.045, count)
        for item in signals:
            offset = (item["frequency"] - tuned_khz) * 1000.0
            if abs(offset) > PASSBAND_HZ[1]:
                self.phases.pop(item["id"], None)
                continue
            audio += self._signal(item, offset, times)
        # A receiver only passes voice-width audio.
        spectrum = np.fft.rfft(audio)
        freqs = np.fft.rfftfreq(count, 1 / self.rate)
        spectrum[freqs > PASSBAND_HZ[1] + 200] = 0
        audio = np.clip(np.fft.irfft(spectrum, count), -1, 1)
        self._view(audio)
        return audio

    def _signal(self, item, offset, times):
        elapsed = times - item["start"]
        end = item["duration"] if item.get("stop") is None else min(item["duration"], item["stop"])
        on_air = (elapsed >= 0) & (elapsed < end)
        if not on_air.any():
            return 0.0
        key = item["id"]
        if key not in self.tables:
            self.tables = {key: _bit_table(item["cipher"]), **dict(list(self.tables.items())[:8])}
        table = self.tables[key]
        lead = lead_in_seconds(item["duration"])
        per_char = max(0.1, item["duration"] - lead) / max(1, len(table))
        position = np.maximum(0.0, elapsed - lead) / per_char
        char = np.minimum(position.astype(int), len(table) - 1)
        bit = np.minimum(((position - char) * BITS_PER_CHAR).astype(int), 7)
        tones = np.where((elapsed < lead) | (table[char, bit] == 1), MARK_HZ, SPACE_HZ) + offset
        phase = self.phases.get(key, 0.0) + np.cumsum(tones) * (2 * np.pi / self.rate)
        self.phases[key] = float(phase[-1] % (2 * np.pi))
        audible = on_air & (tones > PASSBAND_HZ[0]) & (tones < PASSBAND_HZ[1])
        return np.sin(phase) * audible * (0.05 + 0.07 * item["signal"])

    def _view(self, audio):
        size = len(audio) // 4
        window = np.hanning(size)
        freqs = np.fft.rfftfreq(size, 1 / self.rate)
        usable = freqs < VIEW_MAX_HZ
        for part in range(4):
            level = np.abs(np.fft.rfft(audio[part * size:(part + 1) * size] * window))[usable]
            level = 20 * np.log10(level / size + 1e-6)
            row = np.interp(np.linspace(0, VIEW_MAX_HZ, VIEW_BINS), freqs[usable], level)
            self.rows = np.vstack((self.rows[1:], np.clip((row + 75) / 60, 0, 1)))
        self.trace = audio[:: max(1, len(audio) // 400)][:400]


def waterfall_rgb(rows):
    """Spectrum rows to an (x, y, 3) colour array, newest at the top."""
    level = rows[::-1].T
    red = np.clip(level * 3 - 1.4, 0, 1)
    green = np.clip(level * 2.2 - 0.5, 0, 1)
    blue = np.clip(level * 1.5 + 0.08, 0, 0.75)
    return (np.stack((red, green, blue), axis=2) * 255).astype(np.uint8)


def alert_tone(rate, notes):
    """A short sound from (frequency, seconds) notes; 0 Hz is a gap."""
    parts = []
    for frequency, seconds in notes:
        count = int(rate * seconds)
        edge = np.minimum(1.0, np.minimum(np.arange(count), np.arange(count)[::-1]) / (rate * 0.006))
        parts.append(np.sin(2 * np.pi * frequency * np.arange(count) / rate) * edge * 0.45)
    return np.concatenate(parts)


def fading_ping(rate, frequency, seconds):
    times = np.arange(int(rate * seconds)) / rate
    return np.sin(2 * np.pi * frequency * times) * np.exp(-times * 7) * np.minimum(1, times / 0.004) * 0.5
