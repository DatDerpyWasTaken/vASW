import numpy as np
import pyaudio
import math
from scipy.signal import butter, filtfilt

# =====================
# CONFIG
# =====================

FS = 16000
CHUNK = 1024
BACKGROUND_DB = -70
BACKGROUND_RANGE = (20, 5000)

phase_memory = {}

# =====================
# BAND LIMITED NOISE
# =====================

def band_limited_noise(min_freq, max_freq, fs, duration, amplitude):

    nyquist = fs / 2
    max_freq = min(max_freq, nyquist - 1)

    if min_freq >= max_freq:
        return np.zeros(int(fs * duration))

    t = np.arange(int(fs * duration)) / fs
    noise = np.random.normal(0, 1, len(t))

    b, a = butter(4, [min_freq/nyquist, max_freq/nyquist], btype='band')
    filtered = filtfilt(b, a, noise)

    return filtered * amplitude


# =====================
# SIMPLE TONE CLASS
# =====================

class Tone:
    def __init__(self, freq, db):
        self.freq = freq
        self.db = db

    def get_components(self):
        return [(self.freq, self.db)]


# Example contact
contacts = [
    [Tone(350, -20), Tone(1500, -30)]
]

# =====================
# SIGNAL GENERATOR
# =====================

def generate_chunk():

    global phase_memory

    duration = CHUNK / FS
    t = np.arange(CHUNK) / FS
    signal = np.zeros(CHUNK)

    for contact in contacts:
        for tone in contact:
            for freq, db in tone.get_components():

                amp = 10 ** (db / 20)

                if freq not in phase_memory:
                    phase_memory[freq] = 0

                phase = phase_memory[freq]
                omega = 2 * np.pi * freq

                chunk = amp * np.sin(omega * t + phase)

                phase_memory[freq] = (phase + omega * duration) % (2*np.pi)

                signal += chunk

    # Add background
    bg_amp = 10 ** (BACKGROUND_DB / 20)
    background = band_limited_noise(
        BACKGROUND_RANGE[0],
        BACKGROUND_RANGE[1],
        FS,
        duration,
        bg_amp
    )

    signal += background

    # Prevent clipping
    max_val = np.max(np.abs(signal))
    if max_val > 1:
        signal /= max_val

    return signal.astype(np.float32).tobytes()


# =====================
# STREAM LOOP
# =====================

p = pyaudio.PyAudio()

stream = p.open(format=pyaudio.paFloat32,
                channels=1,
                rate=FS,
                output=True,
                frames_per_buffer=CHUNK)

print("Streaming sonar audio... Press Ctrl+C to stop")

try:
    while True:
        stream.write(generate_chunk())

except KeyboardInterrupt:
    print("Stopping")

stream.stop_stream()
stream.close()
p.terminate()