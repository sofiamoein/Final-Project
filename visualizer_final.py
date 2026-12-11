"this code is supposed to visualize the inputs that the STM is pushing through the terminal. We read the wavemode (chord/note), key"
"and the volume. The visualization is done in two steps: the wave form and the frequency domain equivalent. From the terminal passed"
"values, we recreate the waveform, and then run an fft on it. This uses the same tables as myaudio.c: rootNotes, majorIntervals, semitoneMul"
"we recreate the fillbuffer which includdes the 4096 samples that we pass to the DAC. "
"Once the DACs 4096 samples are formed (fillbuffer) we get the spectrum from the fft."

import glob
import math
import re
import sys
import threading
import time
import serial
import numpy as np
import pygame

BAUD = 115200
FS = 32000 # DAC sample rate (DACFS in myaudio.c) 32 MHz
TABLELEN = 4096 # wavetable length (TABLELEN in myaudio.c)
N_FFT = 4096 # samples per FFT 32000/4096 = 7.8 Hz per bin 
W, H = 1200, 800
FPS = 30
DB_MIN, DB_MAX = -100.0, 0.0
F_MIN, F_MAX = 20.0, FS / 2 # we are essentially recreating everything our system has. 


# pygame controls
HEADER_H = 64
SCOPE = pygame.Rect(70, HEADER_H + 20, W - 100, 230)
SPEC = pygame.Rect(70, SCOPE.bottom + 60, W - 100, H - SCOPE.bottom - 120)

BG = (12, 12, 18)
GRID = (38, 40, 54)
TEXT = (200, 202, 215)
DIM = (110, 112, 130)
SCOPE_COL = (90, 220, 255)
SPEC_COL = (120, 255, 170)
ALIAS_COL = (255, 150, 70)


#this is our tables from the audio.c files because we want to recreate fillbuffer. 
ROOT_NOTES = [261.63, 392.00, 293.66, 440.00, 329.63, 493.88, 369.99, 277.18, 415.30, 311.13, 466.16, 349.23]
KEY_NAMES = ["C", "G", "D", "A", "E", "B", "F#", "Db", "Ab", "Eb", "Bb", "F"]
SEMITONE_MUL = [1.000000, 1.059463, 1.122462, 1.189207, 1.259921, 1.334840, 1.414214, 1.498307, 1.587401, 1.681793, 1.781797, 1.887749, 2.000000]
MAJOR_INTERVALS = [0, 2, 4, 5, 7, 9, 11, 12]
CHORD_QUALITY = ["MAJ", "MIN", "MIN", "MAJ", "MAJ", "MIN", "DIM", "MAJ"]
TRIADS = {"MAJ": (0, 4, 7), "MIN": (0, 3, 7), "DIM": (0, 3, 6)}
DEGREES = ["I", "ii", "iii", "IV", "V", "vi", "vii°", "I'"]
WAVE_NAMES = ["Sine", "Square", "Saw"]
NOTE_NAMES = ["C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B"]

#we recreate the sine, square and sawtooth waves
i = np.arange(TABLELEN)
x = 2 * np.pi * i / TABLELEN
SINE = np.trunc(420 * np.sin(x) + 120 * np.sin(2 * x) + 60 * np.sin(3 * x)).astype(np.int64)
SQUARE = np.where(i < TABLELEN // 2, 600, -600).astype(np.int64)
SAW = np.trunc(600 * (2.0 * i / TABLELEN - 1.0)).astype(np.int64)
TABLES = [SINE, SQUARE, SAW]

#we now want recreate the samples. (reproduces setNote() + fillBuffer() sample for sample)
#what frequencies the board is playing right now. so this can be a note or chord. 
def voice_freqs(idx, key, chord):
    if idx < 0 or idx > 7:
        return []
    root = ROOT_NOTES[key] * SEMITONE_MUL[MAJOR_INTERVALS[idx]]
    if chord:
        return [root * SEMITONE_MUL[s] for s in TRIADS[CHORD_QUALITY[idx]]]
    return [root]

# Returns the 4096 DAC values that the fillbuffer gives us
def synthesize(freqs, wave, vol, n=N_FFT):
    k = np.arange(1, n + 1, dtype=np.uint64)          # phase += step happens before the lookup
    total = np.zeros(n, dtype=np.int64)
    for f in freqs:
        step = np.uint64(int(f * 4294967296.0 / FS))  # setNote()
        phase = (step * k) & np.uint64(0xFFFFFFFF)    # 32-bit phase accumulator wraps around
        total += TABLES[wave][(phase >> np.uint64(20)).astype(np.int64)]  # top 12 bits in the table index
    total = (total * vol) >> 12  # volume: sum * vol / 4096
    return np.clip(2048 + total, 0, 4095) #DAC midpoint + clipping

#now the spectrum needs to be created
WINDOW = np.hanning(N_FFT)
FREQS = np.fft.rfftfreq(N_FFT, 1 / FS)  # frequency of every FFT bin
BIN_HZ = FREQS[1] #we want the smallest frequency component from the FFT as the frequency separating the samples. 

def spectrum_db(dac):
    sig = dac - dac.mean() # remove the DAC's DC offset (the 2048 midpoint)
    X = np.fft.rfft(sig * WINDOW)
    amp = np.abs(X) * 4.0 / N_FFT    # x2 one-sided, /0.5 Hann gain -> peak amplitude
    return 20 * np.log10(np.maximum(amp, 1e-6) / 2048.0)   # 0 dB = full-scale sine

def note_name(f):
    if f <= 0:
        return "-"
    m = round(69 + 12 * math.log2(f / 440.0))
    return f"{NOTE_NAMES[m % 12]}{m // 12 - 1}"


# this is for reading the terminal and displaying the wave at the same time.
class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.idx, self.vol, self.wave, self.key, self.chord = -1, 0, 0, 0, 0
        self.status = "Waiting for board..."
        self.last_rx = 0.0


def parse_line(line, st):
    nums = [int(n) for n in re.findall(r"-?\d+", line)]
    if len(nums) < 4:
        return
    with st.lock:
        st.idx = nums[0]
        st.vol = max(0, min(4095, nums[1]))
        st.wave = nums[2] % 3
        st.key = nums[3] % 12
        st.chord = 1 if (len(nums) > 4 and nums[4]) else 0
        st.last_rx = time.time()


def find_port():
    ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if ports:
        return ports[0]
    return None

def serial_reader(st, port_arg):
    if serial is None:
        st.status = "pyserial missing: pip3 install pyserial"
        return
    while True:
        port = port_arg or find_port()
        if not port:
            st.status = "No board found (is it plugged in?)"
            time.sleep(1)
            continue
        try:
            with serial.Serial(port, BAUD, timeout=0.2) as ser:
                st.status = f"Connected: {port}"
                buf = b""
                while True:
                    buf += ser.read(256)
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        parse_line(line.decode(errors="ignore"), st)
        except (serial.SerialException, OSError):
            st.status = f"Port busy or lost ({port}) - close screen?"
            time.sleep(1)

#drawing the pygame window. 
def freq_to_x(f):
    frac = math.log(max(f, F_MIN) / F_MIN) / math.log(F_MAX / F_MIN)
    return SPEC.left + frac * SPEC.width

def db_to_y(db):
    frac = (db - DB_MIN) / (DB_MAX - DB_MIN)
    return SPEC.bottom - max(0.0, min(1.0, frac)) * SPEC.height

# tghis tells us that for each pixel column, which fft bins fall inside it
def build_columns():

    xs = np.arange(SPEC.width + 1) / SPEC.width
    edges = F_MIN * (F_MAX / F_MIN) ** xs
    bins = np.clip(np.searchsorted(FREQS, edges), 0, len(FREQS) - 1)
    centers = 0.5 * (edges[:-1] + edges[1:])
    return bins[:-1], bins[1:], centers

"""One dB value per pixel: max over the bins in a wide column, interpolation in a narrow one."""
def column_values(db, cols):
    start, end, centers = cols
    widest = np.maximum.reduceat(db, start)
    narrow = (end - start) <= 1
    return np.where(narrow, np.interp(centers, FREQS, db), widest)


def draw_scope(screen, font, dac, freqs_playing):
    pygame.draw.rect(screen, (16, 17, 25), SCOPE)
    for v in (0, 1024, 2048, 3072, 4095):
        y = SCOPE.bottom - v / 4095 * SCOPE.height
        pygame.draw.aaline(screen, GRID, (SCOPE.left, y), (SCOPE.right, y), 1)
        screen.blit(font.render(str(v), True, DIM), (SCOPE.left - 48, y - 8))
    # show about two periods of the lowest note, or 10 ms if silent
    if freqs_playing:
        n = int(min(1024, max(64, 2 * FS / min(freqs_playing))))
    else:
        n = 320
    seg = dac[:n]
    xs = SCOPE.left + np.arange(n) / (n - 1) * SCOPE.width
    ys = SCOPE.bottom - seg / 4095 * SCOPE.height
    pygame.draw.aalines(screen, SCOPE_COL, False, list(zip(xs, ys)), 2)
    label = f"Oscilloscope  ·  DAC output  ·  {n / FS * 1000:.1f} ms window"
    screen.blit(font.render(label, True, TEXT), (SCOPE.left, SCOPE.top - 20))



def draw_spectrum(screen, font, shown, cols):
    pygame.draw.rect(screen, (16, 17, 25), SPEC)

    # grid: dB lines and frequency lines
    for d in range(int(DB_MIN), int(DB_MAX) + 1, 20):
        y = db_to_y(d)
        pygame.draw.aaline(screen, GRID, (SPEC.left, y), (SPEC.right, y), 1)
        screen.blit(font.render(f"{d} dB", True, DIM), (SPEC.left - 62, y - 8))
    ticks = [50, 100, 200, 500, 1000, 2000, 5000, 10000, 16000]
    for f in ticks:
        x = freq_to_x(f)
        pygame.draw.aaline(screen, GRID, (x, SPEC.top), (x, SPEC.bottom), 1)
        txt = f"{f // 1000}k" if f >= 1000 else str(f)
        img = font.render(txt, True, DIM)
        screen.blit(img, img.get_rect(midtop=(x, SPEC.bottom + 6)))

    # the curve, filled underneath
    vals = column_values(shown, cols)
    pts = [(SPEC.left + i, db_to_y(v)) for i, v in enumerate(vals)]
    fill = pygame.Surface(SPEC.size, pygame.SRCALPHA)
    poly = [(x - SPEC.left, y - SPEC.top) for x, y in pts]
    poly += [(SPEC.width, SPEC.height), (0, SPEC.height)]
    pygame.draw.polygon(fill, (*SPEC_COL, 45), poly)
    screen.blit(fill, SPEC.topleft)
    pygame.draw.aalines(screen, SPEC_COL, False, pts, 2)

    axis = "log"
    title = f"Spectrum  ·  {N_FFT}-point FFT, Hann window  ·  {BIN_HZ:.1f} Hz/bin  ·  {axis} axis  ·  Nyquist = {FS // 2} Hz"
    screen.blit(font.render(title, True, TEXT), (SPEC.left, SPEC.top - 20))


def draw_header(screen, font_big, font, idx, vol, wave, key, chord, freqs_playing, status, stale):
    if freqs_playing:
        notes = " ".join(note_name(f) for f in freqs_playing)
        what = f"{DEGREES[idx]} {'triad' if chord else 'note'}: {notes}"
    else:
        what = "silent"
    line = f"{KEY_NAMES[key]} major   ·   {what}   ·   {WAVE_NAMES[wave]}   ·   vol {vol * 100 // 4095}%"
    screen.blit(font_big.render(line, True, (240, 240, 250)), (SCOPE.left, 18))
    if stale:
        info = status + ("   (no data)") + " F: fullscreen   Q: quit"
    else: 
        info = status + " F: fullscreen   Q: quit"
    screen.blit(font.render(info, True, DIM), (SCOPE.left, H - 28))

def main():
    demo = "--demo" in sys.argv
    port_arg = next((a for a in sys.argv[1:] if not a.startswith("--")), None)

    st = State()
    threading.Thread(target=serial_reader, args=(st, port_arg), daemon=True).start()

    pygame.init()
    screen = pygame.display.set_mode((W, H), pygame.SCALED)
    pygame.display.set_caption("STM32 Spectrum Analyzer")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("Menlo", 14)
    font_big = pygame.font.SysFont("Helvetica", 24, bold=True)

    show_peaks = True
    cols = build_columns()
    shown = np.full(len(FREQS), DB_MIN)      # what's on screen, with slow fall-off

    running = True
    while running:
        clock.tick(FPS)
        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.KEYDOWN:
                if ev.key in (pygame.K_q, pygame.K_ESCAPE):
                    running = False
                elif ev.key == pygame.K_f:
                    pygame.display.toggle_fullscreen()

        with st.lock:
            idx, vol, wave, key, chord = st.idx, st.vol, st.wave, st.key, st.chord
            status, last_rx = st.status, st.last_rx

        freqs_playing = voice_freqs(idx, key, chord)
        dac = synthesize(freqs_playing, wave, vol)
        db = spectrum_db(dac)
        shown = np.maximum(db, shown - 2.5) # jump up instantly, fall 2.5 dB per frame


        screen.fill(BG)
        stale = (time.time() - last_rx) > 1.0 and not demo
        draw_header(screen, font_big, font, idx, vol, wave, key, chord, freqs_playing, status, stale)
        draw_scope(screen, font, dac, freqs_playing)
        draw_spectrum(screen, font, shown, cols)
        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()