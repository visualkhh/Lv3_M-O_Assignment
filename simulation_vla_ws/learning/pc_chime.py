"""Two-note chime on the PC speaker when a script waits for the user (Enter prompts in mission.py, precise_dock.py).

ask(prompt) plays the chime without blocking and then returns input(prompt). The sound is made here and piped to
`aplay`; without aplay the terminal bell is rung instead. PROJECT3_CHIME=0 turns it off.
"""
import io
import os
import shutil
import subprocess
import sys
import wave

import numpy as np

RATE = 22050
NOTES = ((1319., .09), (1760., .32))     # E6 then A6, seconds; each with a bell-like decay
VOLUME = .35


def chime_wav():
    """The chime as WAV bytes (16-bit mono)."""
    parts = []
    for freq, length in NOTES:
        t = np.arange(int(RATE*length))/RATE
        tone = np.sin(2*np.pi*freq*t) + .25*np.sin(4*np.pi*freq*t)
        env = np.exp(-t/(length*.35))*np.minimum(1., t/.004)     # 4 ms attack, no click
        parts.append(tone*env)
    pcm = (np.concatenate(parts)/1.25*VOLUME*32767).astype('<i2')
    buf = io.BytesIO()
    with wave.open(buf, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(pcm.tobytes())
    return buf.getvalue()


def chime():
    """Play the chime and return at once."""
    if os.environ.get('PROJECT3_CHIME', '1') == '0':
        return
    player = shutil.which('aplay')
    if player is None:
        sys.stdout.write('\a')
        sys.stdout.flush()
        return
    try:
        p = subprocess.Popen([player, '-q', '-'], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
        p.stdin.write(chime_wav())       # ~17 kB: fits the pipe buffer, no wait
        p.stdin.close()
    except OSError:
        sys.stdout.write('\a')
        sys.stdout.flush()


def ask(prompt=''):
    """input(prompt) after the chime."""
    chime()
    return input(prompt)


if __name__ == '__main__':
    chime()
