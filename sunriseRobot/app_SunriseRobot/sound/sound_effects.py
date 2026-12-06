"""
Short sound effects (e.g. the vision "target reached" jingle), played through the robot speakers (ReSpeaker output)
in a background thread, with a buzzer pattern as fallback when the speakers are not available.

The effects, their files and fallback patterns are in configs/sound_effects.yaml. Files are WAV (16 bit, any rate
and channel count), with paths relative to the app folder.
"""
import threading
import time
import wave
from pathlib import Path

import numpy as np

import args
import utils
import global_constants as gc

try:
    import alsaaudio
except ImportError:  # off-robot: only the buzzer fallback
    alsaaudio = None

APP_FOLDER = Path(__file__).resolve().parent.parent


class SoundEffects(object):
    def __init__(self, robot_body, **kwargs):
        parameters = args.import_args(yaml_path=gc.CONFIG_FOLDER_PATH + 'sound_effects.yaml', **kwargs)
        self.robot_body = robot_body
        self.verbose = parameters['verbose']
        self.enabled = parameters['enabled']
        self.device = parameters['device']
        self.volume = parameters['volume']
        self.period_size = parameters['period_size']
        self.effects = parameters['effects']
        # one effect at a time: a new one while another plays is skipped, not queued
        self._playing = threading.Lock()

    def play(self, name: str) -> None:
        """Start playing the effect `name` and return at once. Does nothing if it is unknown, disabled, or another
        effect is still playing."""
        if not self.enabled or name not in self.effects:
            return
        if not self._playing.acquire(blocking=False):
            return
        threading.Thread(target=self._play, args=(name,), name=f'sound_effect_{name}', daemon=True).start()

    def _play(self, name: str) -> None:
        effect = self.effects[name]
        try:
            if effect.get('file'):
                try:
                    self._play_file(APP_FOLDER / effect['file'])
                    return
                except Exception as e:
                    if self.verbose >= 1:
                        utils.print_exception(exception=e, message=f'Sound effect "{name}": speaker playback failed,'
                                                                   f' using the buzzer')
            self._play_buzzer(effect.get('buzzer_pattern') or [])
        finally:
            self._playing.release()

    def _play_file(self, path: Path) -> None:
        if alsaaudio is None:
            raise RuntimeError('alsaaudio not available')
        with wave.open(str(path)) as w:
            rate, channels, width = w.getframerate(), w.getnchannels(), w.getsampwidth()
            if width != 2:
                raise ValueError(f'{path.name}: only 16-bit WAV files are supported')
            samples = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16)
        samples = np.clip(samples.astype(np.float32) * self.volume, -32768, 32767).astype(np.int16)
        # 'default' (not hw:) so the effect is mixed with the voice replies and the VR audio. Opening it fails when
        # the ReSpeaker (the only sound card) is not connected: the caller then uses the buzzer.
        playback = alsaaudio.PCM(
            type=alsaaudio.PCM_PLAYBACK,
            mode=alsaaudio.PCM_NORMAL,
            device=self.device,
            rate=rate,
            channels=channels,
            format=alsaaudio.PCM_FORMAT_S16_LE,
            periodsize=self.period_size,
        )
        try:
            # whole periods, the last one padded with silence (robust across pyalsaaudio versions)
            period_bytes = self.period_size * channels * 2
            data = samples.tobytes()
            for offset in range(0, len(data), period_bytes):
                period = data[offset:offset + period_bytes]
                playback.write(period + b'\x00' * (period_bytes - len(period)))
        finally:
            playback.close()

    def _play_buzzer(self, pattern: list) -> None:
        # pattern: [on ms, off ms, on ms, ...]
        for index, milliseconds in enumerate(pattern):
            if index % 2 == 0:
                self.robot_body.set_beep(int(milliseconds))
            time.sleep(milliseconds / 1000)
