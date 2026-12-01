"""Presses of the steering-wheel follow-distance button (ASCMSteeringButton bit 22).

The DBC has DistanceButton in 0x1E1, the same message the cruise SET/RES
buttons come from on this car, and the parser already subscribed to it, but
nothing read it. Whether this Equinox actually sends it is not known, so each
press goes to /data/log/distance_button.jsonl -- when it went down, how long
it was held, and the speed -- before anything is built on it.

Per-frame cost: one dict read and a compare; a line only on release.
"""
import json
import os
import threading

LOG_PATH = os.getenv("DISTANCE_BUTTON_LOG_PATH", "/data/log/distance_button.jsonl")
LOG_MAX_BYTES = 512 * 1024


def _write(line):
  def write():
    try:
      if os.path.exists(LOG_PATH) and os.path.getsize(LOG_PATH) > LOG_MAX_BYTES:
        os.replace(LOG_PATH, LOG_PATH + ".1")
      with open(LOG_PATH, 'a') as f:
        f.write(line + "\n")
    except Exception:
      pass
  threading.Thread(target=write, daemon=True).start()


class DistanceButtonLog:
  def __init__(self):
    self.pressed = False
    self.down_t = 0.0
    self.down_kph = 0.0
    self.count = 0

  def update(self, pressed, now, v_ego):
    pressed = bool(pressed)
    if pressed and not self.pressed:
      self.down_t = now
      self.down_kph = v_ego * 3.6
    elif not pressed and self.pressed:
      self.count += 1
      _write(json.dumps({
        't': round(self.down_t, 2), 'event': 'press', 'n': self.count,
        'held_s': round(now - self.down_t, 2), 'kph': round(self.down_kph, 1),
      }, separators=(',', ':')))
    self.pressed = pressed
    return pressed


TURN_SIGNAL_LOG_PATH = os.getenv("TURN_SIGNAL_LOG_PATH", "/data/log/turn_signal_raw.jsonl")
TURN_SIGNAL_EPISODE_GAP_S = 2.0


class TurnSignalLog:
  """One line to turn_signal_raw.jsonl per episode of BCMTurnSignals.TurnSignals
  outside 0..2 (both lamps, 3, expected for hazards; 2026-12-02). The value
  follows the flashing lamp, so an episode ends after TURN_SIGNAL_EPISODE_GAP_S
  without it. Per-frame cost: one compare."""
  def __init__(self):
    self.last_t = -1e9

  def update(self, value, now, v_ego):
    if value in (0, 1, 2):
      return
    if now - self.last_t > TURN_SIGNAL_EPISODE_GAP_S:
      line = json.dumps({'t': round(now, 2), 'event': 'turn_signals', 'value': int(value),
                         'kph': round(v_ego * 3.6, 1)}, separators=(',', ':'))

      def write():
        try:
          if os.path.exists(TURN_SIGNAL_LOG_PATH) and os.path.getsize(TURN_SIGNAL_LOG_PATH) > LOG_MAX_BYTES:
            os.replace(TURN_SIGNAL_LOG_PATH, TURN_SIGNAL_LOG_PATH + ".1")
          with open(TURN_SIGNAL_LOG_PATH, 'a') as f:
            f.write(line + "\n")
        except Exception:
          pass
      threading.Thread(target=write, daemon=True).start()
    self.last_t = now
