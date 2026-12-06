"""Raw BCMTurnSignals.TurnSignals values outside 0..2, logged per episode.

Per-frame cost: one compare; a line only per episode.
"""
import json
import os
import threading

LOG_MAX_BYTES = 512 * 1024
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
