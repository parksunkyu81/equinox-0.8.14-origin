import datetime
import json
import os
import signal
import time


PROCESS_DIAGNOSTICS_PATH = os.getenv(
  "PROCESS_DIAGNOSTICS_PATH", "/data/log/process_diagnostics.jsonl"
)
# This is intentionally separate from process_diagnostics.jsonl: a controls mismatch
# can include a five-second state history, while the process log should stay compact.
CONTROLS_MISMATCH_DIAGNOSTICS_PATH = os.getenv(
  "CONTROLS_MISMATCH_DIAGNOSTICS_PATH", "/data/log/controls_mismatch_diagnostics.jsonl"
)
# process_diagnostics.jsonl had reached 50 MB (August to 2026-12-09) on an 89%
# full /data. Past this size a JSON diagnostic file moves to <path>.1, replacing
# the older one. controlsd_step_timing alone writes about 0.5 MB per driving hour,
# so the two files keep roughly the last 30 hours of driving.
JSON_DIAGNOSTIC_MAX_BYTES = 8 * 1024 * 1024
ABORT_PROCESS_LOG_DIR = os.getenv("ABORT_PROCESS_LOG_DIR", "/data/log")
KST = datetime.timezone(datetime.timedelta(hours=9), name="KST")


SIGNAL_NAMES = {
  2: "SIGINT",
  4: "SIGILL",
  6: "SIGABRT",
  7: "SIGBUS",
  8: "SIGFPE",
  9: "SIGKILL",
  11: "SIGSEGV",
  13: "SIGPIPE",
  15: "SIGTERM",
}
SIGNAL_REASON_KO = {
  2: "SIGINT 종료 요청을 받았습니다.",
  4: "지원되지 않거나 손상된 CPU 명령을 실행했습니다.",
  6: "프로세스가 내부 오류를 감지해 abort를 호출했습니다.",
  7: "잘못된 메모리 정렬 또는 접근으로 버스 오류가 발생했습니다.",
  8: "0으로 나누기 등 잘못된 산술 연산이 발생했습니다.",
  # Do not lead with OOM. On this device every recorded signal 9 has been the
  # shutdown path killing the processes that hold /data/media open -- loggerd
  # and, until shutdownd's pattern was fixed, deleter with it -- while the
  # other nineteen processes were still running and memory was not short.
  9: "SIGKILL로 즉시 종료되었습니다. 종료/재부팅 중 시스템이 보낸 신호일 가능성이 가장 높습니다. "
     "메모리 부족(OOM)이나 watchdog도 가능하므로, 같은 시각 다른 프로세스도 함께 죽었는지와 "
     "당시 여유 메모리를 확인하세요.",
  11: "잘못된 메모리 주소에 접근해 세그멘테이션 오류가 발생했습니다.",
  13: "닫힌 파이프 또는 소켓에 쓰기를 시도했습니다.",
  15: "SIGTERM 종료 요청을 받았습니다.",
}


def describe_process_exit(exit_code):
  """Return a human-readable Korean explanation for a process exit code."""
  if exit_code is None:
    return "종료 코드가 확인되지 않았습니다. 갑작스러운 프로세스 소실 또는 상태 수집 지연 가능성이 있습니다."

  if exit_code < 0:
    signum = -int(exit_code)
    try:
      signal_name = signal.Signals(signum).name
    except ValueError:
      signal_name = SIGNAL_NAMES.get(signum, "UNKNOWN_SIGNAL")
    detail = SIGNAL_REASON_KO.get(
      signum, "운영체제 시그널에 의해 프로세스가 종료되었습니다."
    )
    return f"시그널 {signum}({signal_name})로 종료됨: {detail}"

  if exit_code == 0:
    return "종료 코드 0으로 끝났지만 운행 중 필수 프로세스이므로 비정상 종료로 기록했습니다."

  return (
    f"종료 코드 {int(exit_code)}로 종료됨: 처리되지 않은 예외, 초기화 실패 또는 "
    "프로세스 내부 오류 가능성이 있습니다. 상세 traceback은 process_diagnostics.jsonl을 확인하세요."
  )


def _append_bytes(path, payload, durable=False):
  """Append one record. `durable` costs an fsync, so only crash paths ask for it.

  The fsync used to be unconditional, and on the EON's eMMC it blocks for as
  long as the flash wants. controlsd writes controlsd_loop_lagging from inside
  update_events, so the flush landed in the 100 Hz loop. Over 5.1 h of the
  2026-09-12 drives the worst frame in the "device" slice was 691 us median
  across the 303 windows that wrote nothing, against 3430 us median, 21 ms at
  the 95th percentile and 1.09 s at worst across the 1537 that wrote a line.
  The slice's own work is the 691; everything above it was this call.

  It was also self-feeding: that record is only written once the loop has
  already lost rate, so the flush that followed cost it more rate. 1310 of them
  in 5.1 h, one every 14 s.

  Without the fsync the bytes sit in the page cache and reach flash on the
  kernel's own schedule. A power cut can drop the last few seconds, which for
  periodic telemetry is a fair price for a loop that keeps its frames. Anything
  written because something has already gone wrong -- a crash, a traceback, a
  process that exited -- still passes durable=True: those are rare, written off
  the control thread, and are exactly what a power cut would otherwise erase.
  """
  os.makedirs(os.path.dirname(path), exist_ok=True)
  fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
  try:
    remaining = memoryview(payload)
    while remaining:
      written = os.write(fd, remaining)
      if written <= 0:
        raise OSError("failed to append process diagnostic")
      remaining = remaining[written:]
    if durable:
      os.fsync(fd)
  finally:
    os.close(fd)


def append_abort_process_log(process_name, pid, exit_code, reason=None,
                             log_dir=None, now=None):
  """Append one unexpected onroad process exit to a daily KST text log."""
  now = now or datetime.datetime.now(datetime.timezone.utc)
  if now.tzinfo is None:
    now = now.replace(tzinfo=datetime.timezone.utc)
  now_kst = now.astimezone(KST)
  path = os.path.join(
    log_dir or ABORT_PROCESS_LOG_DIR,
    f"abort_process_{now_kst:%Y%m%d}.log",
  )
  explanation = (reason or describe_process_exit(exit_code)).replace("\r", " ").replace("\n", " ")
  line = (
    f"[{now_kst:%Y-%m-%d %H:%M:%S} KST] "
    f"process={process_name} pid={int(pid)} exit_code={exit_code} "
    f"reason={explanation}\n"
  ).encode("utf-8")

  try:
    _append_bytes(path, line, durable=True)
    return True
  except Exception:
    return False


def _append_json_diagnostic(path, event_type, durable=False, **fields):
  """Persist one diagnostic as a single JSON line."""
  record = {
    "timestamp": datetime.datetime.now(datetime.timezone.utc).isoformat(),
    "mono_time": time.monotonic(),
    "event_type": event_type,
  }
  record.update(fields)

  try:
    line = (json.dumps(record, ensure_ascii=False, separators=(",", ":"), default=str) + "\n").encode("utf-8")
    try:
      if os.path.getsize(path) > JSON_DIAGNOSTIC_MAX_BYTES:
        os.replace(path, path + ".1")
    except OSError:
      pass
    _append_bytes(path, line, durable=durable)
    return True
  except Exception:
    return False


def append_process_diagnostic(event_type, durable=False, **fields):
  """Persist one process/communication diagnostic as a single JSON line.

  durable=True belongs only to a process that is not running a control loop --
  manager and its supervisor -- where the record describes a failure that has
  to survive the power going away. It is a named parameter rather than one of
  **fields, so a diagnostic cannot carry a field called durable.
  """
  return _append_json_diagnostic(PROCESS_DIAGNOSTICS_PATH, event_type,
                                 durable=durable, **fields)


def append_controls_mismatch_diagnostic(event_type, **fields):
  """Persist a controls-mismatch episode without relying on logmessaged.

  Never durable: controlsd writes this from its own loop, and the worst flush
  seen on 2026-09-12 was 54 ms, which is five missed frames.
  """
  return _append_json_diagnostic(CONTROLS_MISMATCH_DIAGNOSTICS_PATH, event_type, **fields)
