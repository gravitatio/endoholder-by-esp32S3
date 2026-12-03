"""Read-only COM16 verification; sends HELLO only, never motion or ZERO."""
import json
import time
from collections import Counter
from pathlib import Path

import serial

folder = Path(__file__).resolve().parent
counts = Counter()
latest = {}
faults = set()
boots = set()
errors = []
buffer = b""
last_cable = None
max_cable_gap = 0.0
sent = 0
port = serial.Serial()
port.port = "COM16"
port.baudrate = 115200
port.timeout = 0.02
port.write_timeout = 0.2
port.dtr = False
port.rts = False
start = time.monotonic()
next_hello = start
with port, (folder / "after-upload-serial.txt").open("w", encoding="utf-8") as log:
    while time.monotonic() - start < 15:
        now = time.monotonic()
        if now >= next_hello:
            command = f"HELLO,{4150020000 + sent}\n"
            port.write(command.encode("ascii"))
            log.write(f"{now-start:.4f} TX {command}")
            sent += 1
            next_hello = now + 1
        buffer += port.read(max(1, port.in_waiting))
        while b"\n" in buffer:
            raw, buffer = buffer.split(b"\n", 1)
            line = raw.decode("ascii", errors="replace").strip()
            elapsed = time.monotonic() - start
            log.write(f"{elapsed:.4f} RX {line}\n")
            fields = line.split(",")
            kind = fields[0]
            if kind not in {"INFO", "STATE", "CABLE", "ERR", "EVENT"}:
                continue
            counts[kind] += 1
            values = dict(item.split("=", 1) for item in fields[2:] if "=" in item)
            latest[kind] = values
            if "fault" in values:
                faults.add(values["fault"])
            if "boot" in values:
                boots.add(values["boot"])
            if kind == "ERR":
                errors.append(line)
            if kind == "CABLE":
                if last_cable is not None:
                    max_cable_gap = max(max_cable_gap, elapsed-last_cable)
                last_cable = elapsed
summary = {"port": "COM16", "duration_s": 15, "hello_sent": sent,
           "counts": dict(counts), "boots": sorted(boots),
           "faults": sorted(faults), "errors": errors,
           "max_cable_gap_ms": round(max_cable_gap*1000, 3), "latest": latest}
(folder / "after-upload.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
print(json.dumps(summary, indent=2))
assert counts["INFO"] == sent and counts["STATE"] >= 100 and counts["CABLE"] >= 100
assert len(boots) == 1 and faults == {"NONE"} and not errors
assert latest["CABLE"]["fresh_mask"] == "15" and latest["CABLE"]["status"] == "0/0/0/0"
