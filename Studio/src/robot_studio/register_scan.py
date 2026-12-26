"""Read the drive addresses that the manual leaves out. Reads only, no motion.

    python -m robot_studio.register_scan --port COM4 --node 5 --output scan.json

The motor needs its 24 V supply and must not be running a test. Nothing is
written to the drive. A value is raw: its meaning and scale are unknown until
it has been compared with a known quantity.
"""

import argparse
import json
from pathlib import Path
import time

from .acquisition import sdo_diagnostic, sdo_record
from .communication.connection import Connection
from .communication.protocol import DeviceError, ProtocolError, _response_parts

# Named in the manual or the EDS file. Read for comparison.
DOCUMENTED = {
    0x2600: "Modbus enable", 0x2601: "drive output enable", 0x2604: "weak magnetic angle",
    0x2609: "DIR polarity", 0x260A: "electronic gear numerator", 0x260B: "electronic gear denominator",
    0x260C: "incremental position", 0x260E: "alarm code", 0x2612: "temperature (deg C)",
    0x2613: "PWM (32768 = 100 %)", 0x2614: "save flag", 0x2615: "device address",
    0x2618: "stationary maximum output (506 = 50.6 %)", 0x2619: "special function",
    0x261C: "synchronization", 0x261D: "maximum current (mA)", 0x6078: "current (2000 = 1 A)",
    0x6079: "supply voltage (327 = 1 V)", 0x607A: "target position", 0x60F9: "velocity gains",
    0x60FB: "position gains", 0x60FD: "digital inputs", 0x60FF: "target velocity",
}
# Most promising first: next to temperature and PWM, then torque and current of CiA 402.
FIRST = (0x2610, 0x2611, 0x2616, 0x2617, 0x260D, 0x260F, 0x261A, 0x261B, 0x261E, 0x261F,
         0x6077, 0x6074, 0x6075, 0x6076, 0x6071, 0x6072, 0x6073, 0x60F6, 0x60F7,
         0x2602, 0x2603, 0x2605, 0x2606, 0x2607, 0x2608)
ADDRESSES = tuple(dict.fromkeys((*FIRST, *DOCUMENTED, *range(0x2600, 0x2630),
                                 *range(0x6070, 0x6080), *range(0x60F0, 0x6100))))
MAX_SILENT = 16     # the firmware locks after 24 unanswered addresses since its last reset
REPEATS = 10


def scan(read, addresses=ADDRESSES, repeats=REPEATS):
    """read(index) -> record with availability and value_unsigned."""
    found, silent, skipped = {}, 0, []
    for index in addresses:
        if silent >= MAX_SILENT:
            skipped.append(index)
            continue
        record = read(index)
        found[index] = record
        silent += record["availability"] == "no_answer"
    for index, record in found.items():
        if record["availability"] == "returned":
            record["values"] = [record["value_unsigned"]]
            record["values"] += [read(index)["value_unsigned"] for _ in range(repeats)]
    return found, skipped


def scan_motor(port, node):
    record = {}

    def log(line):
        if line.startswith("> AQ_READ,"):
            record["request_id"] = line.split(",")[1]
        if record.get("request_id") and line.startswith(("AQ_SDO_TRACE,", "AQ_SDO_CAN,")):
            sdo_diagnostic(line, record)

    connection = Connection(log)

    def wait():
        while (result := connection.poll()) is None:
            time.sleep(0.001)
        return result.value

    def request(verb, *args):
        connection.request(lambda ident: ",".join(map(str, (verb, ident, *args))),
                           lambda line, ident: _response_parts(line, ident)[3:], 5)
        return wait()

    def read(index):
        record.clear()
        record.update(index=index, subindex=0)
        parts = request("AQ_READ", index, 0)
        if parts[0] == "AQ_TIMEOUT":
            return {"index": index, "availability": "no_answer", "value_unsigned": None}
        return sdo_record(parts, node, index, 0)

    try:
        connection.connect(port)
        wait()
        if "REG_SCAN1" not in connection.capabilities:
            raise ProtocolError("The firmware on the Tiva is older than this tool: flash the current one")
        if request("AQ_OPEN", node) != ["AQ_OK"]:
            raise ProtocolError("Unexpected answer to AQ_OPEN")
        result = scan(read)
        request("AQ_CLOSE")
        return result
    finally:
        connection.close()


def report(found, skipped):
    lines = []
    for index, r in sorted(found.items()):
        name = DOCUMENTED.get(index)
        if r["availability"] == "returned":
            values = r["values"]
            text = f"{r['returned_size']} bytes, {min(values)} to {max(values)}"
        elif name is None:
            continue
        else:
            text = r["availability"]
        lines.append(f"0x{index:04X}  {name or 'NOT DOCUMENTED':42s} {text}")
    absent = sum(r["availability"] not in ("returned", "no_answer") for r in found.values())
    silent = sum(r["availability"] == "no_answer" for r in found.values())
    lines.append(f"{len(found)} addresses asked: {absent} refused, {silent} without an answer, {len(skipped)} skipped")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", required=True)
    parser.add_argument("--node", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("the output file already exists")
    try:
        found, skipped = scan_motor(args.port, args.node)
    except (DeviceError, ProtocolError, OSError, TimeoutError) as exc:
        parser.exit(1, f"Scan failed: {exc}\n")
    args.output.write_text(json.dumps(
        {"node": args.node, "skipped": skipped, "objects": list(found.values())}, indent=1), encoding="utf-8")
    print(report(found, skipped))


if __name__ == "__main__":
    main()
