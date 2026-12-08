"""Generate deterministic, synthetic starter inputs for fuzz_parsers_smoke."""

import gzip
import io
from pathlib import Path
import struct
import sys
import zipfile


def fit_record():
    # One little-endian FIT record definition and one synthetic Null Island fix.
    definition = bytes.fromhex("40 00 00 14 00 02 00 04 85 01 04 85")
    record = definition + struct.pack("<Bii", 0, 0, 0)
    header = struct.pack("<BBHI4s", 12, 0x20, 0, len(record), b".FIT")
    message = header + record
    crc = 0
    for byte in message:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return message + struct.pack("<H", crc)


def write_corpus(output):
    output.mkdir(parents=True, exist_ok=True)
    gpx = (Path(__file__).resolve().parents[1] / "fixtures" / "synthetic_berlin_loop.gpx").read_bytes()
    tcx = (b"<TrainingCenterDatabase><Activities><Activity Sport='Biking'><Lap><Track>"
           b"<Trackpoint><Position><LatitudeDegrees>0</LatitudeDegrees><LongitudeDegrees>0</LongitudeDegrees>"
           b"</Position></Trackpoint></Track></Lap></Activity></Activities></TrainingCenterDatabase>")
    (output / "gpx").write_bytes(b"\x01" + gpx)
    archive = io.BytesIO()
    with zipfile.ZipFile(archive, "w") as nested:
        for selector, extension, activity in [(4, "fit", fit_record()), (5, "gpx", gpx), (6, "tcx", tcx)]:
            parts = [activity]
            if extension == "gpx":
                mid = len(activity) // 2
                parts = [activity[:mid], activity[mid:]]
            member = b"".join(gzip.compress(part, mtime=0) for part in parts)
            (output / f"gzip-{extension}").write_bytes(bytes([selector]) + member)
            entry = zipfile.ZipInfo(f"activities/synthetic.{extension}.gz")
            nested.writestr(entry, member)
    (output / "zip-gzip-activities").write_bytes(b"\x03" + archive.getvalue())


if __name__ == "__main__":
    write_corpus(Path(sys.argv[1]))
