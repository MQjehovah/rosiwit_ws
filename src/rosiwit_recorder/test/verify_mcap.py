#!/usr/bin/env python3
"""Read the generated files back with the reference MCAP implementation.

This is the real check: if the reference reader is happy about profile /
message_encoding / schema_encoding / QoS metadata, Foxglove and the mcap CLI
will be too.
"""
import glob
import sys

from mcap.reader import make_reader

root = sys.argv[1] if len(sys.argv) > 1 else "/tmp/mcap_recorder_test"
files = sorted(glob.glob(root + "/**/data_*.mcap", recursive=True))
if not files:
    sys.exit("no mcap files produced under " + root)

ok = True
total_msgs = 0
for path in files:
    with open(path, "rb") as fh:
        reader = make_reader(fh)
        header = reader.get_header()
        summary = reader.get_summary()

    stats = summary.statistics
    comps = sorted({ci.compression for ci in summary.chunk_indexes})
    total_msgs += stats.message_count
    print(f"{path}")
    print(f"   profile={header.profile!r} library={header.library!r}")
    print(f"   messages={stats.message_count} chunks={len(summary.chunk_indexes)} "
          f"compressions={comps}")
    for ch in summary.channels.values():
        print(f"   ch {ch.topic} enc={ch.message_encoding} meta={dict(ch.metadata)}")
    for sc in summary.schemas.values():
        print(f"   schema {sc.name} enc={sc.encoding} bytes={len(sc.data)}")

    if header.profile != "ros2":
        ok = False
        print("   !! profile must be ros2")
    for ch in summary.channels.values():
        if ch.message_encoding != "cdr":
            ok = False
            print("   !! message_encoding must be cdr")
        if "offered_qos_profiles" not in ch.metadata:
            ok = False
            print("   !! missing offered_qos_profiles")
    for sc in summary.schemas.values():
        if sc.encoding not in ("ros2msg", "ros2idl"):
            ok = False
            print("   !! bad schema encoding")

print(f"\nfiles={len(files)} messages={total_msgs}")
print("RESULT:", "OK" if ok else "FAILED")
sys.exit(0 if ok else 1)
