"""Independently validate START-anchored V4 windows and explicit rail sums."""
from pathlib import Path
import argparse
import hashlib
import json
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from quick_rails import summarize as summarize_v3
from quick_base import fields

PROTOCOL = "V4_QUICK64_START_ANCHORED_SCREEN_ONLY"
FCNT_MIN = 99000000
FCNT_MAX = 101000000
FPL_MAX = 301000000
TAIL_TICKS = 202000
EXPECTED_CLOCKS = dict(acpu=0x03000100, apll=0x00014800, frac=0, wprot=0,
                       ddr=0x01000200, topsw=0x01000203, pl0=0x01010f00, iopll=0x00015a00)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def summarize(raw):
    require(len(raw) <= 122880, "Report exceeds transport capacity")
    text = raw.decode("ascii").rstrip("\0")
    require("\0" not in text, "Embedded NUL in report")
    headers = re.findall(r"^STEADY_PROTOCOL_(\S+).*$", text, re.M)
    require(headers == [PROTOCOL], "Expected exactly one fixed-clock V4 header")
    require(text.count("V4_BOUNDS ") == 1 and
            "V4_BOUNDS fcnt_min=99000000 fcnt_max=101000000 fpl_max=301000000 tail_ticks=202000 r13_bias=1 host_offsets=H0" in text,
            "Missing or mismatched timing bounds")
    # Reuse all V3 sample/config/output/power arithmetic checks on an in-memory
    # protocol-label adapter. Original raw bytes and protocol remain in output.
    adapted = text.replace("STEADY_PROTOCOL_" + PROTOCOL,
                           "STEADY_PROTOCOL_V3_CLASS64_NO_HOT_LOGGING", 1).encode("ascii")
    result = summarize_v3(adapted)
    clocks = [dict(re.findall(r"(\w+)=([^\s]+)", line))
              for line in text.splitlines() if line.startswith("V4_CLOCKS ")]
    require([x.get("phase") for x in clocks] == ["BEGIN", "END"], "Missing or duplicate clock snapshots")
    for row in clocks:
        for key, expected in EXPECTED_CLOCKS.items():
            require(int(row[key], 16) == expected, f"Unexpected {key} in {row['phase']} snapshot")
        require(row["ok"] == "1", "Firmware clock precondition failed")
        require(FCNT_MIN <= int(row["cntfrq"]) <= FCNT_MAX, "Host frequency outside declared bounds")
    require(clocks[0]["cntfrq"] == clocks[1]["cntfrq"], "Host timebase changed")
    header_cntfrq = int(re.search(r"^STEADY_PROTOCOL_.* CNTFRQ=(\d+)", text, re.M)[1])
    require(header_cntfrq == int(clocks[0]["cntfrq"]), "Header and clock snapshots disagree")
    windows = [fields(line) for line in text.splitlines() if line.startswith("SWIN ")]
    require(len(windows) == 64, "Wrong number of V4 windows")
    tail_margins = []
    lead_margins = []
    previous_h0 = -1
    for w in sorted(windows, key=lambda x: (x["r"], x["c"])):
        label = f"round {w['r']} window {w['c']}"
        require(0 < w["h0"] < 2**64 and w["h0"] > previous_h0, label + ": invalid/nonmonotonic H0")
        previous_h0 = w["h0"]
        require(all(0 <= w[k] < 2**32 - 1 for k in ("h1", "a", "b", "h13")), label + ": invalid host offsets")
        require(0 < w["cyc"] < w["r13"] <= 2**32 - 1, label + ": invalid raw R13/cycle interval")
        dt_lb = (w["r13"] - 1) * FCNT_MIN // FPL_MAX
        require(w["h0"] + dt_lb < 2**64, label + ": bound overflow")
        require(w["b"] + TAIL_TICKS <= dt_lb, label + ": sample crosses conservative retirement lower bound")
        require(dt_lb <= w["h13"], label + ": observation earlier than theoretical lower bound")
        tail_margins.append((dt_lb - w["b"]) / FCNT_MAX)
        lead_margins.append((w["a"] - w["h1"]) / FCNT_MAX)
    storage = re.findall(r"^REPORT_STORAGE used=(\d+) capacity=(\d+) overflow=(\d+)$", text, re.M)
    require(len(storage) == 1, "Missing/duplicate report capacity check")
    used, capacity, overflow = map(int, storage[0])
    require(capacity == 122880 and overflow == 0 and len(text) < capacity, "Report overflow")
    require(used == text.index("REPORT_STORAGE "), "Report byte count mismatch")
    result["status"] = "VALIDATED_V4_START_ANCHORED_EXPLICIT_RAIL_BOUNDARIES"
    identity = json.loads((HERE/"payload_identity.json").read_text())
    require(text.count("SCREEN_PLAN rounds=1 warmup_campaigns=128 measured_campaigns=64 images_per_campaign=16 exact_checks=3072 purpose=SCREEN_ONLY\n")==1,"Wrong screen plan")
    require(text.count("SCREEN_HASH_SELFTEST ok=1\n")==1,"SHA self-test missing/failed")
    cached = re.findall(r"^SCREEN_PAYLOAD name=(\S+) base=([0-9a-f]{8}) bytes=(\d+) sha256=([0-9a-f]{64}) ok=(\d+) ticks=(\d+)$",text,re.M)
    require(len(cached)==9,"Wrong cached payload count")
    for observed, expected in zip(cached,identity["regions"]):
        n,addr,size,digest,ok,ticks=observed
        require(n==expected["name"] and int(addr,16)==expected["address"] and int(size)==expected["bytes"] and digest==expected["sha256"] and ok=="1" and int(ticks)>0,"DDR identity mismatch "+n)
    require(len(re.findall(r"^SCREEN_CACHE_VERIFIED regions=9 ticks=\d+$",text,re.M))==1,"Cache verification incomplete")
    qs=re.findall(r"^SCREEN_CACHE_QUIESCENT status=([0-9a-f]{8}) fault=([0-9a-f]{8})$",text,re.M)
    require(len(qs)==1 and (int(qs[0][0],16)&(1<<20)) and not(int(qs[0][0],16)&0x2a) and int(qs[0][1],16)==0,"Cache was not quiescent")
    result["status"]="VALIDATED_QUICK_SCREEN_ONLY_NOT_PUBLICATION_PROTOCOL"
    result["purpose"]="Compare only against P3 using this identical short protocol; one round has no repeatability estimate."
    cache_ticks=int(re.search(r"^SCREEN_CACHE_VERIFIED regions=9 ticks=(\d+)$",text,re.M)[1])
    hash_ticks=sum(int(x[5])for x in cached)
    require(cache_ticks>=hash_ticks,"Identity wall time shorter than hashing sum")
    result["payload_identity"]={"regions":9,"bytes":identity["bytes"],"validated":True,
        "hash_compute_seconds":hash_ticks/header_cntfrq,
        "identity_preflight_wall_seconds":cache_ticks/header_cntfrq,
        "excluded_from_retirement_fps":True}
    result["protocol"] = PROTOCOL
    result["cpu_divider_observations"] = []
    result["clock_snapshots"] = clocks
    result["timing_boundary"] = dict(
        method="H0 recorded before START; R13 is current-campaign counter captured by RTL result relay",
        bounds_hz=dict(host_min=FCNT_MIN, host_max=FCNT_MAX, pl_max=FPL_MAX),
        assumptions="Actual physical frequencies lie in the recorded bounds; CNTFRQ/register checks alone are not an oscillator calibration.",
        expression="H0 + floor((R13-1)*99000000/301000000)",
        required_tail_ticks=TAIL_TICKS, host_fields="h1/a/b/h13 are offsets from raw h0",
        windows_validated=len(windows), minimum_tail_margin_ms=1000*min(tail_margins),
        minimum_lead_margin_ms=1000*min(lead_margins),
    )
    result["report_storage"] = dict(used_before_trailer=used, final_text_bytes=len(text), capacity=capacity, overflow=overflow)
    result["raw_report_sha256"] = hashlib.sha256(raw).hexdigest()
    result["limitations"].append("V4 is a strict timing-bound check conditional on declared physical clock bounds; power remains sampled, not integrated per-image energy.")
    result["validator_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("report", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    if args.out.exists():
        raise SystemExit("Refusing overwrite of existing evidence")
    raw = args.report.read_bytes()
    result = summarize(raw)
    result["raw_report"] = dict(path=str(args.report.resolve()), sha256=hashlib.sha256(raw).hexdigest())
    with args.out.open("x") as handle:
        json.dump(result, handle, indent=2)
    print(result["status"])
    print(json.dumps(result["aggregate"], indent=2))
    print(json.dumps(result["timing_boundary"], indent=2))


if __name__ == "__main__":
    main()
