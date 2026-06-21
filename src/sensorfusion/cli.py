"""Command-line entry point: ``python -m sensorfusion <command>``.

Commands
    run        live parallel visualization of the filters over a source
    scan       list nearby BLE devices (find the XIAO-IMU board)
    record     capture a source to a replay CSV
    benchmark  measure per-update computational cost (Python and, if built, C)
"""

from __future__ import annotations

import argparse
import sys

from .filters import FILTERS


def _selected_filters(spec: str) -> dict:
    """Turn ``all`` or ``complementary,ekf`` into instantiated filters."""
    keys = list(FILTERS) if spec == "all" else [k.strip() for k in spec.split(",")]
    out = {}
    for k in keys:
        if k not in FILTERS:
            raise SystemExit(f"unknown filter {k!r}; choose from {', '.join(FILTERS)}")
        out[FILTERS[k].name] = FILTERS[k]()
    return out


def _build_source(args):
    if args.source == "sim":
        from .sources import SimulatedSource

        source = SimulatedSource(
            duration=args.duration, rate=args.rate, realtime=not args.fast
        )
    elif args.source == "replay":
        from .sources import ReplaySource

        if not args.file:
            raise SystemExit("--file is required for --source replay")
        source = ReplaySource(args.file, realtime=not args.fast)
    elif args.source == "ble":
        from .sources import BLESource

        source = BLESource(address=args.address)
    else:
        raise SystemExit(f"unknown source {args.source!r}")

    calibrate = getattr(args, "calibrate", 0.0)
    if calibrate and calibrate > 0:
        from .sources import CalibratedSource

        def report(est):
            dps = est.bias_dps
            tag = "" if est.is_stationary else "  [NOT STILL -> bias NOT applied]"
            print(
                f"Gyro bias: [{dps[0]:+.2f}, {dps[1]:+.2f}, {dps[2]:+.2f}] deg/s "
                f"from {est.n} samples (accel |g|={est.accel_mag:.3f}){tag}"
            )
            if not est.is_stationary:
                print("  Hold the board still during calibration, then restart.")

        print(f"Calibrating gyro bias: keep the board STILL for {calibrate:.1f}s ...")
        source = CalibratedSource(source, warmup_s=calibrate, on_bias=report)
    return source


def _cmd_run(args) -> None:
    from .app import run_live

    source = _build_source(args)
    filters = _selected_filters(args.filters)
    print(f"Running {', '.join(filters)} over '{args.source}' source. Close window to stop.")
    run_live(source, filters)


def _cmd_scan(args) -> None:
    import asyncio

    from bleak import BleakScanner

    async def scan():
        from .protocol import DEVICE_NAME, SERVICE_UUID

        svc = SERVICE_UUID.lower()
        print(f"Scanning {args.timeout:.0f}s for BLE devices...")
        found = await BleakScanner.discover(timeout=args.timeout, return_adv=True)
        for d, adv in sorted(found.values(), key=lambda x: x[0].address):
            name = d.name or adv.local_name or "(unknown)"
            is_board = svc in [u.lower() for u in (adv.service_uuids or [])] or (
                name != "(unknown)" and (name.startswith("XIAO") or DEVICE_NAME.startswith(name))
            )
            mark = "  <-- the board (XIAO-IMU)" if is_board else ""
            print(f"  {d.address}  {name}{mark}")

    asyncio.run(scan())


def _cmd_record(args) -> None:
    from .sources.replay import write_csv

    source = _build_source(args)
    print(f"Recording '{args.source}' to {args.out} ...")
    n = write_csv(args.out, iter(source))
    print(f"Wrote {n} samples to {args.out}")


def _cmd_benchmark(args) -> None:
    from .benchmark import run_benchmark

    run_benchmark(
        n_samples=args.samples, repeats=args.repeats, include_c=not args.no_c
    )


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="sensorfusion", description=__doc__)
    sub = p.add_subparsers(dest="command", required=True)

    def add_source_args(sp):
        sp.add_argument("--source", choices=["sim", "ble", "replay"], default="sim")
        sp.add_argument("--address", help="BLE address (else scan by name)")
        sp.add_argument("--file", help="CSV path for --source replay")
        sp.add_argument("--duration", type=float, default=60.0, help="sim seconds")
        sp.add_argument("--rate", type=float, default=100.0, help="sim Hz")
        sp.add_argument("--fast", action="store_true", help="don't pace to real time")
        sp.add_argument(
            "--calibrate", type=float, default=0.0, metavar="SECONDS",
            help="estimate & remove gyro bias from a still warmup window (e.g. 1.0)",
        )

    run = sub.add_parser("run", help="live visualization")
    add_source_args(run)
    run.add_argument("--filters", default="all", help="'all' or comma list")
    run.set_defaults(func=_cmd_run)

    scan = sub.add_parser("scan", help="list BLE devices")
    scan.add_argument("--timeout", type=float, default=6.0)
    scan.set_defaults(func=_cmd_scan)

    rec = sub.add_parser("record", help="capture a source to CSV")
    add_source_args(rec)
    rec.add_argument("--out", required=True, help="output CSV path")
    rec.set_defaults(func=_cmd_record)

    bench = sub.add_parser("benchmark", help="per-update cost (Python/C)")
    bench.add_argument("--samples", type=int, default=200_000)
    bench.add_argument("--repeats", type=int, default=5)
    bench.add_argument("--no-c", action="store_true", help="skip the C build")
    bench.set_defaults(func=_cmd_benchmark)

    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv if argv is not None else sys.argv[1:])
    args.func(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
