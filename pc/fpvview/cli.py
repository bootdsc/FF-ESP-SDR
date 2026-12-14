"""Entry point. No arguments: the window. With arguments: terminal tools.

    python -B -m fpvview --probe        is the bridge there, and its status
    python -B -m fpvview --usb-test 10  mode T for N seconds, measures MB/s and checks the counter
"""

from __future__ import annotations

import argparse
import os
import sys
import time
import traceback

import numpy as np

from . import proto
from .applaunch import is_cli, safe_streams, windowless


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(prog="fpvview", description="5.8 GHz FPV video from the C5 + P4 bridge.")
    p.add_argument("--cli", action="store_true", help="Terminal instead of the window")
    p.add_argument("--probe", action="store_true", help="Find the bridge and print its status")
    p.add_argument("--usb-test", type=float, metavar="S", help="Run the USB counter test for S seconds")
    p.add_argument("--c5-on", type=float, metavar="S", help="Hold the C5 on for S seconds, print the bus rate, then off")
    p.add_argument("--stats", type=float, metavar="S",
                   help="Run the full pipeline S seconds, one measurement row a second (console only)")
    p.add_argument("--stream", choices=["A6", "B8", "C6"], default="B8", help="Stream mode for --stats")
    p.add_argument("--demo", choices=["PAL", "NTSC"], help="--stats on the built-in test signal instead of the bridge")
    p.add_argument("--sdr", type=float, metavar="S", help="SDR for S seconds: one line a second with the strongest signals")
    p.add_argument("--freq", type=int, default=2437, help="--sdr centre frequency, MHz")
    p.add_argument("--gain", type=int, help="--sdr gain table index (default: leave as is)")
    p.add_argument("--rate", choices=["S10", "S5"], default="S10", help="--sdr rate: 10 or 5 MS/s")
    p.add_argument("--sdr-demo", action="store_true", help="--sdr on a synthetic signal instead of the bridge")
    p.add_argument("--params", action="store_true", help="List the P4's runtime parameters")
    p.add_argument("--param", nargs=2, metavar=("NAME", "VALUE"), help="Set a P4 runtime parameter (RAM only)")
    p.add_argument("--p4-update", metavar="BIN", help="Update the P4 firmware over the high speed link")
    p.add_argument("--c5-flash", metavar="BUILD_DIR", help="Flash the C5 through the P4 (esptool via a local relay)")
    p.add_argument("--esptool-python", default=os.environ.get("ESPTOOL_PYTHON", sys.executable),
                   help="Python with esptool, for --c5-flash (default: ESPTOOL_PYTHON or this Python)")
    p.add_argument("--baud", type=int, default=460800, help="--c5-flash loader baud")
    p.add_argument("--open-sdr", type=int, metavar="MHZ", help="Open the window already running SDR (USB) at MHZ")
    p.add_argument("--rtl-tcp", type=int, nargs="?", const=1234, metavar="PORT",
                   help="Serve the bridge as rtl_tcp on 127.0.0.1 (GNU Radio, SDR++, Gqrx); one client")
    p.add_argument("--sdrpp-server", type=int, nargs="?", const=5259, metavar="PORT",
                   help="Serve the bridge as an SDR++ server on 127.0.0.1 (40 to 1.252 MS/s); one client")
    p.add_argument("--sdrpp-session", action="store_true",
                   help="Open SDR++ with the server running until SDR++ closes; silent, no console")
    return p.parse_args(argv)


def log(msg: str) -> None:
    print(msg, flush=True)


def probe() -> int:
    from .usb_link import Bridge, LinkError, find_paths
    n = len(find_paths())
    log(f"bridges found: {n}")
    if not n:
        log("FAIL no bridge")
        return 1
    try:
        b = Bridge()
        st = b.status()
        b.close()
    except LinkError as e:
        log(f"FAIL {e}")
        return 1
    if st is None:
        log("FAIL status reply not recognized")
        return 1
    log(f"mode {proto.MODE_NAMES.get(st.mode, st.mode)}  host {'yes' if st.mounted else 'no'}  "
        f"bus {st.rate_hz} Hz  usb {st.usb_bytes_per_s / 1e6:.2f} MB/s  drops rx {st.drops_rx} usb {st.drops_usb}")
    log("PASS bridge answers")
    return 0


def usb_test(seconds: float) -> int:
    """Mode T: every payload byte is a running counter. Checks order and rate."""
    from .usb_link import Bridge, LinkError
    try:
        b = Bridge()
        b.set_mode(proto.MODE_T)
    except LinkError as e:
        log(f"FAIL {e}")
        return 1
    total, bad, gaps, expect, seq = 0, 0, 0, None, None
    t0 = time.perf_counter()
    try:
        while time.perf_counter() - t0 < seconds:
            data = b.read()
            if not data:
                continue
            for off in range(0, len(data), proto.BLOCK_BYTES):
                blk = data[off:off + proto.BLOCK_BYTES]
                h = proto.parse_header(blk)
                if h is None or h.mode != proto.MODE_T:
                    bad += 1
                    continue
                if seq is not None and h.seq != (seq + 1) & 0xFFFFFFFF:
                    gaps += 1
                    expect = None
                seq = h.seq
                pay = np.frombuffer(blk, np.uint8, h.payload_bytes, proto.HEADER_BYTES)
                if expect is not None and pay[0] != expect:
                    bad += 1
                if np.any(np.diff(pay.astype(np.int16)) % 256 != 1):
                    bad += 1
                expect = (int(pay[-1]) + 1) & 255
                total += len(blk)
    finally:
        b.set_mode(proto.MODE_A6)
        b.close()
    dt = time.perf_counter() - t0
    mb = total / dt / 1e6
    log(f"{total / 1e6:.1f} MB in {dt:.1f} s = {mb:.2f} MB/s, bad blocks {bad}, sequence gaps {gaps}")
    ok = bad == 0 and gaps == 0 and mb >= 30.0
    log(f"{'PASS' if ok else 'FAIL'} usb test (needs 30 MB/s, no bad blocks, no gaps)")
    return 0 if ok else 1


def c5_on(seconds: float) -> int:
    """Power the C5 through the P4, renew the lease each second, report, power off."""
    from .usb_link import Bridge, LinkError
    try:
        b = Bridge()
        b.set_power(True)
    except LinkError as e:
        log(f"FAIL {e}")
        return 1
    t0, first_clock = time.perf_counter(), None
    try:
        while time.perf_counter() - t0 < seconds:
            time.sleep(1.0)
            st = b.status()
            t = time.perf_counter() - t0
            if st is None:
                log(f"{t:5.1f} s  no status")
                continue
            if st.rate_hz and first_clock is None:
                first_clock = t
            log(f"{t:5.1f} s  c5 {'on' if st.c5_power else 'off'}  bus {st.rate_hz} Hz")
    finally:
        b.set_power(False)
        st = b.status()
        b.close()
    log(f"c5 now {'on' if st and st.c5_power else 'off'}; first bus clock at "
        f"{'%.1f s' % first_clock if first_clock is not None else 'never'}")
    ok = first_clock is not None and st is not None and not st.c5_power
    log(f"{'PASS' if ok else 'FAIL'} c5 power cycle")
    return 0 if ok else 1


def stats(seconds: float, stream: str, demo: str | None) -> int:
    """The real pipeline, headless: bridge (C5 on under the lease) or demo signal."""
    from .meter import row
    from .pipeline import BridgeSource, DemoSource, Pipeline
    mode = {"A6": proto.MODE_A6, "B8": proto.MODE_B8, "C6": proto.MODE_C6}[stream]
    make = (lambda: DemoSource(demo, mode)) if demo else (lambda: BridgeSource(mode))
    p = Pipeline(make)
    p.start()
    shown, t0 = 0, time.perf_counter()
    try:
        while time.perf_counter() - t0 < seconds and p.is_alive():
            time.sleep(0.2)
            while shown < len(p.windows):
                w = list(p.windows)[shown]
                shown += 1
                log(f"{shown:4d}  {row(w)}")
    finally:
        p.stop()
        p.join(5)
    if p.stats.error:
        log(f"FAIL {p.stats.error}")
        return 1
    log(f"{'PASS' if shown else 'FAIL'} stats, {shown} rows")
    return 0 if shown else 1


def sdr(seconds: float, freq: int, gain: int | None, rate: str, demo: bool) -> int:
    from .pipeline import BridgeSource
    from .sdr import SdrDemoSource, SdrPipeline
    mode = proto.MODE_S10 if rate == "S10" else proto.MODE_S5
    p = SdrPipeline((lambda: SdrDemoSource(mode)) if demo else (lambda: BridgeSource(mode)))
    p.command(f"F {freq}")
    if gain is not None:
        p.command(f"G {gain}")
    p.start()
    t0, rows_seen = time.perf_counter(), 0
    try:
        while time.perf_counter() - t0 < seconds and p.is_alive():
            time.sleep(1.0)
            new = p.row_no - rows_seen
            rows_seen = p.row_no
            pk = "  ".join(f"{freq + off:9.3f} MHz {db:6.1f} dB" for off, db in p.peaks())
            log(f"{time.perf_counter() - t0:5.1f} s  {p.fs / 1e6:5.2f} MS/s  {p.mb_s:5.2f} MB/s  "
                f"rows {new:3d}  gaps {p.gaps}  drops {p.drops[0]}/{p.drops[1]}  peaks: {pk or '-'}")
    finally:
        p.stop()
        p.join(5)
    if p.error:
        log(f"FAIL {p.error}")
        return 1
    log(f"{'PASS' if rows_seen else 'FAIL'} sdr, {rows_seen} spectrum rows")
    return 0 if rows_seen else 1


def params(set_pair) -> int:
    from .usb_link import Bridge, LinkError
    try:
        b = Bridge()
        if set_pair:
            name, value = set_pair
            if name not in proto.PARAMS:
                log(f"FAIL unknown parameter {name}; known: {', '.join(proto.PARAMS)}")
                return 1
            b.set_param(proto.PARAMS[name], int(value))
        for name, pid in proto.PARAMS.items():
            log(f"{name:16s} {b.get_param(pid)}")
        b.close()
    except (LinkError, ValueError) as e:
        log(f"FAIL {e}")
        return 1
    log("PASS params")
    return 0


def p4_update(path: str) -> int:
    from pathlib import Path
    from .usb_link import Bridge, LinkError
    image = Path(path).read_bytes()
    if not image or image[0] != 0xE9:
        log("FAIL not an ESP app image (first byte must be 0xE9)")
        return 1
    try:
        b = Bridge()
        t0 = time.perf_counter()
        b.p4_update(image, lambda n, tot: None)
        b.close()
    except LinkError as e:
        log(f"FAIL {e}")
        return 1
    log(f"{len(image)} bytes in {time.perf_counter() - t0:.1f} s; the P4 reboots into it now")
    for _ in range(30):                       # wait for it to come back
        time.sleep(0.5)
        try:
            from .usb_link import find_paths
            if find_paths():
                time.sleep(0.5)
                b = Bridge()
                st = b.status()
                b.close()
                log(f"PASS p4 update, back after reboot (uptime {st.uptime_s} s)")
                return 0
        except LinkError:
            pass
    log("FAIL p4 did not come back within 15 s")
    return 1


def c5_flash(build_dir: str, esptool_python: str, baud: int) -> int:
    import subprocess
    from pathlib import Path
    from .flash_relay import Relay
    from .usb_link import Bridge, LinkError
    build = Path(build_dir)
    if not (build / "flash_args").is_file():
        log(f"FAIL no flash_args in {build}")
        return 1
    try:
        b = Bridge()
    except LinkError as e:
        log(f"FAIL {e}")
        return 1
    relay = Relay(b, log=log)
    relay.start()
    cmd = [esptool_python, "-m", "esptool", "--chip", "esp32c5", "--port", f"socket://127.0.0.1:{relay.port}",
           "--baud", str(baud), "--before", "no-reset", "--after", "no-reset", "write-flash", "@flash_args"]
    r = subprocess.run(cmd, cwd=build, capture_output=True, text=True)
    relay.done.wait(10)
    b.close()
    lines = (r.stdout + r.stderr).splitlines()
    for ln in lines[-6:]:
        log(ln)
    ok = r.returncode == 0 and any("Hash of data verified" in ln for ln in lines)
    log(f"{'PASS' if ok else 'FAIL'} c5 flash through the P4 (sent {relay.bytes_up} bytes, got {relay.bytes_down})")
    return 0 if ok else 1


def main(argv: list[str] | None = None) -> int:
    safe_streams()
    args = parse_args(argv)
    try:
        if args.sdrpp_session:
            windowless()
            from .sdrpp_server import session
            return session()
        if args.open_sdr or not is_cli(args, argv):
            windowless()
            from .gui import run_gui
            return run_gui(sdr_mhz=args.open_sdr)
        if args.probe:
            return probe()
        if args.usb_test:
            return usb_test(args.usb_test)
        if args.c5_on:
            return c5_on(args.c5_on)
        if args.stats:
            return stats(args.stats, args.stream, args.demo)
        if args.sdr:
            return sdr(args.sdr, args.freq, args.gain, args.rate, args.sdr_demo)
        if args.params or args.param:
            return params(args.param)
        if args.p4_update:
            return p4_update(args.p4_update)
        if args.c5_flash:
            return c5_flash(args.c5_flash, args.esptool_python, args.baud)
        if args.rtl_tcp:
            from .rtl_tcp import RtlTcpServer
            RtlTcpServer(args.rtl_tcp, log).serve()
            return 0
        if args.sdrpp_server:
            from .sdrpp_server import SdrppServer
            SdrppServer(args.sdrpp_server, log).serve()
            return 0
        log("Nothing to do. --probe, --usb-test S, --c5-on S or --stats S.")
        return 2
    except KeyboardInterrupt:
        log("\nInterrupted.")
        return 130
    except Exception:
        traceback.print_exc()
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
