"""Command line interface.

    python -m atorch_dl24 status
    python -m atorch_dl24 set 60 --run
    python -m atorch_dl24 off
    python -m atorch_dl24 calibrate
    python -m atorch_dl24 serve                 # UDP :5599 + HTTP :5600
    python -m atorch_dl24 monitor               # live telemetry
    python -m atorch_dl24 shell                 # legacy stdin shell
    python -m atorch_dl24 send '{"cmd":"status"}'
"""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import sys
import time
from pathlib import Path

from .device import Config, DL24M, DeviceError
from .server import Server

LOG = logging.getLogger("atorch_dl24")


def setup_logging(verbose: bool, quiet: bool = False) -> None:
    level = logging.DEBUG if verbose else logging.INFO
    if quiet:
        level = logging.WARNING
    handler = logging.StreamHandler(sys.stderr)
    handler.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(message)s", "%H:%M:%S"))
    root = logging.getLogger()
    root.handlers[:] = [handler]
    root.setLevel(level)


def add_common(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--address", default=None, help="BLE address (default: scan for the name)")
    parser.add_argument("--name", default="DL24M_BLE", help="advertised BLE name to scan for")
    parser.add_argument("--state", default="dl24m_state.json", help="tracked state file")
    parser.add_argument("--max-w", type=float, default=350.0, help="maximum programmable setpoint")
    parser.add_argument("--trip-w", type=float, default=380.0, help="over-power trip threshold")
    parser.add_argument("--no-verify", action="store_true", help="skip the verification blip")
    parser.add_argument(
        "--verify-on-connect",
        action="store_true",
        help="check the persisted setpoint at startup (draws power for a few seconds)",
    )
    parser.add_argument("--verbose", "-v", action="store_true")


def config_from_args(args: argparse.Namespace) -> Config:
    config = Config(address=args.address, name=args.name, state_path=Path(args.state))
    config.max_w = args.max_w
    config.trip_w = args.trip_w
    if getattr(args, "no_verify", False):
        config.verify_frames = 0
    return config


async def _with_device(args, action) -> int:
    config = config_from_args(args)
    device = DL24M(config, log=LOG)
    try:
        await device.connect(verify=bool(getattr(args, "verify_on_connect", False)))
    except Exception as exc:  # noqa: BLE001
        print(f"connect failed: {exc}", file=sys.stderr)
        return 2
    try:
        return await action(device)
    finally:
        await device.close()


def _print_status(device: DL24M) -> None:
    status = device.status()
    report = status.get("telemetry") or {}
    print(
        "state={load} setpoint={sp:.1f}W V={v} I={i} P={p}W temp={t}C "
        "trips={trips} calibrated={cal}".format(
            load=str(status["load"]).upper(),
            sp=status["setpoint_w"],
            v=report.get("voltage_v"),
            i=report.get("current_a"),
            p=report.get("power_w"),
            t=report.get("temperature_c"),
            trips=status["trip_count"],
            cal=status["calibrated"],
        )
    )


# --------------------------------------------------------------------- commands


async def cmd_status(args) -> int:
    async def action(device: DL24M) -> int:
        if args.json:
            print(json.dumps(device.status(), indent=2))
        else:
            _print_status(device)
        return 0

    return await _with_device(args, action)


async def cmd_set(args) -> int:
    async def action(device: DL24M) -> int:
        result = await device.set_watts(
            args.watts, run=args.run, verify=None if not args.no_verify else False
        )
        print(
            "setpoint {sp:.1f}W{verified} load {load}".format(
                sp=result["setpoint_w"],
                verified=_verification_text(result.get("measurement")),
                load="ON" if args.run else "OFF",
            )
        )
        return 0

    return await _with_device(args, action)


def _verification_text(measurement: dict | None) -> str:
    if not measurement:
        return ""
    if measurement["match"]:
        return f" (verified {measurement['measured_w']:.1f}W)"
    return f" (WARNING measured {measurement['measured_w']:.1f}W)"


async def cmd_on(args) -> int:
    async def action(device: DL24M) -> int:
        await device.load_on()
        print("load ON")
        return 0

    return await _with_device(args, action)


async def cmd_off(args) -> int:
    async def action(device: DL24M) -> int:
        await device.load_off()
        print("load OFF")
        return 0

    return await _with_device(args, action)


async def cmd_calibrate(args) -> int:
    async def action(device: DL24M) -> int:
        result = await device.calibrate()
        print(json.dumps(result, indent=2))
        return 0

    return await _with_device(args, action)


async def cmd_resync(args) -> int:
    async def action(device: DL24M) -> int:
        result = await device.resync()
        print(json.dumps(result, indent=2))
        return 0 if result.get("ok") else 1

    return await _with_device(args, action)


async def cmd_zero(args) -> int:
    async def action(device: DL24M) -> int:
        await device.zero_counter()
        print("setpoint counter zeroed (load not switched)")
        return 0

    return await _with_device(args, action)


async def cmd_align(args) -> int:
    async def action(device: DL24M) -> int:
        print(json.dumps(await device.align(), indent=2))
        return 0

    return await _with_device(args, action)


async def cmd_recover(args) -> int:
    async def action(device: DL24M) -> int:
        print(json.dumps(await device.recover(), indent=2))
        return 0

    return await _with_device(args, action)


async def cmd_verify(args) -> int:
    async def action(device: DL24M) -> int:
        result = await device.verify()
        print(json.dumps(result, indent=2))
        return 0 if result["match"] else 1

    return await _with_device(args, action)


async def cmd_press(args) -> int:
    async def action(device: DL24M) -> int:
        result = await device.press_button(args.button, args.count)
        print(json.dumps(result["telemetry"], indent=2) if result.get("telemetry") else "ok")
        return 0

    return await _with_device(args, action)


async def cmd_sweep(args) -> int:
    async def action(device: DL24M) -> int:
        step = abs(args.step) or 1.0
        points: list[float] = []
        value = args.start
        while value <= args.stop + 1e-9:
            points.append(round(value, 3))
            value += step
        rows = []
        print(f"{'setpoint':>9} {'measured':>9} {'peak':>8} {'V':>6} {'A':>8}")
        try:
            for watts in points:
                await device.set_watts(watts, verify=False)
                result = await device.measure(frames=args.frames)
                rows.append(result)
                print(
                    f"{result['setpoint_w']:9.1f} {result['measured_w']:9.2f} "
                    f"{result['peak_w']:8.2f} {result['voltage_v']:6.1f} "
                    f"{result['current_a']:8.3f}",
                    flush=True,
                )
        finally:
            await device.set_watts(0, verify=False)
            await device.ensure_idle()
        if args.csv:
            import csv

            with open(args.csv, "w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
            print(f"wrote {args.csv}", file=sys.stderr)
        return 0

    return await _with_device(args, action)


async def cmd_monitor(args) -> int:
    async def action(device: DL24M) -> int:
        deadline = time.monotonic() + args.seconds if args.seconds else None
        print(f"{'time':>8} {'V':>7} {'A':>8} {'W':>8} {'setpoint':>9} {'T':>4} {'state':>7} {'Ah':>8} {'Wh':>8}")
        while True:
            report = await device.wait(1)
            print(
                f"{time.strftime('%H:%M:%S'):>8} {report.voltage:7.1f} {report.current:8.3f} "
                f"{report.power:8.2f} {device.state.setpoint_w:9.1f} {report.temperature_c:4.0f} "
                f"{device.state.load:>7} {report.capacity_ah:8.2f} {report.energy_wh:8.0f}",
                flush=True,
            )
            if deadline and time.monotonic() > deadline:
                return 0

    return await _with_device(args, action)


async def cmd_serve(args) -> int:
    setup_logging(args.verbose)
    config = config_from_args(args)
    config.autorecover = not args.no_autorecover
    device = DL24M(config, log=LOG)
    LOG.info("connecting to the load ...")
    try:
        await device.connect(verify=args.verify_on_connect)
    except Exception as exc:  # noqa: BLE001
        LOG.error("connect failed: %s", exc)
        return 2
    server = Server(
        device,
        udp_host=args.udp_host,
        udp_port=args.udp_port,
        http_host=args.http_host if args.http_port else None,
        http_port=args.http_port or None,
        deadman_s=args.deadman,
    )
    urls = await server.start()
    LOG.info("ready - %s", ", ".join(urls))
    print("READY " + " ".join(urls), flush=True)
    if args.http_port:
        LOG.info("dashboard: http://%s:%d/", args.http_host, args.http_port)
        if args.open_browser:
            import webbrowser

            webbrowser.open(f"http://{args.http_host}:{args.http_port}/")
    try:
        await server.serve_forever()
    except (KeyboardInterrupt, asyncio.CancelledError):
        pass
    finally:
        await server.close()
    return 0


async def cmd_send(args) -> int:
    loop = asyncio.get_running_loop()

    class Client(asyncio.DatagramProtocol):
        def __init__(self):
            self.done = loop.create_future()

        def datagram_received(self, data, addr):
            if not self.done.done():
                self.done.set_result(data)

        def error_received(self, exc):
            if not self.done.done():
                self.done.set_exception(exc)

    transport, protocol = await loop.create_datagram_endpoint(
        Client, remote_addr=(args.host, args.port)
    )
    payload = args.payload
    if payload == "-":
        payload = sys.stdin.read()
    if not payload.lstrip().startswith("{"):
        words = payload.split()
        payload = json.dumps({"cmd": words[0], "watts": float(words[1])} if len(words) > 1
                             else {"cmd": words[0]})
    transport.sendto(payload.encode())
    try:
        data = await asyncio.wait_for(protocol.done, args.timeout)
    finally:
        transport.close()
    print(data.decode().strip())
    return 0


async def cmd_shell(args) -> int:
    """Compatibility shell: same stdin/stdout contract as the old dl24m_cli.py."""
    setup_logging(args.verbose, quiet=not args.verbose)
    config = config_from_args(args)
    device = DL24M(config, log=LOG)
    try:
        await device.connect()
    except Exception as exc:  # noqa: BLE001
        print(f"startup failed: {exc}", file=sys.stderr)
        return 1
    if not device.state.calibrated:
        print("cursor map unknown - calibrating (one-off, ~90 s)", file=sys.stderr, flush=True)
        try:
            await device.calibrate()
        except DeviceError as exc:
            print(f"startup failed: {exc}", file=sys.stderr)
            await device.close()
            return 1
    print(f"ready: setpoint {device.state.setpoint_w:.1f}W, load OFF")
    print("commands: set <W> | on | off | status | verify | calibrate | quit", flush=True)
    loop = asyncio.get_running_loop()
    try:
        while True:
            try:
                line = await loop.run_in_executor(None, input, "dl24m> ")
            except (EOFError, KeyboardInterrupt):
                break
            parts = line.strip().split()
            if not parts:
                continue
            cmd = parts[0].lower()
            if cmd in ("quit", "exit"):
                break
            try:
                if cmd == "set" and len(parts) > 1:
                    await device.set_watts(float(parts[1]))
                    # cap_load_guard.ps1 decides "is it off?" from `status`
                    # alone and treats I >= 0.25 A as conducting, so wait for
                    # the switch-off transient before claiming the load is off
                    await device.wait_current_below(0.25)
                    print(f"setpoint {device.state.setpoint_w:.1f}W, load OFF", flush=True)
                elif cmd == "on":
                    await device.load_on()
                    print("load ON", flush=True)
                elif cmd == "off":
                    await device.load_off()
                    await device.wait_current_below(0.25)
                    print("load OFF", flush=True)
                elif cmd == "status":
                    report = device.report
                    print(
                        "state={load} setpoint={sp:.1f}W V={v} I={i} P={p:.2f}W".format(
                            load="ON" if device.conducting else "OFF",
                            sp=device.state.setpoint_w,
                            v=report.voltage,
                            i=report.current,
                            p=report.power,
                        ),
                        flush=True,
                    )
                elif cmd == "verify":
                    print(json.dumps(await device.verify()), flush=True)
                elif cmd == "calibrate":
                    print(json.dumps(await device.calibrate()), flush=True)
                else:
                    print("commands: set <W> | on | off | status | verify | calibrate | quit", flush=True)
            except (DeviceError, ValueError, asyncio.TimeoutError) as exc:
                print(f"error: {exc}", flush=True)
    finally:
        await device.close()
    return 0


# ------------------------------------------------------------------------ main


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="atorch_dl24", description=__doc__.splitlines()[0])
    parser.add_argument("--verbose", "-v", action="store_true", help=argparse.SUPPRESS)
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("status", help="print telemetry and tracked state")
    p.add_argument("--json", action="store_true")
    add_common(p)

    p = sub.add_parser("set", help="program the setpoint")
    p.add_argument("watts", type=float)
    p.add_argument("--run", action="store_true", help="leave the load on")
    add_common(p)

    for name, func, text in (
        ("on", cmd_on, "switch the load on"),
        ("off", cmd_off, "switch the load off"),
        ("calibrate", cmd_calibrate, "learn the cursor map"),
        ("align", cmd_align, "re-anchor the cursor map from one measurement"),
        ("recover", cmd_recover, "zero the counter and re-learn everything"),
        ("resync", cmd_resync, "check the tracked setpoint"),
        ("zero", cmd_zero, "drive the setpoint counter to zero (DOWN only)"),
        ("verify", cmd_verify, "measure and compare with the setpoint"),
    ):
        p = sub.add_parser(name, help=text)
        add_common(p)

    p = sub.add_parser("press", help="send raw button presses")
    p.add_argument("button", choices=["set", "ok", "up", "down"])
    p.add_argument("count", type=int, nargs="?", default=1)
    add_common(p)

    p = sub.add_parser("monitor", help="live telemetry")
    p.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = forever)")
    add_common(p)

    p = sub.add_parser("sweep", help="step through a setpoint range and log the measurements")
    p.add_argument("start", type=float)
    p.add_argument("stop", type=float)
    p.add_argument("step", type=float, nargs="?", default=10.0)
    p.add_argument("--frames", type=int, default=3)
    p.add_argument("--csv", default=None)
    add_common(p)

    p = sub.add_parser("serve", help="run the UDP/HTTP control server")
    p.add_argument("--udp-host", default="127.0.0.1")
    p.add_argument("--udp-port", type=int, default=5599)
    p.add_argument("--http-host", default="127.0.0.1")
    p.add_argument("--http-port", type=int, default=5600, help="0 disables HTTP + dashboard")
    p.add_argument("--open", dest="open_browser", action="store_true", help="open the dashboard in a browser")
    p.add_argument("--deadman", type=float, default=0.0, help="switch off after N s without requests (0 = off)")
    p.add_argument("--no-autorecover", action="store_true")
    add_common(p)

    p = sub.add_parser("send", help="send a UDP command to a running server")
    p.add_argument("payload", help="JSON object, 'status', or '-' to read stdin")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=5599)
    p.add_argument("--timeout", type=float, default=30.0)

    p = sub.add_parser("shell", help="legacy stdin shell (cap_load_guard.ps1 compatible)")
    add_common(p)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    setup_logging(getattr(args, "verbose", False))
    handlers = {
        "status": cmd_status,
        "set": cmd_set,
        "on": cmd_on,
        "off": cmd_off,
        "calibrate": cmd_calibrate,
        "align": cmd_align,
        "recover": cmd_recover,
        "resync": cmd_resync,
        "zero": cmd_zero,
        "verify": cmd_verify,
        "press": cmd_press,
        "monitor": cmd_monitor,
        "sweep": cmd_sweep,
        "serve": cmd_serve,
        "send": cmd_send,
        "shell": cmd_shell,
    }
    try:
        return asyncio.run(handlers[args.command](args))
    except KeyboardInterrupt:
        return 130
    except (DeviceError, asyncio.TimeoutError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
