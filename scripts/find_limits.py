#!/usr/bin/env python3
"""Measure the travel of wrist J3 and the trigger (J4) to set position_min_pi/max_pi.

Start with J3 and the trigger at their startup pose (fully down), run this, move both through
their full range by hand, then press Ctrl+C to print the limits for haptic_wrist.yaml.
"""
import argparse
import asyncio
import math
import os
import signal

import moteus
import yaml

CONFIG_DIR = os.environ.get("HAPTIC_WRIST_CONFIG_DIR", "/etc/haptic_wrist")
MOTOR_IDS = (3, 4)


async def configure(c, m, zero):
    # Same output-side setup as HapticWristImpl, so the numbers match what the library sees
    s = moteus.Stream(c)
    await s.command(f"conf set motor_position.output.sign {m['sign']}".encode())
    await s.command(f"conf set motor_position.rotor_to_output_ratio {1.0 / m['reduction']}".encode())
    await c.set_stop()
    if zero:
        await c.set_output_exact(position=0.0)


async def main(args):
    with open(os.path.join(CONFIG_DIR, "haptic_wrist.yaml")) as f:
        cfg = yaml.safe_load(f)["moteus"]
    motors = {m["id"]: m for m in cfg["motors"]}
    transport = moteus.Fdcanusb(cfg["transport_usb"]) if cfg["transport_type"] == "usb" else None
    ctrls = {i: moteus.Controller(id=i, transport=transport) for i in MOTOR_IDS}

    for i, c in ctrls.items():
        await configure(c, motors[i], cfg.get("zero_on_start", True))

    lo = {i: math.inf for i in MOTOR_IDS}
    hi = {i: -math.inf for i in MOTOR_IDS}
    stop = asyncio.Event()
    asyncio.get_running_loop().add_signal_handler(signal.SIGINT, stop.set)
    print("Motors free. Move J3 and the trigger through their full range, then press Ctrl+C.")
    while not stop.is_set():
        line = []
        for i, c in ctrls.items():
            # set_stop keeps the motor unpowered while also returning its state
            r = await c.set_stop(query=True)
            pos = r.values[moteus.Register.POSITION]
            lo[i], hi[i] = min(lo[i], pos), max(hi[i], pos)
            line.append(f"J{i}: {math.degrees(pos * 2 * math.pi):7.2f} deg "
                        f"[{math.degrees(lo[i] * 2 * math.pi):7.2f}, {math.degrees(hi[i] * 2 * math.pi):7.2f}]")
        print("  ".join(line), end="\r", flush=True)
        await asyncio.sleep(0.02)

    margin_rev = args.margin_deg / 360.0
    print("\n\nMeasured travel (relative to startup zero):")
    for i in MOTOR_IDS:
        print(f"  J{i}: {math.degrees(lo[i] * 2 * math.pi):.2f} .. {math.degrees(hi[i] * 2 * math.pi):.2f} deg")
    print(f"\nSuggested haptic_wrist.yaml values ({args.margin_deg} deg inside the hard stops):")
    for i in MOTOR_IDS:
        mn = (lo[i] + margin_rev) * 2.0
        mx = (hi[i] - margin_rev) * 2.0
        print(f"  id {i}: position_min_pi: {mn:.4f}, position_max_pi: {mx:.4f}")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--margin-deg", type=float, default=1.0, help="pull each limit inward by this much")
    asyncio.run(main(p.parse_args()))
