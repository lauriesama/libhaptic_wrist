#!/usr/bin/env python3
"""Find which way a trigger squeeze moves the trigger relative to J3 (aux_follow.squeeze_sign).

Start with J3 and the trigger both pointed down, run this, hold J3 still and squeeze the trigger
a few times, then press Ctrl+C.
"""
import asyncio
import math
import os
import signal

import moteus
import yaml

from find_limits import CONFIG_DIR, configure


async def main():
    with open(os.path.join(CONFIG_DIR, "haptic_wrist.yaml")) as f:
        cfg = yaml.safe_load(f)["moteus"]
    motors = {m["id"]: m for m in cfg["motors"]}
    transport = moteus.Fdcanusb(cfg["transport_usb"])
    j3 = moteus.Controller(id=3, transport=transport)
    trig = moteus.Controller(id=4, transport=transport)
    await configure(j3, motors[3], cfg.get("zero_on_start", True))
    await configure(trig, motors[4], cfg.get("zero_on_start", True))

    async def offset():
        a = (await j3.set_stop(query=True)).values[moteus.Register.POSITION]
        b = (await trig.set_stop(query=True)).values[moteus.Register.POSITION]
        return math.degrees((b - a) * 2 * math.pi)

    start = await offset()
    lo = hi = 0.0
    stop = asyncio.Event()
    asyncio.get_running_loop().add_signal_handler(signal.SIGINT, stop.set)
    print("Hold J3 still and squeeze the trigger a few times, then press Ctrl+C.")
    while not stop.is_set():
        d = await offset() - start
        lo, hi = min(lo, d), max(hi, d)
        print(f"trigger - J3 change: {d:7.2f} deg  [{lo:7.2f}, {hi:7.2f}]", end="\r", flush=True)
        await asyncio.sleep(0.02)

    print()
    if max(hi, -lo) < 3.0:
        print("Less than 3 deg of squeeze seen; squeeze harder and run again.")
    else:
        print(f"aux_follow.squeeze_sign: {1 if hi >= -lo else -1}")


if __name__ == "__main__":
    asyncio.run(main())
