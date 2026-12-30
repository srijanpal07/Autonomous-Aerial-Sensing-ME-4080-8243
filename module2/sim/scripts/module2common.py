"""Shared helper for the Module 2 scripts: connect to the simulated drone."""
import asyncio
import os
import socket

from mavsdk_grpc import System


def _free_port():
    # Each script starts its own MAVSDK server; give it a free local port so a
    # leftover server from another script is never used by mistake.
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


async def connect_drone(timeout=30):
    port = os.environ.get("MODULE2_MAVLINK_PORT", "14540")   # where PX4 sends its MAVLink (instance 0)
    print("Connecting to the simulated drone ...")
    drone = System(port=_free_port())
    await drone.connect(system_address=f"udpin://0.0.0.0:{port}")

    async def connected():
        async for state in drone.core.connection_state():
            if state.is_connected:
                return

    try:
        await asyncio.wait_for(connected(), timeout=timeout)
    except asyncio.TimeoutError:
        raise SystemExit(f"No drone found after {timeout} s. Is the simulation running (./module2 start_sim, "
                         f"or ./module2 start_px4)? Is another script still running?")
    return drone
