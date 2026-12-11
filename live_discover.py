"""Live test of discover(): full state sync from zero knowledge.
Run at program start. Prints every phase."""

import asyncio

from dl24m_ui import DL24UI


async def main():
    ui = DL24UI()
    await ui.connect()
    print(f"bus {ui.V}V")
    result = await ui.ensure_synced(max_attempts=3)
    print(f"sync returned: {result}")
    # independent conduction check: place 30W via the M-free climb and see
    if result and result.get("verified"):
        try:
            await ui.handle("set 30.0W")
        except Exception as e:
            print(f"post-discover set failed: {type(e).__name__}: {e}")
    try:
        if ui.is_on:
            await ui.cmd_off()
    except Exception:
        pass
    await ui.disconnect()


asyncio.run(main())
