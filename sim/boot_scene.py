import asyncio
import omni.usd

async def boot():
    for _ in range(20):
        await omni.kit.app.get_app().next_update_async()
    root = "http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac"
    print("[boot] Loading warehouse ONLY")
    omni.usd.get_context().open_stage(root + "/5.1/Isaac/Environments/Simple_Warehouse/warehouse.usd")
    print("[boot] Warehouse loaded! GUI should be stable.")

asyncio.ensure_future(boot())
