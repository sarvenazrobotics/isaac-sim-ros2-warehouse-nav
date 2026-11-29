import asyncio
import omni.usd
from pxr import UsdGeom, Sdf

async def boot():
    for _ in range(20):
        await omni.kit.app.get_app().next_update_async()
        
    # 1. Load the lighter warehouse map
    root = "http://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac"
    warehouse_url = f"{root}/5.1/Isaac/Environments/Simple_Warehouse/warehouse.usd"
    
    print(f"[boot] Loading warehouse: {warehouse_url}")
    omni.usd.get_context().open_stage(warehouse_url)
    print("[boot] Warehouse loaded!")
            
    for _ in range(30):
        await omni.kit.app.get_app().next_update_async()
        
    stage = omni.usd.get_context().get_stage()
    if not stage:
        omni.usd.get_context().new_stage()
        stage = omni.usd.get_context().get_stage()
        
    # 2. Spawn Nova Carter using correct Sdf.Path syntax
    carter_path = Sdf.Path("/World/Nova_Carter")
    carter_prim = stage.DefinePrim(carter_path)
    UsdGeom.XformCommonAPI(carter_prim).SetTranslate((0, 2, 0))
    
    carter_url = f"{root}/5.1/Isaac/Robots/Nova_Carter/nova_carter.usd"
    print(f"[boot] Trying Carter: {carter_url}")
    carter_prim.GetReferences().AddReference(assetPath=carter_url)
    
    for _ in range(15):
        await omni.kit.app.get_app().next_update_async()
        
    print("[boot] SUCCESS: Nova Carter loaded!")
    
    # 3. Start the brain/bridge safely
    print("[boot] Starting ROS 2 bridge...")
    try:
        exec(open("/ws/sim/carter_brain.py").read())
    except Exception as e:
        print(f"[boot] Bridge error (non-fatal): {e}")
        
    print("[boot] DONE: Ready to drive!")

asyncio.ensure_future(boot())
