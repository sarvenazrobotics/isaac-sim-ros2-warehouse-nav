import asyncio
import omni.usd
import omni.kit.app
import omni.replicator.core as rep
from pxr import UsdGeom, Gf, Sdf

async def run_demo():
    # 1. Wait for app initialization
    for _ in range(20):
        await omni.kit.app.get_app().next_update_async()
    
    # 2. Get or create stage
    stage = omni.usd.get_context().get_stage()
    if not stage:
        omni.usd.get_context().new_stage()
        stage = omni.usd.get_context().get_stage()
        
    # 3. Create green cube
    cube = UsdGeom.Cube.Define(stage, Sdf.Path("/World/DemoRobot"))
    UsdGeom.XformCommonAPI(cube).SetTranslate(Gf.Vec3d(0, 0, 0.5))
    cube.GetDisplayColorAttr().Set([Gf.Vec3f(0.0, 0.7, 0.2)])
    
    # 4. Setup Replicator Camera and Writer (Writing to /tmp to avoid permission issues)
    camera = rep.create.camera(position=(0, -4, 2), look_at=(0, 0, 0.5))
    render_product = rep.create.render_product(camera, (1280, 720))
    
    writer = rep.WriterRegistry.get("BasicWriter")
    writer.initialize(output_dir="/tmp/frames", rgb=True)
    writer.attach([render_product])
    
    print("🎬 Starting headless simulation and capturing 300 frames...")
    
    # 5. Run simulation loop and step the replicator
    for i in range(300):
        await omni.kit.app.get_app().next_update_async()
        t = i / 30.0
        UsdGeom.XformCommonAPI(cube).SetTranslate(Gf.Vec3d(t * 2.0, 0.0, 0.5))
        rep.orchestrator.step()  # Triggers the frame capture
        
    print("✅ Recording complete. Frames saved to /tmp/frames/")
    omni.kit.app.get_app().post_quit(0)

asyncio.ensure_future(run_demo())
