import omni.usd
import omni.kit.app
from pxr import UsdGeom, Gf, Sdf

class DemoRunner:
    def __init__(self):
        self.frame = 0
        self.cube = None
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(self.on_update)

    def on_update(self, e):
        self.frame += 1
        if self.frame == 10:
            stage = omni.usd.get_context().get_stage()
            if not stage:
                omni.usd.get_context().new_stage()
                stage = omni.usd.get_context().get_stage()
            self.cube = UsdGeom.Cube.Define(stage, Sdf.Path("/World/DemoRobot"))
            UsdGeom.XformCommonAPI(self.cube).SetTranslate(Gf.Vec3d(0, 0, 0.5))
            self.cube.GetDisplayColorAttr().Set([Gf.Vec3f(0.0, 0.7, 0.2)])
            print("Starting headless simulation and recording for 10 seconds...")
        elif 10 < self.frame < 310 and self.cube:
            t = (self.frame - 10) / 30.0
            UsdGeom.XformCommonAPI(self.cube).SetTranslate(Gf.Vec3d(t * 2.0, 0.0, 0.5))
        elif self.frame == 310:
            print("Recording complete.")
            omni.kit.app.get_app().quit()

runner = DemoRunner()
