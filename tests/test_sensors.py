import math

from core.sensors import initialize_sensors


class FakeSim:
    """Just enough of the CoppeliaSim API for initialize_sensors: two square vision sensors."""
    visionfloatparam_perspective_angle = 1004
    visionintparam_resolution_x = 1002
    visionintparam_resolution_y = 1003
    handle_world = -1

    def __init__(self, angle_deg=60.0, res=128):
        self.angle = {1: math.radians(angle_deg), 2: math.radians(angle_deg)}
        self.res = {1: res, 2: res}

    def getObject(self, path):
        return 1 if path.endswith("depth") else 2

    def getVisionSensorResolution(self, h):
        return [self.res[h], self.res[h]]

    def getObjectFloatParam(self, h, p):
        return self.angle[h]

    def setObjectFloatParam(self, h, p, v):
        self.angle[h] = v

    def setObjectInt32Param(self, h, p, v):
        self.res[h] = v

    def getObjectMatrix(self, h, rel):
        return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0]


def test_focal_length_comes_from_the_sensor_view_angle():
    # The scene's own angle is used, not a fixed 60 deg: a 90 deg, 128 px sensor has fx = 64 / tan 45 = 64 px.
    _, _, cam = initialize_sensors(FakeSim(angle_deg=90.0), None)
    assert math.isclose(cam["fx"], 64.0) and math.isclose(cam["fy"], 64.0)


def test_a_wider_view_keeps_the_angle_per_pixel():
    # --depth-fov 120 on the 60 deg / 128 px Kinect: both sensors widened, 256 px so each pixel still spans 60/128 deg.
    sim = FakeSim()
    _, _, cam = initialize_sensors(sim, None, fov_deg=120.0)
    assert all(math.isclose(a, math.radians(120.0)) for a in sim.angle.values())
    assert cam["width"] == cam["height"] == 256 and sim.res == {1: 256, 2: 256}
    assert math.isclose(cam["fx"], 128.0 / math.tan(math.radians(60.0)))


def test_without_a_wider_view_the_scene_is_left_as_it_is():
    sim = FakeSim()
    _, _, cam = initialize_sensors(sim, None)
    assert sim.res == {1: 128, 2: 128} and all(math.isclose(a, math.radians(60.0)) for a in sim.angle.values())
    assert math.isclose(cam["fx"], 64.0 / math.tan(math.radians(30.0)))


def test_setting_60_after_a_wide_run_restores_the_kinect():
    # A value set over the API stays in the loaded scene after the run: the next 60 deg run must undo it.
    sim = FakeSim()
    initialize_sensors(sim, None, fov_deg=120.0)
    _, _, cam = initialize_sensors(sim, None, fov_deg=60.0)
    assert sim.res == {1: 128, 2: 128} and cam["width"] == 128
    assert all(math.isclose(a, math.radians(60.0)) for a in sim.angle.values())


def test_main_always_sets_the_view_angle():
    # main_agentic passes --depth-fov (default 60) every run, so a run never inherits the previous run's angle.
    import main_agentic
    src = open(main_agentic.__file__, encoding="utf-8").read()
    assert '"--depth-fov", type=float, default=60.0' in src and "fov_deg=args.depth_fov" in src
