"""Từ khai báo vật và khai báo xe tính ra: xe dừng ở đâu, bắt đầu vào từ đâu, có lọt không."""
import math

import numpy as np
import pytest

from camera3d_docking.app import dock, objects
from camera3d_docking.cameras.virtual import SyntheticCamera
from camera3d_docking.core.calibration import Mount
from camera3d_docking.core.control import path_error
from camera3d_docking.core.estimator import Status
from camera3d_docking.core.pipeline import DockingPipeline
from camera3d_docking.core.shapes import Box
from camera3d_docking.core.stereo import StereoNoise

PALLET = {"kind": "pallet", "params": {}}
CART = {"kind": "legs", "params": {"width": 700, "depth": 900, "height": 400, "leg": 40}}
CRATE = {"kind": "box", "params": {"width": 600, "depth": 400, "height": 400}}
LOW_CAR = {"front": 450, "back": 450, "width": 560, "height": 250, "forks": False, "low": 250, "high": 420}


def robot(**changes):
    return {**{f.key: f.default for f in dock.ROBOT}, **changes}


def plan(spec, car=None, camera_x=0.0, **way):
    spec = objects.check({**spec, "dock": way})
    return dock.plan(spec, objects.build(spec), car or robot(), camera_x)


def test_forks_go_in_until_the_backrest_is_at_the_pallet():
    p = plan(PALLET, robot(front=300, fork_length=1150), gap=50)
    assert not p.problems and p.way == "fork"
    assert p.goal == pytest.approx(-0.35)                         # tâm xe tới lưng càng 300, chừa 50
    assert p.clear == pytest.approx(0.030, abs=0.001)             # hốc 72,5..300 mm, càng 110..270 mm tính từ giữa
    assert p.lift_in == pytest.approx(0.085) and p.lift_up == pytest.approx(0.150)     # hốc cao 100: nhấc thêm 50
    assert p.align_at == pytest.approx(1.10 + 0.10)               # mũi càng còn cách mặt pallet 100 là phải thẳng rồi
    assert p.needs_odom
    assert -p.start - (0.300 + 1.150) == pytest.approx(1.1)       # mũi càng cách mặt pallet lúc bắt đầu
    assert -p.start + p.goal >= p.align_at + 1.0 - 1e-9           # đủ 1 m để lấy thẳng hàng


def test_wheels_under_the_forks_put_the_centre_ahead_of_the_backrest():
    """Xe nâng tự hành hay có bánh tải nằm dưới càng: tâm xe, chỗ odometry tính, ở trước lưng càng."""
    truck = robot(front=-900, back=1600, fork_length=1150)
    assert next(f for f in dock.ROBOT if f.key == "front").read(-900) == -900
    p = plan(PALLET, truck, camera_x=-0.85, gap=50)
    assert not p.problems and p.needs_odom
    assert p.goal == pytest.approx(0.85)                          # lưng càng cách mặt pallet 50, tâm xe đã ở trong
    assert p.reach == pytest.approx(0.25) and p.goal + p.reach == pytest.approx(1.10)
    assert -p.start - p.reach == pytest.approx(1.1)               # mũi càng cách mặt pallet lúc bắt đầu, như xe kia
    assert dock.shape(truck)[0] == [-1600, -350, -900, 350] and dock.shape(truck)[1][0::2] == [-900, 250]
    run = dock.Run({"code": "P1", "name": "Pallet"}, p, truck)
    x, y, yaw = drive(run, p, p.start, 0.20, math.radians(-15))
    assert run.view()["state"] == "DOCKED" and x == pytest.approx(0.85, abs=0.02) and abs(y) < 0.005


def test_camera_declared_between_the_forks_is_mentioned():
    """Chọn mẫu xe có bánh dưới càng mà quên sửa chỗ gắn camera: camera thành ra nằm giữa hai càng."""
    truck = robot(front=-900, back=1600, fork_length=1150)
    told = [n for n in plan(PALLET, truck, camera_x=0.0).notes if "Nằm trước tâm xe" in n]
    assert len(told) == 1 and "900 mm" in told[0] and "-900" in told[0], told
    for car, x in ((truck, -0.9), (truck, -1.0), (robot(front=300, fork_length=1150), 0.35), (robot(front=300), 0.0)):
        assert not any("Nằm trước tâm xe" in n for n in plan(PALLET, car, camera_x=x).notes), (car["front"], x)


@pytest.mark.parametrize("spec, car", [(PALLET, {"front": -600, "back": 500}), (CRATE, {"front": -100, "forks": False})])
def test_centre_outside_a_robot_that_cannot_be_is_refused(spec, car):
    p = plan(spec, robot(**car))
    assert p.problems and "Tâm xe" in p.problems[0], p.problems


def test_robot_without_forks_cannot_fork_a_pallet():
    p = plan(PALLET, robot(forks=False))
    assert len(p.problems) == 1 and "càng" in p.problems[0] and "Cài đặt" in p.problems[0]


@pytest.mark.parametrize("car, words", [
    ({"fork_outer": 685}, "không lọt"),                           # hai càng xòe rộng: đụng chân ngoài
    ({"fork_outer": 400}, "không lọt"),                           # chụm quá: đụng chân giữa
    ({"fork_thick": 110, "low": 120}, "không lọt"),               # dày hơn hốc 100 mm
    ({"low": 130}, "không lọt"),                                  # hạ hết vẫn cao hơn hốc
])
def test_forks_that_do_not_fit_are_refused(car, words):
    p = plan(PALLET, robot(**car))
    assert p.problems and words in p.problems[0], p.problems


def test_wide_side_of_a_pallet_and_bottom_boards_across():
    """Vào cạnh 1200: ván đáy nằm ngang chắn 22 mm dưới cùng, và càng dài 1150 thò ra sau pallet sâu 800."""
    wide = dict(next(p for n, p in objects.KINDS["pallet"].presets if n.endswith("cạnh 1200")))
    p = plan({"kind": "pallet", "params": wide})
    assert not p.problems and p.lift_in - 0.045 >= 0.022 and p.lift_in <= 0.100
    assert any("thò ra" in n and "300" in n for n in p.notes)
    assert not plan({"kind": "pallet", "params": {}}).notes


def test_low_car_drives_under_the_middle_of_a_cart():
    p = plan(CART, robot(**LOW_CAR))
    assert not p.problems and p.way == "under"
    assert p.goal == pytest.approx(0.45)                          # tâm xe trùng giữa vật sâu 900
    assert p.clear == pytest.approx(0.03, abs=0.001)              # lọt lòng 620, xe rộng 560
    assert any("30 mm" in n for n in p.notes)                     # hẹp hơn mức nên có 50 mm mỗi bên
    assert p.lift_up == pytest.approx(0.39)                       # gầm cao 370, nâng thêm 20
    assert p.align_at == pytest.approx(0.45 + 0.45 + 0.10) and p.needs_odom
    assert plan(CART, robot(**LOW_CAR), offset=-100).goal == pytest.approx(0.35)


@pytest.mark.parametrize("cart, car, words", [
    ({}, {"height": 390}, "cao"),
    ({}, {"width": 640}, "rộng"),
    ({"shelves": "200"}, {}, "cao"),                              # tầng dưới dày 30 ở độ cao 200: gầm chỉ còn 170
])
def test_car_that_does_not_fit_under_is_refused(cart, car, words):
    p = plan({"kind": "legs", "params": {**CART["params"], **cart}}, robot(**{**LOW_CAR, **car}))
    assert p.problems and words in p.problems[0] and "không" in p.problems[0], p.problems


def test_stopping_in_front_needs_no_odometry_while_the_camera_still_sees():
    p = plan(CRATE, robot(**LOW_CAR), camera_x=0.40, gap=350)
    assert p.way == "front" and p.goal == pytest.approx(-0.80)
    assert not p.needs_odom                                       # camera còn cách mặt vật 400, vật rộng 600
    near = plan(CRATE, robot(**LOW_CAR), camera_x=0.40, gap=50)
    assert near.needs_odom and near.goal == pytest.approx(-0.50)
    forks = plan(CRATE, robot(front=300, fork_length=1150), gap=50)
    assert forks.goal == pytest.approx(-1.50)                     # mũi càng là chỗ chạm vật trước


def test_stopping_in_front_gets_a_longer_way_to_straighten():
    """Hai cách kia còn được nắn tiếp lúc đi vào trong vật; dừng trước mặt thì không, nên phải bắt đầu xa hơn."""
    p = plan(CRATE, robot(forks=False, front=350), gap=50)
    assert -p.start - 0.35 == pytest.approx(1.4)
    assert any("1400" in n for n in plan(CRATE, robot(forks=False), start=500).notes)


def test_crooked_in_front_of_the_object_it_backs_out_and_tries_again():
    p, car = plan(CRATE, robot(forks=False, front=350), gap=50), robot(forks=False, front=350)
    run = dock.Run({"code": "T1", "name": "Thùng"}, p, car)
    x, y, yaw = drive(run, p, p.goal - 0.35, 0.20, 0.0)           # đặt xe quá gần mà còn lệch 20 cm
    assert run.view()["state"] == "DOCKED" and 1 <= run.fsm.retries <= 2
    assert x == pytest.approx(p.goal, abs=0.02) and abs(y) < 0.015 and abs(math.degrees(yaw)) < 2.0


def test_start_can_be_chosen_and_a_poor_one_is_mentioned():
    assert plan(PALLET, start=1300).start == pytest.approx(-(1.3 + 0.3 + 1.15))
    short = plan(PALLET, start=500)
    assert short.start == pytest.approx(-(0.5 + 1.45)) and any("ngắn" in n for n in short.notes)
    far = plan(PALLET, start=2500)
    assert any("xa" in n for n in far.notes)


def test_object_without_boxes_is_checked_by_its_surface(tmp_path):
    """Vật quét hoặc bản vẽ CAD không có khối hộp: soi các điểm bề mặt."""
    objects.build(PALLET).template.save(tmp_path / "quet.npz")
    scan = objects.build({"kind": "scan"}, tmp_path / "quet.npz")
    spec = objects.check({"kind": "scan", "dock": {"way": "fork"}})
    p = dock.plan(spec, scan, robot(), 0.0)
    assert not p.problems and p.clear == pytest.approx(0.030, abs=0.012) and p.lift_in == pytest.approx(0.085)
    assert dock.plan(spec, scan, robot(fork_outer=685), 0.0).problems


def test_solid_object_has_nowhere_for_forks():
    p = plan(CRATE, way="fork")
    assert p.problems and "không lọt" in p.problems[0]


def test_tolerance_before_going_in_follows_the_gap():
    wide, tight = plan(CART, robot(**{**LOW_CAR, "width": 480})), plan(CART, robot(**{**LOW_CAR, "width": 600}))
    assert wide.tol_y == pytest.approx(0.03) and tight.tol_y < 0.01
    assert 0.4 <= tight.tol_yaw_deg < wide.tol_yaw_deg <= 2.0


def test_robot_that_reverses_in_gets_what_the_core_gives_for_backing_up():
    """Ứng dụng đo như thể phía vào vật là đầu xe; số gửi cho xe lùi phải đúng như ``DockingPipeline(backward=True)``."""
    frame, t = SyntheticCamera(1.6, 0.1, 6.0, mount=(0.0, 0.3, 10.0)).read(), objects.build(PALLET).template
    here, goal = (0.4, -0.2, 0.3), (-0.35, 0.0, 0.0)
    seen = DockingPipeline(t, Mount(0.2, 0.05, 0.3, 0.0, 10.0, 0.0), goal)
    real = DockingPipeline(t, Mount(-0.2, -0.05, 0.3, 0.0, 10.0, 180.0), goal, backward=True)
    seen.update(frame, (here[0], here[1], here[2] + math.pi))
    real.update(frame, here)
    a = dock.turned(seen.coordinates((here[0], here[1], here[2] + math.pi)))
    b = real.coordinates(here)
    assert b.object[0] < -1.0 and b.error.remaining > 1.0                      # vật nằm sau lưng xe
    for name in ("object", "goal", "staging", "error", "object_fixed", "goal_fixed", "staging_fixed"):
        p, q = np.array(getattr(a, name)), np.array(getattr(b, name))
        assert np.abs((p - q + math.pi) % (2 * math.pi) - math.pi).max() < 0.004, name


# ------------------------------------------------------------------ một lượt vào
class Fix:
    """Vị trí tính đúng tuyệt đối, để thử riêng phần điều khiển."""
    detection_age, age, blind = 0.0, 0.0, False

    def __init__(self, x, y, yaw, plan):
        c, s = math.cos(yaw), math.sin(yaw)                       # vật nằm ở gốc, xe ở (x, y, yaw)
        gx, gy = plan.goal - x, -y
        self.goal = (c * gx + s * gy, -s * gx + c * gy, -yaw)
        self.error = path_error(*self.goal)


def drive(run, plan, x, y, yaw, seconds=120.0, odom=(0.0, 0.0, 0.0)):
    t = 0.0
    while t < seconds and not run.over:
        v, w = run.step(t, Fix(x, y, yaw, plan), odom)
        x, y, yaw, t = x + 0.1 * v * math.cos(yaw), y + 0.1 * v * math.sin(yaw), yaw + 0.1 * w, t + 0.1
    return x, y, yaw


def test_sample_robots_fit_the_sample_objects():
    """Bấm mẫu có sẵn là chạy thử được ngay, không phải sửa số nào."""
    fork, wheels, low, plain = (dict(values) for _, values in dock.ROBOTS)
    assert fork["front"] > 0 > wheels["front"]                    # xe nâng có tâm ở sau, hoặc ở trước lưng càng
    for truck in (fork, wheels):
        for name, params in objects.KINDS["pallet"].presets:
            p = plan({"kind": "pallet", "params": params}, truck)
            assert not p.problems and p.clear > 0.02, (name, p.problems, p.clear)
    carts = [params for name, params in objects.KINDS["legs"].presets if "chui gầm" in name]
    assert carts and not any(plan({"kind": "legs", "params": params}, low).problems for params in carts)
    for name, params in objects.KINDS["box"].presets:
        assert not plan({"kind": "box", "params": params}, plain).problems, name


def test_plan_tells_which_height_goes_into_the_object():
    """Trang vẽ đậm những phần của vật nằm ngang tầm với càng, hoặc với thân xe chui gầm."""
    assert plan(PALLET).view()["band_mm"] == [40, 85]             # càng dày 45, mặt trên ở 85
    assert plan(CART, robot(**LOW_CAR)).view()["band_mm"] == [0, 250]
    assert plan(CRATE, robot(forks=False)).view()["band_mm"] == [0, 1200]


def test_run_drives_to_the_stop_and_then_asks_to_lift():
    p, car = plan(PALLET), robot()
    run = dock.Run({"code": "P1", "name": "Pallet"}, p, car)
    assert run.view()["state"] == "WAIT_DETECTION" and run.view()["lift_mm"] == 85
    x, y, yaw = drive(run, p, p.start, 0.10, math.radians(-6))
    assert run.view()["state"] == "DOCKED" and run.over
    assert x == pytest.approx(p.goal, abs=0.02) and abs(y) < 0.005 and abs(math.degrees(yaw)) < 0.5
    assert run.view()["lift_mm"] == 150                           # tới nơi rồi mới nâng
    assert run.step(200.0, None, None) == (0.0, 0.0)


@pytest.mark.parametrize("width", [300, 600, 900])
def test_car_without_odometry_is_measured_all_the_way_to_the_stop(width):
    """Camera hai ống kính mù một dải 5 cm ở mép trái ảnh, và xe được phép còn lệch 3 cm: đứng vừa khít khung hình là đã
    mất vật ngay trước khi dừng."""
    crate = {"kind": "box", "params": {"width": width, "depth": 400, "height": 400}}
    plans = (plan(crate, robot(**LOW_CAR), camera_x=0.40, gap=g) for g in range(0, 1500, 10))
    p = next(p for p in plans if not p.needs_odom)            # chỗ dừng gần nhất mà không cần odometry
    template = objects.build(objects.check(crate)).template
    cam = SyntheticCamera(-p.goal, 0.03, 1.0, boxes=[Box((0.2, 0.0, 0.2), (0.4, width / 1000, 0.4))],
                          noise=StereoNoise(subpixel=0.02, fatten=0, holes=0.0), mount=(0.40, 0.30, 10.0))
    pipe = DockingPipeline(template, Mount(0.40, 0.0, 0.30, 0.0, 10.0, 0.0))
    for back in np.arange(0.40, -0.001, -0.02):
        cam.robot_pose = (-back, 0.0, 0.0)
        det = pipe.update(cam.read())
        assert det.status == Status.OK, (width, p.goal, back, det.message)


@pytest.mark.parametrize("y, yaw, words", [(0.6, 0.0, "lệch"), (0.0, 40.0, "xoay")])
def test_run_refuses_a_start_too_far_off(y, yaw, words):
    p = plan(PALLET)
    run = dock.Run({"code": "P1", "name": "Pallet"}, p, robot())
    assert drive(run, p, p.start, y, math.radians(yaw), 5.0)[0] == pytest.approx(p.start)      # chưa nhúc nhích
    assert run.view()["state"] == "FAILED" and words in run.view()["message"]


@pytest.mark.parametrize("y, yaw, odom, goes", [(0.30, 20.0, (0.0, 0.0, 0.0), True), (0.08, -8.0, None, True),
                                                (0.20, 0.0, None, False), (0.0, 15.0, None, False)])
def test_start_must_be_nearer_to_the_line_without_odometry(y, yaw, odom, goes):
    """Bẻ lái gắt thì vật ra khỏi hình; không có odometry là mất luôn vị trí."""
    p = plan(CRATE, robot(forks=False, front=450), camera_x=0.4, gap=400)
    assert not p.needs_odom
    run = dock.Run({"code": "V1", "name": "Thùng"}, p, robot())
    drive(run, p, p.start, y, math.radians(yaw), 3.0, odom)
    assert (run.view()["state"] != "FAILED") == goes, run.view()


def test_run_tells_how_well_it_stopped():
    p = plan(PALLET)
    run = dock.Run({"code": "P1", "name": "Pallet"}, p, robot())
    assert run.view()["lateral_mm"] is None
    drive(run, p, p.start, 0.0, 0.0)
    v = run.view()
    assert v["state"] == "DOCKED" and abs(v["remaining_mm"]) < 15
    assert abs(v["lateral_mm"]) < 5 and abs(v["angle_deg"]) < 0.5
    run.fix = Fix(-1.0, 0.05, math.radians(10), p)                # lệch trái 50 mm, xoay trái 10°: phải xoay sang phải
    assert run.view()["lateral_mm"] == 50 and run.view()["angle_deg"] == -10


def test_run_stops_when_the_wheels_go_silent():
    p = plan(PALLET)
    run = dock.Run({"code": "P1", "name": "Pallet"}, p, robot())
    x, *_ = drive(run, p, p.start, 0.0, 0.0, 6.0)
    assert x > p.start + 0.5 and not run.over
    assert run.step(6.1, Fix(x, 0.0, 0.0, p), None) == (0.0, 0.0)
    assert run.view()["state"] == "FAILED" and "odometry" in run.view()["message"]


def test_run_can_be_stopped():
    p = plan(PALLET)
    run = dock.Run({"code": "P1", "name": "Pallet"}, p, robot())
    drive(run, p, p.start, 0.0, 0.0, 3.0)
    run.stop("Đã dừng theo lệnh")
    assert run.over and run.view()["state"] == "IDLE" and run.step(3.1, None, None) == (0.0, 0.0)
    assert run.view()["message"] == "Đã dừng theo lệnh"
