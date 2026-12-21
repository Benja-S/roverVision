import numpy as np

from rover.bus import Bus
from rover.contracts import Frame, PhoneState, defaults
from rover.vision import Vision, process
from rover.vision.rays import project

CAM = {"height_cm": 10.0, "tilt_deg": 45.0, "hfov_deg": 60.0, "offset_right_cm": 0}


def test_centre_pixel_at_45_degrees_is_one_height_away():
    dist, bearing = project(320, 180, CAM, 640, 360)
    assert abs(dist - 10) < 0.01 and abs(bearing) < 0.01


def test_nearer_obstacle_gives_shorter_distance_and_left_is_positive():
    prob = np.zeros((360, 640), np.float32)
    prob[100:] = 1
    prob[:250, :320] = 0                                    # obstacle reaches lower on the left
    rays, mask = process(prob, CAM, defaults())
    assert rays["ray_dist_cm"][2] < rays["ray_dist_cm"][20]
    assert rays["ray_angles_deg"][0] > 0 > rays["ray_angles_deg"][-1]
    assert mask[-1, -1] == 0 and mask[-1, 0] == 1            # car body masked bottom-right
    assert min(rays["ray_conf"]) > 0.5


def test_without_camera_file_confidence_is_low():
    rays, _ = process(np.ones((360, 640), np.float32), None, defaults())
    assert max(rays["ray_conf"]) < defaults()["vision_conf_min"]


def test_module_publishes_once_per_frame():
    bus = Bus()
    vision = Vision(bus, CAM, model=lambda img: np.ones(img.shape[:2], np.float32))
    bus.publish("frame", Frame(t=1.0, image=np.zeros((360, 640, 3), np.uint8)))
    assert vision.step() is True and vision.step() is False
    assert bus.latest("vision").t == 1.0 and len(bus.latest("vision").ray_dist_cm) == 32


def test_a_soft_model_edge_is_still_confident():
    column = np.clip((np.arange(360) - 90) / 20, 0, 1).astype(np.float32)   # 20 px transition
    rays, _ = process(np.repeat(column[:, None], 640, axis=1), CAM, defaults())
    assert min(rays["ray_conf"]) > 0.8


def test_keeps_the_last_phone_tilt_while_the_phone_hides_it():
    bus, seen = Bus(), []
    column = (np.arange(360) > 200).astype(np.float32)
    vision = Vision(bus, CAM, model=lambda img: np.repeat(column[:, None], 640, axis=1), clock=lambda: 10.0)
    for t, tilt in ((9.0, 20.0), (9.5, None)):
        bus.publish("phone", PhoneState(t=t, heading_deg=0, tilt_deg=tilt))
        bus.publish("frame", Frame(t=t, image=np.zeros((360, 640, 3), np.uint8)))
        vision.step()
        seen.append(bus.latest("vision").ray_dist_cm)
    assert seen[0] == seen[1]
