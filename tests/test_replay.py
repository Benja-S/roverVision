from rover.recorder import Recorder
from rover.bus import Bus
from rover.contracts import Frame, PhoneState, VisionResult
from rover.replay import export


def test_export_writes_a_map_from_a_recorded_run(tmp_path):
    import numpy as np
    bus, now = Bus(), [100.0]
    rec = Recorder(bus=bus, out_root=str(tmp_path), clock=lambda: now[0])
    path = rec.start()
    for i in range(10):
        now[0] = 100 + i * 0.1
        bus.publish("phone", PhoneState(now[0], 0.0, None))
        bus.publish("vision", VisionResult(now[0], [0], [80.0], [0.9]))
        bus.publish("frame", Frame(now[0], np.zeros((360, 640, 3), np.uint8)))
    rec.stop()
    export(path, video=False)
    assert (tmp_path / path.split("/")[-1] / "mapa.png").stat().st_size > 1000
    # floor overlay, with a stand-in for the model: lower part of the picture is floor
    export(path, model=lambda im: (np.indices(im.shape[:2])[0] > im.shape[0] * 0.6).astype(np.float32))
    import cv2
    ok, page = cv2.VideoCapture(path + "/demo.mp4").read()
    assert ok and page[350, 100][1] > 50
