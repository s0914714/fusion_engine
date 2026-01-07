import threading
import queue
import time
from src.sensor.camera import Camera, CameraIntrinsics, Bbox
from src.sensor.radar import Radar
from src.geometry.coordinates import Extrinsics
from src.fusion.fusion import FusionEngine
from src.error.error import CoordinateError


def main() -> None:
    data_queue = queue.Queue()
    """ fusion process
        1. Create camera(including intrinsics) and radar(extrinsics is optional) objects.
        2. Create bounding box if needed.
        3. Create fusion engine and invoke fuse method.
    """
    intrinsics = CameraIntrinsics(600, 800, 640, 360)
    extrinsics = Extrinsics(0, 4, 2, 1, 1, 2)
    camera = Camera(intrinsics)
    radar = Radar(extrinsics)
    bbox = Bbox(200, 300, 700, 750)
    fusion_engine = FusionEngine(camera, radar, bbox)

    # Send data to the queue
    stop_event = threading.Event()
    sender_thread = threading.Thread(
        target=radar.generate_point,
        args=(
            data_queue,
            stop_event,
        ),
    )
    sender_thread.start()

    try:
        while True:
            data = data_queue.get()
            print(f"radar raw data: {data}")
            try:
                x, y = fusion_engine.fuse(data)
                print(f"data coordinates at ({x}, {y})\n")

                if fusion_engine.check_fusion_match(x, y):
                    print(f"\033[31mBbox detected at ({x}, {y})!!!\033[0m\n")
            except CoordinateError as e:
                print(e)

            time.sleep(1)
    except KeyboardInterrupt:
        stop_event.set()  # notify the sender thread
        sender_thread.join()
        print("Process is done!")


if __name__ == "__main__":
    main()
