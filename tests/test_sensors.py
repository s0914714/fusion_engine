import unittest
from queue import Queue
from threading import Event
from time import sleep

from src.sensor.camera import Bbox, Camera, CameraIntrinsics
from src.sensor.radar import Radar
from src.geometry.coordinates import Extrinsics


class TestBbox(unittest.TestCase):
    def test_contains_point(self):
        bbox = Bbox(x_min=0, y_min=0, x_max=10, y_max=10)
        self.assertTrue(bbox.contains_point(5, 5))
        self.assertFalse(bbox.contains_point(11, 5))
        self.assertFalse(bbox.contains_point(5, 11))
        self.assertFalse(bbox.contains_point(-1, 5))
        self.assertFalse(bbox.contains_point(5, -1))
        self.assertTrue(bbox.contains_point(0, 0))
        self.assertTrue(bbox.contains_point(10, 10))


class TestCamera(unittest.TestCase):
    def test_camera_initialization(self):
        intrinsics = CameraIntrinsics(fx=500, fy=500, cx=320, cy=240)
        camera = Camera(intrinsics=intrinsics, id=1)
        self.assertEqual(camera.id, 1)
        self.assertEqual(camera.intrinsics.fx, 500)


class TestRadar(unittest.TestCase):
    def test_radar_initialization(self):
        extrinsics = Extrinsics(rotation_y=90.0, translation_x=1.0)
        radar = Radar(extrinsics=extrinsics, id=10)
        self.assertEqual(radar.id, 10)
        if radar.extrinsics:
            self.assertEqual(radar.extrinsics.rotation_y, 90.0)
            self.assertEqual(radar.extrinsics.translation_x, 1.0)

    def test_generate_point(self):
        radar = Radar(id=1)
        q = Queue()
        stop_event = Event()

        import threading

        thread = threading.Thread(target=radar.generate_point, args=(q, stop_event))
        thread.start()

        sleep(0.1)  # Allow some time for the thread to generate a point
        stop_event.set()
        thread.join()

        self.assertFalse(q.empty(), "The queue should not be empty")
        point = q.get()
        self.assertIsInstance(point, tuple)
        self.assertEqual(len(point), 3)
