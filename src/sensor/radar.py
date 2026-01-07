from __future__ import annotations
from typing import Optional
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from queue import Queue

import random
import time
from dataclasses import dataclass

from ..geometry.coordinates import Extrinsics


@dataclass
class Radar:
    extrinsics: Optional[Extrinsics] = None
    id: int = -1

    def generate_point(
        self, queue: Queue[tuple[float, float, float]], stop_event
    ) -> None:
        while not stop_event.is_set():
            data = (
                random.uniform(-10, 10),
                random.uniform(-10, 10),
                random.uniform(-10, 20),
            )
            queue.put(data)
            time.sleep(1)
        print("generator stopped")
