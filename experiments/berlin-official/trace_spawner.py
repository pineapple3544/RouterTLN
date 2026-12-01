"""Timing-only diagnostic launcher for the installed official ROS spawner."""
import functools
import json
import sys
import time

from rclpy.publisher import Publisher
from race_manager.obstacle_spawner import ObstacleManager, main


def run():
    output = sys.argv.pop(1)
    # Remove only the trace path. The official entry point processes every ROS argument.
    with open(output, "x", buffering=1) as stream:
        def record(event, edge, lap):
            stream.write(json.dumps([event, edge, lap, time.time(), time.monotonic(),
                                     time.thread_time()]) + "\n")

        current_lap = [0]
        publish = Publisher.publish

        @functools.wraps(publish)
        def timed_publish(pub, msg):
            topic = pub.topic_name
            if topic not in ("/sim/obstacles", "/sim/obstacles/markers"):
                return publish(pub, msg)
            record(topic, "start", current_lap[0])
            try:
                return publish(pub, msg)
            finally:
                record(topic, "end", current_lap[0])

        Publisher.publish = timed_publish

        def decorate(name):
            original = getattr(ObstacleManager, name)

            @functools.wraps(original)
            def timed(self, *args, **kwargs):
                lap = args[0].data if name == "lap_callback" else self.lap
                current_lap[0] = lap
                record(name, "start", lap)
                try:
                    return original(self, *args, **kwargs)
                finally:
                    record(name, "end", lap)
            return timed

        for name in ("lap_callback", "place", "pick", "republish"):
            setattr(ObstacleManager, name, decorate(name))
        main()


if __name__ == "__main__":
    run()
