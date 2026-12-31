"""The one way fleet.py and record.py read their ROS messages."""
import time

from rclpy.executors import TimeoutException


def serve(executor, wait):
    """Sleep briefly, then handle everything that has arrived. For rclpy, one look at all topics costs about as much as handling twenty
    messages, so looking again after every single message (what spin_once does) kept two processor cores half busy with eight robots.
    One look yields at most one message per topic: look again until nothing is left, or a slow moment turns into a lasting backlog.
    But come back after a second at the latest, so the caller can still react to a stop signal."""
    time.sleep(wait); found, end = True, time.monotonic()+1
    while found and time.monotonic() < end:
        found = False
        try:
            while True:
                job = executor.wait_for_ready_callbacks(timeout_sec=0)[0]; job(); found = True
                if job.exception():
                    raise job.exception()
        except TimeoutException:
            pass
