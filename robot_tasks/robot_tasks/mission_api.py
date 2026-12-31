"""
HTTP API of the station, the only link to the outside.

POST /station/picks {"item_class": "box_small", "count": 2}  starts StationPick, returns the job id
GET  /station/status                                         state, current job, picks so far
"""
import threading

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, Field
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from robot_interfaces.action import StationPick
import uvicorn

IDLE, STARTING = 'IDLE', 'STARTING'


class PickOrder(BaseModel):
    item_class: str = Field(min_length=1, max_length=64)
    count: int = Field(ge=1, le=255)


class MissionApi(Node):
    def __init__(self):
        super().__init__('mission_api')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 8000).value
        self.client = ActionClient(self, StationPick, 'station_pick')
        self.lock = threading.Lock()
        self.jobs, self.job, self.state = 0, None, IDLE

    def start(self, order):
        """Job number, or (HTTP status, reason) if the station does not take the job."""
        if not self.client.wait_for_server(1.0):
            return 503, 'the station is not running'
        with self.lock:
            if self.state != IDLE:
                return 409, f'job {self.job["id"]} is still running'
            before, self.state = self.job, STARTING
            self.jobs += 1
            self.job = job = {'id': self.jobs, 'item_class': order.item_class, 'count': order.count,
                              'picked': 0, 'status': 'running', 'message': ''}
        done = threading.Event()
        future = self.client.send_goal_async(
            StationPick.Goal(item_class=order.item_class, count=order.count), self._on_feedback)
        future.add_done_callback(lambda _: done.set())
        handle = future.result() if done.wait(5.0) else None
        if handle is None or not handle.accepted:
            with self.lock:
                self.job, self.state = before, IDLE
                self.jobs -= 1
            if handle is None:
                # it may still be taken later on; then nobody would follow it
                future.add_done_callback(lambda f: f.result().accepted and f.result().cancel_goal_async())
                return 504, 'the station does not answer'
            return 409, 'the station refused the job: unknown item class, not ready, or E-stop'
        handle.get_result_async().add_done_callback(self._on_result)
        return job['id']

    def _on_feedback(self, message):
        with self.lock:
            if self.state != IDLE:
                self.state = message.feedback.state
                self.job['picked'] = message.feedback.picked_so_far

    def _on_result(self, future):
        result = future.result().result
        with self.lock:
            done = result.picked == self.job['count']
            self.job.update(picked=result.picked, message=result.message,
                            status='done' if done else 'failed')
            self.state = IDLE

    def status(self):
        with self.lock:
            return {'state': self.state, 'job': dict(self.job) if self.job else None}


def make_app(station):
    app = FastAPI(title='Station Arm')

    @app.post('/station/picks', status_code=202)
    def picks(order: PickOrder):
        job = station.start(order)
        if isinstance(job, tuple):
            raise HTTPException(*job)
        return {'job_id': job}

    @app.get('/station/status')
    def status():
        return station.status()
    return app


def main():
    rclpy.init()
    node = MissionApi()

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
    threading.Thread(target=spin, daemon=True).start()
    uvicorn.run(make_app(node), host=node.host, port=node.port, log_level='warning')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
