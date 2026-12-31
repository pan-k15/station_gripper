"""
Measures the station in the simulation. Start bringup first (tasks:=true), then for example

  ros2 run robot_tasks check_station reach repeat safety
  ros2 run robot_tasks check_station picks --picks 20 --totes 3

reach   share of random points in both totes with joint angles and a collision-free path
repeat  spread of the TCP when it goes to one pose from different starts
safety  time from a broken light curtain to standstill, and back to full speed
picks   success rate, cycle time and failure reasons
"""
import argparse
from collections import Counter
import sys
import threading

import numpy as np
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from robot_interfaces.action import StationPick
from robot_manipulation.arm import Arm, ArmError, JOINTS
from robot_manipulation.kinematics import tool_down
from robot_manipulation.moveit_config import named_poses
from robot_manipulation.scene import station_objects
from robot_simulation.gz_world import GzWorld
from robot_simulation.layout import inbound_tote, load_items, load_station, outbound_tote
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

TOOL = 0.173                                    # wrist centre (link6) to suction_tcp
OBSTACLE = ('<sdf version="1.9"><model name="curtain_test"><static>true</static><link name="link">'
            '<collision name="c"><geometry><box><size>0.2 0.2 0.2</size></box></geometry></collision>'
            '<visual name="v"><geometry><box><size>0.2 0.2 0.2</size></box></geometry></visual>'
            '</link></model></sdf>')


class Checks:
    def __init__(self, node):
        self.node, self.arm, self.world = node, Arm(node, 0.5), GzWorld()
        self.station, self.poses = load_station(), named_poses()
        self.random = np.random.default_rng(1)
        self.moving, self.broken = [], None
        node.create_subscription(JointState, 'joint_states', self._on_joints, 50,
                                 callback_group=self.arm.group)
        node.create_subscription(Bool, 'light_curtain/left/broken', self._on_curtain, 10,
                                 callback_group=self.arm.group)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _on_joints(self, message):
        speed = max((abs(v) for v in message.velocity), default=0.0)
        self.moving.append((message.header.stamp.sec + message.header.stamp.nanosec * 1e-9, speed))

    def _on_curtain(self, message):
        if self.broken is None and message.data:
            self.broken = self.now()

    def wait(self, condition, timeout, what):
        begin, pause = self.now(), threading.Event()
        while not condition():
            if self.now() - begin > timeout:
                raise RuntimeError(f'timeout: {what}')
            pause.wait(0.005)

    def trigger(self, name):
        client = self.node.create_client(Trigger, name, callback_group=self.arm.group)
        if not client.wait_for_service(20.0):
            raise RuntimeError(f'no service {name}')
        reply = self.arm.call(client, Trigger.Request(), 60.0)
        if not reply.success:
            raise RuntimeError(f'{name}: {reply.message}')

    def reach(self, args):
        margin = min(min(i['size'][:2]) for i in load_items().values()) / 2
        for name, tote in (('inbound', inbound_tote(self.station)), ('outbound', outbound_tote(self.station))):
            count, home = Counter(), self.poses['home']
            for _ in range(args.points):
                half = np.array(tote.size[:2]) / 2 - tote.wall - margin
                x, y = np.array([tote.x, tote.y]) + self.random.uniform(-half, half)
                z = self.random.uniform(tote.floor + 0.05, tote.top)
                count['ik'] += self.arm.inverse((x, y, z), tool_down(0), home, avoid=False) is not None
                goals = [self.arm.inverse((x, y, z), tool_down(yaw), [
                    np.arctan2(y, x), 0.3, 1.3, r4, 1.5 if r4 == 0 else -1.5, 0.0])
                    for yaw in (0, np.pi / 2) for r4 in (0.0, np.pi)]
                goals = [g for g in goals if g]
                count['free'] += bool(goals)
                for goal in goals:
                    try:
                        self.arm.plan_to(goal, home)
                        count['path'] += 1
                        break
                    except ArmError:
                        pass
            n = args.points
            print(f'reach {name}: {n} points, joint angles {count["ik"] / n:.1%}, without collision '
                  f'{count["free"] / n:.1%}, collision-free path from home {count["path"] / n:.1%}', flush=True)

    def tcp_truth(self):
        r, p = self.world.poses('link6')['link6']
        return p + TOOL * r[:, 2]

    def repeat(self, args):
        goal, seen = self.poses['above_outbound'], []
        for _ in range(args.repeats):
            for _ in range(20):
                start = np.array(goal) + self.random.uniform(-1, 1, 6) * [1.4, 0.3, 0.4, 0.8, 0.5, 1.5]
                try:
                    self.arm.move_to(start)
                    break
                except ArmError:
                    continue
            self.arm.move_to(goal)
            threading.Event().wait(0.4)
            seen.append(self.tcp_truth())
        seen = 1000 * np.array(seen)
        off = np.linalg.norm(seen - seen.mean(axis=0), axis=1)
        print(f'repeat: {len(seen)} times, TCP off the mean: largest {off.max():.3f} mm, '
              f'mean {off.mean():.3f} mm; standard deviation x y z {seen.std(axis=0).round(3)} mm', flush=True)

    def safety(self, args):
        x, y = self.station['light_curtains']['left']['from'][0], 0.0
        aside = ('curtain_test', (3.0, 3.0, 0.8), (0, 0, 0, 1))
        self.world.create([('curtain_test', OBSTACLE, *aside[1:])])
        for k in range(args.breaks):
            self.arm.move_to(self.poses['above_outbound'])
            errors = []

            def go():
                try:
                    self.arm.move_to(self.poses['home'])
                except ArmError as error:
                    errors.append(error)
            move = threading.Thread(target=go)
            move.start()
            self.wait(lambda: self.moving[-1][1] > 0.3, 10, 'the arm moves')
            self.broken, begin = None, self.now()
            self.world.move([('curtain_test', (x, y, 0.8), (0, 0, 0, 1))])
            self.wait(lambda: self.broken, 5, 'the light curtain breaks')
            self.wait(lambda: self.moving[-1][1] < 0.005, 5, 'the arm stops')
            stopped = self.moving[-1][0]
            q = dict(self.arm.joints)
            self.wait(lambda: self.now() - stopped > 1.5, 5, '')
            drift = max(abs(self.arm.joints[j] - q[j]) for j in JOINTS)
            clear = self.now()
            self.world.move([aside])
            self.wait(lambda: self.moving[-1][1] > 0.02, 10, 'the arm goes on')
            went_on = self.moving[-1][0]
            move.join()
            moved = 'FAILED: ' + str(errors[0]) if errors else 'finished'
            print(f'safety {k + 1}: standstill {stopped - self.broken:.3f} s after the curtain message, at '
                  f'most {stopped - begin:.3f} s after the object; drift {drift:.4f} rad; goes on '
                  f'{went_on - clear:.2f} s after it is taken away; move {moved}', flush=True)
        self.world.remove(['curtain_test'])

    def picks(self, args):
        client = ActionClient(self.node, StationPick, 'station_pick', callback_group=self.arm.group)
        if not client.wait_for_server(30.0):
            raise RuntimeError('no station_pick action')
        self._keep_tote(True)
        classes = list(load_items())
        tote, seconds, reasons, good = outbound_tote(self.station), [], Counter(), 0
        per_tote = min(8, -(-args.picks // args.totes))
        for k in range(args.picks):
            if k % per_tote == 0:
                if k:
                    self.trigger('station/release_tote')
                    self.trigger('station/outbound_emptied')        # it takes 8 items
                self.trigger('inbound/request_tote')
            item_class = classes[(k % per_tote) % 4]
            before = self._in(tote)
            begin = self.now()
            handle = self._order(client, item_class)
            result = self.arm.result(handle.get_result_async(), 'pick').result
            took = self.now() - begin
            new = [n for n in self._in(tote) - before if n.startswith(f'item_{item_class}_')]
            ok = result.picked == 1 and len(new) == 1
            good += ok
            if ok:
                seconds.append(took)
            else:
                reasons[result.message or 'the item is not in the outbound tote'] += 1
            print(f'pick {k + 1:2d} {item_class:11s} {took:5.1f} s '
                  f'{"ok" if ok else "FAILED: " + (result.message or "not in the outbound tote")}', flush=True)
        self._keep_tote(False)
        print(f'picks: {good} of {args.picks} good ({good / args.picks:.0%}); cycle time mean '
              f'{np.mean(seconds):.1f} s, {min(seconds):.1f} to {max(seconds):.1f} s; '
              f'failures {dict(reasons) or "none"}', flush=True)

    def _order(self, client, item_class):
        for _ in range(60):                     # the station may still be starting
            handle = self.arm.result(client.send_goal_async(
                StationPick.Goal(item_class=item_class, count=1)), 'goal', 10.0)
            if handle.accepted:
                return handle
            threading.Event().wait(1.0)
        raise RuntimeError('goal refused, station_picker logs the reason')

    def _in(self, tote):
        return {n for n, (_, p) in self.world.poses('item_').items() if tote.contains(*p)}

    def _keep_tote(self, keep):
        client = self.node.create_client(
            SetParameters, 'station_picker/set_parameters', callback_group=self.arm.group)
        client.wait_for_service(10.0)
        self.arm.call(client, SetParameters.Request(
            parameters=[rclpy.Parameter('release_tote', value=not keep).to_parameter_msg()]))


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('checks', nargs='+', choices=['reach', 'repeat', 'safety', 'picks'])
    parser.add_argument('--points', type=int, default=200, help='per tote')
    parser.add_argument('--repeats', type=int, default=20)
    parser.add_argument('--breaks', type=int, default=3)
    parser.add_argument('--picks', type=int, default=20)
    parser.add_argument('--totes', type=int, default=3)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('check_station', parameter_overrides=[
        rclpy.Parameter('use_sim_time', value=True)])
    checks = Checks(node)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    try:
        checks.arm.wait_ready()
        checks.arm.add_objects(station_objects(checks.station))     # also there with tasks:=false
        for name in args.checks:
            getattr(checks, name)(args)
    finally:
        checks.world.close()
        executor.shutdown()
        spin.join()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
