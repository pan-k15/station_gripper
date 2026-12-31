"""
Pick one item from the inbound tote and place it in the outbound tote.

Parameters come from config/pick.yaml. Everything raises PickError with the reason when it fails.
"""
from dataclasses import dataclass
import threading

import numpy as np
from robot_interfaces.msg import VacuumState
from robot_interfaces.srv import DetectItem, SetVacuum
from robot_simulation.geometry import rotation
from robot_simulation.layout import cells, inbound_tote, load_items, load_station, outbound_tote

from robot_manipulation.arm import Arm, ArmError, Cancelled, JOINTS
from robot_manipulation.kinematics import tool_down
from robot_manipulation.scene import boxes, station_objects

DEFAULTS = {
    'pregrasp': 0.08, 'lift': 0.03, 'surface_gap': 0.002, 'retry_step': 0.002, 'place_gap': 0.006,
    'grip_timeout': 0.5, 'attempts': 2, 'min_patch': 0.06, 'max_tilt': 0.087, 'settle': 0.3,
    'tote_speed': 0.3, 'approach_speed': 0.1, 'free_speed': 0.5, 'above_tote': 0.03,
    'max_stretch': 0.68}


class PickError(RuntimeError):
    """The pick or the place failed; the text is the reason."""


@dataclass
class Held:
    item_class: str
    turn: float         # yaw of the tool minus yaw of the item
    height: float


class PickPipeline:
    def __init__(self, node):
        self.node = node
        self.p = {k: node.declare_parameter(f'pick.{k}', v).value for k, v in DEFAULTS.items()}
        self.poses = {n: node.declare_parameter(f'poses.{n}', [0.0] * 6).value
                      for n in ('home', 'scan_inbound', 'above_outbound', 'stow')}
        self.station, self.items = load_station(), load_items()
        self.inbound, self.outbound = inbound_tote(self.station), outbound_tote(self.station)
        self.arm = Arm(node, self.p['free_speed'])
        self.vacuum = VacuumState()
        self.held = None
        self.used = {}                          # cell number -> name of the collision object
        self.placed = 0
        self._set = node.create_client(SetVacuum, 'vacuum/set', callback_group=self.arm.group)
        self._detect = node.create_client(DetectItem, 'detect_item', callback_group=self.arm.group)
        node.create_subscription(
            VacuumState, 'vacuum/state', self._on_vacuum, 10, callback_group=self.arm.group)

    def _on_vacuum(self, message):
        self.vacuum = message

    def start(self):
        """Wait for MoveIt, the vacuum and the detector, and set up the planning scene."""
        self.arm.wait_ready()
        for client in (self._set, self._detect):
            if not client.wait_for_service(60.0):
                raise PickError(f'no service {client.srv_name}')
        self.arm.add_objects(station_objects(self.station))

    def go(self, name):
        self.arm.move_to(self.poses[name])

    # vacuum

    def set_vacuum(self, command):
        reply = self.arm.call(self._set, SetVacuum.Request(command=command))
        if not reply.success:
            raise PickError(f'vacuum: {reply.message}')

    def wait_vacuum(self, gripped, timeout):
        """Time [s, of the node clock] until the item is gripped or let go, or None after timeout."""
        clock = self.node.get_clock()
        begin, pause = clock.now(), threading.Event()
        while True:
            passed = (clock.now() - begin).nanoseconds * 1e-9
            if self.vacuum.gripped == gripped:
                return passed
            if passed > timeout:
                return None
            self.arm.check()
            pause.wait(0.01)

    # paths through the tote opening

    def entry(self, x, y, z_open):
        """
        Way points from over the tote to the place straight above x, y in the tote.

        The far places cannot be left straight up, that is out of reach. There the path turns
        towards the arm on its last part, where there is no wall.
        """
        wrist = z_open + self.arm_tool - self.shoulder
        r, most = np.hypot(x, y), np.sqrt(self.p['max_stretch'] ** 2 - wrist ** 2)
        if r <= most:
            return [(x, y, z_open)]
        # highest point that is still in reach straight above x, y
        z = np.sqrt(self.p['max_stretch'] ** 2 - r ** 2) + self.shoulder - self.arm_tool
        return [(x * most / r, y * most / r, z_open), (x, y, z)]

    @property
    def shoulder(self):
        return self.station['pedestal']['height'] + self.arm.chain.steps_height('joint2')

    @property
    def arm_tool(self):
        return self.arm.chain.steps_height(None) - self.arm.chain.steps_height('joint5')

    def _ways(self, x, y, z, z_open, yaws):
        """(joint angles, way points, rotation) to go down to x, y, z, the nearest first."""
        down = self.entry(x, y, z_open)
        now = [self.arm.joints[j] for j in JOINTS]
        found = []
        for yaw in yaws:
            for r4 in (0.0, np.pi, -np.pi):     # both sides of the wrist: the camera needs room
                turn = tool_down(yaw)
                seed = [np.arctan2(y, x), 0.3, 1.3, r4, 1.5 if r4 == 0 else -1.5, now[5]]
                q = self.arm.inverse(down[0], turn, seed)
                if q is not None and not any(np.allclose(q, f[0], atol=1e-3) for f in found):
                    found.append((q, down[1:], turn))
        speed = np.array([1, 1, 1, 2, 2, 2])    # J4-J6 are twice as fast
        return sorted(found, key=lambda f: np.max(np.abs(np.array(f[0]) - now) / speed))

    def _enter(self, x, y, z, z_open, yaws, last):
        """Go over the tote and down to `last` above z. Returns the way back up and the rotation."""
        ways = self._ways(x, y, z, z_open, yaws)
        if not ways:
            raise PickError(f'no joint angles above ({x:.2f}, {y:.2f})')
        reason = 'the straight way down is blocked'
        for q, down, turn in ways:
            first = self.arm.line([*down, (x, y, z + last)], turn, self.p['tote_speed'], q)
            if first is None:
                continue
            end = list(first.joint_trajectory.points[-1].positions)
            if self.arm.line([(x, y, z)], turn, self.p['approach_speed'], end) is None:
                continue
            try:
                over = self.arm.plan_to(q)
            except ArmError as error:
                reason = str(error)
                continue
            self.arm.execute(over)
            self._line([*down, (x, y, z + last)], turn, self.p['tote_speed'])
            return self.entry(x, y, z_open)[::-1], turn
        raise PickError(f'({x:.2f}, {y:.2f}, {z:.2f}): {reason}')

    def _line(self, points, turn, speed):
        path = self.arm.line(points, turn, speed)
        if path is None:
            raise PickError('a straight path is blocked')
        self.arm.execute(path)

    # pick and place

    def detect(self, item_class):
        """Position, yaw and patch size of an item. The arm has to stand at scan_inbound."""
        reply = self.arm.call(self._detect, DetectItem.Request(item_class=item_class), 15.0)
        if not reply.success:
            raise PickError(reply.message)
        if min(reply.patch_length, reply.patch_width) < self.p['min_patch']:
            raise PickError(f'no flat patch of {1000 * self.p["min_patch"]:.0f} mm on the {item_class}')
        o, t = reply.suction_pose.pose.orientation, reply.suction_pose.pose.position
        r = rotation((o.x, o.y, o.z, o.w))
        if r[2, 2] < np.cos(self.p['max_tilt']):
            raise PickError(f'the {item_class} is tilted by {np.degrees(np.arccos(r[2, 2])):.0f} deg')
        return np.array([t.x, t.y, t.z]), float(np.arctan2(r[1, 0], r[0, 0]))

    def pick(self, item_class, on_found=lambda: None):
        """Scan, detect, grip and take one item out of the inbound tote."""
        if item_class not in self.items:
            raise PickError(f'unknown item class {item_class}')
        if self.held:
            raise PickError('there is already an item on the gripper')
        self.go('scan_inbound')
        self.settle()
        (x, y, z), yaw = self.detect(item_class)
        on_found()
        self.grasp(item_class, x, y, z, yaw)

    def settle(self):
        clock, pause = self.node.get_clock(), threading.Event()
        begin = clock.now()
        while (clock.now() - begin).nanoseconds * 1e-9 < self.p['settle']:
            self.arm.check()
            pause.wait(0.01)

    def grasp(self, item_class, x, y, z, yaw):
        size = self.items[item_class]['size']
        z_open = self.inbound.top + self.p['above_tote'] + size[2]
        target = z + self.p['surface_gap']
        yaws = [yaw, yaw + np.pi / 2, yaw - np.pi / 2, yaw + np.pi]
        back, turn = self._enter(x, y, target, z_open, yaws, self.p['pregrasp'])
        for attempt in range(int(self.p['attempts'])):
            depth = target - attempt * self.p['retry_step']
            self._line([(x, y, depth)], turn, self.p['approach_speed'])
            self.set_vacuum(SetVacuum.Request.GRIP)
            seconds = self.wait_vacuum(True, self.p['grip_timeout'])
            if seconds is not None:
                break
            self.set_vacuum(SetVacuum.Request.RELEASE)
            self._line([(x, y, target + self.p['pregrasp'])], turn, self.p['tote_speed'])
        else:
            self._line(back, turn, self.p['tote_speed'])
            raise PickError(f'no grip on the {item_class} after {int(self.p["attempts"])} attempts')
        self.node.get_logger().info(f'{item_class} gripped after {seconds:.2f} s')
        tool_yaw = np.arctan2(turn[1, 1], turn[0, 1])       # tool_down keeps the y axis level
        self.held = Held(item_class, float(tool_yaw - np.pi / 2 - yaw), size[2])
        self.arm.attach(self._in_hand(size))
        try:
            self._line([(x, y, depth + self.p['lift'])], turn, self.p['approach_speed'])
            self._line(back, turn, self.p['tote_speed'])
        finally:
            if not self.vacuum.gripped:
                self._forget()
        if self.held is None:
            raise PickError(f'the {item_class} fell off in the tote')

    def _in_hand(self, size):
        """The held item as a box in suction_tcp, 2 mm smaller than it is, so that it may touch."""
        held = boxes('held_item', [((0, 0, size[2] / 2 + 0.002), [s - 0.004 for s in size])],
                     'suction_tcp')
        a = self.held.turn                                  # z of the tool points down
        held.pose.orientation.z, held.pose.orientation.w = float(np.sin(a / 2)), float(np.cos(a / 2))
        return held

    def _forget(self):
        self.arm.detach('held_item')
        self.held = None

    def free_cells(self):
        return [i for i in range(len(cells(self.outbound))) if i not in self.used]

    def place(self):
        """Put the held item in a free place of the outbound tote."""
        if not self.held:
            raise PickError('there is no item on the gripper')
        held, places = self.held, cells(self.outbound)
        size = self.items[held.item_class]['size']
        z_open = self.outbound.top + self.p['above_tote'] + held.height
        z = self.outbound.floor + held.height + self.p['place_gap']
        reason, jams = 'the outbound tote is full', 0
        # the far places first, then the arm does not carry over the items that are there
        for i in sorted(self.free_cells(), key=lambda i: -np.hypot(*places[i])):
            x, y = places[i]
            yaws = [s * np.pi / 2 + held.turn for s in (1, -1)]     # long side of the item along Y
            try:
                back, turn = self._enter(x, y, z, z_open, yaws, self.p['pregrasp'])
                self._line([(x, y, z)], turn, self.p['approach_speed'])
                break
            except Cancelled:
                raise
            except PickError as error:          # no way there, the arm has not moved in the tote
                reason = str(error)
            except ArmError as error:           # it ran against something that is not in the scene
                reason, jams = str(error), jams + 1
                self.node.get_logger().warn(f'place {i} is blocked: {reason}')
                self.back_out(z_open)
                self.used[i] = f'blocked_{i}'
                self.arm.add_objects([boxes(self.used[i], [
                    ((x, y, self.outbound.floor + held.height / 2 + 0.002),
                     (size[1], size[0], held.height - 0.002))])])
                if jams == 2:
                    raise PickError(f'could not put down the {held.item_class}: {reason}') from error
        else:
            raise PickError(f'no place for the {held.item_class}: {reason}')
        if not self.vacuum.gripped:
            self._forget()
            raise PickError(f'the {held.item_class} fell off on the way')
        self.set_vacuum(SetVacuum.Request.RELEASE)
        if self.wait_vacuum(False, 1.0) is None:
            raise PickError('the gripper does not let go')
        self._forget()
        self._line(back, turn, self.p['tote_speed'])
        self.placed += 1
        self.used[i] = f'placed_{self.placed}'
        self.arm.add_objects([boxes(self.used[i], [
            ((x, y, self.outbound.floor + held.height / 2 + 0.002),
             (size[1], size[0], held.height - 0.002))])])

    def back_out(self, z_open):
        """Go up out of the tote from where the arm stands."""
        turn, (x, y, z) = self.arm.tcp()
        up = [p for p in self.entry(x, y, z_open)[::-1] if p[2] > z]
        # The arm was pushed aside a little; the line starts where it is and keeps the tool as it is.
        self._line(up, turn, self.p['approach_speed'])

    def finish_last(self):
        """Put down an item that is still on the gripper from a job that was stopped."""
        if self.held and self.vacuum.gripped:
            self.place()
        elif self.held:
            self._forget()

    def outbound_emptied(self):
        """Forget the placed items, for a new or an emptied outbound tote."""
        if self.used:
            self.arm.remove_objects(list(self.used.values()))
        self.used = {}
