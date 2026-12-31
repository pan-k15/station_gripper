"""The station as MoveIt collision objects, from robot_simulation/config/station.yaml."""
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from robot_simulation.layout import inbound_tote, outbound_tote
from shape_msgs.msg import SolidPrimitive


def boxes(name, parts, frame='world'):
    """One collision object from (centre, size) boxes."""
    o = CollisionObject(id=name, operation=CollisionObject.ADD)
    o.header.frame_id = frame
    o.pose.orientation.w = 1.0
    for centre, size in parts:
        o.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size]))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, centre)
        pose.orientation.w = 1.0
        o.primitive_poses.append(pose)
    return o


def station_objects(station):
    """Everything that stands still. The pedestal is part of the robot model."""
    conveyor, outbound, curtains = station['conveyor'], station['outbound'], station['light_curtains']
    posts = {tuple(c[k]) for c in (curtains['left'], curtains['right']) for k in ('from', 'to')}
    h, w = curtains['height'], curtains['post']
    return [
        boxes('floor', [((0, 0, -0.01), (4, 4, 0.02))]),
        boxes('conveyor', [((*conveyor['center'], conveyor['top'] / 2),
                            (*conveyor['size'], conveyor['top']))]),
        boxes('outbound_stand', [((*outbound['stand_center'], outbound['top'] / 2),
                                  (*outbound['stand_size'], outbound['top']))]),
        boxes('inbound_tote', [(c, s) for _, c, s in inbound_tote(station).walls()]),
        boxes('outbound_tote', [(c, s) for _, c, s in outbound_tote(station).walls()]),
        boxes('light_curtain_posts', [((x, y, h / 2), (w, w, h)) for x, y in sorted(posts)])]
