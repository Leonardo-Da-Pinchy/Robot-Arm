"""Removable pen geometry; bare hand remains part of the immutable robot model.

Unknown inventory always carries the conservative nominal pen. No collision
permissions are changed. Scoped preview contexts do not mutate the live scene.
"""
import copy,hashlib,json
from contextvars import ContextVar
from functools import lru_cache
import xml.etree.ElementTree as ET
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject,CollisionObject
from shape_msgs.msg import SolidPrimitive
from scipy.spatial.transform import Rotation
from .scene_geometry import stl_mesh,resolve_package_mesh

PAYLOAD_ID='pinchy_carried_sharpie'
_override=ContextVar('pinchy_payload_mode',default=None)

def mode(server):
    value=_override.get()
    if value is not None:return value
    return 'loaded'  # General motion and complete jobs retain conservative coverage.

def begin(value):
    if value not in ('empty','loaded','vertical_extract'):raise ValueError('Invalid tool payload state')
    return _override.set(value)

def end(token):_override.reset(token)

def inventory_signature(server):
    value=getattr(server,'pen_inventory',dict(held=None,source='startup_unknown'))
    return hashlib.sha256(json.dumps(value,sort_keys=True,allow_nan=False).encode()).hexdigest()

@lru_cache(maxsize=4)
def payload(model):
    root=ET.fromstring(model);definition=root.find('pinchy_payload')
    if definition is None:return None  # Older descriptions retain welded pen geometry.
    if definition.get('name')!=PAYLOAD_ID or definition.get('parent')!='pen_holder_link':raise ValueError('Unexpected pen payload definition')
    attached=AttachedCollisionObject();attached.link_name='pen_holder_link';attached.touch_links=['pen_holder_link','wrist_roll_link']  # Same-link + existing SRDF adjacency, no new fixture exemption.
    obj=attached.object;obj.id=PAYLOAD_ID;obj.header.frame_id=attached.link_name;obj.operation=CollisionObject.ADD;obj.pose.orientation.w=1.
    shapes=definition.findall('collision')
    if {s.get('name') for s in shapes}!={'standard_sharpie_body','standard_sharpie_tail_envelope'}:raise ValueError('Incomplete pen payload geometry')
    for shape in shapes:
        origin=shape.find('origin');pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,origin.get('xyz').split());q=Rotation.from_euler('xyz',list(map(float,origin.get('rpy').split()))).as_quat();pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=map(float,q)
        mesh=shape.find('geometry/mesh');cylinder=shape.find('geometry/cylinder')
        if mesh is not None:
            obj.meshes.append(stl_mesh(resolve_package_mesh(mesh.get('filename')),list(map(float,mesh.get('scale').split()))));obj.mesh_poses.append(pose)
        elif cylinder is not None:
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[float(cylinder.get('length')),float(cylinder.get('radius'))]));obj.primitive_poses.append(pose)
        else:raise ValueError('Unsupported pen payload shape')
    return attached

def state(server,state):
    """Override only this MoveIt request, preserving the conservative scene."""
    definition=payload(server.model)
    if definition is None:
        if mode(server) in ('empty','vertical_extract'):raise ValueError('Empty-tool planning needs the updated payload model; restart the stack')
        return state
    state.is_diff=True
    if mode(server) in ('empty','vertical_extract'):
        removed=AttachedCollisionObject();removed.link_name=definition.link_name;removed.object.id=PAYLOAD_ID;removed.object.operation=CollisionObject.REMOVE
        state.attached_collision_objects=[removed]
    elif not getattr(server,'payload_scene_verified',False):
        # Explicit ADD also protects callers of a MoveIt scene that has not
        # retained the default attachment; absence never means empty implicitly.
        state.attached_collision_objects=[copy.deepcopy(definition)]
    return state

def vertical_extraction_ignores_pen():
    from .pickup_transit import defaults
    value=defaults().get('ignore_pen_during_vertical_extraction',False)
    if type(value) is not bool:raise ValueError('Vertical extraction collision policy must be boolean')
    return value


def handling_mode(server,data):
    from .pen_handling import session_for
    d,session,rows,row=session_for(server,data);kind=row['kind']
    if kind in ('confirm_inventory','confirm_drop') and row['value']==0:return 'empty'
    if kind=='extract':return 'vertical_extract' if vertical_extraction_ignores_pen() else 'loaded'
    if kind in ('post_unload','post_touch','confirm_pickup'):return 'loaded'
    inventory=getattr(server,'pen_inventory',{})
    empty=type(inventory.get('held')) is int and inventory['held']==0
    if kind in ('pickup_approach','open','preinsert','touch','unload','grip') and not empty:raise ValueError('Confirm the actual empty gripper before planning insertion')
    return 'empty' if empty else 'loaded'


def attachment_fingerprint(attachment):
    from rosidl_runtime_py.convert import message_to_ordereddict
    data=message_to_ordereddict(attachment)
    data['object']['header'].pop('stamp',None)
    data['touch_links']=sorted(data['touch_links'])
    # MoveIt round-trips the object-frame identity through floating-point
    # transforms. Only its pose gets a 1e-12 roundoff allowance; shape data and
    # all other geometry fields remain exact.
    def pose_round(value):
        if isinstance(value,dict):return {k:pose_round(v) for k,v in value.items()}
        if isinstance(value,float):return 0. if abs(value)<5e-13 else round(value,12)
        return value
    data['object']['pose']=pose_round(data['object']['pose'])
    return hashlib.sha256(json.dumps(data,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()

@lru_cache(maxsize=4)
def expected_fingerprint(model):
    return attachment_fingerprint(payload(model))

def verify_scene(server,scene):
    if payload(server.model) is None:return
    attached=[a for a in scene.robot_state.attached_collision_objects if a.object.id==PAYLOAD_ID]
    if len(attached)!=1 or attachment_fingerprint(attached[0])!=expected_fingerprint(server.model):
        server.payload_scene_verified=False
        raise RuntimeError('Shared pen collision payload changed or disappeared; restart/review the scene')
    server.payload_scene_verified=True
