import numpy as np
from scipy.spatial.transform import Rotation as R

canonical_quat = True # if True then w is always +ve

### Helper function to make quaternion canonical ###
def make_canonical(quat):
    x, y, z, w = quat
    if w < 0:
        quat = -quat
    elif w == 0:
        # If w is zero, make the first nonzero component among x, y, z positive
        for component in [x, y, z]:
            if component != 0:
                if component < 0:
                    quat = -quat
                break
    return quat

### Conversions ###
def quat_to_euler(quat, degrees=False):
    if canonical_quat:
        quat = make_canonical(quat)
    euler = R.from_quat(quat).as_euler("xyz", degrees=degrees)
    return euler

def euler_to_quat(euler, degrees=False):
    quat = R.from_euler("xyz", euler, degrees=degrees).as_quat()
    if canonical_quat:
        quat = make_canonical(quat)
    return quat

def rmat_to_euler(rot_mat, degrees=False):
    euler = R.from_matrix(rot_mat).as_euler("xyz", degrees=degrees)
    return euler

def euler_to_rmat(euler, degrees=False):
    return R.from_euler("xyz", euler, degrees=degrees).as_matrix()

def rmat_to_quat(rot_mat):
    quat = R.from_matrix(rot_mat).as_quat()
    if canonical_quat:
        quat = make_canonical(quat)
    return quat

def quat_to_rmat(quat):
    if canonical_quat:
        quat = make_canonical(quat)
    return R.from_quat(quat).as_matrix()

### Subtractions ###
def quat_diff(target, source):
    result = R.from_quat(target) * R.from_quat(source).inv()
    quat = result.as_quat()
    if canonical_quat:
        quat = make_canonical(quat)
    return quat

def angle_diff(target, source, degrees=False):
    target_rot = R.from_euler("xyz", target, degrees=degrees)
    source_rot = R.from_euler("xyz", source, degrees=degrees)
    result = target_rot * source_rot.inv()
    return result.as_euler("xyz")

### Additions ###
def add_quats(delta, source):
    result = R.from_quat(delta) * R.from_quat(source)
    quat = result.as_quat()
    if canonical_quat:
        quat = make_canonical(quat)
    return quat

def add_angles(delta, source, degrees=False):
    delta_rot = R.from_euler("xyz", delta, degrees=degrees)
    source_rot = R.from_euler("xyz", source, degrees=degrees)
    new_rot = delta_rot * source_rot
    return new_rot.as_euler("xyz", degrees=degrees)

def add_poses(delta, source, degrees=False):
    lin_sum = np.array(delta[:3]) + np.array(source[:3])
    rot_sum = add_angles(delta[3:6], source[3:6], degrees=degrees)
    result = np.concatenate([lin_sum, rot_sum])
    return result

### MISC ###
def change_pose_frame(pose, frame, degrees=False):
    R_frame = euler_to_rmat(frame[3:6], degrees=degrees)
    R_pose = euler_to_rmat(pose[3:6], degrees=degrees)
    t_frame, t_pose = frame[:3], pose[:3]
    euler_new = rmat_to_euler(R_frame @ R_pose, degrees=degrees)
    t_new = R_frame @ t_pose + t_frame
    result = np.concatenate([t_new, euler_new])
    return result
