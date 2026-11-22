"""
The arm's URDF, rendered from urdf/camera_arm_v2.urdf.xacro.

Joint types, limits and velocities come from arm_config's arm.yaml; the geometry is in the
xacro.

    from arm_description_v2 import robot_description, load_urdf
    xml = robot_description()                   # installed xacro and arm_config
    xml = robot_description(arm_config_dir=d)   # another arm_config/config directory
    xml = load_urdf(path)                       # a .xacro (rendered) or a plain .urdf (read)
"""

import os

XACRO_NAME = 'camera_arm_v2.urdf.xacro'


def _share_or_source(package, *parts):
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory(package), *parts)
        if os.path.exists(path):
            return path
    except Exception:   # not installed through colcon
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', '..', package, *parts))


def xacro_path():
    """Return the installed urdf/camera_arm_v2.urdf.xacro, else the source tree's."""
    return _share_or_source('arm_description_v2', 'urdf', XACRO_NAME)


def robot_description(arm_config_dir=None, path=None):
    """
    Render the arm's URDF and return it as a string.

    arm_config_dir defaults to the installed arm_config's config directory (else the source
    tree's). path defaults to xacro_path().
    """
    import xacro
    if arm_config_dir is None:
        arm_config_dir = _share_or_source('arm_config', 'config')
    doc = xacro.process_file(path or xacro_path(),
                             mappings={'arm_config_dir': str(arm_config_dir)})
    return doc.toprettyxml(indent='  ')


def load_urdf(path=None):
    """Return URDF text from `path`: rendered if it's a .xacro, read if not; no path: the arm."""
    if not path or str(path).endswith('.xacro'):
        return robot_description(path=path or None)
    with open(path) as f:
        return f.read()
