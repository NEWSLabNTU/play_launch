# Run in the default mode after a collect-mode run in the same interpreter:
# nothing collect mode did to ament_index_python may still be in place.
import sys

from launch import LaunchDescription


def generate_launch_description():
    top = sys.modules.get('ament_index_python')
    pk = sys.modules.get('ament_index_python.packages')
    if top is not None and getattr(top, '__play_launch_stand_in__', False):
        raise RuntimeError('the collect-mode ament_index_python stand-in is still installed')
    if pk is not None and getattr(pk, '__play_launch_originals__', None):
        raise RuntimeError('the collect-mode ament_index_python wrappers are still installed')
    return LaunchDescription([])
