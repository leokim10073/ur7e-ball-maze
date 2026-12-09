from maze_control.common.launch import controller_launch


def generate_launch_description():
    return controller_launch('lqr')
