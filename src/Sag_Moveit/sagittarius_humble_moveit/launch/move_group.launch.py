from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("sgr532", package_name="sagittarius_humble_moveit").planning_pipelines(default_planning_pipeline="chomp", pipelines=["chomp"]).to_moveit_configs()
    return generate_move_group_launch(moveit_config)
