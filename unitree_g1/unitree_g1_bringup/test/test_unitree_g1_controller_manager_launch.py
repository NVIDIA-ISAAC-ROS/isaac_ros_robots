#!/usr/bin/env python3

# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for Unitree G1 launch-file LEAPP config path logic."""

import ast
import copy
import math
from pathlib import Path
from typing import Any

import pytest
import yaml


BRINGUP_ROOT = Path(__file__).parents[1]


def _load_launch_function(launch_file_name, function_name):
    launch_file = BRINGUP_ROOT / "launch" / launch_file_name
    tree = ast.parse(launch_file.read_text())
    function_def = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == function_name
    )
    module = ast.Module(body=[function_def], type_ignores=[])
    ast.fix_missing_locations(module)
    namespace = {
        "copy": copy,
        "Any": Any,
        "Path": Path,
        "get_package_share_directory": lambda package_name: f"/opt/ros/{package_name}",
    }
    exec(compile(module, str(launch_file), "exec"), namespace)
    return namespace[function_name]


def _contains_string(node, value):
    return any(
        isinstance(child, ast.Constant) and child.value == value
        for child in ast.walk(node)
    )


def _dict_keys(node):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
        if node.func.attr == "items":
            node = node.func.value
    if not isinstance(node, ast.Dict):
        return set()
    return {
        key.value
        for key in node.keys
        if isinstance(key, ast.Constant) and isinstance(key.value, str)
    }


def _dict_string_value(node, key_name):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
        if node.func.attr == "items":
            node = node.func.value
    if not isinstance(node, ast.Dict):
        return None
    for key, value in zip(node.keys, node.values):
        if isinstance(key, ast.Constant) and key.value == key_name:
            return value.value if isinstance(value, ast.Constant) else None
    return None


def _declared_launch_arguments(tree):
    names = set()
    for call in [node for node in ast.walk(tree) if isinstance(node, ast.Call)]:
        if getattr(call.func, "id", "") != "DeclareLaunchArgument":
            continue
        if not call.args:
            continue
        name = call.args[0]
        if isinstance(name, ast.Constant) and isinstance(name.value, str):
            names.add(name.value)
    return names


def _launch_argument_default(tree, argument_name):
    for call in [node for node in ast.walk(tree) if isinstance(node, ast.Call)]:
        if getattr(call.func, "id", "") != "DeclareLaunchArgument":
            continue
        if not call.args:
            continue
        name = call.args[0]
        if not isinstance(name, ast.Constant) or name.value != argument_name:
            continue
        return next(
            (
                keyword.value.value
                for keyword in call.keywords
                if keyword.arg == "default_value"
                and isinstance(keyword.value, ast.Constant)
            ),
            None,
        )
    return None


def test_inference_graph_forwards_inference_controller_config_path_to_controller_manager():
    launch_file = BRINGUP_ROOT / "launch" / "unitree_g1_inference_graph.launch.py"
    tree = ast.parse(launch_file.read_text())

    for call in [node for node in ast.walk(tree) if isinstance(node, ast.Call)]:
        if not getattr(call.func, "id", "") == "IncludeLaunchDescription":
            continue
        if not _contains_string(call, "unitree_g1_controller_manager.launch.py"):
            continue
        launch_arguments = next(
            keyword.value
            for keyword in call.keywords
            if keyword.arg == "launch_arguments"
        )

        assert "inference_controller_config_path" in _dict_keys(launch_arguments)
        return

    raise AssertionError("unitree_g1_controller_manager.launch.py include not found")


def test_inference_graph_declares_and_forwards_triton_cpu_models():
    launch_file = BRINGUP_ROOT / "launch" / "unitree_g1_inference_graph.launch.py"
    tree = ast.parse(launch_file.read_text())

    assert "triton_cpu_models" in _declared_launch_arguments(tree)

    for call in [node for node in ast.walk(tree) if isinstance(node, ast.Call)]:
        if not getattr(call.func, "id", "") == "IncludeLaunchDescription":
            continue
        if not _contains_string(call, "inference_graph.launch.py"):
            continue
        launch_arguments = next(
            keyword.value
            for keyword in call.keywords
            if keyword.arg == "launch_arguments"
        )

        assert "triton_cpu_models" in _dict_keys(launch_arguments)
        return

    raise AssertionError("inference_graph.launch.py include not found")


def test_controller_manager_exposes_configurable_spawner_timeout():
    launch_file = BRINGUP_ROOT / "launch" / "unitree_g1_controller_manager.launch.py"
    tree = ast.parse(launch_file.read_text())

    assert "controller_spawner_timeout" in _declared_launch_arguments(tree)
    assert _launch_argument_default(tree, "controller_spawner_timeout") == "60"


def test_spawner_parameter_files_exclude_hardware_pid_yaml():
    spawner_parameter_files = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_spawner_parameter_files",
    )
    controller_params = [
        {"robot_description": "<robot/>"},
        {"use_sim_time": True},
        "/tmp/controller_manager.yaml",
        "/tmp/mujoco_pid.yaml",
        "/tmp/runtime_params.yaml",
    ]

    assert spawner_parameter_files(
        controller_params,
        hardware_parameter_files=("/tmp/mujoco_pid.yaml",),
    ) == [
        "/tmp/controller_manager.yaml",
        "/tmp/runtime_params.yaml",
    ]


def test_spawner_parameter_files_keep_controller_yaml_when_pid_absent():
    spawner_parameter_files = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_spawner_parameter_files",
    )
    controller_params = [
        {"robot_description": "<robot/>"},
        {"use_sim_time": False},
        "/tmp/controller_manager.yaml",
        "/tmp/runtime_params.yaml",
    ]

    assert spawner_parameter_files(controller_params) == [
        "/tmp/controller_manager.yaml",
        "/tmp/runtime_params.yaml",
    ]


def test_spawner_loads_controller_parameter_files_via_param_file():
    launch_file = BRINGUP_ROOT / "launch" / "unitree_g1_controller_manager.launch.py"
    tree = ast.parse(launch_file.read_text())
    spawn = next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name == "spawn_controllers_sequentially"
    )

    assert _contains_string(spawn, "--param-file")
    assert _contains_string(spawn, "_controller_parameter_files")


def test_controller_loading_places_inference_last():
    order_controllers = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_inference_controller_last",
    )

    assert order_controllers(
        [
            "safety_controller_lower_body",
            "inference_controller",
            "upper_body_forward_joint_command_controller",
            "freeze_controller",
        ]
    ) == [
        "safety_controller_lower_body",
        "upper_body_forward_joint_command_controller",
        "freeze_controller",
        "inference_controller",
    ]


def test_topic_input_sources_match_source_to_topic_keys():
    topic_input_sources = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_topic_input_sources",
    )

    assert topic_input_sources(
        {
            "source_to_topic": {
                "command/body/velocity": "/cmd_vel",
                "state/camera/image": "/camera/image",
            }
        }
    ) == ["command/body/velocity", "state/camera/image"]


def test_gr00t_observation_replay_allows_slow_controller_configuration():
    launch_file = (
        BRINGUP_ROOT.parents[2]
        / "isaac_ros_physical_ai"
        / "unitree_g1_gr00t_tests"
        / "test"
        / "test_dataset_observation_replay_pipeline.launch.py"
    )
    tree = ast.parse(launch_file.read_text())

    for call in [node for node in ast.walk(tree) if isinstance(node, ast.Call)]:
        if not getattr(call.func, "id", "") == "IncludeLaunchDescription":
            continue
        if not _contains_string(call, "unitree_g1_controller_manager.launch.py"):
            continue
        launch_arguments = next(
            keyword.value
            for keyword in call.keywords
            if keyword.arg == "launch_arguments"
        )
        assert _dict_string_value(launch_arguments, "controller_spawner_timeout") == "300"
        return

    raise AssertionError("unitree_g1_controller_manager.launch.py include not found")


def test_inference_controller_config_path_override_takes_precedence_over_agile_config(
    tmp_path
):
    resolve_path = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_resolve_inference_controller_config_path",
    )
    override_path = tmp_path / "custom_policy.yaml"
    group_config = {
        "data_package": "policy_pkg",
        "config": "policy.yaml",
        "agile_data_package": "agile_pkg",
        "agile_config": "agile.yaml",
    }

    assert resolve_path(
        group_config, str(override_path)
    ) == str(override_path.resolve())


def test_inference_controller_config_path_uses_agile_config_default_when_override_empty():
    resolve_path = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_resolve_inference_controller_config_path",
    )
    group_config = {
        "data_package": "policy_pkg",
        "config": "policy.yaml",
        "agile_data_package": "agile_pkg",
        "agile_config": "agile.yaml",
    }

    assert resolve_path(
        group_config, ""
    ) == "/opt/ros/agile_pkg/data/agile.yaml"


def test_inference_graph_config_path_override_takes_precedence_over_group_config(tmp_path):
    resolve_path = _load_launch_function(
        "unitree_g1_inference_graph.launch.py",
        "_resolve_inference_graph_config_path",
    )
    override_path = tmp_path / "graph_policy.yaml"
    group_config = {
        "data_package": "policy_pkg",
        "config": "policy.yaml",
    }

    assert resolve_path(
        group_config, str(override_path)
    ) == str(override_path.resolve())


def test_inference_graph_config_path_uses_group_config_when_override_empty():
    resolve_path = _load_launch_function(
        "unitree_g1_inference_graph.launch.py",
        "_resolve_inference_graph_config_path",
    )
    group_config = {
        "data_package": "policy_pkg",
        "config": "policy.yaml",
        "agile_data_package": "agile_pkg",
        "agile_config": "agile.yaml",
    }

    assert resolve_path(
        group_config, ""
    ) == "/opt/ros/policy_pkg/data/policy.yaml"


def test_inference_params_apply_group_overrides():
    inference_ros_params = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_inference_ros_params",
    )
    inference_ros_params.__globals__["_topic_input_sources"] = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_topic_input_sources",
    )

    params = inference_ros_params(
        {"inference_controller_parameters": {"use_cpu": True}}, "/policy.yaml", "safety"
    )

    assert params["use_cpu"] is True
    assert params["config_path"] == "/policy.yaml"
    assert params["command_prefix"] == "safety"
    assert "use_cpu" not in inference_ros_params({}, "/policy.yaml", None)
    with pytest.raises(ValueError, match="config_path"):
        inference_ros_params(
            {"inference_controller_parameters": {"config_path": "/other.yaml"}},
            "/policy.yaml",
            None,
        )


def test_safety_params_apply_group_overrides():
    safety_ros_params = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_safety_ros_params",
    )
    overrides = {
        "safety_controller": {
            "gravity_compensation_mode": "blend",
            "interpolate_max_velocity": {".*(shoulder|elbow|wrist|hand).*": 0.0},
            "out_of_domain_detection": {"switch_timeout": 5.0},
        },
    }

    group_config = {"blend_strategy": "interpolate", "safety_controller_parameters": overrides}
    params = safety_ros_params(group_config, 0.0, ["inference_controller"], "safety_controller")
    other_params = safety_ros_params(group_config, 1.0, [], "safety_controller")
    upper_params = safety_ros_params(group_config, 0.0, [], "safety_controller_upper_body")

    assert params["blend_ratio"] == 0.0
    assert params["blend_strategy"] == "interpolate"
    assert params["gravity_compensation_mode"] == "blend"
    assert (
        params["interpolate_max_velocity"]
        == overrides["safety_controller"]["interpolate_max_velocity"]
    )
    assert params["out_of_domain_detection"] == {
        "deactivate_controllers": ["inference_controller"],
        "switch_timeout": 5.0,
    }
    assert upper_params == {"blend_ratio": 0.0, "blend_strategy": "interpolate"}
    # Shared objects would be dumped as YAML aliases, which rcl rejects.
    assert params["interpolate_max_velocity"] is not other_params["interpolate_max_velocity"]
    assert safety_ros_params({}, 1.0, []) == {"blend_ratio": 1.0}


def test_apple_start_pose_matches_upper_body_joints():
    groups = yaml.safe_load((BRINGUP_ROOT / "config" / "controller_groups.yaml").read_text())
    controllers = yaml.safe_load((BRINGUP_ROOT / "config" / "controller_manager.yaml").read_text())
    pose = groups["gr00t_n17_apple_to_plate"]["safety_controller_parameters"][
        "safety_controller_upper_body"
    ]["default_position"]
    upper_joints = controllers["safety_controller_upper_body"]["ros__parameters"]["joints"]
    assert set(pose) == set(upper_joints)
    assert all(isinstance(value, float) and math.isfinite(value) for value in pose.values())


def test_merge_controller_params_replaces_maps_and_preserves_ood():
    merge_params = _load_launch_function(
        "unitree_g1_controller_manager.launch.py",
        "_merge_controller_params",
    )
    base = {
        "safety_controller_upper_body": {
            "ros__parameters": {
                "default_position": {
                    ".*": 0.0,
                    "left_elbow_joint": -0.349,
                },
                "interpolate_max_velocity": {".*": 0.75},
                "out_of_domain_detection": {
                    "emergency_controller": "freeze_controller",
                    "switch_timeout": 2.0,
                },
            }
        }
    }
    runtime = {
        "safety_controller_upper_body": {
            "ros__parameters": {
                "default_position": {"waist_yaw_joint": -0.12},
                "interpolate_max_velocity": {},
                "out_of_domain_detection": {
                    "deactivate_controllers": ["inference_controller"],
                },
            }
        }
    }

    merged = merge_params(base, runtime)
    upper = merged["safety_controller_upper_body"]["ros__parameters"]
    assert upper["default_position"] == {"waist_yaw_joint": -0.12}
    assert "interpolate_max_velocity" not in upper
    assert upper["out_of_domain_detection"] == {
        "emergency_controller": "freeze_controller",
        "switch_timeout": 2.0,
        "deactivate_controllers": ["inference_controller"],
    }


def test_reference_motion_tracking_routes_all_trajectory_kinds_to_the_player():
    groups = yaml.safe_load((BRINGUP_ROOT / "config" / "controller_groups.yaml").read_text())
    group = groups["reference_motion_tracking"]
    trajectory_kinds = {
        "command/joint/position",
        "command/joint/velocity",
        "command/body/position",
        "command/body/rotation",
        "command/body/linear_velocity",
        "command/body/angular_velocity",
    }

    assert group["source_to_topic"] == {
        kind: "/reference_motion_node/trajectory" for kind in trajectory_kinds
    }
    assert group["source_message_type"] == {
        kind: "isaac_ros_deploy_interfaces/msg/ReferenceMotionTrajectory"
        for kind in trajectory_kinds
    }
