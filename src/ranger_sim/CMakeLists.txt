cmake_minimum_required(VERSION 3.8)
project(ranger_sim)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Simulator-agnostic grasp API (/grasp/set), served by grasp_manager.py
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetGrasp.srv"
)
ament_export_dependencies(rosidl_default_runtime)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install Python node scripts as executables
install(PROGRAMS
  scripts/base_handover_gate.py
  scripts/base_joint_state_publisher.py
  scripts/pick_place_demo.py
  scripts/grasp_manager.py
  scripts/handover_baseline.py
  scripts/handover_recorder.py
  scripts/handover_safety.py
  scripts/handover_withdrawal.py
  scripts/mimic_joint_state_relay.py
  scripts/person_proxy.py
  scripts/ranger_motion_adapter.py
  scripts/record_demo_video.py
  scripts/wbmpc_pick_place_demo.py
  scripts/wbmpc_reach_demo.py
  scripts/whole_body_mpc.py
  DESTINATION lib/${PROJECT_NAME}
)
# Loaded by path by the nodes next to them (no rclpy); not nodes.
# whole_body_mpc_core.py: casadi + numpy, for whole_body_mpc.py.
# handover_core.py: geometry and rules of the handover baseline; handover_config.py:
# its shared parameters (loaded by handover_core.py); handover_rules_v2.py: rule version 2;
# handover_scan.py: handover_safety's scan check; handover_person.py and
# handover_metrics.py: the pure classes of person_proxy and handover_recorder (Stage 1);
# handover_episode.py: the kinematic simulator; handover_rules_v3.py: rule versions 3, 4;
# handover_policy.py: the learned policy's NumPy side (handover_baseline loads it);
# handover_env.py: its Gymnasium environment, distribution and reward.
# Stage 4: handover_commitment.py: the commitment contract; handover_contract_episode.py:
# the kinematic episode under it (handover_withdrawal.py loads both); handover_turn_sets.py:
# the fixed sets with the exogenous turn; handover_withdrawal_log.py: the recorder's log.
install(FILES
  scripts/handover_commitment.py
  scripts/handover_config.py
  scripts/handover_contract_episode.py
  scripts/handover_core.py
  scripts/handover_env.py
  scripts/handover_episode.py
  scripts/handover_metrics.py
  scripts/handover_person.py
  scripts/handover_policy.py
  scripts/handover_rules_v2.py
  scripts/handover_rules_v3.py
  scripts/handover_scan.py
  scripts/handover_turn_sets.py
  scripts/handover_withdrawal_log.py
  scripts/whole_body_mpc_core.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install config files
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install URDF/xacro files
install(DIRECTORY urdf/
  DESTINATION share/${PROJECT_NAME}/urdf
)

# Install world files
install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)

# Install models
install(DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
)

# Install test files
if(BUILD_TESTING)
  # No source file carries a per-file copyright header (the package license
  # is declared in package.xml), so skip ament_copyright as the
  # `ros2 pkg create` template does.
  set(ament_cmake_copyright_FOUND TRUE)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Tests publish on /grasp/* and spawn a simulator: keep their traffic off
  # any real robot or running sim (local-only DDS, own domain and gz
  # partition).
  set(RANGER_SIM_TEST_ENV
    ROS_LOCALHOST_ONLY=1
    ROS_DOMAIN_ID=99
    IGN_PARTITION=ranger_sim_test
    GZ_PARTITION=ranger_sim_test
  )

  # Pure-logic unit tests (no simulator).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_grasp_manager test/test_grasp_manager.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_mimic_joint_state_relay test/test_mimic_joint_state_relay.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_ranger_motion_adapter test/test_ranger_motion_adapter.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_record_demo_video test/test_record_demo_video.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_video_rig_launch test/test_video_rig_launch.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_pick_place_geometry test/test_pick_place_geometry.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_pick_place_demo test/test_pick_place_demo.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_pick_place_scenes test/test_pick_place_scenes.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_generate_small_house_world test/test_generate_small_house_world.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_fetch_sim_assets test/test_fetch_sim_assets.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Whole-body MPC handover (docs/sim_whole_body_mpc.md).
  ament_add_pytest_test(test_base_handover_gate test/test_base_handover_gate.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_wbmpc_launch test/test_wbmpc_launch.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Skipped without casadi (pip3 install --user casadi).
  ament_add_pytest_test(test_whole_body_mpc_core test/test_whole_body_mpc_core.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_whole_body_mpc test/test_whole_body_mpc.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_wbmpc_reach_demo test/test_wbmpc_reach_demo.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Whole-body MPC pick in the pick-and-place demo (docs/sim_wbmpc_pick.md).
  ament_add_pytest_test(test_wbmpc_pick_place_demo test/test_wbmpc_pick_place_demo.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Handover baseline, Stage 0 (docs/sim_handover_baseline.md).
  ament_add_pytest_test(test_handover_core test/test_handover_core.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_person_proxy test/test_person_proxy.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_safety test/test_handover_safety.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_baseline test/test_handover_baseline.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_recorder test/test_handover_recorder.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_launch test/test_handover_launch.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_run_handover_batch test/test_run_handover_batch.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_judge_handover_g0 test/test_judge_handover_g0.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Stage 0.5: rule version 2, the scan check, the analysis of the results.
  ament_add_pytest_test(test_handover_rules_v2 test/test_handover_rules_v2.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_scan test/test_handover_scan.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_analyze_handover_results test/test_analyze_handover_results.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Stage 1: the kinematic simulator, its batch, its fit and its fidelity gate
  # (docs/sim_handover_policy.md); the gate plays 204 episodes (~30 s on 4 processes).
  ament_add_pytest_test(test_handover_episode test/test_handover_episode.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_run_handover_sim_batch test/test_run_handover_sim_batch.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_fit_handover_sim test/test_fit_handover_sim.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_episode_fidelity test/test_handover_episode_fidelity.py
    TIMEOUT 600 ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_rules_v3 test/test_handover_rules_v3.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_policy test/test_handover_policy.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_stage2_tables test/test_handover_stage2_tables.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_stage2_bags test/test_handover_stage2_bags.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_stage2b_tables test/test_handover_stage2b_tables.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Stage 4: the commitment contract, its kinematic episode, the turn sets, the
  # withdrawal's driver in Gazebo and the recorder's log of it.
  ament_add_pytest_test(test_handover_commitment test/test_handover_commitment.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_contract_episode test/test_handover_contract_episode.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_turn_sets test/test_handover_turn_sets.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_withdrawal test/test_handover_withdrawal.py
    ENV ${RANGER_SIM_TEST_ENV})
  ament_add_pytest_test(test_handover_withdrawal_log test/test_handover_withdrawal_log.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Skipped without gymnasium (the training environment, not the ROS Python).
  ament_add_pytest_test(test_handover_env test/test_handover_env.py
    ENV ${RANGER_SIM_TEST_ENV})
  # Skipped without sb3_contrib; in the training environment it trains ~3000 steps.
  ament_add_pytest_test(test_train_handover_policy test/test_train_handover_policy.py
    TIMEOUT 3600 ENV ${RANGER_SIM_TEST_ENV})
  # Reach check of the standoffs against the MPC: skipped without casadi; ~1 min.
  ament_add_pytest_test(test_handover_reach test/test_handover_reach.py
    TIMEOUT 600 ENV ${RANGER_SIM_TEST_ENV})

  # Headless Gazebo bringup. Needs a GPU (gpu_lidar / camera sensors), so it
  # is skipped unless RANGER_SIM_GPU=1 is set in the environment.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_sim_smoke.py TIMEOUT 240 ENV ${RANGER_SIM_TEST_ENV})
  # Whole-body MPC reach in Gazebo (also needs casadi); RANGER_SIM_GPU=1 as above.
  add_launch_test(test/test_wbmpc_sim.py TIMEOUT 400 ENV ${RANGER_SIM_TEST_ENV})
  # Whole-body MPC pick from a wrong standoff (needs the house assets too).
  add_launch_test(test/test_wbmpc_pick_sim.py TIMEOUT 400 ENV ${RANGER_SIM_TEST_ENV})
  # One handover baseline episode in the house (GPU, casadi, house assets).
  add_launch_test(test/test_handover_sim.py TIMEOUT 600 ENV ${RANGER_SIM_TEST_ENV})

  install(DIRECTORY test/
    DESTINATION share/${PROJECT_NAME}/test
  )
endif()

ament_package()
