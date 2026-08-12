# integration_test.py is a standalone script, not a pytest module: it launches
# ow_sim_mcu and a live ROS 2 node, and needs a --sim-binary path. CI runs it
# explicitly as its own step. Without this, pytest matches it as *_test.py and
# reports five errors for functions whose Harness argument it cannot supply.
collect_ignore = ["integration_test.py"]
