franka_erasing_controllers
==========================

This package contains a few controllers that can be seen as example of how to write controllers in ROS 2. Currently,
a controller only has access to measured joint positions and joint velocities. Based on this information the controller
can send torque commands. It is currently not possible to use other interfaces like the joint position interface.

Example Controllers
-------------------

This repo comes with a few controllers located in the ``franka_erasing_controllers`` package.

The following launch files are executed with the gripper by default. If you
do not have the gripper attached you can disable the gripper in the launch file with ``load_gripper:=false``.

Move-to-start
^^^^^^^^^^^^^

This controller moves the robot to its home configuration.

.. code-block:: shell

    ros2 launch franka_bringup example.launch.py controller_name:=move_to_start_example_controller

Joint Impedance Erasing Controller Teach
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Group 3 Implementation for Impendence Control recording.

.. code-block:: shell

    ros2 launch franka_bringup example.launch.py controller_name:=impl_group3_erasing_teach arm_id:=<arm_id> robot_ip:=<fci-ip>

Joint Impedance Erasing Controller Exec
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Group 3 Implementation for Impendence Control executing.

.. code-block:: shell

    ros2 launch franka_bringup example.launch.py controller_name:=impl_group3_erasing_exec arm_id:=<arm_id> robot_ip:=<fci-ip>

Writing Custom Controllers
---------------------------

.. important::
    Franka robot state is published through :doc:`franka_robot_state_broadcaster <../../franka_robot_state_broadcaster/doc/index>`
    package to the topic named  `/franka_robot_state_broadcaster/robot_state`

.. important::
    Both Franka robot state and Franka robot model are advised to use through :doc:`franka_semantic_components <../../franka_semantic_components/doc/index>` class.
    They are stored in the state_interface as double pointers and casted back to their original objects inside the franka_semantic_component class.

    Example of using franka_model can be found in the franka_erasing_controllers package:
    `model_example_controller <https://github.com/frankarobotics/franka_ros2/blob/jazzy/franka_example_controllers/src/model_example_controller.cpp>`_.
