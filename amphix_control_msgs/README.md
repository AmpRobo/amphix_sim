# amphix_control_msgs

Copy of `msg/` and `srv/` of the package with the same name in [`amphix_robo`](https://github.com/AmpRobo/amphix_robo) (`src/asr_sdm_msgs/amphix_control_msgs`), so that the simulator takes the commands of the robot without that workspace.

- The package name has to stay the same. ROS 2 nodes only understand each other if the message has the same package, name and content.
- When the messages in `amphix_robo` change, copy them again and build both workspaces. Otherwise the simulator misreads the commands or does not get them:

  ```bash
  rm -r amphix_control_msgs/msg amphix_control_msgs/srv
  cp -r <amphix_robo>/src/asr_sdm_msgs/amphix_control_msgs/{msg,srv} amphix_control_msgs/
  ```

  Add new files to `CMakeLists.txt`.
- Keep all messages, also those the simulator does not use. In a terminal with both workspaces sourced, the nodes of `amphix_robo` may load this copy.
