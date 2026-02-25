#include <iostream>
#include <chrono>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <moveit/move_group_interface/move_group_interface.h>

// TODO: Note: Uncomment for the exercise in Part 2:
// #include <sensor_msgs/msg/image.hpp>
// #include <std_msgs/msg/bool.hpp>
// #include <opencv2/core.hpp>
// #include <opencv2/imgcodecs.hpp>
// #include <cv_bridge/cv_bridge.h>

// Global variables:
// Print message color definitions:
#define RED "\033[1;31m"
#define GREEN "\033[1;32m"
#define RESET "\033[0m"

using std::placeholders::_1;

/* 
 *   Part 1: Joint Space Motion Using Moveit
 *   -----------------------------------------------------
 *
 *   For this exercise, we want to program the robot to move to any joint configuration using the Moveit2 MoveGroup interface
 *   and be able to set our desired joint configuration (a set of 7 joint values) by publishing to a topic from the command
 *   line i.e. using:
 *   > ros2 topic pub --once /fr3_motion_generator/joint_goal sensor_msgs/msg/JointState "{'position': [...]}"
 *   The topic must be subscribed to in this node and should use the message type: sensor_msgs/JointState.
 *   This skeleton code already contains the node, a few ROS parameters, and the MoveGroup interfaces and its
 *   initialization and configuration.
 *
 *   The sections in which you need to fill in, adapt or write your code are annotated using the number of each step below,
 *   e.g. 1.2, 1.5, etc.
 *   You need to refer to the following for some steps:
 *   https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html
 *
 *   Follow these steps to gradually build towards the objective:
 *   1.1  In the main function, complete the code to go to a single, hard-coded joint configuration when the node is started.
 *        Use the FR3's "Ready" joint configuration values (see below).
 *        Test this by running and launching the node (before this, you can move the robot to a random starting position using 
 *        the Moveit MotionPlanning RViz plugin).
 *   1.2  Move this code to a private member function of the class, called `go_to_joint_position`, which accepts a
 *        joint_goal variable of type std::vector<double>, so that you could later call this for different values.
 *        Remove / comment out the code in the main function that you used in step 1.
 *   1.3  Add a subscriber that subscribes to a JointState topic. Use the `joint_goal_topic` variable as the topic name
 *        (the default value will be /fr3_motion_generator/joint_goal, but can be changed in the launch file).
 *   1.4  Write a callback function for the subscriber. Print the received messages' data in the function.
 *   1.5  Launch this node and publish a JointState message from the command line to your subscriber's topic.
 *        Check that your printed messages match what you have sent through the command line.
 *   1.6  Add a call to your `go_to_joint_position` function within your subscriber callback, taking the joint values
 *        from every received JointState message as input to the function.
 *   1.7  Build and launch the node. Test it by publishing a few joint configurations that you want the robot to go to.
 *        Note: be careful when sending joint positions to the robot, as it is not aware of its environment and could collide
 *        with obstacles. Stay at a safe distance, always have the emergency stop at hand, and use joint positions that you know
 *        are safe.
 *
 *   Here are joint positions for some sample arm configurations that you can test:
 *     - FR3 "Ready": {0.000, -0.785, 0.000, -2.355, 0.000, 1.567, 0.777}
 *     - Left from "Ready", preserving EE orientation: {0.167, -0.493, 0.449, -2.100, 0.203, 1.646, 1.328}
 *     - Right from "Ready", preserving EE orientation: {-0.117, -0.649, -0.407, -2.216, -0.238, 1.611, 0.353}
 *     - EE pointing up and forward: {0.337, -0.460, -0.258, -1.960, -0.036, 2.571, 0.481}
 *   For more, you could use the Moveit MotionPlanning RViz plugin's Cartesian interface to move the robot to a 
 *   desired configuration and echo the current /joint_states positions to use in your program.
 *
 *
 *   Part 2: Integrating A Camera and Capturing Images
 *   -----------------------------------------------------
 *
 *   For this exercise, you will integrate some camera sensing in the node to enable subscribing to image data and sending
 *   a command to capture and save an image through a topic.
 *   Similar to the last exercise, this command message will be published from the command line.
 *   We will depend on the OpenCV and cv_bridge libraries, which need to be imported and added as package dependencies.
 *
 *   Reminder: the camera node can be launched using the command:
 *   > ros2 launch realsense2_camera rs_launch.py pointcloud.enable:=true
 *
 *   Follow these steps to gradually build towards the objective:
 *   2.1  Modify CMakeLists.txt and package.xml to include the new dependencies and import the libraries at 
 *        the top of this file by uncommenting the respective lines. Make sure that the package builds successfully.
 *        Also included the currently commented out cv::Mat member variable (see below).
 *   2.2  Add a subscriber that subscribes to an Image topic: the Realsense camera's /camera/color/image_raw. 
 *        Introduce a ROS parameter `image_topic` here and in the launch file for this topic name.
 *        Test by printing the height/width field of the messages in this subscriber's callback function and
 *        running this node and the Realsense node to check the terminal messages.
 *   2.3  Extend the callback function to convert the image into OpenCV format and save it in the class variable image_cv.
 *        The code needed to convert the image has been provided.
 *   2.4  Add a subscriber through which we can send a command from the terminal to save the latest image to a PNG file.
 *        The topic for this subscriber can be of the simple type std_msgs/Bool.
 *   2.5  Extend this subscriber's callback function to save the image in image_cv to a location specified by a ROS parameter,
 *   	  named e.g. image_saving_file_path_
 *   2.6  Try moving the robot to a desired position and saving a photo a few times.
 *        Note: you can send a Bool message from the terminal using:
 *        > ros2 topic pub --once $TOPIC_NAME std_msgs/msg/Bool "{'data': 1}"
 *
 *        As an optional extension, you could modify the image saving command topic to enable specifying an image file path 
 *        in every message (by using e.g. a std_msgs/String message instead of Bool)
 *
 */

class FR3MotionGenerator : public rclcpp::Node
{
  public: FR3MotionGenerator() : Node("fr3_motion_generator")
  {
    // Declare ROS parameters
    this->declare_parameter("moveit_planning_group", "fr3_arm");
    this->declare_parameter("joint_goal_topic", "~/joint_goal");
    this->declare_parameter("velocity_factor", 0.5);
    this->declare_parameter("acceleration_factor", 0.5);
    // TODO: Declare all new ROS parameters here for Part 2 here:
    // Hint: Don't forget to add them in the launch file!
    // YOU CODE HERE


    // Get ROS parameter values
    moveit_planning_group_ = this->get_parameter("moveit_planning_group").as_string();
    joint_goal_topic_ = this->get_parameter("joint_goal_topic").as_string();
    // TODO: Get values of all new ROS parameters here for Part 2 here:
    // YOU CODE HERE


    // Initialize subscribers
    RCLCPP_INFO(this->get_logger(), "Subscribing to topic: '%s'", joint_goal_topic_.c_str());
    // Note: setting the callback group for this subscriber is necessary or it may not receive messages as expected:
    auto joint_goal_subscriber_options = rclcpp::SubscriptionOptions();
    joint_goal_subscriber_options.callback_group = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    // Step 1.3: Add a subscriber that subscribes to a JointState topic and uses `joint_goal_topic_` as the topic name
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    // TODO: Create a subscription for the existing joint_goal_subscriber_ object and include an additional argument: 
    //       the joint_goal_subscriber_options variable
    // Hint: Refer to the C++ subscriber tutorial 

    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

    // Step 2.2: Add a subscriber that subscribes to the Realsense camera images
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    // TODO: Create a subscription to a sensor_msgs/Image topic and add the subscriber object to the class
    //       as a private member below
    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


    // Step 2.4: Add a subscriber for the boolean save image command to be published from the terminal
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    // TODO: Create a subscription and add the subscriber object to the class
    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

  }

  public:
    std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface;

    void initialize_moveit_interface()
    {
        this->move_group_interface = std::make_unique<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), this->moveit_planning_group_);
    }

    void configure_moveit_interface()
    {
        // Set MoveIt velocity and acceleration limits:
        double velocity_factor = this->get_parameter("velocity_factor").as_double();
        double acceleration_factor = this->get_parameter("acceleration_factor").as_double();
        RCLCPP_INFO_STREAM(this->get_logger(), "Setting velocity scaling factor: " << velocity_factor);
        RCLCPP_INFO_STREAM(this->get_logger(), "Setting acceleration scaling factor: " << acceleration_factor);
        this->move_group_interface->setMaxVelocityScalingFactor(velocity_factor);
        this->move_group_interface->setMaxAccelerationScalingFactor(acceleration_factor);

        // Print some MoveGroup information:
        RCLCPP_INFO(this->get_logger(), "MoveGroup Name: %s", this->move_group_interface->getName().c_str());
        RCLCPP_INFO(this->get_logger(), "MoveGroup PlanningTime: %.2fs", this->move_group_interface->getPlanningTime());
        RCLCPP_INFO(this->get_logger(), "MoveGroup EndEffectorLink: %s", this->move_group_interface->getEndEffectorLink().c_str());
    }

  private:
    std::string moveit_planning_group_;
    std::string joint_goal_topic_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_goal_subscriber_;

    // TODO: Uncomment for the exercise in Part 2: class variable for image object:
    // cv::Mat current_image_cv_;

    // TODO: Add variables for all new topics and subscribers for Part 2 here:
    // YOU CODE HERE


    // Step 1.2: Move the hard-coded position command code from main() to a function
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
 
    // TODO: Create a member function `go_to_joint_position` to contain the code from step 1
    // Hint: Since this will be a member function of the node class, you should change all instances of `node` within it to `this`
    // Hint: The function should have one argument for the joint goal and does not need to return anything

    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


    // Step 1.4: Write a callback function for the subscriber. Print the received messages' data in the function
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
 
    // TODO: Create your callback function, as referenced in your subscriber definition, which prints received messages' contents
    // Hint: access a JointState message's position values vector using msg.position

    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


    // Step 1.6: Add a call to your `go_to_joint_position` function within your subscriber callback
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    // TODO: Modify the callback function to call `go_to_joint_position` on the received joint values
    // Hint: the JointState messages's position field is a std::vector<double> and can be passed directly as an 
    // argument to your function.
    // Hint: You can optionally add the following lines after the function call, which get and print the EE pose and joint values
    // after the motion:
    //     geometry_msgs::msg::PoseStamped current_pose = this->move_group_interface->getCurrentPose();
    //     RCLCPP_INFO(this->get_logger(), "Current EE pose:");
    //     RCLCPP_INFO(this->get_logger(), "  - Trans.: (%.5f, %.5f, %.5f). Rot.: (%.5f, %.5f, %.5f, %.5f)",
    //  		current_pose.pose.position.x, current_pose.pose.position.y, current_pose.pose.position.z, 
    //  		current_pose.pose.orientation.x, current_pose.pose.orientation.y, current_pose.pose.orientation.z, 
    //  		current_pose.pose.orientation.w);
    //
    //     std::vector<double> current_joint_values = this->move_group_interface->getCurrentJointValues();
    //     RCLCPP_INFO(this->get_logger(), "Current joint values:");
    //     RCLCPP_INFO(this->get_logger(), "  - [%.5f, %.5f, %.5f, %.5f, %.5f, %.5f, %.5f]", 
    //  		current_joint_values[0], current_joint_values[1], current_joint_values[2], 
    //  		current_joint_values[3], current_joint_values[4], current_joint_values[5], 
    //  		current_joint_values[6]);
    //

    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


    // Step 2.2: Add a callback function for the image subscriber here
    // Step 2.3: Extend the callback function to convert the image into OpenCV format and save it in image_cv
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    // TODO: Write your callback function to receive Image messages
    // TODO: For 2.3: Add the following code snippet to convert and save the converted image in class variable image_cv
    //    try
    //    {
    //        current_image_cv_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8)->image;
    //    }
    //    catch ( cv_bridge::Exception& e )
    //    {
    //        RCLCPP_WARN(this->get_logger(), "Could not convert image message to saveable format!");
    //    }

    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<


    // Step 2.4: Add a callback function for the save image command subscriber here
    // Step 2.5: Extend the callback function to save the image as a PNG file
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    // TODO: Write your callback function to receive a Bool message and print a message to indicate its reception
    // TODO: For 2.5: Add the following code snippet to save the image in the location specified by a class variable: image_saving_file_path_
    //    cv::cvtColor(current_image_cv_, current_image_cv_, cv::COLOR_RGB2BGR);
    //    cv::imwrite(image_saving_file_path_, current_image_cv_);

    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

};


int main(int argc, char * argv[])
{
    // Initialize ROS and create node:
    rclcpp::init(argc, argv);
    auto node = std::make_shared<FR3MotionGenerator>();

    // Create MoveIt MoveGroup Interface:
    node->initialize_moveit_interface();

    // Configure MoveIt MoveGroup Interface:
    node->configure_moveit_interface();

    // Step 1.1: Implement going to a single, hard-coded joint configuration:
    // Note: This section can removed / commented out after step 2.
    // >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    // TODO: Instantiate this variable as follows and fill it with your 7 goal joint position values:
    // std::vector<double> joint_goal = {};

    // YOUR CODE HERE


    // Note: you can uncomment the following to print your joint values in the terminal
    // RCLCPP_INFO(node->get_logger(), "Executing joint goal:");
    // RCLCPP_INFO(node->get_logger(), "[%.5f, %.5f, %.5f, %.5f, %.5f, %.5f, %.5f]", 
    // 		joint_goal[0], joint_goal[1], joint_goal[2], joint_goal[3], 
    // 		joint_goal[4], joint_goal[5], joint_goal[6]);
    

    // TODO: Add code to use the move group interface's setJointValueTarget, including a check if joint limits are within bounds.
    // Hint: Refer to https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html#planning-to-a-joint-space-goal
    // Hint: Call functions of the move group interface object like this: node->move_group_interface->function(). (Note that we are using a pointer here.)
    // Hint: You can ignore the moveit::core::RobotStatePtr, etc. in the tutorial.

    // YOUR CODE HERE

    
    // TODO: Add code to create a Plan object, call move group interface's plan function on it and receive a success boolean
    // Hint: Refer again to https://moveit.picknik.ai/main/doc/examples/move_group_interface/move_group_interface_tutorial.html#planning-to-a-joint-space-goal
    // Hint: No need to set velocity scaling factors, etc.; this is already done in the configure_moveit_interface function in our node class
    // Hint: You can ignore the RViz visualization code in the tutorial

    // YOUR CODE HERE

    
    // TODO: To execute the plan simply call the move group interface's move() function, if planning was successful.
    // Hint: This very useful function is mentioned, but not used, in the move group tutorial

    // YOUR CODE HERE


    // <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<

    // Define MoveIt-required thread executor and use to spin up node:
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
