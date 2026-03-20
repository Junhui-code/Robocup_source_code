#include <ros/ros.h>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/behavior_tree.h>
#include <behaviortree_cpp_v3/loggers/bt_cout_logger.h>
#include <aricc_vision_msgs/ObjectArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>
#include <mutex>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/move_group_interface/move_group_interface.h>

using namespace BT;

// Mutex for synchronizing access to the detected_objects vector
std::mutex detected_objects_mutex;
std::vector<geometry_msgs::PoseStamped> detected_objects;
int tray = 0;

class Tasks : public BT::SyncActionNode
{
public:
    Tasks(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config)
    {}

    static BT::PortsList providedPorts()
    {
        return {BT::OutputPort<std::vector<std::string>>("tasks")};
    }

    // Execute the behavior tree node logic
    virtual BT::NodeStatus tick() override
    {
        // Create a vector of three strings
        std::vector<std::string> tasks = {"S40_40_B", "S40_40_G", "F20_20_B"};

        // Set the output port with the vector of strings
        setOutput<std::vector<std::string>>("tasks", tasks);

        // Print a message (optional)
        std::cout << "Tasks sent: S40_40_B, S40_40_G, F20_20_B" << std::endl;

        return BT::NodeStatus::SUCCESS;
    }
};

// Callback function for the object detection subscriber
void ObjectDetectionCallback(const aricc_vision_msgs::ObjectArray::ConstPtr& msg)
{
    std::lock_guard<std::mutex> lock(detected_objects_mutex);

    int cnt = 0;
    for (auto& obj : msg->objects)
    {
        geometry_msgs::TransformStamped transformStamped;
        static tf2_ros::TransformBroadcaster tf_broadcaster;

        std::cout << "[" << ++cnt << "] Detect object: '" << obj.name << "'." << std::endl;

        geometry_msgs::PoseStamped pose;
        pose.header.frame_id = obj.name;
        pose.pose.position = obj.position;

        // Fix: Assign Quaternion components individually
        pose.pose.orientation.x = obj.orientation.x;
        pose.pose.orientation.y = obj.orientation.y;
        pose.pose.orientation.z = obj.orientation.z;

        transformStamped.header.stamp = ros::Time::now();
        transformStamped.header.frame_id = "camera_color_optical_frame"; // Parent frame
        transformStamped.child_frame_id = pose.header.frame_id; // Child frame

        transformStamped.transform.translation.x = -pose.pose.position.y; // Object position x
        transformStamped.transform.translation.y = -pose.pose.position.x; // Object position y
        transformStamped.transform.translation.z = pose.pose.position.z;

        tf2::Quaternion q;
        q.setRPY(1.57, -1.57, -pose.pose.orientation.z);
        transformStamped.transform.rotation.x = q.x(); // Rotation
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();

        detected_objects.push_back(pose);
        tf_broadcaster.sendTransform(transformStamped);
    }
}

// ObjectDetection class definition
class ObjectDetection : public BT::SyncActionNode
{
public:
    ObjectDetection(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config), node_(""), listener_(buffer_)
    {
        // Subscriber for object detection
        sub_ = node_.subscribe("/re_dl_detection/YOLOv8RotateObjectDetection/dl_output", 1000, ObjectDetectionCallback);
    }

    // Define the input ports for the behavior tree node
    static BT::PortsList providedPorts()
    {
        return {
            BT::InputPort<std::vector<std::string>>("object"),
            BT::OutputPort<geometry_msgs::Pose>("object_pose")
        };
    }

    // Execute the behavior tree node logic
    virtual BT::NodeStatus tick() override
{
    std::vector<std::string> object_names;
    ros::Duration(1).sleep();

    // Check if the required input "object" is missing
    if (!getInput<std::vector<std::string>>("object", object_names))
    {
        throw BT::RuntimeError("missing required input [object]");
    }

    // Clear the vector of detected_objects
    {
        std::lock_guard<std::mutex> lock(detected_objects_mutex);
        detected_objects.clear();
    }

    // Process the incoming messages
    ros::spinOnce();

    // Filter the detected_objects based on the specified tasks
    auto predicate = [&object_names](const geometry_msgs::PoseStamped& detected_pose) {
        return std::find(object_names.begin(), object_names.end(), detected_pose.header.frame_id) != object_names.end();
    };

    // Apply the predicate to filter the detected_objects
    std::vector<geometry_msgs::PoseStamped> filtered_objects;
    {
        std::lock_guard<std::mutex> lock(detected_objects_mutex);
        std::copy_if(detected_objects.begin(), detected_objects.end(), std::back_inserter(filtered_objects), predicate);
    }

    // Check if there are more than 2 filtered objects
    if (filtered_objects.size() > 2)
    {
        // Perform the transform lookup for the first filtered object
        try {
            ROS_INFO("Nword");
            ROS_INFO_STREAM(filtered_objects[0].header.frame_id);
            buffer_.canTransform("base_link1", filtered_objects[0].header.frame_id, ros::Time(0), ros::Duration(1.0));

            // Now perform the transform lookup
            transformStamped1 = buffer_.lookupTransform("base_link1", filtered_objects[0].header.frame_id, ros::Time(0));
        } catch (tf2::TransformException &ex) {
            ROS_ERROR("Failed to lookup transform: %s", ex.what());
            return BT::NodeStatus::FAILURE;
        }

        // Extract and print the transform information
        move_target.position.x = transformStamped1.transform.translation.x;
        move_target.position.y = transformStamped1.transform.translation.y;
        move_target.position.z = transformStamped1.transform.translation.z;
        move_target.orientation.x = transformStamped1.transform.rotation.x;
        move_target.orientation.y = transformStamped1.transform.rotation.y;
        move_target.orientation.z = transformStamped1.transform.rotation.z;
        move_target.orientation.w = transformStamped1.transform.rotation.w;

        ROS_INFO_STREAM("Transform from base_link1 to " << filtered_objects[0].header.frame_id << " received:");
        ROS_INFO_STREAM(move_target);

        // Set the output pose to the behavior tree
        setOutput<geometry_msgs::Pose>("object_pose", move_target);

        // Remove the picked object from the vector
        {
            std::lock_guard<std::mutex> lock(detected_objects_mutex);
            detected_objects.erase(std::remove_if(detected_objects.begin(), detected_objects.end(),
                                                  [&object_names](const geometry_msgs::PoseStamped& pose) {
                                                      return std::find(object_names.begin(), object_names.end(), pose.header.frame_id) != object_names.end();
                                                  }), detected_objects.end());
        }

        return BT::NodeStatus::SUCCESS;
    }

    return BT::NodeStatus::FAILURE;
}


private:
    ros::NodeHandle node_;
    ros::Subscriber sub_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    geometry_msgs::Pose move_target;
    geometry_msgs::TransformStamped transformStamped1;
};

class PickObject : public BT::SyncActionNode
{
public:
    PickObject(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config), move_group("gluon_arm")
    {}

    // Define the input ports for the behavior tree node
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<geometry_msgs::Pose>("PickObject")};
    }

    // Execute the behavior tree node logic
    virtual BT::NodeStatus tick() override
    {
        if (!getInput<geometry_msgs::Pose>("PickObject", Pick_Object_))
        {
            throw BT::RuntimeError("missing required input [PickObject]");
        }

        ros::AsyncSpinner spinner(1);
        spinner.start();
        ROS_INFO_STREAM(Pick_Object_);
        Pick_Object_.position.z = 0.15;
        move_group.setPlanningTime(10);
        move_group.setPoseReferenceFrame("base_link1");
        move_group.setPoseTarget(Pick_Object_);

        // Attempt to move the robot
        moveit::planning_interface::MoveItErrorCode result = move_group.move();

        spinner.stop();

        // Check the result of the move operation
        if (result == moveit::planning_interface::MoveItErrorCode::SUCCESS)
        {
            ROS_INFO("Robot moved successfully!");
            tray += 1;  // Increment tray
            move_group.setNamedTarget("new_look_table_pose");
                    spinner.start();
            move_group.move();
                    spinner.stop();

            return BT::NodeStatus::SUCCESS;
        }
        else
        {
            ROS_ERROR("Failed to move the robot. MoveItErrorCode: %d", result.val);
            return BT::NodeStatus::FAILURE;
        }
    }

private:
    moveit::planning_interface::MoveGroupInterface move_group;
    geometry_msgs::Pose Pick_Object_;
};

class UpdateTray : public BT::SyncActionNode
{
public:
    UpdateTray(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config)
    {}

      static BT::PortsList providedPorts()
    {
        return {BT::InputPort<int>("Tray1"),
               BT::InputPort<int>("Tray2"),
               BT::InputPort<int>("Tray3")};
    }

    // Execute the behavior tree node logic
    virtual BT::NodeStatus tick() override
    {
        if (tray == 1)
        {
            ROS_INFO("Placing on tray 1");
            setOutput<int>("Tray1" , tray);

            return BT::NodeStatus::SUCCESS;
        }
        else if (tray == 2)
        {
            ROS_INFO("Placing on tray 2");
            setOutput<int>("Tray2" , tray);
            return BT::NodeStatus::SUCCESS;
        }
        else if (tray == 3)
        {
            ROS_INFO("Placing on tray 3");
            setOutput<int>("Tray3" , tray);
            return BT::NodeStatus::SUCCESS;
        }

        return BT::NodeStatus::FAILURE; // Add a default case if necessary
    }
};

class PlaceObject : public BT::SyncActionNode
{
public:
    PlaceObject(const std::string& name, const BT::NodeConfiguration& config)
        : BT::SyncActionNode(name, config)
    {}

      static BT::PortsList providedPorts()
    {
        return {BT::OutputPort<int>("Place1"),
                BT::OutputPort<int>("Place2"),
                BT::OutputPort<int>("Place3")};
    }

    // Execute the behavior tree node logic
    virtual BT::NodeStatus tick() override
    {
        if (tray == 1)
        {
            ROS_INFO("Looking for 1 empty space");
            setOutput<int>("Place1" , tray);
            return BT::NodeStatus::SUCCESS;
        }
        else if (tray == 2)
        {
            ROS_INFO("Looking for 2 empty space");
            setOutput<int>("Place2" , tray);
            return BT::NodeStatus::SUCCESS;
        }
        else if (tray == 3)
        {
            ROS_INFO("Looking for 3 empty space");
            setOutput<int>("Place3" , tray);
            return BT::NodeStatus::SUCCESS;
        }
        
        return BT::NodeStatus::FAILURE; // Add a default case if necessary
    }
};

class GripperInterface
{
public:
  GripperInterface(): _open(true) {}
    
  NodeStatus open() 
  {
    _open = true;
    std::cout << "GripperInterface::open" << std::endl;
    return NodeStatus::SUCCESS;
  }

  NodeStatus close() 
  {
    std::cout << "GripperInterface::close" << std::endl;
    _open = false;
    return NodeStatus::SUCCESS;
  }

private:
  bool _open; // shared information
};



int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_bt");
    ros::NodeHandle nh;

    BehaviorTreeFactory factory;
    factory.registerNodeType<ObjectDetection>("ObjectDetection");
    factory.registerNodeType<PickObject>("PickObject");
    factory.registerNodeType<Tasks>("Tasks");
    factory.registerNodeType<UpdateTray>("UpdateTray");
    factory.registerNodeType<PlaceObject>("PlaceObject");
    GripperInterface gripper;
    factory.registerSimpleAction("OpenGripper", [&](TreeNode&){ return gripper.open(); } );
    factory.registerSimpleAction("CloseGripper", [&](TreeNode&){ return gripper.close(); } );


    auto tree = factory.createTreeFromFile("/home/splackie/catkin_ws_qt/src/test_node/cfg/bt_tree.xml");

    StdCoutLogger logger_cout(tree);

    NodeStatus status = NodeStatus::RUNNING;

    while (ros::ok() && status == NodeStatus::RUNNING)
    {
        status = tree.rootNode()->executeTick();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return 0;
}
