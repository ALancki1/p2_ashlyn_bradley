#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>

int main(int argc, char** argv)
{
    ros::init(argc, argv, "goal_sender");
    ros::NodeHandle nh;

    ros::Publisher goal_pub = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);

    ros::Duration(2.0).sleep();

    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.header.stamp = ros::Time::now();

    // L1
    goal.pose.position.x = 1.5;
    goal.pose.position.y = -3.0;
    goal.pose.orientation.w = 1.0;
    ROS_INFO("Going to L1");
    goal_pub.publish(goal);
    ros::Duration(20.0).sleep();

    // L2
    goal.header.stamp = ros::Time::now();
    goal.pose.position.x = 2.0;
    goal.pose.position.y = 5.5;
    goal.pose.orientation.w = 1.0;
    ROS_INFO("Going to L2");
    goal_pub.publish(goal);
    ros::Duration(20.0).sleep();
    
    // L3
    goal.header.stamp = ros::Time::now();
    goal.pose.position.x = -4.0;
    goal.pose.position.y = 0.5;
    goal.pose.orientation.w = 1.0;
    ROS_INFO("Going to L3");
    goal_pub.publish(goal);
    ros::Duration(20.0).sleep();

    // Return to Start
    goal.header.stamp = ros::Time::now();
    goal.pose.position.x = 0.0;
    goal.pose.position.y = 0.0;
    goal.pose.orientation.w = 1.0;
    ROS_INFO("Returning to L1");
    goal_pub.publish(goal);

    ros::spin();
    return 0;
}
