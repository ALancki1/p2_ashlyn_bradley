#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>

// Callback function
void callback(const geometry_msgs::PointStamped::ConstPtr& msg)
{
    ROS_INFO("Clicked point: x=%.2f, y=%.2f",
             msg->point.x,
             msg->point.y);
}

int main(int argc, char** argv)
{
    ROS_INFO("Ready to Print points");
    ros::init(argc, argv, "coordinate_finder");
    ros::NodeHandle nh;

    ros::Subscriber sub = nh.subscribe("/clicked_point", 10, callback);

    ros::spin();
    return 0;
}
