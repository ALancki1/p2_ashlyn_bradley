// === Added for Assignment Part 2 ===
// - Robot motion control (cmd_vel)
// - Depth processing
// - Distance maintenance (~1 meter)
// ==================================
#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <math.h>
// For publishing robot movement commands
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Image.h>

static const std::string OPENCV_WINDOW = "Image window";

class ImageConverter
{
  ros::NodeHandle nh_;
  image_transport::ImageTransport it_;
  image_transport::Subscriber image_sub_;
  image_transport::Publisher image_pub_;
  // Publisher to send velocity commands to robot
  ros::Publisher cmd_pub_;
  // Subscriber for depth camera
  image_transport::Subscriber depth_sub_;
  // Store latest depth frame
  cv::Mat latest_depth_;

public:
  ImageConverter()
    : it_(nh_)
  {
    // Subscrive to input video feed and publish output video feed
    image_sub_ = it_.subscribe("/camera/color/image_raw", 10, 
      &ImageConverter::imageCb, this);
    image_pub_ = it_.advertise("/image_converter/output_video", 10);

    // Initialize publisher to control robot motion
    cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel_mux/input/navi", 10);
    // Subscribe to depth camera topic
    depth_sub_ = it_.subscribe("/camera/depth/image_raw", 10, &ImageConverter::depthCb, this);

    cv::namedWindow(OPENCV_WINDOW);
  }

  ~ImageConverter()
  {
    cv::destroyWindow(OPENCV_WINDOW);
  }

  // Callback to receive and store depth images
  void depthCb(const sensor_msgs::ImageConstPtr& msg)
  {
    // Convert ROS image to OpenCV format and store it
    try
    {
        latest_depth_ = cv_bridge::toCvCopy(msg, msg->encoding)->image.clone();
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("depth cv_bridge exception: %s", e.what());
    }
  }

  void imageCb(const sensor_msgs::ImageConstPtr& msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception& e)
    {
      ROS_ERROR("cv_bridge exception: %s", e.what());
      return;
    }

    // Create velocity command message
    geometry_msgs::Twist cmd;
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;

    // Find the pixel that is closest to pure green
    int row = 0; 
    int col = 0; 
    int dis_min = 10000;

    bool foundBall = false;
    float depth_value = 0;
    float depth_min = 0.01;
    float depth_max = 3.3;

    for (int i=0; i < cv_ptr->image.rows; i++) {
        for (int j=0; j < cv_ptr->image.cols; j++) {
            
            // Check depth first
            // Get distance to object from depth image
            float depth_val_temp = 0.0;

            if (!latest_depth_.empty())
            {
              // ROS_INFO("Depth image type: %d", latest_depth_.type());

              int depthRow = i;
              int depthCol = j;

              depth_val_temp = (float) (latest_depth_.at<unsigned short>(depthRow, depthCol));
              depth_val_temp = depth_val_temp * 0.001;

              if(depth_val_temp > depth_max || depth_val_temp < depth_min)
              {
                // ROS_INFO("Depth %f too large", depth_val_temp);
                continue;
              }

              // ROS_INFO("Passing Depth Val: %f", depth_val_temp);
            }
            else
            {
              ROS_INFO("Latest Depth is Empty");
            }

            int b = cv_ptr->image.at<cv::Vec3b>(i, j).val[0];
            int g = cv_ptr->image.at<cv::Vec3b>(i, j).val[1];
            int r = cv_ptr->image.at<cv::Vec3b>(i, j).val[2]; 
            // int dis = pow((r-255)*(r-255) + g*g + b*b, 0.5); 
            //int dis = (r-255)*(r-255) + g*g + b*b; 
	          // Instead find most green pixel, we prefer the green ball
            int dis = (r-140)*(r-140) + (g-250)*(g-250)+ b*b;
            // ROS_INFO("b: %d", b); 
            // ROS_INFO("g: %d", g); 
            // ROS_INFO("r: %d", r); 
            // ROS_INFO("%d", dis);
            
            if (dis < dis_min) {
                ROS_INFO("Found New Greenest Object | dis = %d", dis);
                dis_min = dis; 
                row = i; 
                col = j; 

                foundBall = true;
                depth_value = depth_val_temp;
            } else
            {
              // ROS_INFO("Cannot see ball | dis: %d", dis);
            }
        }
    }

    // ROS_INFO("value: %d", cv_ptr->image.at<cv::Vec3b>(0,0).val[0]); 
    // ROS_INFO("value: %d", cv_ptr->image.at<cv::Vec3b>(0,0).val[1]); 
    // ROS_INFO("value: %d", cv_ptr->image.at<cv::Vec3b>(0,0).val[2]); 
    // ROS_INFO("height: %d", msg->height); 
    // ROS_INFO("width: %d", msg->width); 
    // ROS_INFO_STREAM("encoding: " << msg->encoding); 

   
    // ROS_INFO("r: %d", row); 
    // ROS_INFO("c: %d", col); 

    if(foundBall)
    {
      ROS_INFO("Found Ball. Depth Val: %f", depth_value);
      cv::circle(cv_ptr->image, cv::Point(col, row), 10, CV_RGB(255,0,0));

      // Compute how far the ball is from image center
      int image_center_x = cv_ptr->image.cols / 2;
      double error_x = col - image_center_x;
      // Compute horizontal error (how far the ball is from center)
      double normalized_error = error_x / image_center_x;

      // Turn toward the ball
      cmd.angular.z = -1.0 * normalized_error * (1 + fabs(normalized_error));

      // Maintain ~1 meter distance from object
      if(fabs(normalized_error) < 0.2)
      {
        // ~1 meter distance using depth
        if (depth_value > 1.0)
        {
          // move forward
          cmd.linear.x = 0.3 * std::min(((depth_value - 1.0)*(depth_value - 1.0)), 3.0);
        }
        else if (depth_value < 0.9 && depth_value > depth_min)
        {
          // move backward
          cmd.linear.x = -0.6 * std::sqrt(1.0 - depth_value);
          // ROS_INFO("Moving Backward: %f --> %f \t Depth Val: %f", -0.5 * (1.0 - depth_value), cmd.linear.x, depth_value);
        }
        else
        { // Depth val is a number we don't like, don't move
          cmd.linear.x = 0.0;
        }
      }
      else
      { // ball is too far off the center of the screen, dont move
        cmd.linear.x = 0.0;
      }

      ROS_INFO("DEPTH VaL: %f", depth_value);

      ROS_INFO("Moving with the velocity: %f", cmd.linear.x);

    } else // Ball not found
    {
        // stay
        cmd.linear.x = 0.0;
        // rotate to look for it
        cmd.angular.z = 0.2;
    }

    // Update GUI Window
    cv::imshow(OPENCV_WINDOW, cv_ptr->image);
    cv::waitKey(3);

    // Send velocity command to robot
    cmd_pub_.publish(cmd);

    // Output modified video stream
    image_pub_.publish(cv_ptr->toImageMsg());
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "image_converter");
  ImageConverter ic;
  ros::spin();
  return 0;
}
