#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cv_bridge/cv_bridge.h>

#include "feature_tracker.h"
#include "utility/point_cloud_utils.h"

#define SHOW_UNDISTORTION 0

vector<uchar> r_status;
vector<float> r_err;
queue<sensor_msgs::msg::Image::ConstSharedPtr> img_buf;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_img;
rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_match;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_restart;

FeatureTracker trackerData[NUM_OF_CAM];
double first_image_time;
int pub_count = 1;
bool first_image_flag = true;
double last_image_time = 0;
bool init_pub = 0;

void img_callback(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg)
{
    double img_time = rclcpp::Time(img_msg->header.stamp).seconds();
    if(first_image_flag)
    {
        first_image_flag = false;
        first_image_time = img_time;
        last_image_time = img_time;
        return;
    }
    // detect unstable camera stream
    if (img_time - last_image_time > 1.0 || img_time < last_image_time)
    {
        RCLCPP_WARN(rclcpp::get_logger("feature_tracker"), "image discontinue! reset the feature tracker!");
        first_image_flag = true;
        last_image_time = 0;
        pub_count = 1;
        std_msgs::msg::Bool restart_flag;
        restart_flag.data = true;
        pub_restart->publish(restart_flag);
        return;
    }
    last_image_time = img_time;
    // frequency control
    if (round(1.0 * pub_count / (img_time - first_image_time)) <= FREQ)
    {
        PUB_THIS_FRAME = true;
        // reset the frequency control
        if (abs(1.0 * pub_count / (img_time - first_image_time) - FREQ) < 0.01 * FREQ)
        {
            first_image_time = img_time;
            pub_count = 0;
        }
    }
    else
        PUB_THIS_FRAME = false;

    cv_bridge::CvImageConstPtr ptr;
    if (img_msg->encoding == "8UC1")
    {
        sensor_msgs::msg::Image img;
        img.header = img_msg->header;
        img.height = img_msg->height;
        img.width = img_msg->width;
        img.is_bigendian = img_msg->is_bigendian;
        img.step = img_msg->step;
        img.data = img_msg->data;
        img.encoding = "mono8";
        ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
    }
    else
        ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::MONO8);

    cv::Mat show_img = ptr->image;
    TicToc t_r;
    for (int i = 0; i < NUM_OF_CAM; i++)
    {
        RCLCPP_DEBUG(rclcpp::get_logger("feature_tracker"), "processing camera %d", i);
        if (i != 1 || !STEREO_TRACK)
            trackerData[i].readImage(ptr->image.rowRange(ROW * i, ROW * (i + 1)), img_time);
        else
        {
            if (EQUALIZE)
            {
                cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE();
                clahe->apply(ptr->image.rowRange(ROW * i, ROW * (i + 1)), trackerData[i].cur_img);
            }
            else
                trackerData[i].cur_img = ptr->image.rowRange(ROW * i, ROW * (i + 1));
        }

#if SHOW_UNDISTORTION
        trackerData[i].showUndistortion("undistrotion_" + std::to_string(i));
#endif
    }

    for (unsigned int i = 0;; i++)
    {
        bool completed = false;
        for (int j = 0; j < NUM_OF_CAM; j++)
            if (j != 1 || !STEREO_TRACK)
                completed |= trackerData[j].updateID(i);
        if (!completed)
            break;
    }

   if (PUB_THIS_FRAME)
   {
        pub_count++;
        std::vector<float> xs, ys, zs, ids, us, vs, velocity_xs, velocity_ys;

        vector<set<int>> hash_ids(NUM_OF_CAM);
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            auto &un_pts = trackerData[i].cur_un_pts;
            auto &cur_pts = trackerData[i].cur_pts;
            auto &ids_pts = trackerData[i].ids;
            auto &pts_velocity = trackerData[i].pts_velocity;
            for (unsigned int j = 0; j < ids_pts.size(); j++)
            {
                if (trackerData[i].track_cnt[j] > 1)
                {
                    int p_id = ids_pts[j];
                    hash_ids[i].insert(p_id);
                    xs.push_back(un_pts[j].x);
                    ys.push_back(un_pts[j].y);
                    zs.push_back(1);
                    ids.push_back(p_id * NUM_OF_CAM + i);
                    us.push_back(cur_pts[j].x);
                    vs.push_back(cur_pts[j].y);
                    velocity_xs.push_back(pts_velocity[j].x);
                    velocity_ys.push_back(pts_velocity[j].y);
                }
            }
        }

        sensor_msgs::msg::PointCloud2 feature_points =
            vins_cloud::packFeatureCloud(img_msg->header, xs, ys, zs, ids, us, vs, velocity_xs, velocity_ys);
        feature_points.header.frame_id = "world";
        // skip the first image; since no optical speed on first image
        if (!init_pub)
        {
            init_pub = 1;
        }
        else
            pub_img->publish(feature_points);

        if (SHOW_TRACK)
        {
            ptr = cv_bridge::cvtColor(ptr, sensor_msgs::image_encodings::BGR8);
            cv::Mat stereo_img = ptr->image;

            for (int i = 0; i < NUM_OF_CAM; i++)
            {
                cv::Mat tmp_img = stereo_img.rowRange(i * ROW, (i + 1) * ROW);
                cv::cvtColor(show_img, tmp_img, cv::COLOR_GRAY2RGB);

                for (unsigned int j = 0; j < trackerData[i].cur_pts.size(); j++)
                {
                    double len = std::min(1.0, 1.0 * trackerData[i].track_cnt[j] / WINDOW_SIZE);
                    cv::circle(tmp_img, trackerData[i].cur_pts[j], 2, cv::Scalar(255 * (1 - len), 0, 255 * len), 2);
                }
            }
            pub_match->publish(*(ptr->toImageMsg()));
        }
    }
    RCLCPP_INFO(rclcpp::get_logger("feature_tracker"), "whole feature tracker processing costs: %f", t_r.toc());
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto n = std::make_shared<rclcpp::Node>("feature_tracker");
    readParameters(n);

    for (int i = 0; i < NUM_OF_CAM; i++)
        trackerData[i].readIntrinsicParameter(CAM_NAMES[i]);

    if(FISHEYE)
    {
        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            trackerData[i].fisheye_mask = cv::imread(FISHEYE_MASK, 0);
            if(!trackerData[i].fisheye_mask.data)
            {
                RCLCPP_INFO(n->get_logger(), "load mask fail");
                std::abort();
            }
            else
                RCLCPP_INFO(n->get_logger(), "load mask success");
        }
    }

    auto sub_img = n->create_subscription<sensor_msgs::msg::Image>(
        IMAGE_TOPIC, rclcpp::QoS(100), img_callback);

    pub_img = n->create_publisher<sensor_msgs::msg::PointCloud2>("/feature_tracker/feature", rclcpp::QoS(1000));
    pub_match = n->create_publisher<sensor_msgs::msg::Image>("/feature_tracker/feature_img", rclcpp::QoS(1000));
    pub_restart = n->create_publisher<std_msgs::msg::Bool>("/feature_tracker/restart", rclcpp::QoS(1000));

    rclcpp::spin(n);
    return 0;
}
