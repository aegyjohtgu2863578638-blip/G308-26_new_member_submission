#pragma once
// ROS2 migration helper: ROS1 sensor_msgs::PointCloud (+ChannelFloat32)
// is replaced by sensor_msgs::msg::PointCloud2 with custom float32 fields.
// feature cloud layout (per point): x, y, z, id, u, v, velocity_x, velocity_y
// keyframe_point cloud layout (per point): x, y, z, p2d_x, p2d_y, p2d_uv_x, p2d_uv_y, p2d_id
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/header.hpp>
#include <cstring>
#include <vector>
#include <array>

namespace vins_cloud
{

constexpr uint32_t FLOAT32 = 7;  // sensor_msgs::msg::PointField::FLOAT32

inline sensor_msgs::msg::PointField makeField(const std::string &name, uint32_t offset)
{
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = FLOAT32;
    f.count = 1;
    return f;
}

inline sensor_msgs::msg::PointCloud2 makeCloudHeader(const std_msgs::msg::Header &header,
                                                     size_t width, size_t point_step)
{
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = header;
    cloud.height = 1;
    cloud.width = width;
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = point_step;
    cloud.row_step = point_step * width;
    cloud.data.resize(cloud.row_step);
    return cloud;
}

// ---- xyz-only cloud (point_cloud / history_cloud) ----
inline sensor_msgs::msg::PointCloud2 packXyzCloud(
    const std_msgs::msg::Header &header,
    const std::vector<float> &xs, const std::vector<float> &ys, const std::vector<float> &zs)
{
    sensor_msgs::msg::PointCloud2 cloud = makeCloudHeader(header, xs.size(), 3 * sizeof(float));
    cloud.fields.push_back(makeField("x", 0));
    cloud.fields.push_back(makeField("y", sizeof(float)));
    cloud.fields.push_back(makeField("z", 2 * sizeof(float)));
    float *ptr = reinterpret_cast<float *>(cloud.data.data());
    for (size_t i = 0; i < xs.size(); i++)
    {
        ptr[i * 3 + 0] = xs[i];
        ptr[i * 3 + 1] = ys[i];
        ptr[i * 3 + 2] = zs[i];
    }
    return cloud;
}

// ---- keyframe_point cloud: xyz + per-point 2D info (5 floats) ----
inline sensor_msgs::msg::PointCloud2 packKeyframeCloud(
    const std_msgs::msg::Header &header,
    const std::vector<float> &xs, const std::vector<float> &ys, const std::vector<float> &zs,
    const std::vector<std::array<float, 5>> &p2d)
{
    sensor_msgs::msg::PointCloud2 cloud = makeCloudHeader(header, xs.size(), 8 * sizeof(float));
    cloud.fields.push_back(makeField("x", 0));
    cloud.fields.push_back(makeField("y", sizeof(float)));
    cloud.fields.push_back(makeField("z", 2 * sizeof(float)));
    cloud.fields.push_back(makeField("p2d_x", 3 * sizeof(float)));
    cloud.fields.push_back(makeField("p2d_y", 4 * sizeof(float)));
    cloud.fields.push_back(makeField("p2d_uv_x", 5 * sizeof(float)));
    cloud.fields.push_back(makeField("p2d_uv_y", 6 * sizeof(float)));
    cloud.fields.push_back(makeField("p2d_id", 7 * sizeof(float)));
    float *ptr = reinterpret_cast<float *>(cloud.data.data());
    for (size_t i = 0; i < xs.size(); i++)
    {
        ptr[i * 8 + 0] = xs[i];
        ptr[i * 8 + 1] = ys[i];
        ptr[i * 8 + 2] = zs[i];
        ptr[i * 8 + 3] = p2d[i][0];
        ptr[i * 8 + 4] = p2d[i][1];
        ptr[i * 8 + 5] = p2d[i][2];
        ptr[i * 8 + 6] = p2d[i][3];
        ptr[i * 8 + 7] = p2d[i][4];
    }
    return cloud;
}

// ---- keyframe_point cloud: xyz + per-point 2D info (5 floats) ----
struct KeyframePoint
{
    float x, y, z;
    std::array<float, 5> p2d;  // normal_x, normal_y, uv_x, uv_y, id
};

inline void unpackKeyframeCloud(const sensor_msgs::msg::PointCloud2 &cloud,
                                std::vector<KeyframePoint> &points)
{
    points.clear();
    if (cloud.point_step < 8 * sizeof(float))
        return;  // malformed
    points.reserve(cloud.width * cloud.height);
    for (size_t i = 0; i < cloud.width * cloud.height; i++)
    {
        const float *p = reinterpret_cast<const float *>(cloud.data.data() + i * cloud.point_step);
        KeyframePoint kp;
        kp.x = p[0];
        kp.y = p[1];
        kp.z = p[2];
        for (int j = 0; j < 5; j++)
            kp.p2d[j] = p[3 + j];
        points.push_back(kp);
    }
}

// ---- feature cloud (from feature_tracker): x, y, z, id, u, v, velocity_x, velocity_y ----
struct FeaturePoint
{
    float x, y, z, id, u, v, velocity_x, velocity_y;
};

inline void unpackFeatureCloud(const sensor_msgs::msg::PointCloud2 &cloud,
                               std::vector<FeaturePoint> &points)
{
    points.clear();
    if (cloud.point_step < 8 * sizeof(float))
        return;  // malformed
    points.reserve(cloud.width * cloud.height);
    for (size_t i = 0; i < cloud.width * cloud.height; i++)
    {
        const float *p = reinterpret_cast<const float *>(cloud.data.data() + i * cloud.point_step);
        FeaturePoint fp;
        fp.x = p[0];
        fp.y = p[1];
        fp.z = p[2];
        fp.id = p[3];
        fp.u = p[4];
        fp.v = p[5];
        fp.velocity_x = p[6];
        fp.velocity_y = p[7];
        points.push_back(fp);
    }
}

}  // namespace vins_cloud

// ---- match_points cloud (relocalization): per point 11 float32 ----
//   x, y, z                                  -> (u, v, id) of the matched 2D point
//   tx, ty, tz, qw, qx, qy, qz, frame_index  -> relocalization pose (same for every point)
namespace vins_cloud
{

inline sensor_msgs::msg::PointCloud2 packMatchPointsCloud(
    const std_msgs::msg::Header &header,
    const std::vector<float> &us, const std::vector<float> &vs, const std::vector<float> &ids,
    const std::array<float, 8> &tq_index)
{
    sensor_msgs::msg::PointCloud2 cloud = makeCloudHeader(header, us.size(), 11 * sizeof(float));
    cloud.fields.push_back(makeField("x", 0));
    cloud.fields.push_back(makeField("y", sizeof(float)));
    cloud.fields.push_back(makeField("z", 2 * sizeof(float)));
    cloud.fields.push_back(makeField("tx", 3 * sizeof(float)));
    cloud.fields.push_back(makeField("ty", 4 * sizeof(float)));
    cloud.fields.push_back(makeField("tz", 5 * sizeof(float)));
    cloud.fields.push_back(makeField("qw", 6 * sizeof(float)));
    cloud.fields.push_back(makeField("qx", 7 * sizeof(float)));
    cloud.fields.push_back(makeField("qy", 8 * sizeof(float)));
    cloud.fields.push_back(makeField("qz", 9 * sizeof(float)));
    cloud.fields.push_back(makeField("frame_index", 10 * sizeof(float)));
    float *ptr = reinterpret_cast<float *>(cloud.data.data());
    for (size_t i = 0; i < us.size(); i++)
    {
        ptr[i * 11 + 0] = us[i];
        ptr[i * 11 + 1] = vs[i];
        ptr[i * 11 + 2] = ids[i];
        for (int j = 0; j < 8; j++)
            ptr[i * 11 + 3 + j] = tq_index[j];
    }
    return cloud;
}

}  // namespace vins_cloud
