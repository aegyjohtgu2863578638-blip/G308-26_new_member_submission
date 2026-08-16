#pragma once
// ROS2 migration helper: ROS1 sensor_msgs::PointCloud (+ChannelFloat32)
// is replaced by sensor_msgs::msg::PointCloud2 with custom float32 fields.
// Field layout (all float32, in this order per point):
//   x, y, z, id, u, v, velocity_x, velocity_y
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/header.hpp>
#include <cstring>
#include <vector>

namespace vins_cloud
{

constexpr uint32_t FLOAT32 = 7;  // sensor_msgs::msg::PointField::FLOAT32
constexpr size_t FEATURE_POINT_STEP = 8 * sizeof(float);

inline sensor_msgs::msg::PointField makeField(const std::string &name, uint32_t offset)
{
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = FLOAT32;
    f.count = 1;
    return f;
}

// Pack tracked features: points (x, y, z) + per-point id / u / v / velocity
inline sensor_msgs::msg::PointCloud2 packFeatureCloud(
    const std_msgs::msg::Header &header,
    const std::vector<float> &xs, const std::vector<float> &ys,
    const std::vector<float> &zs, const std::vector<float> &ids,
    const std::vector<float> &us, const std::vector<float> &vs,
    const std::vector<float> &velocity_xs, const std::vector<float> &velocity_ys)
{
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = header;
    cloud.height = 1;
    cloud.width = xs.size();
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = FEATURE_POINT_STEP;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.fields.push_back(makeField("x", 0 * sizeof(float)));
    cloud.fields.push_back(makeField("y", 1 * sizeof(float)));
    cloud.fields.push_back(makeField("z", 2 * sizeof(float)));
    cloud.fields.push_back(makeField("id", 3 * sizeof(float)));
    cloud.fields.push_back(makeField("u", 4 * sizeof(float)));
    cloud.fields.push_back(makeField("v", 5 * sizeof(float)));
    cloud.fields.push_back(makeField("velocity_x", 6 * sizeof(float)));
    cloud.fields.push_back(makeField("velocity_y", 7 * sizeof(float)));
    cloud.data.resize(cloud.row_step);

    float *ptr = reinterpret_cast<float *>(cloud.data.data());
    for (size_t i = 0; i < xs.size(); i++)
    {
        ptr[i * 8 + 0] = xs[i];
        ptr[i * 8 + 1] = ys[i];
        ptr[i * 8 + 2] = zs[i];
        ptr[i * 8 + 3] = ids[i];
        ptr[i * 8 + 4] = us[i];
        ptr[i * 8 + 5] = vs[i];
        ptr[i * 8 + 6] = velocity_xs[i];
        ptr[i * 8 + 7] = velocity_ys[i];
    }
    return cloud;
}

struct FeaturePoint
{
    float x, y, z, id, u, v, velocity_x, velocity_y;
};

inline void unpackFeatureCloud(const sensor_msgs::msg::PointCloud2 &cloud,
                               std::vector<FeaturePoint> &points)
{
    points.clear();
    if (cloud.point_step < FEATURE_POINT_STEP)
        return;  // malformed
    points.reserve(cloud.width * cloud.height);
    const float *ptr = reinterpret_cast<const float *>(cloud.data.data());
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
    (void)ptr;
}

}  // namespace vins_cloud
