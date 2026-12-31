#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

class GlobalRelocalization
{
public:
    using Cloud = pcl::PointCloud<pcl::PointXYZ>;
    using Poses = std::vector<Eigen::Isometry3f>;

    GlobalRelocalization(Cloud::ConstPtr map, const Eigen::Vector3f &map_up,
                         const Eigen::Vector3f &map_start, const std::string &engine);
    ~GlobalRelocalization();

    // Returns distinct body-to-map hypotheses, refined by 3D NDT.
    Poses search(const Cloud::ConstPtr &scan, const Eigen::Vector3f &body_up);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
