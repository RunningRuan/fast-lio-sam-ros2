#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// Keyframe poses and factors use the native PCD coordinate frame on disk.
class SessionGraph
{
public:
    using Scan = pcl::PointCloud<pcl::PointXYZI>;
    using Descriptor = std::array<float, 20>;
    static constexpr uint64_t fixed_map = std::numeric_limits<uint64_t>::max();

    struct Keyframe
    {
        Eigen::Isometry3f pose;
        Scan::ConstPtr scan;
        Descriptor descriptor;
    };
    struct Factor
    {
        uint64_t from, to;
        Eigen::Isometry3f measurement;
        std::array<double, 6> sigmas;
        bool robust = false;
    };
    struct Snapshot
    {
        Eigen::Vector3f up;
        uint64_t legacy_points = 0;
        std::vector<Keyframe> frames;
        std::vector<Factor> factors;
    };

    SessionGraph(Snapshot reference, float keyframe_voxel);
    ~SessionGraph();

    static std::optional<Snapshot> load(const std::filesystem::path &pcd);
    static std::filesystem::path stageSave(const Snapshot &snapshot, const std::filesystem::path &staged_pcd,
                                           const std::filesystem::path &output_pcd);
    static std::filesystem::path checkpointFor(const std::filesystem::path &pcd);
    static Keyframe makeKeyframe(const Eigen::Isometry3f &pose, const Scan::ConstPtr &scan,
                                 const Eigen::Vector3f &up, float voxel_size);

    // A verified match uses the immutable reference loaded at startup. Local odometry
    // measurements remain in the original local frame even after a graph correction.
    bool addKeyframe(const Scan &scan, const Eigen::Isometry3f &local_from_body,
                     const Eigen::Isometry3f &prediction, const std::optional<Eigen::Isometry3f> &match);
    const Eigen::Isometry3f &latestPose() const;
    const Snapshot &estimate();
    size_t newKeyframes() const;
    size_t newLoopFactors() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
