#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <unordered_set>
#include <vector>
#include <sys/stat.h>

#include <Eigen/Geometry>
#include <pcl/PCLPointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "sessionGraph.hpp"

class MapExtension
{
public:
    using Cloud = pcl::PointCloud<pcl::PointXYZ>;
    using Scan = pcl::PointCloud<pcl::PointXYZI>;

    MapExtension(const Eigen::Isometry3f &map_from_pcd, double voxel_size,
                 std::filesystem::path reference_path, std::filesystem::path output_path);

    void anchor(const Eigen::Isometry3f &map_from_local);
    const std::optional<Eigen::Isometry3f> &alignment() const { return map_from_local_; }
    void rebuild(const SessionGraph::Snapshot &session);
    size_t referenceRecords() const { return reference_pcd_.data.size() / reference_pcd_.point_step; }
    Cloud cloudInPcdFrame() const;
    Scan displayCloud() const;
    std::optional<SessionGraph::Snapshot> loadSession() const;
    void save(const SessionGraph::Snapshot &session);
    static void saveInitialMap(const std::filesystem::path &path, const pcl::PCLPointCloud2 &pcd,
                               const SessionGraph::Snapshot &session);
    const std::filesystem::path &outputPath() const { return output_path_; }

private:
    using Voxel = std::array<int64_t, 3>;
    struct VoxelHash
    {
        size_t operator()(const Voxel &voxel) const;
    };
    std::optional<Voxel> voxelAt(const pcl::PointXYZI &point) const;
    pcl::PointXYZI referencePoint(size_t index) const;
    void addScan(const Scan &scan, const Eigen::Isometry3f &pcd_from_body);
    void checkDestination() const;
    pcl::PCLPointCloud2 mergedPcd() const;

    Scan merged_;
    std::unordered_set<Voxel, VoxelHash> occupied_;
    size_t reference_size_ = 0;
    size_t legacy_records_ = 0;
    const Eigen::Isometry3f map_from_pcd_;
    const double voxel_size_;
    const std::filesystem::path reference_path_, output_path_;
    const struct stat reference_version_;
    pcl::PCLPointCloud2 reference_pcd_;
    Eigen::Vector4f pcd_origin_;
    Eigen::Quaternionf pcd_orientation_;
    std::array<size_t, 3> xyz_offsets_;
    std::optional<size_t> intensity_offset_;
    std::optional<Eigen::Isometry3f> map_from_local_;
};
