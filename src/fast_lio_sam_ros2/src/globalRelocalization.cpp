#include "globalRelocalization.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <lidar_localization/bbs3d_topk_search.hpp>
#include <lidar_localization/bbs_branch_and_bound.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/ndt.h>

namespace
{
namespace bbs = lidar_localization::bbs;
namespace bbs3d = lidar_localization::bbs3d;
using Cloud = GlobalRelocalization::Cloud;
using Poses = GlobalRelocalization::Poses;
constexpr double grid_resolution = 0.25;
constexpr size_t candidate_count = 20;
constexpr size_t max_search_nodes = 1'000'000;
constexpr size_t scan_budget = 768;
constexpr double pi = 3.14159265358979323846;

Eigen::Matrix3f levelFromUp(const Eigen::Vector3f &up)
{
    return Eigen::Quaternionf::FromTwoVectors(up.normalized(), Eigen::Vector3f::UnitZ()).toRotationMatrix();
}

bool inHeightBand(double z)
{
    return z >= -1.0 && z <= 0.85;
}

Cloud::Ptr voxelize(const Cloud::ConstPtr &cloud, float leaf)
{
    Cloud::Ptr filtered(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> filter;
    filter.setLeafSize(leaf, leaf, leaf);
    filter.setInputCloud(cloud);
    filter.filter(*filtered);
    return filtered;
}
}

struct GlobalRelocalization::Impl
{
    Impl(const Cloud::ConstPtr &map, const Eigen::Vector3f &map_up,
         const Eigen::Vector3f &map_start, const std::string &engine)
        : level_from_map(levelFromUp(map_up)), sensor_z((level_from_map * map_start).z())
    {
        if (engine != "bbs2d" && engine != "bbs3d")
            throw std::invalid_argument("global_search_engine must be bbs2d or bbs3d");
        ndt.setInputTarget(map);
        ndt.setResolution(1.0);
        ndt.setMaximumIterations(16);
        ndt.setStepSize(0.25);
        ndt.setTransformationEpsilon(0.01);

        bbs3d::Points level_points;
        level_points.reserve(map->size());
        for (const auto &p : *map)
        {
            const Eigen::Vector3d level_point = (level_from_map * p.getVector3fMap()).cast<double>();
            if (engine == "bbs3d" || inHeightBand(level_point.z() - sensor_z))
                level_points.push_back(level_point);
        }
        if (level_points.size() < 50)
            throw std::runtime_error("Too few map points in the search height band. Try global_search_engine:=bbs3d.");
        if (engine == "bbs3d")
        {
            spatial_search = std::make_unique<bbs3d::TopkSearch>(level_points, 0.4, 5);
            return;
        }

        Eigen::Vector2d maximum = level_points.front().head<2>();
        grid_origin = maximum;
        for (const auto &point : level_points)
        {
            maximum = maximum.cwiseMax(point.head<2>());
            grid_origin = grid_origin.cwiseMin(point.head<2>());
        }
        grid_origin.array() -= 2.0;
        const Eigen::Array2d dimensions = ((maximum - grid_origin).array() + 2.0) / grid_resolution + 1.0;
        if (dimensions.prod() > 4000000.0)
            throw std::runtime_error("The map is too large for the 2D search grid. Try global_search_engine:=bbs3d.");
        grid = bbs::Grid(static_cast<int>(dimensions.y()), static_cast<int>(dimensions.x()));
        for (const auto &point : level_points)
        {
            const Eigen::Vector2d cell = (point.head<2>() - grid_origin) / grid_resolution;
            grid.set(static_cast<int>(cell.y()), static_cast<int>(cell.x()), 1);
        }
    }

    Poses coarseSearch(const bbs3d::Points &points) const
    {
        Poses results;
        if (spatial_search)
        {
            bbs3d::SearchParams params;
            params.k = 12;
            params.min_separation_m = 1.5;
            params.max_tilt_rad = 0.045;
            params.min_score_ratio = 0.21;
            params.relative_score_floor = 0.80;
            params.timeout_ms = 8000;
            params.max_queue_nodes = max_search_nodes;
            params.num_threads = 2;
            const auto search = spatial_search->search(points, params);
            if (!search.timed_out && !search.queue_capped)
                for (const auto &candidate : search.candidates)
                    results.emplace_back(candidate.pose.cast<float>());
            return results;
        }

        std::vector<std::array<double, 2>> scan_xy;
        scan_xy.reserve(points.size());
        for (const auto &point : points)
            if (inHeightBand(point.z()))
                scan_xy.push_back({point.x(), point.y()});
        if (scan_xy.size() < 25)
            return results;
        const auto candidates = bbs::branch_and_bound_candidates(
            grid, scan_xy, grid_resolution, pi / 36.0, 5, candidate_count,
            5, 0.0, pi, std::chrono::seconds(5), max_search_nodes);
        for (const auto &candidate : candidates)
        {
            if (candidate.score < 0.16)
                break;
            Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
            pose.linear() = Eigen::AngleAxisf(candidate.yaw_rad, Eigen::Vector3f::UnitZ()).toRotationMatrix();
            pose.translation() = Eigen::Vector3f(
                grid_origin.x() + (candidate.tx_cell + 0.5) * grid_resolution,
                grid_origin.y() + (candidate.ty_cell + 0.5) * grid_resolution, sensor_z);
            results.push_back(pose);
        }
        return results;
    }

    Poses search(const Cloud::ConstPtr &scan, const Eigen::Vector3f &body_up)
    {
        const Eigen::Matrix3f level_from_body = levelFromUp(body_up);
        Cloud::Ptr bounded(new Cloud);
        bounded->reserve(scan->size());
        for (const auto &point : *scan)
        {
            const float range_squared = point.getVector3fMap().squaredNorm();
            if (range_squared > 0.6f * 0.6f && range_squared < 22.0f * 22.0f)
                bounded->push_back(point);
        }
        if (bounded->size() < 50)
            return {};
        const auto source = voxelize(bounded, 0.35f);
        bbs3d::Points points;
        points.reserve(source->size());
        for (const auto &p : *source)
            points.push_back((level_from_body * p.getVector3fMap()).cast<double>());
        if (points.size() < 50)
            return {};
        if (points.size() > scan_budget)
        {
            bbs3d::Points sampled;
            for (size_t i = 0; i < scan_budget; ++i)
                sampled.push_back(points[i * points.size() / scan_budget]);
            points = std::move(sampled);
        }

        const Eigen::Isometry3f map_from_level(level_from_map.transpose());
        const Eigen::Isometry3f leveled_from_body(level_from_body);
        ndt.setInputSource(source);
        Poses refined;
        for (const auto &level_pose : coarseSearch(points))
        {
            const Eigen::Isometry3f guess = map_from_level * level_pose * leveled_from_body;
            Cloud aligned;
            ndt.align(aligned, guess.matrix());
            const Eigen::Matrix4f result = ndt.getFinalTransformation();
            if (ndt.hasConverged() && result.allFinite() &&
                (result.block<3, 1>(0, 3) - guess.translation()).norm() < 1.0f &&
                Eigen::AngleAxisf(guess.linear().transpose() * result.block<3, 3>(0, 0)).angle() < 0.30f)
                refined.emplace_back(result);
            else
                refined.push_back(guess);
        }
        return refined;
    }

    Eigen::Matrix3f level_from_map;
    double sensor_z;
    Eigen::Vector2d grid_origin;
    bbs::Grid grid;
    std::unique_ptr<bbs3d::TopkSearch> spatial_search;
    pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
};

GlobalRelocalization::GlobalRelocalization(Cloud::ConstPtr map, const Eigen::Vector3f &map_up,
                                           const Eigen::Vector3f &map_start, const std::string &engine)
    : impl_(std::make_unique<Impl>(map, map_up, map_start, engine))
{
}

GlobalRelocalization::~GlobalRelocalization() = default;

GlobalRelocalization::Poses GlobalRelocalization::search(const Cloud::ConstPtr &scan, const Eigen::Vector3f &body_up)
{
    return impl_->search(scan, body_up);
}
