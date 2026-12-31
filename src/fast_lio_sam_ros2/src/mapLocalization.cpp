#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/common/io.h>
#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/transformation_estimation_point_to_plane_lls.h>
#include <pcl_conversions/pcl_conversions.h>
#include "initialAlignment.hpp"
#include "mapExtension.hpp"
#include "ros_time.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/bool.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace
{
using Cloud = MapExtension::Cloud;
using SurfaceCloud = pcl::PointCloud<pcl::PointNormal>;
using Registration = pcl::IterativeClosestPoint<pcl::PointNormal, pcl::PointNormal>;
constexpr char map_frame[] = "map";
constexpr char local_frame[] = "camera_init";
constexpr char body_frame[] = "body";
constexpr float inlier_distance = 0.4f;
constexpr size_t min_points = 50;
constexpr int required_matches = 2;
constexpr double path_sample_period = 0.25;
constexpr double path_sample_distance = 0.05;
constexpr size_t max_path_poses = 4096;

bool readPose(const geometry_msgs::msg::Pose &pose, Eigen::Isometry3f &transform)
{
    const Eigen::Vector3f position(pose.position.x, pose.position.y, pose.position.z);
    Eigen::Quaternionf rotation(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const float norm = rotation.norm();
    if (!position.allFinite() || !std::isfinite(norm) || norm < 1e-6f)
        return false;
    rotation.normalize();
    transform.setIdentity();
    transform.linear() = rotation.toRotationMatrix();
    transform.translation() = position;
    return true;
}

geometry_msgs::msg::Pose toPose(const Eigen::Isometry3f &transform)
{
    const Eigen::Quaternionf rotation(transform.linear());
    geometry_msgs::msg::Pose pose;
    pose.position.x = transform.translation().x();
    pose.position.y = transform.translation().y();
    pose.position.z = transform.translation().z();
    pose.orientation.x = rotation.x();
    pose.orientation.y = rotation.y();
    pose.orientation.z = rotation.z();
    pose.orientation.w = rotation.w();
    return pose;
}

Eigen::Vector3f estimateMapUp(const SurfaceCloud &map, Eigen::Vector3f up)
{
    const auto vote = [&map, &up](float min_cosine) -> Eigen::Vector3f {
        Eigen::Vector3f sum = Eigen::Vector3f::Zero();
        for (const auto &point : map)
        {
            const auto normal = point.getNormalVector3fMap();
            const float dot = up.dot(normal);
            if (std::abs(dot) > min_cosine)
                sum += std::copysign(1.0f, dot) * normal;
        }
        if (sum.norm() < 30.0f)
            return up;
        return sum.normalized();
    };
    up = vote(0.86f);
    return vote(0.99f);
}

class MapLocalization : public rclcpp::Node
{
public:
    MapLocalization() : Node("map_localization"), tf_buffer_(get_clock()),
        tf_listener_(tf_buffer_, this, /*spin_thread=*/false), tf_broadcaster_(*this), synchronizer_(8)
    {
        const std::string map_path = declare_parameter<std::string>("map_path", "");
        const std::string map_coordinates = declare_parameter<std::string>("map_coordinates", "waist_init");
        pose_frame_ = declare_parameter<std::string>("pose_frame", "waist");
        voxel_size_ = declare_parameter("voxel_size", 0.2);
        const double registration_hz = declare_parameter("registration_hz", 2.0);
        match_timeout_ = declare_parameter("match_timeout", 3.0);
        min_overlap_ = declare_parameter("min_overlap", 0.45);
        max_rmse_ = declare_parameter("max_rmse", 0.12);
        const double map_head_to_waist = declare_parameter("map_head_to_waist", 0.4);
        const bool extend_map = declare_parameter("extend_map", false);
        const auto global_search_engine = declare_parameter<std::string>("global_search_engine", "bbs2d");
        const auto extension_map_path = declare_parameter<std::string>("extension_map_path", "");
        const auto input_odometry_topic = declare_parameter<std::string>(
            "input_odometry_topic", extend_map ? "/fast_lio_sam/_odometry_raw" : "/Odometry");

        if (map_path.empty() || pose_frame_.empty() ||
            (map_coordinates != "camera_init" && map_coordinates != "waist_init") ||
            !std::isfinite(map_head_to_waist) ||
            !(voxel_size_ > 0 && std::isfinite(voxel_size_) &&
              registration_hz > 0 && std::isfinite(registration_hz) &&
              match_timeout_ > 1.0 / registration_hz && std::isfinite(match_timeout_) &&
              min_overlap_ > 0 && min_overlap_ <= 1 &&
              max_rmse_ > 0 && max_rmse_ <= inlier_distance))
            throw std::runtime_error("Invalid map localization parameters. Check map_path, map_coordinates, pose_frame and registration thresholds.");

        registration_period_ = 1.0 / registration_hz;
        // PCDs from /save_map use camera_init. Convert to the original RViz
        // waist_init coordinate convention when that was used to define goals.
        if (map_coordinates == "waist_init")
        {
            map_from_local_.linear() =
                Eigen::AngleAxisf(std::acos(-1.0f), Eigen::Vector3f::UnitX()).toRotationMatrix();
            map_from_local_.translation().z() = map_head_to_waist;
        }

        map_from_pcd_ = map_from_local_;
        Cloud raw_map;
        std::optional<SessionGraph::Snapshot> checkpoint;
        if (extend_map)
        {
            extension_ = std::make_unique<MapExtension>(
                map_from_local_, voxel_size_, map_path, extension_map_path);
            raw_map = extension_->cloudInPcdFrame();
            checkpoint = extension_->loadSession();
            extension_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
                "/map_extension/map_cloud", rclcpp::QoS(1).transient_local());
            extension_odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>("/Odometry", 10);
            extension_path_pub_ = create_publisher<nav_msgs::msg::Path>(
                "/map_extension/path", rclcpp::QoS(1).transient_local());
            publishExtensionMap();
            extension_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publishExtensionMap(); });
            RCLCPP_INFO(fastLioLogger(), "Map extension output: %s", extension_->outputPath().c_str());
        }
        else if (pcl::io::loadPCDFile(map_path, raw_map) < 0)
        {
            throw std::runtime_error("Cannot load PCD map: " + map_path);
        }
        pcl::transformPointCloud(raw_map, raw_map, map_from_local_.matrix());
        const Cloud::Ptr map = downsample(raw_map);
        if (map->size() < min_points)
            throw std::runtime_error("Too few usable XYZ points in PCD map: " + map_path);
        const SurfaceCloud::Ptr map_with_normals = estimateMapNormals(map);
        if (map_with_normals->size() < min_points)
            throw std::runtime_error("Too few map points with surface normals: " + map_path);
        map_search_.setInputCloud(map_with_normals);
        coarse_icp_.setInputTarget(map_with_normals);
        coarse_icp_.setMaximumIterations(35);
        coarse_icp_.setTransformationEpsilon(1e-5);
        fine_icp_.setInputTarget(map_with_normals);
        fine_icp_.setMaximumIterations(1);
        fine_icp_.setMaxCorrespondenceDistance(inlier_distance);
        using PointToPlane = pcl::registration::TransformationEstimationPointToPlaneLLS<
            pcl::PointNormal, pcl::PointNormal>;
        fine_icp_.setTransformationEstimation(PointToPlane::Ptr(new PointToPlane));

        if (extension_)
        {
            const Eigen::Vector3f nominal_up(0.0f, 0.0f, map_coordinates == "waist_init" ? 1.0f : -1.0f);
            const Eigen::Vector3f map_up = checkpoint
                ? Eigen::Vector3f(map_from_pcd_.linear() * checkpoint->up)
                : estimateMapUp(*map_with_normals, nominal_up);
            const Eigen::Vector3f map_start = checkpoint && !checkpoint->frames.empty()
                ? Eigen::Vector3f(map_from_pcd_ * checkpoint->frames.front().pose.translation())
                : Eigen::Vector3f(map_from_pcd_.translation());
            global_relocalization_ = std::make_shared<GlobalRelocalization>(map, map_up, map_start, global_search_engine);
            RCLCPP_INFO(fastLioLogger(), "Using %s with %zu previous keyframes.",
                        global_search_engine.c_str(), checkpoint ? checkpoint->frames.size() : 0);
            SessionGraph::Snapshot legacy;
            legacy.up = map_from_pcd_.linear().transpose() * map_up;
            legacy.legacy_points = extension_->referenceRecords();
            session_ = std::make_unique<SessionGraph>(checkpoint ? std::move(*checkpoint) : std::move(legacy), 0.12f);
            gravity_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
                "/fast_lio_sam/gravity", rclcpp::QoS(1).transient_local(),
                [this](geometry_msgs::msg::Vector3Stamped::ConstSharedPtr message)
                {
                    const Eigen::Vector3f g(message->vector.x, message->vector.y, message->vector.z);
                    if (message->header.frame_id == local_frame && g.allFinite() && g.norm() > 1.0f)
                        local_up_ = -g.normalized();
                });
        }

        if (!extend_map)
            pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/localization/pose", 2);
        status_pub_ = create_publisher<std_msgs::msg::Bool>("/localization/valid", rclcpp::QoS(1).transient_local());
        map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/localization/map_cloud", rclcpp::QoS(1).transient_local());
        publishStatus(false);
        sensor_msgs::msg::PointCloud2 map_message;
        pcl::toROSMsg(*map, map_message);
        map_message.header.frame_id = map_frame;
        map_pub_->publish(map_message);

        initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 1, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose)
            { receiveInitialPose(pose); });
        odom_sub_.subscribe(this, input_odometry_topic, rclcpp::QoS(8).get_rmw_qos_profile());
        cloud_sub_.subscribe(this, "/cloud_registered_body", rclcpp::QoS(4).get_rmw_qos_profile());
        synchronizer_.connectInput(odom_sub_, cloud_sub_);
        synchronizer_.registerCallback(&MapLocalization::receiveScan, this);
        watchdog_ = create_wall_timer(std::chrono::milliseconds(250), [this] { checkTimeout(); });
        RCLCPP_INFO(fastLioLogger(), "Loaded %zu map points from %s. Waiting for LiDAR odometry. %s",
                    map->size(), map_path.c_str(),
                    extend_map ? "Global relocalization will search the saved map." :
                                 "Use /initialpose if starting away from the original start.");
    }

    void saveExtension()
    {
        if (!extension_)
            return;
        if (!session_->newKeyframes())
        {
            RCLCPP_INFO(fastLioLogger(), "Map extension added no verified keyframes. No PCD was written.");
            return;
        }
        extension_->save(session_->estimate());
        RCLCPP_INFO(fastLioLogger(), "Saved extended map to %s (%zu new keyframes, %zu cross-session loops).",
                    extension_->outputPath().c_str(), session_->newKeyframes(), session_->newLoopFactors());
    }

private:
    void publishExtensionMap()
    {
        const size_t keyframes = session_ ? session_->newKeyframes() : 0;
        if (published_extension_keyframes_ == keyframes)
            return;
        if (keyframes)
            extension_->rebuild(session_->estimate());
        sensor_msgs::msg::PointCloud2 message;
        pcl::toROSMsg(extension_->displayCloud(), message);
        message.header.frame_id = map_frame;
        extension_map_pub_->publish(message);
        published_extension_keyframes_ = keyframes;
    }

    void publishMapTransform(const rclcpp::Time &stamp,
                             const Eigen::Isometry3f &map_from_local)
    {
        const auto pose = toPose(map_from_local);
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = map_frame;
        transform.child_frame_id = local_frame;
        transform.transform.translation.x = pose.position.x;
        transform.transform.translation.y = pose.position.y;
        transform.transform.translation.z = pose.position.z;
        transform.transform.rotation = pose.orientation;
        tf_broadcaster_.sendTransform(transform);
    }

    void publishExtensionPath(const nav_msgs::msg::Odometry &odom, const rclcpp::Time &stamp)
    {
        auto &poses = extension_path_.poses;
        if (!poses.empty())
        {
            const auto &last = poses.back();
            const auto &position = odom.pose.pose.position;
            const auto &previous = last.pose.position;
            if ((stamp - rclcpp::Time(last.header.stamp)).seconds() < path_sample_period ||
                std::hypot(position.x - previous.x, position.y - previous.y, position.z - previous.z) < path_sample_distance)
                return;
        }

        // Thin older samples while retaining the start and end of the trajectory.
        if (poses.size() == max_path_poses)
        {
            auto kept = poses.begin() + 1;
            for (auto sample = poses.begin() + 2; sample < poses.end() - 1; sample += 2)
                *kept++ = std::move(*sample);
            *kept++ = std::move(poses.back());
            poses.erase(kept, poses.end());
        }

        extension_path_.header = odom.header;
        auto &pose = poses.emplace_back();
        pose.header = odom.header;
        pose.pose = odom.pose.pose;
        extension_path_pub_->publish(extension_path_);
    }

    void extendScan(const sensor_msgs::msg::PointCloud2 &cloud, const nav_msgs::msg::Odometry &odom,
                    const rclcpp::Time &stamp, const Eigen::Isometry3f &local_from_body,
                    const std::optional<Eigen::Isometry3f> &map_match)
    {
        if (stamp <= last_extended_stamp_)
            return;
        const bool starting = !extension_->alignment();
        if (starting && !valid_)
            return;
        MapExtension::Scan scan;
        const bool has_intensity = std::any_of(cloud.fields.begin(), cloud.fields.end(), [](const auto &field)
        {
            return field.name == "intensity" && field.count == 1 &&
                   field.datatype == sensor_msgs::msg::PointField::FLOAT32;
        });
        if (has_intensity)
            pcl::fromROSMsg(cloud, scan);
        else
        {
            Cloud geometry;
            pcl::fromROSMsg(cloud, geometry);
            pcl::copyPointCloud(geometry, scan);
        }
        const auto pcd_from_map = map_from_pcd_.inverse();
        const Eigen::Isometry3f prediction =
            pcd_from_map * extension_->alignment().value_or(map_from_local_) * local_from_body;
        std::optional<Eigen::Isometry3f> pcd_match;
        if (map_match)
            pcd_match = pcd_from_map * *map_match;
        else if (starting)
            pcd_match = prediction;
        try
        {
            if (session_->addKeyframe(scan, local_from_body, prediction, pcd_match))
            {
                extension_->anchor(map_from_pcd_ * session_->latestPose() * local_from_body.inverse());
            }
        }
        catch (const std::exception &error)
        {
            RCLCPP_ERROR_THROTTLE(fastLioLogger(), steadyClock(), 5000, "Cannot add a keyframe: %s", error.what());
        }
        if (!extension_->alignment())
            return;
        last_extended_stamp_ = stamp;

        const auto &map_from_local = *extension_->alignment();
        auto map_odometry = odom;
        map_odometry.header.frame_id = map_frame;
        map_odometry.pose.pose = toPose(map_from_local * local_from_body);

        // The pose covariance rotates with the parent frame. Twist stays in body.
        using Covariance = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
        const Eigen::Matrix3d rotation = map_from_local.linear().cast<double>();
        Covariance jacobian = Covariance::Zero();
        jacobian.topLeftCorner<3, 3>() = rotation;
        jacobian.bottomRightCorner<3, 3>() = rotation;
        const Eigen::Map<const Covariance> local_covariance(odom.pose.covariance.data());
        Eigen::Map<Covariance> map_covariance(map_odometry.pose.covariance.data());
        map_covariance.noalias() = jacobian * local_covariance * jacobian.transpose();

        extension_odometry_pub_->publish(map_odometry);
        if (starting)
        {
            const auto &position = map_odometry.pose.pose.position;
            RCLCPP_INFO(fastLioLogger(), "Map extension anchored to the reference. Published /Odometry (map -> body) x=%.3f y=%.3f z=%.3f m.",
                        position.x, position.y, position.z);
        }
        publishExtensionPath(map_odometry, stamp);
        publishMapTransform(stamp, map_from_local);
    }

    Cloud::Ptr downsample(const Cloud &cloud) const
    {
        Cloud::Ptr finite(new Cloud);
        finite->reserve(cloud.size());
        for (const auto &point : cloud)
            if (pcl::isFinite(point))
                finite->push_back(point);
        Cloud::Ptr output(new Cloud);
        pcl::VoxelGrid<pcl::PointXYZ> filter;
        filter.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
        filter.setInputCloud(finite);
        filter.filter(*output);
        return output;
    }

    SurfaceCloud::Ptr estimateMapNormals(const Cloud::Ptr &map) const
    {
        pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> estimator;
        estimator.setInputCloud(map);
        estimator.setKSearch(16);
        pcl::PointCloud<pcl::Normal> normals;
        estimator.compute(normals);
        SurfaceCloud::Ptr result(new SurfaceCloud);
        result->reserve(map->size());
        for (size_t i = 0; i < map->size(); ++i)
        {
            const auto &normal = normals[i];
            if (!pcl::isFinite(normal))
                continue;
            pcl::PointNormal point;
            point.getVector3fMap() = (*map)[i].getVector3fMap();
            point.getNormalVector3fMap() = normal.getNormalVector3fMap();
            point.curvature = normal.curvature;
            result->push_back(point);
        }
        return result;
    }

    bool bodyFromPose(const rclcpp::Time &stamp, Eigen::Isometry3f &result)
    {
        result.setIdentity();
        if (pose_frame_ == body_frame)
            return true;
        geometry_msgs::msg::TransformStamped transform;
        try
        {
            transform = tf_buffer_.lookupTransform(body_frame, pose_frame_, stamp);
        }
        catch (const tf2::TransformException &error)
        {
            RCLCPP_WARN_THROTTLE(fastLioLogger(), steadyClock(), 5000, "Waiting for body -> %s TF: %s", pose_frame_.c_str(), error.what());
            return false;
        }
        geometry_msgs::msg::Pose pose;
        pose.position.x = transform.transform.translation.x;
        pose.position.y = transform.transform.translation.y;
        pose.position.z = transform.transform.translation.z;
        pose.orientation = transform.transform.rotation;
        return readPose(pose, result);
    }

    void receiveInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr &message)
    {
        if (extension_ && extension_->alignment())
            return;
        if (message->header.frame_id != map_frame || !readPose(message->pose.pose, initial_pose_))
        {
            RCLCPP_WARN(fastLioLogger(), "Ignoring /initialpose: expected a finite pose in the map frame.");
            return;
        }
        pending_initial_pose_ = true;
        initial_alignment_.reset();
        discard_global_result_ = global_search_.valid();
        last_attempt_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        invalidate();
        RCLCPP_INFO(fastLioLogger(), "Received an initial map pose for %s. Verifying against the saved map.", pose_frame_.c_str());
    }

    void publishStatus(bool valid)
    {
        valid_ = valid;
        std_msgs::msg::Bool message;
        message.data = valid;
        status_pub_->publish(message);
    }

    void invalidate()
    {
        matches_ = 0;
        if (valid_)
            publishStatus(false);
    }

    void checkTimeout()
    {
        if (matches_ > 0 && (steadyClock().now() - last_match_).seconds() > match_timeout_)
        {
            invalidate();
            RCLCPP_WARN(fastLioLogger(), "Map localization timed out. Waiting for a fresh match.");
        }
    }

    Cloud::Ptr prepareScan(const sensor_msgs::msg::PointCloud2 &message) const
    {
        Cloud raw_scan;
        pcl::fromROSMsg(message, raw_scan);
        return downsample(raw_scan);
    }

    bool registerScan(const Cloud::Ptr &scan, const Eigen::Isometry3f &guess,
                      Eigen::Isometry3f &match, double *geometric_score = nullptr)
    {
        if (scan->size() < min_points)
        {
            RCLCPP_DEBUG(fastLioLogger(), "Too few scan points after filtering (%zu).", scan->size());
            return false;
        }

        // PCL 1.10 requires matching point types for its correspondence search.
        SurfaceCloud::Ptr source(new SurfaceCloud);
        pcl::copyPointCloud(*scan, *source);
        SurfaceCloud aligned;
        coarse_icp_.setInputSource(source);
        const bool tracking = valid_ || (extension_ && extension_->alignment());
        coarse_icp_.setMaxCorrespondenceDistance(tracking ? inlier_distance : 1.2);
        coarse_icp_.align(aligned, guess.matrix());
        if (!coarse_icp_.hasConverged() || !coarse_icp_.getFinalTransformation().allFinite())
        {
            RCLCPP_DEBUG(fastLioLogger(), "Coarse ICP did not converge.");
            return false;
        }

        // Point-to-plane refinement reduces bias from differing sample locations on walls and floors.
        // Validate each step before reusing it as a guess in degenerate geometry.
        fine_icp_.setInputSource(source);
        Eigen::Matrix4f result = coarse_icp_.getFinalTransformation();
        for (int step = 0; step < 12; ++step)
        {
            fine_icp_.align(aligned, result);
            const Eigen::Matrix4f next = fine_icp_.getFinalTransformation();
            if (!fine_icp_.hasConverged() || !next.allFinite())
            {
                RCLCPP_DEBUG(fastLioLogger(), "Fine ICP did not converge.");
                return false;
            }
            const bool settled = (next - result).norm() < 1e-4f;
            result = next;
            if (settled)
                break;
        }
        match.matrix() = result;
        if (!poseWithin(guess, match, tracking ? 0.5f : 1.5f, tracking ? 0.25f : 0.55f))
        {
            RCLCPP_DEBUG_STREAM(fastLioLogger(), "ICP correction exceeded the search limits. Seed: "
                             << guess.translation().transpose() << ", result: " << match.translation().transpose());
            return false;
        }

        size_t inliers = 0;
        double squared_error = 0;
        double support = 0;
        std::vector<int> neighbor(1);
        std::vector<float> squared_distance(1);
        for (const auto &point : aligned)
        {
            if (map_search_.nearestKSearch(point, 1, neighbor, squared_distance) == 1 &&
                squared_distance[0] <= inlier_distance * inlier_distance)
            {
                ++inliers;
                if (geometric_score)
                    support += 1.0 - squared_distance[0] / (inlier_distance * inlier_distance);
                const auto &target = map_search_.getInputCloud()->points[neighbor[0]];
                const float residual = (point.getVector3fMap() - target.getVector3fMap())
                                           .dot(target.getNormalVector3fMap());
                squared_error += residual * residual;
            }
        }
        const double overlap = static_cast<double>(inliers) / scan->size();
        if (inliers < min_points || overlap < min_overlap_)
        {
            RCLCPP_DEBUG(fastLioLogger(), "ICP match had %zu inliers and %.2f overlap.", inliers, overlap);
            return false;
        }
        const double rmse = std::sqrt(squared_error / inliers);
        RCLCPP_DEBUG(fastLioLogger(), "ICP match: overlap %.2f, point-to-plane RMSE %.3f m.", overlap, rmse);
        if (geometric_score)
            *geometric_score = support / scan->size();
        return rmse <= max_rmse_;
    }

    void verifyGlobalGuesses(const GlobalRelocalization::Poses &guesses, const rclcpp::Time &stamp,
                             const sensor_msgs::msg::PointCloud2 &cloud, const Eigen::Isometry3f &local_from_body)
    {
        const auto result = initial_alignment_.observe(global_view_, guesses,
            [this](const auto &scan, const auto &guess, auto &match, double &score) {
                return registerScan(scan, guess, match, &score);
            });
        if (result.samples == 0)
        {
            RCLCPP_WARN_THROTTLE(fastLioLogger(), steadyClock(), 5000,
                                 "No verified global candidate. Retrying in mapped space.");
            return;
        }
        if (result.ambiguous)
        {
            RCLCPP_INFO(fastLioLogger(), "Global relocalization ambiguous. Similar places remain; retrying.");
            return;
        }
        if (!result.map_from_local)
        {
            RCLCPP_INFO(fastLioLogger(), "Global relocalization awaiting confirmation from another scan (score %.2f).",
                        result.score);
            return;
        }

        // The search ran asynchronously. Verify the predicted pose against the
        // latest scan before publishing a fix or inserting a session keyframe.
        const Eigen::Isometry3f prediction = *result.map_from_local * local_from_body;
        Eigen::Isometry3f match;
        double score = 0.0;
        if (!registerScan(prepareScan(cloud), prediction, match, &score) ||
            score < 0.30 || !poseWithin(prediction, match, 0.35f, 0.16f))
        {
            RCLCPP_WARN(fastLioLogger(), "Current scan rejected the global pose. Retrying.");
            initial_alignment_.reset();
            return;
        }
        map_from_local_ = match * local_from_body.inverse();
        matches_ = required_matches;
        last_match_ = steadyClock().now();
        last_attempt_ = stamp;
        initial_alignment_.reset();
        publishStatus(true);
        RCLCPP_INFO(fastLioLogger(), "Global relocalization confirmed from %zu scans (score %.2f).",
                    result.samples, result.score);
    }

    void searchSavedMap(const sensor_msgs::msg::PointCloud2 &cloud, const rclcpp::Time &stamp,
                        const Eigen::Isometry3f &local_from_body)
    {
        const auto now = std::chrono::steady_clock::now();
        if (global_search_.valid())
        {
            if (global_search_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
                return;
            try
            {
                const auto guesses = global_search_.get();
                if (!discard_global_result_ && stamp.nanoseconds() > global_view_.stamp_ns)
                    verifyGlobalGuesses(guesses, stamp, cloud, local_from_body);
            }
            catch (const std::exception &error)
            {
                RCLCPP_WARN(fastLioLogger(), "Global search failed: %s", error.what());
            }
            discard_global_result_ = false;
            next_global_attempt_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
            return;
        }
        if (!local_up_ || now < next_global_attempt_ || !initial_alignment_.ready(local_from_body, stamp.nanoseconds()))
            return;
        const auto scan = prepareScan(cloud);
        if (scan->size() < min_points)
            return;
        global_view_ = {scan, local_from_body, stamp.nanoseconds()};
        const Eigen::Vector3f body_up = local_from_body.linear().transpose() * *local_up_;
        RCLCPP_INFO_THROTTLE(fastLioLogger(), steadyClock(), 5000,
                            "Searching the saved map for the current scan.");
        global_search_ = std::async(std::launch::async, [search = global_relocalization_, scan, body_up]()
        {
            return search->search(scan, body_up);
        });
    }

    void receiveScan(const nav_msgs::msg::Odometry::ConstSharedPtr &odom, const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud)
    {
        const rclcpp::Time stamp(odom->header.stamp);
        Eigen::Isometry3f local_from_body;
        if (odom->header.frame_id != local_frame || odom->child_frame_id != body_frame ||
            cloud->header.frame_id != body_frame || stamp.nanoseconds() == 0 ||
            !readPose(odom->pose.pose, local_from_body))
            return;
        Eigen::Isometry3f local_from_pose = local_from_body;
        if (!extension_ || pending_initial_pose_)
        {
            Eigen::Isometry3f body_from_pose;
            if (!bodyFromPose(stamp, body_from_pose))
                return;
            local_from_pose = local_from_body * body_from_pose;
        }
        const bool manual_guess = pending_initial_pose_;
        if (manual_guess)
        {
            map_from_local_ = initial_pose_ * local_from_pose.inverse();
            pending_initial_pose_ = false;
        }

        checkTimeout();
        const bool finding_start = extension_ && !extension_->alignment();
        if (finding_start && matches_ == 0 && !manual_guess)
        {
            searchSavedMap(*cloud, stamp, local_from_body);
            if (!valid_)
                return;
        }
        std::optional<Eigen::Isometry3f> map_match;
        if (last_attempt_.nanoseconds() == 0 || stamp < last_attempt_ ||
            (stamp - last_attempt_).seconds() >= registration_period_)
        {
            last_attempt_ = stamp;
            Eigen::Isometry3f match;
            const auto &alignment = extension_ && extension_->alignment() ? *extension_->alignment() : map_from_local_;
            if (registerScan(prepareScan(*cloud), alignment * local_from_body, match))
            {
                const Eigen::Isometry3f correction = match * local_from_body.inverse();
                if (!valid_ && matches_ > 0 && !poseWithin(map_from_local_, correction, 0.3f, 0.15f))
                    matches_ = 0;
                if (extension_ && extension_->alignment())
                    map_match = match;
                else
                    map_from_local_ = correction;
                last_match_ = steadyClock().now();
                if (!valid_ && ++matches_ >= required_matches)
                {
                    publishStatus(true);
                    RCLCPP_INFO(fastLioLogger(), "Map localization established. Publishing %s for %s.",
                                extension_ ? "/Odometry" : "/localization/pose",
                                extension_ ? body_frame : pose_frame_.c_str());
                }
            }
            else if (!valid_)
            {
                matches_ = 0;
                RCLCPP_WARN_THROTTLE(fastLioLogger(), steadyClock(), 5000, "%s",
                                     finding_start ? "The initial map alignment could not be confirmed. Retrying global relocalization." :
                                     "Scan could not be verified in the saved map. If starting at a different location, provide /initialpose.");
            }
        }
        checkTimeout();
        if (extension_)
        {
            extendScan(*cloud, *odom, stamp, local_from_body, map_match);
            return;
        }
        if (!valid_)
            return;

        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = stamp;
        pose.header.frame_id = map_frame;
        pose.pose = toPose(map_from_local_ * local_from_pose);
        pose_pub_->publish(pose);

        publishMapTransform(stamp, map_from_local_);
    }

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    std::unique_ptr<MapExtension> extension_;
    std::unique_ptr<SessionGraph> session_;
    std::optional<Eigen::Vector3f> local_up_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr gravity_sub_;
    std::shared_ptr<GlobalRelocalization> global_relocalization_;
    std::future<GlobalRelocalization::Poses> global_search_;
    std::chrono::steady_clock::time_point next_global_attempt_{};
    InitialAlignment::View global_view_;
    InitialAlignment initial_alignment_;
    bool discard_global_result_ = false;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr extension_map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr extension_odometry_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr extension_path_pub_;
    nav_msgs::msg::Path extension_path_;
    rclcpp::TimerBase::SharedPtr extension_timer_;
    std::optional<size_t> published_extension_keyframes_;
    rclcpp::Time last_extended_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::TimerBase::SharedPtr watchdog_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> cloud_sub_;
    message_filters::TimeSynchronizer<nav_msgs::msg::Odometry, sensor_msgs::msg::PointCloud2> synchronizer_;
    Registration coarse_icp_, fine_icp_;
    pcl::KdTreeFLANN<pcl::PointNormal> map_search_;
    Eigen::Isometry3f map_from_pcd_ = Eigen::Isometry3f::Identity();
    Eigen::Isometry3f map_from_local_ = Eigen::Isometry3f::Identity();
    Eigen::Isometry3f initial_pose_ = Eigen::Isometry3f::Identity();
    std::string pose_frame_;
    double voxel_size_, registration_period_, match_timeout_, min_overlap_, max_rmse_;
    rclcpp::Time last_match_{0, 0, RCL_STEADY_TIME};
    rclcpp::Time last_attempt_{0, 0, RCL_ROS_TIME};
    int matches_ = 0;
    bool valid_ = false;
    bool pending_initial_pose_ = false;
};
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        const auto node = std::make_shared<MapLocalization>();
        rclcpp::spin(node);
        node->saveExtension();
    }
    catch (const std::exception &error)
    {
        RCLCPP_FATAL(fastLioLogger(), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
