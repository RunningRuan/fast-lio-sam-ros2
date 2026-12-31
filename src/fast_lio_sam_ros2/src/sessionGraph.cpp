#include "sessionGraph.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <type_traits>
#include <fcntl.h>
#include <unistd.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace fs = std::filesystem;

namespace
{
constexpr uint64_t format_version = 0x314e4f4953534553ULL;
constexpr std::array<double, 6> odom_sigmas{0.02, 0.02, 0.03, 0.07, 0.07, 0.07};
constexpr std::array<double, 6> loop_sigmas{0.04, 0.04, 0.05, 0.12, 0.12, 0.12};

std::string fingerprint(const fs::path &pcd)
{
    std::ifstream file(pcd, std::ios::binary);
    if (!file)
        throw std::runtime_error("Cannot open " + pcd.string());
    uint64_t hash = 14695981039346656037ULL;
    std::array<char, 65536> bytes;
    while (file.read(bytes.data(), bytes.size()) || file.gcount())
        for (std::streamsize i = 0; i < file.gcount(); ++i)
            hash = (hash ^ static_cast<unsigned char>(bytes[i])) * 1099511628211ULL;
    if (file.bad())
        throw std::runtime_error("Cannot read " + pcd.string());
    std::ostringstream hex;
    hex << std::hex << std::setw(16) << std::setfill('0') << hash;
    return hex.str();
}

fs::path checkpoint(const fs::path &pcd, const std::string &hash)
{
    return fs::path(pcd.string() + ".sessions") / (hash + ".bin");
}

void syncPath(const fs::path &path, int flags = 0)
{
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | flags);
    if (fd < 0)
        throw std::system_error(errno, std::generic_category(), "Cannot open " + path.string());
    const int error = fsync(fd) == 0 ? 0 : errno;
    close(fd);
    if (error)
        throw std::system_error(error, std::generic_category(), "Cannot flush " + path.string());
}

template<class T>
void put(std::ostream &out, const T &value)
{
    static_assert(std::is_trivially_copyable_v<T>);
    out.write(reinterpret_cast<const char *>(&value), sizeof(value));
}

template<class T>
T take(std::istream &in)
{
    static_assert(std::is_trivially_copyable_v<T>);
    T value;
    if (!in.read(reinterpret_cast<char *>(&value), sizeof(value)))
        throw std::runtime_error("Truncated FAST-LIO session checkpoint.");
    return value;
}

void putPose(std::ostream &out, const Eigen::Isometry3f &pose)
{
    const Eigen::Quaternionf q(pose.linear());
    put(out, std::array<float, 7>{pose.translation().x(), pose.translation().y(),
                                  pose.translation().z(), q.x(), q.y(), q.z(), q.w()});
}

Eigen::Isometry3f takePose(std::istream &in)
{
    const auto values = take<std::array<float, 7>>(in);
    Eigen::Quaternionf q(values[6], values[3], values[4], values[5]);
    const Eigen::Vector3f t(values[0], values[1], values[2]);
    if (!t.allFinite() || !q.coeffs().allFinite() || !(q.norm() > 0.5f && q.norm() < 1.5f))
        throw std::runtime_error("Invalid pose in FAST-LIO session checkpoint.");
    Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    pose.linear() = q.normalized().toRotationMatrix();
    pose.translation() = t;
    return pose;
}

gtsam::Pose3 toGtsam(const Eigen::Isometry3f &pose)
{
    return gtsam::Pose3(gtsam::Rot3(pose.linear().cast<double>()), pose.translation().cast<double>());
}

void addFactor(gtsam::NonlinearFactorGraph &graph, const SessionGraph::Factor &factor)
{
    const Eigen::Map<const Eigen::Matrix<double, 6, 1>> sigmas(factor.sigmas.data());
    gtsam::SharedNoiseModel noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    if (factor.robust)
        noise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), noise);
    if (factor.from == SessionGraph::fixed_map)
        graph.add(gtsam::PriorFactor<gtsam::Pose3>(factor.to, toGtsam(factor.measurement), noise));
    else
        graph.add(gtsam::BetweenFactor<gtsam::Pose3>(
            factor.from, factor.to, toGtsam(factor.measurement), noise));
}

// Read a rotation-invariant ring key from a gravity-levelled Scan Context grid.
// The fixed-size key is used to order nearby reference keyframes before geometry checks.
SessionGraph::Descriptor describe(const SessionGraph::Scan &scan, const Eigen::Vector3f &up)
{
    constexpr int sectors = 60;
    constexpr float radius = 24.0f;
    constexpr float two_pi = 6.283185307179586f;
    std::array<std::array<float, sectors>, 20> cells{};
    const Eigen::Quaternionf level = Eigen::Quaternionf::FromTwoVectors(up, Eigen::Vector3f::UnitZ());
    for (const auto &p : scan)
    {
        const Eigen::Vector3f point = level * p.getVector3fMap();
        const float distance = point.head<2>().norm();
        if (distance >= radius || distance < 0.6f)
            continue;
        const auto ring = std::min(19, static_cast<int>(distance / radius * 20));
        const float angle = std::atan2(point.y(), point.x()) + 0.5f * two_pi;
        const auto sector = std::min(sectors - 1, static_cast<int>(angle / two_pi * sectors));
        auto &cell = cells[ring][sector];
        cell = std::max(cell, std::clamp(point.z() + 2.0f, 0.1f, 4.0f));
    }
    SessionGraph::Descriptor key{};
    for (size_t ring = 0; ring < key.size(); ++ring)
        for (const auto cell : cells[ring])
            key[ring] += cell / sectors;
    return key;
}
}

fs::path SessionGraph::checkpointFor(const fs::path &pcd)
{
    return checkpoint(pcd, fingerprint(pcd));
}

std::optional<SessionGraph::Snapshot> SessionGraph::load(const fs::path &pcd)
{
    // Ordinary legacy PCDs have no sibling checkpoint directory.
    if (!fs::exists(fs::path(pcd.string() + ".sessions")))
        return std::nullopt;
    const auto path = checkpointFor(pcd);
    if (!fs::exists(path))
        return std::nullopt;
    std::ifstream in(path, std::ios::binary);
    if (take<uint64_t>(in) != format_version)
        throw std::runtime_error("Unsupported FAST-LIO session checkpoint: " + path.string());

    Snapshot result;
    const auto up = take<std::array<float, 3>>(in);
    result.up = Eigen::Vector3f(up[0], up[1], up[2]);
    if (!result.up.allFinite() || !(result.up.norm() > 0.5f && result.up.norm() < 1.5f))
        throw std::runtime_error("Invalid gravity in FAST-LIO session checkpoint.");
    result.up.normalize();
    result.legacy_points = take<uint64_t>(in);
    const auto frames = take<uint64_t>(in);
    const auto factors = take<uint64_t>(in);
    const auto bytes = fs::file_size(path);
    if (frames > bytes / 116 || factors > bytes / 93)
        throw std::runtime_error("Invalid record count in FAST-LIO session checkpoint.");
    result.frames.reserve(frames);
    result.factors.reserve(factors);
    for (uint64_t i = 0; i < frames; ++i)
    {
        const auto pose = takePose(in);
        const auto descriptor = take<Descriptor>(in);
        if (std::any_of(descriptor.begin(), descriptor.end(), [](float value) { return !std::isfinite(value); }))
            throw std::runtime_error("Invalid descriptor in FAST-LIO session checkpoint.");
        const auto length = take<uint64_t>(in);
        if (!length || length > bytes / 16)
            throw std::runtime_error("Invalid cloud size in FAST-LIO session checkpoint.");
        Scan::Ptr scan(new Scan);
        for (uint64_t p = 0; p < length; ++p)
        {
            const auto xyz = take<std::array<float, 4>>(in);
            pcl::PointXYZI point;
            point.x = xyz[0];
            point.y = xyz[1];
            point.z = xyz[2];
            point.intensity = xyz[3];
            if (!pcl::isFinite(point))
                throw std::runtime_error("Non-finite cloud in FAST-LIO session checkpoint.");
            scan->push_back(point);
        }
        result.frames.push_back({pose, scan, descriptor});
    }
    for (uint64_t i = 0; i < factors; ++i)
    {
        Factor factor;
        factor.from = take<uint64_t>(in);
        factor.to = take<uint64_t>(in);
        factor.measurement = takePose(in);
        factor.sigmas = take<decltype(factor.sigmas)>(in);
        factor.robust = take<uint8_t>(in) != 0;
        if (factor.to >= frames || (factor.from != fixed_map && factor.from >= frames) ||
            std::any_of(factor.sigmas.begin(), factor.sigmas.end(),
                        [](double sigma) { return !(std::isfinite(sigma) && sigma > 0); }))
            throw std::runtime_error("Invalid factor in FAST-LIO session checkpoint.");
        result.factors.push_back(factor);
    }
    if (in.peek() != std::char_traits<char>::eof())
        throw std::runtime_error("Unexpected data after FAST-LIO session checkpoint.");
    return result;
}

fs::path SessionGraph::stageSave(const Snapshot &snapshot, const fs::path &staged_pcd, const fs::path &output_pcd)
{
    const auto path = checkpoint(output_pcd, fingerprint(staged_pcd));
    fs::create_directories(path.parent_path());
    auto temporary = path;
    temporary += ".tmp";
    try
    {
        std::ofstream out;
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.open(temporary, std::ios::binary | std::ios::trunc);
        put(out, format_version);
        put(out, std::array<float, 3>{snapshot.up.x(), snapshot.up.y(), snapshot.up.z()});
        put(out, snapshot.legacy_points);
        put(out, static_cast<uint64_t>(snapshot.frames.size()));
        put(out, static_cast<uint64_t>(snapshot.factors.size()));
        for (const auto &frame : snapshot.frames)
        {
            if (frame.scan->empty())
                throw std::runtime_error("Cannot save a session with an empty keyframe.");
            putPose(out, frame.pose);
            put(out, frame.descriptor);
            put(out, static_cast<uint64_t>(frame.scan->size()));
            for (const auto &p : *frame.scan)
                put(out, std::array<float, 4>{p.x, p.y, p.z, p.intensity});
        }
        for (const auto &factor : snapshot.factors)
        {
            put(out, factor.from);
            put(out, factor.to);
            putPose(out, factor.measurement);
            put(out, factor.sigmas);
            put(out, static_cast<uint8_t>(factor.robust));
        }
        out.close();
        syncPath(temporary);
        fs::rename(temporary, path);
        syncPath(path.parent_path(), O_DIRECTORY);
    }
    catch (...)
    {
        std::error_code ignored;
        fs::remove(temporary, ignored);
        throw;
    }
    return path;
}

SessionGraph::Keyframe SessionGraph::makeKeyframe(const Eigen::Isometry3f &pose,
    const Scan::ConstPtr &scan, const Eigen::Vector3f &up, float voxel_size)
{
    Scan::Ptr finite(new Scan);
    finite->reserve(scan->size());
    for (auto point : *scan)
    {
        if (!pcl::isFinite(point))
            continue;
        if (!std::isfinite(point.intensity))
            point.intensity = 0.0f;
        finite->push_back(point);
    }
    Scan::Ptr downsampled(new Scan);
    pcl::VoxelGrid<pcl::PointXYZI> filter;
    filter.setLeafSize(voxel_size, voxel_size, voxel_size);
    filter.setInputCloud(finite);
    filter.filter(*downsampled);
    return {pose, downsampled, describe(*downsampled, pose.linear().transpose() * up)};
}

struct SessionGraph::Impl
{
    Impl(Snapshot old, float leaf)
        : snapshot(std::move(old)), historical(snapshot.frames), voxel(leaf)
    {
        resetOptimizer();
    }

    void resetOptimizer()
    {
        gtsam::ISAM2Params params;
        params.relinearizeThreshold = 0.025;
        params.relinearizeSkip = 1;
        optimizer = std::make_unique<gtsam::ISAM2>(params);
        if (snapshot.frames.empty())
            return;
        gtsam::NonlinearFactorGraph graph;
        gtsam::Values initial;
        graph.add(gtsam::PriorFactor<gtsam::Pose3>(0, toGtsam(snapshot.frames.front().pose),
                                                  gtsam::noiseModel::Isotropic::Sigma(6, 1e-5)));
        for (size_t i = 0; i < snapshot.frames.size(); ++i)
            initial.insert(i, toGtsam(snapshot.frames[i].pose));
        for (const auto &factor : snapshot.factors)
            addFactor(graph, factor);
        optimizer->update(graph, initial);
    }

    std::optional<size_t> matchingReference(const Keyframe &frame, const Eigen::Isometry3f &match) const
    {
        std::vector<std::pair<float, size_t>> nearby;
        for (size_t i = 0; i < historical.size(); ++i)
        {
            const float distance = (historical[i].pose.translation() - match.translation()).norm();
            if (distance > 3.0f)
                continue;
            const auto &key = historical[i].descriptor;
            float descriptor_distance = 0.0f;
            for (size_t j = 0; j < key.size(); ++j)
                descriptor_distance += std::abs(key[j] - frame.descriptor[j]);
            nearby.emplace_back(distance + 0.2f * descriptor_distance, i);
        }
        const size_t candidates = std::min<size_t>(3, nearby.size());
        std::partial_sort(nearby.begin(), nearby.begin() + candidates, nearby.end());
        for (size_t i = 0; i < candidates; ++i)
        {
            const size_t index = nearby[i].second;
            const auto &previous = historical[index];
            const Eigen::Isometry3f previous_from_body = previous.pose.inverse() * match;
            pcl::KdTreeFLANN<pcl::PointXYZI> tree;
            tree.setInputCloud(previous.scan);
            std::vector<int> indices(1);
            std::vector<float> dist(1);
            size_t inliers = 0, sampled = 0;
            const size_t step = std::max<size_t>(1, frame.scan->size() / 400);
            for (size_t j = 0; j < frame.scan->size(); j += step)
            {
                auto point = (*frame.scan)[j];
                point.getVector3fMap() = previous_from_body * Eigen::Vector3f(point.getVector3fMap());
                if (tree.nearestKSearch(point, 1, indices, dist) && dist[0] < 0.35f * 0.35f)
                    ++inliers;
                ++sampled;
            }
            if (inliers >= 30 && inliers >= 0.25 * sampled)
                return index;
        }
        return std::nullopt;
    }

    Snapshot snapshot;
    const std::vector<Keyframe> historical;
    const float voxel;
    std::unique_ptr<gtsam::ISAM2> optimizer;
    std::optional<Eigen::Isometry3f> previous_local;
    size_t cross_factors = 0;
};

SessionGraph::SessionGraph(Snapshot reference, float voxel) : impl_(std::make_unique<Impl>(std::move(reference), voxel)) {}
SessionGraph::~SessionGraph() = default;

bool SessionGraph::addKeyframe(const Scan &scan, const Eigen::Isometry3f &local,
    const Eigen::Isometry3f &prediction, const std::optional<Eigen::Isometry3f> &match)
{
    auto &state = *impl_;
    if (state.previous_local)
    {
        const Eigen::Isometry3f delta = state.previous_local->inverse() * local;
        if (delta.translation().norm() < (match ? 0.18f : 0.25f) &&
            Eigen::AngleAxisf(delta.linear()).angle() < 0.12f)
            return false;
    }
    else if (!match)
    {
        return false;
    }

    const uint64_t id = state.snapshot.frames.size();
    auto frame = makeKeyframe(prediction, scan.makeShared(), state.snapshot.up, state.voxel);
    if (frame.scan->size() < 50)
        return false;
    std::vector<Factor> factors;
    if (state.previous_local)
        factors.push_back({id - 1, id, state.previous_local->inverse() * local, odom_sigmas});
    bool inter_session = false;
    if (match)
    {
        const auto old = state.matchingReference(frame, *match);
        if (old)
        {
            factors.push_back({*old, id, state.historical[*old].pose.inverse() * *match, loop_sigmas, true});
            inter_session = true;
        }
        else if (!state.previous_local || state.snapshot.legacy_points)
        {
            factors.push_back({fixed_map, id, *match, loop_sigmas, state.previous_local.has_value()});
        }
    }

    gtsam::Values initial;
    initial.insert(id, toGtsam(prediction));
    gtsam::NonlinearFactorGraph graph;
    for (const auto &factor : factors)
        addFactor(graph, factor);
    try
    {
        state.optimizer->update(graph, initial);
        if (match)
            state.optimizer->update();
        frame.pose.matrix() = state.optimizer->calculateEstimate<gtsam::Pose3>(id).matrix().cast<float>();
    }
    catch (...)
    {
        state.resetOptimizer();
        throw;
    }
    state.snapshot.frames.push_back(std::move(frame));
    state.snapshot.factors.insert(state.snapshot.factors.end(), factors.begin(), factors.end());
    state.previous_local = local;
    state.cross_factors += inter_session;
    return true;
}

const Eigen::Isometry3f &SessionGraph::latestPose() const { return impl_->snapshot.frames.back().pose; }
size_t SessionGraph::newKeyframes() const { return impl_->snapshot.frames.size() - impl_->historical.size(); }
size_t SessionGraph::newLoopFactors() const { return impl_->cross_factors; }

const SessionGraph::Snapshot &SessionGraph::estimate()
{
    const auto values = impl_->optimizer->calculateEstimate();
    for (size_t i = 0; i < impl_->snapshot.frames.size(); ++i)
        impl_->snapshot.frames[i].pose.matrix() = values.at<gtsam::Pose3>(i).matrix().cast<float>();
    return impl_->snapshot;
}
