#include "mapExtension.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <pcl/common/io.h>
#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>

namespace fs = std::filesystem;

namespace
{
class FileDescriptor
{
public:
    FileDescriptor(int fd, const char *error) : fd_(fd)
    {
        if (fd_ < 0)
            throw std::system_error(errno, std::generic_category(), error);
    }
    ~FileDescriptor() { close(fd_); }
    FileDescriptor(const FileDescriptor &) = delete;
    FileDescriptor &operator=(const FileDescriptor &) = delete;
    int get() const { return fd_; }

private:
    int fd_;
};

struct stat fileVersion(const fs::path &path)
{
    struct stat version{};
    if (stat(path.c_str(), &version) != 0)
        throw std::system_error(errno, std::generic_category(), "Cannot inspect PCD " + path.string());
    return version;
}

bool sameVersion(const struct stat &a, const struct stat &b)
{
    return a.st_dev == b.st_dev && a.st_ino == b.st_ino && a.st_size == b.st_size &&
           a.st_mtim.tv_sec == b.st_mtim.tv_sec && a.st_mtim.tv_nsec == b.st_mtim.tv_nsec &&
           a.st_ctim.tv_sec == b.st_ctim.tv_sec && a.st_ctim.tv_nsec == b.st_ctim.tv_nsec;
}

std::optional<size_t> floatFieldOffset(const pcl::PCLPointCloud2 &cloud, const char *name)
{
    const int index = pcl::getFieldIndex(cloud, name);
    if (index < 0)
        return std::nullopt;
    const auto &field = cloud.fields[index];
    if (field.datatype != pcl::PCLPointField::FLOAT32 || field.count != 1 ||
        field.offset > cloud.point_step || cloud.point_step - field.offset < sizeof(float))
        return std::nullopt;
    return field.offset;
}

void writeCheckpoint(const fs::path &output, const pcl::PCLPointCloud2 &pcd,
                     const Eigen::Vector4f &origin, const Eigen::Quaternionf &orientation,
                     const SessionGraph::Snapshot &session, const struct stat *permissions,
                     const std::function<void()> &checkOutput)
{
    const auto parent = output.parent_path();
    fs::create_directories(parent);
    const std::string pattern = output.string() + ".tmp-XXXXXX";
    std::vector<char> name(pattern.begin(), pattern.end());
    name.push_back('\0');
    const FileDescriptor file(mkstemp(name.data()), "Cannot create a temporary map file");
    try
    {
        if (pcl::PCDWriter().writeBinary(name.data(), pcd, origin, orientation) != 0)
            throw std::runtime_error("Failed to write the map PCD.");
        const auto mode = permissions ? permissions->st_mode & 0777 : 0644;
        if (fchmod(file.get(), mode) != 0 || fsync(file.get()) != 0)
            throw std::system_error(errno, std::generic_category(), "Cannot flush the map PCD");

        const FileDescriptor directory(open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC),
                                       "Cannot open the map output directory");
        if (flock(directory.get(), LOCK_EX) != 0)
            throw std::system_error(errno, std::generic_category(), "Cannot lock the map output directory");
        checkOutput();
        fs::path previous;
        if (fs::exists(output) && fs::exists(fs::path(output.string() + ".sessions")))
            previous = SessionGraph::checkpointFor(output);
        // Publish the checkpoint first. Its name is bound to the new PCD contents.
        const auto next = SessionGraph::stageSave(session, name.data(), output);
        fs::rename(name.data(), output);
        if (fsync(directory.get()) != 0)
            throw std::system_error(errno, std::generic_category(), "Cannot flush the map directory");
        if (!previous.empty() && previous != next)
        {
            std::error_code ignored;
            fs::remove(previous, ignored);
        }
    }
    catch (...)
    {
        std::error_code ignored;
        fs::remove(name.data(), ignored);
        throw;
    }
}
}

MapExtension::MapExtension(const Eigen::Isometry3f &map_from_pcd, double voxel_size,
                           fs::path reference_path, fs::path output_path)
    : map_from_pcd_(map_from_pcd), voxel_size_(voxel_size),
      reference_path_(fs::canonical(reference_path)),
      output_path_(output_path.empty() ? reference_path_ : fs::weakly_canonical(fs::absolute(output_path))),
      reference_version_(fileVersion(reference_path_))
{
    if (!std::isfinite(voxel_size_) || voxel_size_ <= 0 || !output_path_.has_filename())
        throw std::invalid_argument("An extension requires a positive voxel size and an output PCD path.");
    checkDestination();

    int pcd_version;
    if (pcl::PCDReader().read(reference_path_.string(), reference_pcd_,
                              pcd_origin_, pcd_orientation_, pcd_version) < 0)
        throw std::runtime_error("Cannot load PCD map: " + reference_path_.string());
    if (!sameVersion(reference_version_, fileVersion(reference_path_)))
        throw std::runtime_error("The reference PCD changed while it was being read. Reload the map.");
    const auto bytes_per_row = static_cast<uint64_t>(reference_pcd_.width) * reference_pcd_.point_step;
    if (bytes_per_row == 0 || bytes_per_row != reference_pcd_.row_step ||
        bytes_per_row * reference_pcd_.height != reference_pcd_.data.size())
        throw std::runtime_error("The reference PCD has an invalid point layout.");
    const std::array<const char *, 3> axes{"x", "y", "z"};
    for (size_t axis = 0; axis < axes.size(); ++axis)
    {
        const auto offset = floatFieldOffset(reference_pcd_, axes[axis]);
        if (!offset)
            throw std::runtime_error("The reference PCD requires float32 XYZ fields.");
        xyz_offsets_[axis] = *offset;
    }
    intensity_offset_ = floatFieldOffset(reference_pcd_, "intensity");

    merged_.reserve(referenceRecords());
    for (size_t i = 0; i < referenceRecords(); ++i)
    {
        const auto point = referencePoint(i);
        if (pcl::isFinite(point))
            merged_.push_back(point);
    }
    reference_size_ = merged_.size();
}

void MapExtension::anchor(const Eigen::Isometry3f &map_from_local)
{
    map_from_local_ = map_from_local;
}

std::optional<SessionGraph::Snapshot> MapExtension::loadSession() const
{
    auto session = SessionGraph::load(reference_path_);
    if (!sameVersion(reference_version_, fileVersion(reference_path_)) ||
        (session && session->legacy_points > referenceRecords()))
        throw std::runtime_error("The keyframe checkpoint does not match the reference PCD.");
    return session;
}

void MapExtension::rebuild(const SessionGraph::Snapshot &session)
{
    if (session.legacy_points > referenceRecords())
        throw std::runtime_error("The session checkpoint has more legacy points than the reference map.");
    legacy_records_ = session.legacy_points;
    merged_.clear();
    occupied_.clear();
    for (size_t i = 0; i < legacy_records_; ++i)
    {
        const auto point = referencePoint(i);
        if (const auto voxel = voxelAt(point))
        {
            merged_.push_back(point);
            occupied_.insert(*voxel);
        }
    }
    reference_size_ = merged_.size();
    for (const auto &frame : session.frames)
        addScan(*frame.scan, frame.pose);
}

pcl::PointXYZI MapExtension::referencePoint(size_t index) const
{
    const auto *record = reference_pcd_.data.data() + index * reference_pcd_.point_step;
    pcl::PointXYZI point;
    for (size_t axis = 0; axis < xyz_offsets_.size(); ++axis)
        std::memcpy(&point.getVector3fMap()[axis], record + xyz_offsets_[axis], sizeof(float));
    point.intensity = 0.0f;
    if (intensity_offset_)
        std::memcpy(&point.intensity, record + *intensity_offset_, sizeof(float));
    if (!std::isfinite(point.intensity))
        point.intensity = 0.0f;
    return point;
}

void MapExtension::addScan(const Scan &scan, const Eigen::Isometry3f &pcd_from_body)
{
    for (const auto &point : scan)
    {
        if (!pcl::isFinite(point))
            continue;
        pcl::PointXYZI transformed;
        transformed.getVector3fMap() = pcd_from_body * point.getVector3fMap();
        transformed.intensity = std::isfinite(point.intensity) ? point.intensity : 0.0f;
        if (const auto voxel = voxelAt(transformed); voxel && occupied_.insert(*voxel).second)
            merged_.push_back(transformed);
    }
}

MapExtension::Cloud MapExtension::cloudInPcdFrame() const
{
    Cloud xyz;
    pcl::copyPointCloud(merged_, xyz);
    return xyz;
}

MapExtension::Scan MapExtension::displayCloud() const
{
    Scan display;
    pcl::transformPointCloud(merged_, display, map_from_pcd_.matrix());
    return display;
}

size_t MapExtension::VoxelHash::operator()(const Voxel &voxel) const
{
    size_t hash = 0;
    for (const auto coordinate : voxel)
        hash ^= std::hash<int64_t>{}(coordinate) + 0x9e3779b9U + (hash << 6) + (hash >> 2);
    return hash;
}

std::optional<MapExtension::Voxel> MapExtension::voxelAt(const pcl::PointXYZI &point) const
{
    Voxel voxel;
    constexpr double limit = 0x1p63;
    for (size_t axis = 0; axis < voxel.size(); ++axis)
    {
        const double coordinate = std::floor(point.getVector3fMap()[axis] / voxel_size_);
        if (!std::isfinite(coordinate) || coordinate < -limit || coordinate >= limit)
            return std::nullopt;
        voxel[axis] = static_cast<int64_t>(coordinate);
    }
    return voxel;
}

void MapExtension::checkDestination() const
{
    if (output_path_ != reference_path_ && fs::exists(output_path_) &&
        fs::equivalent(reference_path_, output_path_))
        throw std::invalid_argument("Use the reference PCD path directly to update it, or select a separate file.");
}

pcl::PCLPointCloud2 MapExtension::mergedPcd() const
{
    pcl::PCLPointCloud2 output = reference_pcd_;
    const auto original_bytes = legacy_records_ * output.point_step;
    const auto original_points = original_bytes / output.point_step;
    const auto added_points = merged_.size() - reference_size_;
    const auto max_points = std::numeric_limits<uint32_t>::max() / output.point_step;
    if (original_points > max_points || added_points > max_points - original_points)
        throw std::runtime_error("The extended map exceeds the size supported by a single PCD row.");
    output.width = static_cast<uint32_t>(original_points + added_points);
    output.height = 1;
    output.row_step = output.width * output.point_step;
    output.data.resize(original_bytes);
    output.data.resize(output.row_step, 0);
    for (size_t i = 0; i < added_points; ++i)
    {
        auto *record = output.data.data() + original_bytes + i * output.point_step;
        const auto &point = merged_[reference_size_ + i];
        for (size_t axis = 0; axis < xyz_offsets_.size(); ++axis)
        {
            const float coordinate = point.getVector3fMap()[axis];
            std::memcpy(record + xyz_offsets_[axis], &coordinate, sizeof(coordinate));
        }
        if (intensity_offset_)
            std::memcpy(record + *intensity_offset_, &point.intensity, sizeof(float));
    }
    return output;
}

void MapExtension::save(const SessionGraph::Snapshot &session)
{
    rebuild(session);
    const bool write_back = output_path_ == reference_path_;
    writeCheckpoint(output_path_, mergedPcd(), pcd_origin_, pcd_orientation_, session,
        write_back ? &reference_version_ : nullptr, [&] {
        checkDestination();
        if (!sameVersion(reference_version_, fileVersion(reference_path_)))
            throw std::runtime_error("The reference PCD changed during extension. Reload it before saving.");
    });
}

void MapExtension::saveInitialMap(const fs::path &path, const pcl::PCLPointCloud2 &pcd,
                                  const SessionGraph::Snapshot &session)
{
    // PCL 1.10 writes binary padding from field offsets in their supplied order.
    // PointXYZINormal registers intensity before normals despite its later offset.
    auto ordered = pcd;
    std::sort(ordered.fields.begin(), ordered.fields.end(),
              [](const auto &left, const auto &right) { return left.offset < right.offset; });
    writeCheckpoint(fs::absolute(path), ordered, Eigen::Vector4f::Zero(), Eigen::Quaternionf::Identity(),
                    session, nullptr, [] {});
}
