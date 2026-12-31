#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>

#include <pcl/common/transforms.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>

#include "initialAlignment.hpp"
#include "mapExtension.hpp"

namespace
{
namespace fs = std::filesystem;
using Cloud = GlobalRelocalization::Cloud;

void require(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

Eigen::Isometry3f at(float x)
{
    Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    pose.translation().x() = x;
    return pose;
}

void testStationaryConsensus()
{
    InitialAlignment consensus;
    const auto verify = [](const auto &, const auto &guess, auto &match, double &score) {
        match = guess;
        score = 0.65;
        return true;
    };
    const auto query = [&](int seconds, const GlobalRelocalization::Poses &guesses) {
        return consensus.observe({{}, at(0), seconds * 1'000'000'000LL}, guesses, verify);
    };
    require(!query(1, {at(2)}).map_from_local, "Only one scan was used");
    require(!consensus.ready(at(0), 1'000'000'000) && !consensus.ready(at(0), 2'999'999'999),
            "Repeated or closely spaced stationary observations counted twice");
    require(consensus.ready(at(0.5f), 1'100'000'000), "Motion did not trigger a new query");
    require(query(3, {at(2)}).map_from_local.has_value(), "Stationary consensus failed");
    consensus.reset();
    for (int i : {1, 3, 5})
    {
        const auto result = query(i, {at(0), at(5)});
        require(result.ambiguous && !result.map_from_local, "Stationary ambiguity was accepted");
    }
    require(!query(7, {at(0)}).map_from_local, "A missing BBS alternative cleared ambiguity");
    consensus.reset();
    query(1, {at(0)});
    require(!query(3, {at(5)}).map_from_local, "A conflicting query confirmed the old pose");
    consensus.reset();
    query(1, {at(0)});
    query(3, {});
    require(!query(5, {at(0)}).map_from_local, "An empty search counted toward confirmation");
}

void testDistinctViewConsensus()
{
    InitialAlignment consensus;
    const auto verify = [](const Cloud::Ptr &cloud, const auto &guess, auto &match, double &score) {
        match = guess;
        score = 0.65;
        return cloud->front().z == 0.0f || guess.translation().x() < 4.0f;
    };
    for (int i = 0; i < 3; ++i)
    {
        const float x = 0.7f * i;
        Cloud::Ptr scan(new Cloud);
        scan->emplace_back(0.0f, 0.0f, 0.0f);
        const InitialAlignment::View view{scan, at(x), i * 1'000'000'000LL};
        const auto result = consensus.observe(view, {at(x + 5.0f), at(x)}, verify);
        require(result.ambiguous && !result.map_from_local, "A corridor alias was accepted");
        require(!consensus.ready(at(x + 0.05f), view.stamp_ns + 100'000'000), "Jitter triggered a new query");
    }
    Cloud::Ptr distinctive(new Cloud);
    distinctive->emplace_back(0.0f, 0.0f, 1.0f);
    const auto result = consensus.observe({distinctive, at(2.1f), 3'000'000'000}, {at(2.1f)}, verify);
    require(result.map_from_local && result.map_from_local->translation().norm() < 1e-4f,
            "A distinctive fourth scan did not resolve the alias");
}

SessionGraph::Scan::Ptr scene()
{
    auto scan = SessionGraph::Scan::Ptr(new SessionGraph::Scan);
    for (int i = 0; i < 23; ++i)
        for (int j = 0; j < 18; ++j)
        {
            pcl::PointXYZI p;
            p.x = -1.7f + i * 0.16f;
            p.y = -1.2f + j * 0.14f;
            p.z = 0.13f * ((i + j) % 4);
            p.intensity = 42.0f;
            if (j < 4 || i < 3 || j > 14 || (i > 14 && i < 18 && j > 8))
                scan->push_back(p);
        }
    return scan;
}

void testSearchEngines()
{
    Cloud::Ptr scan(new Cloud);
    pcl::copyPointCloud(*scene(), *scan);
    Cloud::Ptr map(new Cloud);
    for (float x : {0.0f, 5.0f})
    {
        Cloud copy;
        pcl::transformPointCloud(*scan, copy, at(x).matrix());
        *map += copy;
    }
    for (const std::string engine : {"bbs2d", "bbs3d"})
    {
        GlobalRelocalization search(map, Eigen::Vector3f::UnitZ(), Eigen::Vector3f::Zero(), engine);
        const auto hypotheses = search.search(scan, Eigen::Vector3f::UnitZ());
        for (float x : {0.0f, 5.0f})
            require(std::any_of(hypotheses.begin(), hypotheses.end(), [x](const auto &guess) {
                return (guess.translation() - at(x).translation()).norm() < 0.65f;
            }), (engine + " discarded one of the two close matches").c_str());
    }
}

struct TemporaryDirectory
{
    TemporaryDirectory()
    {
        auto pattern = (fs::temp_directory_path() / "fastlio-session-XXXXXX").string();
        if (!mkdtemp(pattern.data()))
            throw std::runtime_error("Cannot create a test directory");
        path = pattern;
    }
    ~TemporaryDirectory()
    {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
    fs::path path;
};

void testInitialMapWithNormals()
{
    const TemporaryDirectory temporary;
    const auto path = temporary.path / "filterGlobalMap.pcd";
    pcl::PointCloud<pcl::PointXYZINormal> cloud;
    for (float x : {1.0f, 2.0f})
    {
        pcl::PointXYZINormal point{};
        point.x = x;
        point.y = 3.0f;
        point.z = 4.0f;
        point.intensity = 42.0f;
        point.normal_z = 1.0f;
        point.curvature = 0.25f;
        cloud.push_back(point);
    }
    pcl::PCLPointCloud2 pcd;
    pcl::toPCLPointCloud2(cloud, pcd);
    SessionGraph::Snapshot session;
    session.up = Eigen::Vector3f::UnitZ();
    session.legacy_points = cloud.size();
    MapExtension::saveInitialMap(path, pcd, session);

    pcl::PointCloud<pcl::PointXYZINormal> loaded;
    require(pcl::io::loadPCDFile(path.string(), loaded) == 0 && loaded.size() == cloud.size(),
            "The initial PCD with normals could not be read");
    const auto &point = loaded.back();
    require(point.x == 2.0f && point.y == 3.0f && point.z == 4.0f && point.intensity == 42.0f &&
            point.normal_z == 1.0f && point.curvature == 0.25f,
            "The saved initial PCD changed point fields");
    MapExtension extension(at(0.0f), 0.2, path, {});
    const auto checkpoint = extension.loadSession();
    require(checkpoint && checkpoint->legacy_points == cloud.size(),
            "The saved initial PCD lost its checkpoint");
}

void testSaveReloadAndCrossSession()
{
    const TemporaryDirectory temporary;
    const auto path = temporary.path / "filterGlobalMap.pcd";
    const auto scan = scene();
    require(pcl::io::savePCDFileBinary(path.string(), *scan) == 0, "Cannot write legacy PCD");
    const Eigen::Isometry3f identity = at(0.0f);
    MapExtension legacy(identity, 0.2, path, {});
    require(!legacy.loadSession(), "Legacy PCD unexpectedly has a session");
    const auto legacy_display = legacy.displayCloud();
    require(legacy_display.size() == scan->size() && legacy_display.front().intensity == 42.0f,
            "The RViz cloud discarded intensity from the legacy PCD");
    SessionGraph::Snapshot base;
    base.up = Eigen::Vector3f::UnitZ();
    base.legacy_points = legacy.referenceRecords();
    SessionGraph first(std::move(base), 0.12f);
    require(!first.addKeyframe(*scan, identity, identity, std::nullopt),
            "A session was writable before the first verified pose");
    require(first.addKeyframe(*scan, identity, identity, identity), "Cannot anchor a legacy PCD");
    require(first.addKeyframe(*scan, at(0.8f), at(0.8f), std::nullopt),
            "Local odometry did not add a keyframe in new space");
    legacy.save(first.estimate());

    const auto older_checkpoint = SessionGraph::checkpointFor(path);
    require(fs::exists(older_checkpoint), "The first session has no checkpoint");
    MapExtension shared(identity, 0.2, path, {});
    const auto extended_display = shared.displayCloud();
    require(extended_display.size() > scan->size() && extended_display.back().intensity == 42.0f,
            "The RViz cloud discarded intensity from the added keyframes");
    auto loaded = shared.loadSession();
    require(loaded && loaded->frames.size() == 2 && loaded->legacy_points == scan->size(),
            "Keyframes or legacy point count did not reload");
    SessionGraph second(std::move(*loaded), 0.12f);
    require(second.addKeyframe(*scan, identity, identity, identity) && second.newLoopFactors() == 1,
            "A verified old keyframe did not produce a cross-session factor");
    require(second.addKeyframe(*scan, at(0.98f), at(0.98f), at(0.8f)) &&
            second.latestPose().translation().x() < 0.97f,
            "A second cross-session match did not correct the drifted odometry");
    require(second.addKeyframe(*scan, at(3.0f), at(3.0f), std::nullopt), "Cannot extend the second session");
    shared.save(second.estimate());

    const auto final = SessionGraph::load(path);
    require(final && final->frames.size() == 5 && final->factors.back().from == 3,
            "The latest checkpoint did not preserve graph edges");
    require(!fs::exists(older_checkpoint), "An obsolete checkpoint remained after replacement");
    SessionGraph third(*final, 0.12f);
    require(third.addKeyframe(*scan, at(0.0f), at(0.0f), at(0.0f)) && third.newLoopFactors() == 1,
            "The second save could not be resumed");
    bool stale_writer_rejected = false;
    try
    {
        legacy.save(first.estimate());
    }
    catch (const std::runtime_error &)
    {
        stale_writer_rejected = true;
    }
    require(stale_writer_rejected, "A stale session overwrote the latest map");
}
}

int main()
{
    try
    {
        testStationaryConsensus();
        testDistinctViewConsensus();
        testSearchEngines();
        testInitialMapWithNormals();
        testSaveReloadAndCrossSession();
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
