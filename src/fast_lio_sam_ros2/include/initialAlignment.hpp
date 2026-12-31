#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

#include "globalRelocalization.hpp"

inline bool poseWithin(const Eigen::Isometry3f &a, const Eigen::Isometry3f &b, float meters, float radians)
{
    return (a.translation() - b.translation()).norm() <= meters &&
           Eigen::AngleAxisf(a.linear().transpose() * b.linear()).angle() <= radians;
}

class InitialAlignment
{
public:
    struct View
    {
        GlobalRelocalization::Cloud::Ptr cloud;
        Eigen::Isometry3f local_from_body;
        int64_t stamp_ns;
    };
    struct Result
    {
        std::optional<Eigen::Isometry3f> map_from_local;
        double score = 0;
        size_t samples = 0;
        bool ambiguous = false;
    };

    // Use acquisition time so a stationary robot can confirm a fix in live runs and replays.
    bool ready(const Eigen::Isometry3f &pose, int64_t stamp_ns) const
    {
        if (!last_stamp_ns_)
            return true;
        if (stamp_ns <= *last_stamp_ns_)
            return false;
        constexpr float turn = 0.2617994f; // 15 degrees
        return stamp_ns - *last_stamp_ns_ >= 2'000'000'000 ||
               (last_pose_.translation() - pose.translation()).norm() >= 0.5f ||
               Eigen::AngleAxisf(last_pose_.linear().transpose() * pose.linear()).angle() >= turn;
    }

    void reset()
    {
        last_stamp_ns_.reset();
        previous_.clear();
        previous_ambiguous_ = false;
    }

    template<class Register>
    Result observe(const View &current, const GlobalRelocalization::Poses &guesses, Register register_scan)
    {
        if (!ready(current.local_from_body, current.stamp_ns))
            return {};
        last_stamp_ns_ = current.stamp_ns;
        last_pose_ = current.local_from_body;

        // Only a fresh global search can cast a vote. Recheck old alternatives
        // below so a missed BBS candidate cannot make a repeated corridor look unique.
        std::vector<Match> matches;
        const auto refine = [&](const Eigen::Isometry3f &guess) {
            Eigen::Isometry3f match;
            double score = 0.0;
            if (register_scan(current.cloud, guess, match, score) && score >= 0.30)
                matches.push_back({match * current.local_from_body.inverse(), score});
        };
        for (const auto &guess : guesses)
            refine(guess);
        if (matches.empty())
        {
            for (auto &old : previous_)
                old.samples = 0;
            return {};
        }
        const auto fresh = matches.size();
        for (const auto &old : previous_)
        {
            if (std::none_of(matches.begin(), matches.end(), [&](const auto &candidate) {
                    return poseWithin(old.map_from_local, candidate.map_from_local, 0.35f, 0.16f);
                }))
                refine(old.map_from_local * current.local_from_body);
        }

        // Compare map -> camera_init, compensating for motion between scans.
        for (size_t i = 0; i < fresh; ++i)
        {
            auto &candidate = matches[i];
            candidate.samples = 1;
            for (const auto &old : previous_)
            {
                if (poseWithin(old.map_from_local, candidate.map_from_local, 0.35f, 0.16f))
                    candidate.samples = std::max(candidate.samples, old.samples + 1);
            }
        }
        const auto by_score = [](const Match &a, const Match &b) { return a.score < b.score; };
        const Match best = *std::max_element(matches.begin(), matches.begin() + fresh, by_score);
        Result result;
        result.score = best.score;
        result.samples = best.samples;
        std::sort(matches.rbegin(), matches.rend(), by_score);
        previous_.clear();
        for (const auto &candidate : matches)
        {
            if (candidate.score < best.score - 0.06)
                break;
            if (!poseWithin(best.map_from_local, candidate.map_from_local, 0.35f, 0.16f))
                result.ambiguous = true;
            if (previous_.size() < 20 && std::none_of(previous_.begin(), previous_.end(), [&](const auto &other) {
                    return poseWithin(other.map_from_local, candidate.map_from_local, 0.22f, 0.12f);
                }))
                previous_.push_back(candidate);
        }
        if (!result.ambiguous && result.samples >= (previous_ambiguous_ ? 3u : 2u))
            result.map_from_local = best.map_from_local;
        previous_ambiguous_ = result.ambiguous;
        return result;
    }

private:
    struct Match
    {
        Eigen::Isometry3f map_from_local;
        double score;
        size_t samples = 0;
    };
    std::optional<int64_t> last_stamp_ns_;
    Eigen::Isometry3f last_pose_ = Eigen::Isometry3f::Identity();
    std::vector<Match> previous_;
    bool previous_ambiguous_ = false;
};
