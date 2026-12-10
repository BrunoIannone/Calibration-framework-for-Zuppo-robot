#pragma once

#include "draw_primitives.h"

#include <algorithm>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

class HorizontalReplay
{
public:
    using Segment = std::pair<Eigen::Vector2i, Eigen::Vector2i>;

    void begin(const Canvas &background, const GridMapping &mapping, size_t frame_count)
    {
        *this = HorizontalReplay{};
        mapping_ = mapping;
        frames_.reserve(frame_count);
        checkpoint_interval_ = std::max<size_t>(1, frame_count / 4 + (frame_count % 4 != 0));
        checkpoints_.push_back({0, background.clone()});
    }

    void append(const Eigen::Isometry2f &pose, std::vector<Eigen::Vector2f> points,
                const std::optional<Segment> &segment, const Canvas &canvas)
    {
        frames_.push_back({pose, std::move(points), segment});
        if (frames_.size() % checkpoint_interval_ == 0 && checkpoints_.size() < 4)
            checkpoints_.push_back({frames_.size(), canvas.clone()});
    }

    void finish(const Canvas &canvas)
    {
        current_ = canvas.clone();
        current_frame_ = frames_.size();
    }

    bool available() const { return !current_.empty() && !frames_.empty(); }
    size_t frameCount() const { return frames_.size(); }
    size_t currentFrame() const { return current_frame_; }

    const Canvas &seek(size_t target)
    {
        if (!available() || target > frames_.size())
            throw std::out_of_range("Invalid horizontal replay frame");

        const Checkpoint *best = nullptr;
        for (const auto &checkpoint : checkpoints_)
            if (checkpoint.frame <= target && (!best || checkpoint.frame > best->frame))
                best = &checkpoint;

        if (current_frame_ > target || (best && best->frame > current_frame_))
        {
            current_ = best->canvas.clone();
            current_frame_ = best->frame;
        }
        while (current_frame_ < target)
        {
            const auto &frame = frames_[current_frame_++];
            if (frame.segment)
                drawLine(current_, frame.segment->first, frame.segment->second, cv::Scalar(255, 0, 0), 1);
            drawPoints(current_, mapping_, frame.points, cv::Scalar(0, 0, 255), frame.pose);
            drawCircle(current_, mapping_.worldToGrid(frame.pose.translation()), 2, cv::Scalar(0, 255, 0));
        }
        return current_;
    }

private:
    struct Frame
    {
        Eigen::Isometry2f pose;
        std::vector<Eigen::Vector2f> points;
        std::optional<Segment> segment;
    };
    struct Checkpoint
    {
        size_t frame;
        Canvas canvas;
    };
    GridMapping mapping_;
    std::vector<Frame> frames_;
    std::vector<Checkpoint> checkpoints_;
    size_t checkpoint_interval_ = 1;
    Canvas current_;
    size_t current_frame_ = 0;
};
