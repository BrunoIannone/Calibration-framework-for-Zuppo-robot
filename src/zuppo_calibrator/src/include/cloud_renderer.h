#pragma once

#include <Eigen/Core>
#include <vector>

class CloudRenderer
{
public:
    void upload(const std::vector<Eigen::Vector3f> &walls,
                const std::vector<Eigen::Vector3f> &floor);
    unsigned int render(int width, int height, float logical_width, float logical_height,
                        float yaw, float pitch, float zoom, float pan_x, float pan_y);
    bool empty() const { return wall_count_ == 0 && floor_count_ == 0; }
    void clear();
    void shutdown();

private:
    void initialize();
    unsigned int program_ = 0, vao_ = 0, buffers_[2] = {}, framebuffer_ = 0;
    unsigned int texture_ = 0, depth_ = 0;
    int wall_count_ = 0, floor_count_ = 0, width_ = 0, height_ = 0;
    Eigen::Vector3f center_ = Eigen::Vector3f::Zero();
    float diameter_ = 1.0f;
    float last_yaw_ = 0, last_pitch_ = 0, last_zoom_ = 0, last_pan_x_ = 0, last_pan_y_ = 0;
    float last_logical_width_ = 0, last_logical_height_ = 0;
    bool dirty_ = true;
};
