#pragma once

#include <cstdio>
#include <array>
#include <optional>
#include <vector>
#include <Eigen/Core>

void writePolyscopeScene(std::FILE *file, const std::vector<Eigen::Vector3f> &walls,
                         const std::vector<Eigen::Vector3f> &floor);
struct PolyscopeScene
{
    std::vector<std::array<float, 3>> walls;
    std::vector<std::array<float, 3>> floor;
};
PolyscopeScene readPolyscopeScene(std::FILE *file);
void registerPolyscopeScene(const PolyscopeScene &scene, bool italian);
#if defined(__linux__)
void sendPolyscopeScene(int socket, const std::vector<Eigen::Vector3f> &walls,
                        const std::vector<Eigen::Vector3f> &floor);
std::optional<PolyscopeScene> receivePolyscopeScene(int socket, bool &disconnected, bool nonblocking);
#endif
int runPolyscopeViewer(bool italian);
