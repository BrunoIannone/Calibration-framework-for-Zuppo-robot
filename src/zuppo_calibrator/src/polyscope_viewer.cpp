#include "polyscope_viewer.h"

#include <array>
#include <cstdint>
#include <cerrno>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>
#if defined(__linux__)
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/options.h>
#include <polyscope/view.h>

namespace
{
void writePoints(std::FILE *file, const std::vector<Eigen::Vector3f> &points)
{
    const std::uint64_t count = points.size();
    if (std::fwrite(&count, sizeof(count), 1, file) != 1)
        throw std::runtime_error("Unable to write point cloud size");
    for (const auto &point : points)
        if (std::fwrite(point.data(), sizeof(float), 3, file) != 3)
            throw std::runtime_error("Unable to write point cloud");
}

std::vector<std::array<float, 3>> readPoints(std::FILE *file)
{
    std::uint64_t count = 0;
    if (std::fread(&count, sizeof(count), 1, file) != 1)
        throw std::runtime_error("Unable to read point cloud size");
    std::vector<std::array<float, 3>> points;
    if (count > points.max_size())
        throw std::runtime_error("Point cloud is too large");
    points.resize(static_cast<std::size_t>(count));
    for (auto &point : points)
        if (std::fread(point.data(), sizeof(float), point.size(), file) != point.size())
            throw std::runtime_error("Incomplete point cloud");
    return points;
}
}

void writePolyscopeScene(std::FILE *file, const std::vector<Eigen::Vector3f> &walls,
                         const std::vector<Eigen::Vector3f> &floor)
{
    writePoints(file, walls);
    writePoints(file, floor);
    if (std::fflush(file) != 0 || std::fseek(file, 0, SEEK_SET) != 0)
        throw std::runtime_error("Unable to prepare point cloud for Polyscope");
}

PolyscopeScene readPolyscopeScene(std::FILE *file)
{
    return {readPoints(file), readPoints(file)};
}

void registerPolyscopeScene(const PolyscopeScene &scene, bool italian)
{
    if (polyscope::view::getUpDir() != polyscope::UpDir::ZUp)
        polyscope::view::setUpDir(polyscope::UpDir::ZUp);
    const char *floor_name = italian ? "Pavimento" : "Floor";
    const char *wall_name = italian ? "Pareti" : "Walls";
    polyscope::removePointCloud(floor_name);
    polyscope::removePointCloud(wall_name);
    if (!scene.floor.empty())
        polyscope::registerPointCloud(floor_name, scene.floor)
            ->setPointColor({0.2f, 0.4f, 1.0f})->setPointRadius(0.003, false);
    if (!scene.walls.empty())
        polyscope::registerPointCloud(wall_name, scene.walls)
            ->setPointColor({1.0f, 0.2f, 0.2f})->setPointRadius(0.003, false);
}

#if defined(__linux__)
void sendPolyscopeScene(int socket, const std::vector<Eigen::Vector3f> &walls,
                        const std::vector<Eigen::Vector3f> &floor)
{
    const auto close_file = [](std::FILE *file) { std::fclose(file); };
    std::unique_ptr<std::FILE, decltype(close_file)> scene(std::tmpfile(), close_file);
    if (!scene)
        throw std::runtime_error(std::string("Cannot create temporary scene: ") + std::strerror(errno));
    writePolyscopeScene(scene.get(), walls, floor);

    char payload = 'S';
    iovec data{&payload, sizeof(payload)};
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
    msghdr message{};
    message.msg_iov = &data;
    message.msg_iovlen = 1;
    message.msg_control = control;
    message.msg_controllen = sizeof(control);
    cmsghdr *header = CMSG_FIRSTHDR(&message);
    header->cmsg_level = SOL_SOCKET;
    header->cmsg_type = SCM_RIGHTS;
    header->cmsg_len = CMSG_LEN(sizeof(int));
    const int fd = fileno(scene.get());
    std::memcpy(CMSG_DATA(header), &fd, sizeof(fd));
    ssize_t sent;
    do
        sent = sendmsg(socket, &message, MSG_NOSIGNAL | MSG_DONTWAIT);
    while (sent < 0 && errno == EINTR);
    if (sent != 1)
        throw std::runtime_error(std::string("Cannot send scene to Polyscope: ") + std::strerror(errno));
}

std::optional<PolyscopeScene> receivePolyscopeScene(int socket, bool &disconnected, bool nonblocking)
{
    char payload = 0;
    iovec data{&payload, sizeof(payload)};
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
    msghdr message{};
    message.msg_iov = &data;
    message.msg_iovlen = 1;
    message.msg_control = control;
    message.msg_controllen = sizeof(control);
    ssize_t received;
    do
        received = recvmsg(socket, &message, MSG_CMSG_CLOEXEC | (nonblocking ? MSG_DONTWAIT : 0));
    while (received < 0 && errno == EINTR);
    if (received < 0)
    {
        if (nonblocking && (errno == EAGAIN || errno == EWOULDBLOCK))
            return std::nullopt;
        throw std::runtime_error(std::string("Cannot receive Polyscope scene: ") + std::strerror(errno));
    }
    if (received == 0)
    {
        disconnected = true;
        return std::nullopt;
    }
    cmsghdr *header = CMSG_FIRSTHDR(&message);
    if (message.msg_flags & MSG_CTRUNC || !header || header->cmsg_level != SOL_SOCKET ||
        header->cmsg_type != SCM_RIGHTS || header->cmsg_len != CMSG_LEN(sizeof(int)))
        throw std::runtime_error("Invalid Polyscope scene message");
    int fd = -1;
    std::memcpy(&fd, CMSG_DATA(header), sizeof(fd));
    std::FILE *raw = fdopen(fd, "rb");
    if (!raw)
    {
        const int error = errno;
        close(fd);
        throw std::runtime_error(std::string("Cannot open Polyscope scene: ") + std::strerror(error));
    }
    const auto close_file = [](std::FILE *file) { std::fclose(file); };
    std::unique_ptr<std::FILE, decltype(close_file)> file(raw, close_file);
    return readPolyscopeScene(file.get());
}
#endif

int runPolyscopeViewer(bool italian)
{
#if defined(__linux__)
    bool disconnected = false;
    const auto scene = receivePolyscopeScene(STDIN_FILENO, disconnected, false);
    if (!scene)
        throw std::runtime_error("Polyscope scene connection closed");
    polyscope::options::usePrefsFile = false;
    polyscope::options::openImGuiWindowForUserCallback = false;
    polyscope::init("openGL3_glfw");
    registerPolyscopeScene(*scene, italian);
    polyscope::state::userCallback = [&]()
    {
        if (!disconnected)
        {
            const auto update = receivePolyscopeScene(STDIN_FILENO, disconnected, true);
            if (update)
                registerPolyscopeScene(*update, italian);
        }
    };
    polyscope::show();
    polyscope::shutdown();
    return 0;
#else
    (void)italian;
    throw std::runtime_error("Polyscope viewer is only supported on Linux");
#endif
}
