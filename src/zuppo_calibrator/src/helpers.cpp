#include "helpers.h"
#include <fstream>
#include <iomanip>
#include <filesystem>
#include <stdexcept>
#include <sstream>
#include <yaml-cpp/yaml.h>

bool saveCalibrationToLogFormat(const std::string &filename, const Zuppo &zuppo)
{
    std::ofstream out(filename);
    if (!out)
    {
        std::cerr << "Error: Could not open " << filename << " for writing calibration log.\n";
        return false;
    }

    out << std::defaultfloat
        << std::setprecision(std::numeric_limits<float>::max_digits10);

    // 1. Save Unicycle Drive Parameters
    out << "# CONFIG DRIVE " << 0 << " "
        << "k_left:" << zuppo._kl << " "
        << "k_right:" << zuppo._kr << " "
        << "baseline:" << zuppo._wb << "\n";

    for (size_t lidar_idx = 0; lidar_idx < zuppo._lidar_vec.size(); lidar_idx++)
    {
        const auto &r_X_l = zuppo._lidar_vec[lidar_idx]._r_X_l;
        // 2. Save LIDAR Extrinsics Parameters
        float tx = r_X_l.translation().x();
        float ty = r_X_l.translation().y();
        float tz = r_X_l.translation().z();

        Eigen::Quaternionf q(r_X_l.linear());
        q.normalize();

        // double theta = Eigen::Rotation2Dd(zuppo._lidar_vec[lidar_idx]._r_X_l.linear()).angle();
        // double qz = std::sin(theta / 2.0);
        // double qw = std::cos(theta / 2.0);

        out << "# CONFIG LIDAR " << lidar_idx << " "
            << "tx:" << tx << " "
            << "ty:" << ty << " "
            << "tz:" << tz << " "
            << "qx:" << q.x() << " "
            << "qy:" << q.y() << " "
            << "qz:" << q.z() << " "
            << "qw:" << q.w() << "\n";
    }
    out.close();
    if (!out)
    {
        std::cerr << "Error: Could not write calibration log to " << filename << ".\n";
        return false;
    }
    std::cout << GREEN << "Calibration successfully saved: " << RESET << filename << std::endl;
    return true;
}

SavedCalibration loadSavedCalibration(const std::string &filename)
{
    std::ifstream input(filename);
    if (!input)
        throw std::runtime_error("Impossibile aprire il file di parametri: " + filename);
    SavedCalibration saved{};
    bool have_drive = false;
    std::map<size_t, Eigen::Isometry3f> poses;
    std::string line;
    size_t line_number = 0;
    while (std::getline(input, line))
    {
        ++line_number;
        std::istringstream stream(line);
        std::string hash, config, kind;
        if (!(stream >> hash))
            continue;
        if (hash != "#" || !(stream >> config >> kind) || config != "CONFIG" ||
            (kind != "DRIVE" && kind != "LIDAR"))
            throw std::runtime_error("Riga non valida nel file di parametri: " + std::to_string(line_number));
        size_t index;
        if (!(stream >> index) || index >= LIDAR_NUM)
            throw std::runtime_error("Indice non valido nel file di parametri: " + std::to_string(line_number));
        std::map<std::string, float> values;
        std::string token;
        while (stream >> token)
        {
            const auto colon = token.find(':');
            if (colon == std::string::npos)
                throw std::runtime_error("Parametro non valido alla riga " + std::to_string(line_number));
            const auto key = token.substr(0, colon);
            const auto number = token.substr(colon + 1);
            size_t parsed = 0;
            float value;
            try { value = std::stof(number, &parsed); }
            catch (const std::exception &) { throw std::runtime_error("Numero non valido alla riga " + std::to_string(line_number)); }
            if (parsed != number.size() || !std::isfinite(value) || !values.emplace(key, value).second)
                throw std::runtime_error("Parametro non valido o duplicato alla riga " + std::to_string(line_number));
        }
        const auto require = [&](const std::string &key)
        {
            const auto it = values.find(key);
            if (it == values.end())
                throw std::runtime_error("Manca " + key + " alla riga " + std::to_string(line_number));
            return it->second;
        };
        if (kind == "DRIVE")
        {
            if (have_drive || index != 0 || values.size() != 3)
                throw std::runtime_error("Configurazione DRIVE non valida o duplicata.");
            saved.kl = require("k_left");
            saved.kr = require("k_right");
            saved.wb = require("baseline");
            if (saved.wb <= 0 || saved.kl == 0 || saved.kr == 0)
                throw std::runtime_error("Parametri di odometria non validi.");
            have_drive = true;
        }
        else
        {
            if (values.size() != 7 || poses.count(index))
                throw std::runtime_error("Configurazione LiDAR non valida o duplicata.");
            Eigen::Quaternionf q(require("qw"), require("qx"), require("qy"), require("qz"));
            const float norm = q.norm();
            if (!std::isfinite(norm) || norm < 1e-6f || std::abs(norm - 1.0f) > 1e-3f)
                throw std::runtime_error("Quaternione LiDAR non valido.");
            Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
            pose.translation() = Eigen::Vector3f(require("tx"), require("ty"), require("tz"));
            pose.linear() = q.normalized().toRotationMatrix();
            poses.emplace(index, pose);
        }
    }
    if (input.bad())
        throw std::runtime_error("Errore di lettura del file di parametri.");
    if (!have_drive || poses.size() != LIDAR_NUM)
        throw std::runtime_error("Il file deve contenere DRIVE e le pose di entrambi i LiDAR.");
    for (size_t i = 0; i < LIDAR_NUM; ++i)
        saved.lidar_poses.push_back(poses.at(i));
    return saved;
}

void applySavedCalibration(const SavedCalibration &saved, Zuppo &zuppo)
{
    if (saved.lidar_poses.size() != zuppo._lidar_vec.size())
        throw std::runtime_error("Il numero di LiDAR nel salvataggio non corrisponde al log.");
    zuppo._kl = saved.kl;
    zuppo._kr = saved.kr;
    zuppo._wb = saved.wb;
    for (size_t i = 0; i < saved.lidar_poses.size(); ++i)
        zuppo._lidar_vec[i]._r_X_l = saved.lidar_poses[i];
}

Eigen::Vector2f parseOriginFromYaml(const std::string &input_path)
{
    std::filesystem::path path(input_path);
    path.replace_extension(".yaml");

    YAML::Node config = YAML::LoadFile(path.string()); // throws if file missing/invalid

    if (!config["origin"] || !config["origin"].IsSequence() || config["origin"].size() < 2)
    {
        throw std::runtime_error("Key 'origin' with valid [x, y, z] array not found in: " + path.string());
    }

    float x = config["origin"][0].as<float>();
    float y = config["origin"][1].as<float>();
    return Eigen::Vector2f(x, y);
}

Eigen::Isometry2f odomAt(const std::map<uint64_t, Eigen::Isometry2f> &buf, const uint64_t t)
{
    if (buf.empty())
        return Eigen::Isometry2f::Identity();
    auto it = buf.lower_bound(t);
    if (it == buf.end())
        return std::prev(it)->second;
    if (it == buf.begin())
        return it->second;
    auto next = it, prev = std::prev(it);
    float alpha = (float)(t - prev->first) / (float)(next->first - prev->first);
    Eigen::Isometry2f T;
    float a0 = Eigen::Rotation2Df(prev->second.linear()).angle();
    float a1 = Eigen::Rotation2Df(next->second.linear()).angle();
    T.linear() = Eigen::Rotation2Df((1.f - alpha) * a0 + alpha * a1).toRotationMatrix();
    T.translation() = (1.f - alpha) * prev->second.translation() + alpha * next->second.translation();
    return T;
}
