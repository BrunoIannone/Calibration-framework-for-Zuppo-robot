#define GL_GLEXT_PROTOTYPES
#include <GL/gl.h>
#include <GL/glext.h>

#include "cloud_renderer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
class GlState
{
public:
    GlState()
    {
        glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &draw_fb);
        glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &read_fb);
        glGetIntegerv(GL_RENDERBUFFER_BINDING, &renderbuffer);
        glGetIntegerv(GL_CURRENT_PROGRAM, &program);
        glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao);
        glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &buffer);
        glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &unpack_buffer);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &texture);
        glGetIntegerv(GL_VIEWPORT, viewport);
        glGetIntegerv(GL_DEPTH_FUNC, &depth_func);
        glGetBooleanv(GL_DEPTH_WRITEMASK, &depth_mask);
        glGetBooleanv(GL_COLOR_WRITEMASK, color_mask);
        glGetFloatv(GL_COLOR_CLEAR_VALUE, clear_color);
        glGetDoublev(GL_DEPTH_CLEAR_VALUE, &clear_depth);
        glGetDoublev(GL_DEPTH_RANGE, depth_range);
        depth_test = glIsEnabled(GL_DEPTH_TEST);
        blend = glIsEnabled(GL_BLEND);
        scissor = glIsEnabled(GL_SCISSOR_TEST);
        cull = glIsEnabled(GL_CULL_FACE);
        point_size = glIsEnabled(GL_PROGRAM_POINT_SIZE);
        framebuffer_srgb = glIsEnabled(GL_FRAMEBUFFER_SRGB);
    }

    ~GlState()
    {
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, draw_fb);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, read_fb);
        glBindRenderbuffer(GL_RENDERBUFFER, renderbuffer);
        glUseProgram(program);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, buffer);
        glBindBuffer(GL_PIXEL_UNPACK_BUFFER, unpack_buffer);
        glBindTexture(GL_TEXTURE_2D, texture);
        glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
        glDepthFunc(depth_func);
        glDepthMask(depth_mask);
        glColorMask(color_mask[0], color_mask[1], color_mask[2], color_mask[3]);
        glClearColor(clear_color[0], clear_color[1], clear_color[2], clear_color[3]);
        glClearDepth(clear_depth);
        glDepthRange(depth_range[0], depth_range[1]);
        set(GL_DEPTH_TEST, depth_test);
        set(GL_BLEND, blend);
        set(GL_SCISSOR_TEST, scissor);
        set(GL_CULL_FACE, cull);
        set(GL_PROGRAM_POINT_SIZE, point_size);
        set(GL_FRAMEBUFFER_SRGB, framebuffer_srgb);
    }

private:
    static void set(GLenum capability, GLboolean enabled)
    {
        if (enabled) glEnable(capability); else glDisable(capability);
    }
    GLint draw_fb, read_fb, renderbuffer, program, vao, buffer, unpack_buffer, texture;
    GLint viewport[4], depth_func;
    GLboolean depth_mask, color_mask[4], depth_test, blend, scissor, cull, point_size, framebuffer_srgb;
    GLfloat clear_color[4];
    GLdouble clear_depth, depth_range[2];
};

void checkGl(const char *operation)
{
    const GLenum error = glGetError();
    if (error != GL_NO_ERROR)
        throw std::runtime_error(std::string(operation) + ": OpenGL error " + std::to_string(error));
}

GLuint compileShader(GLenum type, const char *source)
{
    const GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    GLint success = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success)
    {
        GLint length = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &length);
        std::string log(static_cast<size_t>(std::max(length, 1)), '\0');
        glGetShaderInfoLog(shader, length, nullptr, log.data());
        glDeleteShader(shader);
        throw std::runtime_error("Compilazione shader nuvola: " + log);
    }
    return shader;
}
}

void CloudRenderer::initialize()
{
    if (program_) return;
    GlState state;
    static const char *vertex_source = R"(
        #version 150
        in vec3 position;
        uniform vec3 center;
        uniform vec4 rotation;
        uniform vec2 scale_xy;
        uniform vec2 pan;
        uniform float diameter;
        uniform float point_size;
        void main() {
            vec3 p = position - center;
            float x = p.x * rotation.x - p.y * rotation.y;
            float d = p.x * rotation.y + p.y * rotation.x;
            float y = p.z * rotation.z - d * rotation.w;
            float depth = -(d * rotation.z + p.z * rotation.w) / diameter;
            gl_Position = vec4(x * scale_xy.x + pan.x, y * scale_xy.y + pan.y, depth, 1.0);
            gl_PointSize = point_size;
        }
    )";
    static const char *fragment_source = R"(
        #version 150
        uniform vec3 color;
        out vec4 output_color;
        void main() { output_color = vec4(color, 1.0); }
    )";
    GLuint vertex = 0, fragment = 0;
    try
    {
        vertex = compileShader(GL_VERTEX_SHADER, vertex_source);
        fragment = compileShader(GL_FRAGMENT_SHADER, fragment_source);
        program_ = glCreateProgram();
        glAttachShader(program_, vertex);
        glAttachShader(program_, fragment);
        glBindAttribLocation(program_, 0, "position");
        glLinkProgram(program_);
        GLint success = 0;
        glGetProgramiv(program_, GL_LINK_STATUS, &success);
        if (!success)
        {
            GLint length = 0;
            glGetProgramiv(program_, GL_INFO_LOG_LENGTH, &length);
            std::string log(static_cast<size_t>(std::max(length, 1)), '\0');
            glGetProgramInfoLog(program_, length, nullptr, log.data());
            throw std::runtime_error("Link shader nuvola: " + log);
        }
        glDeleteShader(vertex);
        glDeleteShader(fragment);
        vertex = fragment = 0;
        glGenVertexArrays(1, &vao_);
        glGenBuffers(2, buffers_);
        glGenFramebuffers(1, &framebuffer_);
        glGenTextures(1, &texture_);
        glGenRenderbuffers(1, &depth_);
        checkGl("Inizializzazione nuvola 3D");
    }
    catch (...)
    {
        if (vertex) glDeleteShader(vertex);
        if (fragment) glDeleteShader(fragment);
        shutdown();
        throw;
    }
}

void CloudRenderer::upload(const std::vector<Eigen::Vector3f> &walls,
                           const std::vector<Eigen::Vector3f> &floor)
{
    if (walls.empty() && floor.empty()) { clear(); return; }
    const auto max_count = static_cast<size_t>(std::numeric_limits<GLsizei>::max());
    if (walls.size() > max_count || floor.size() > max_count ||
        walls.size() > static_cast<size_t>(std::numeric_limits<GLsizeiptr>::max()) / sizeof(Eigen::Vector3f) ||
        floor.size() > static_cast<size_t>(std::numeric_limits<GLsizeiptr>::max()) / sizeof(Eigen::Vector3f))
        throw std::runtime_error("Nuvola 3D troppo grande per OpenGL.");

    Eigen::Vector3f minimum = !floor.empty() ? floor.front() : walls.front();
    Eigen::Vector3f maximum = minimum;
    const auto bounds = [&](const std::vector<Eigen::Vector3f> &points)
    {
        for (const auto &point : points)
        {
            if (!point.allFinite()) throw std::runtime_error("La nuvola 3D contiene coordinate non finite.");
            minimum = minimum.cwiseMin(point);
            maximum = maximum.cwiseMax(point);
        }
    };
    bounds(floor);
    bounds(walls);
    initialize();
    GlState state;
    const std::vector<Eigen::Vector3f> *groups[] = {&floor, &walls};
    for (int i = 0; i < 2; ++i)
    {
        glBindBuffer(GL_ARRAY_BUFFER, buffers_[i]);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(groups[i]->size() * sizeof(Eigen::Vector3f)),
                     groups[i]->empty() ? nullptr : groups[i]->data(), GL_STATIC_DRAW);
        checkGl("Caricamento punti sulla GPU");
    }
    center_ = (minimum + maximum) * 0.5f;
    diameter_ = std::max((maximum - minimum).norm(), 1e-4f);
    floor_count_ = static_cast<int>(floor.size());
    wall_count_ = static_cast<int>(walls.size());
    dirty_ = true;
}

unsigned int CloudRenderer::render(int width, int height, float logical_width, float logical_height,
                                   float yaw, float pitch, float zoom, float pan_x, float pan_y)
{
    if (empty()) return 0;
    if (width <= 0 || height <= 0 || logical_width <= 0 || logical_height <= 0)
        throw std::runtime_error("Dimensioni non valide per la vista 3D.");
    if (!dirty_ && width == width_ && height == height_ && yaw == last_yaw_ &&
        pitch == last_pitch_ && zoom == last_zoom_ && pan_x == last_pan_x_ &&
        pan_y == last_pan_y_ && logical_width == last_logical_width_ && logical_height == last_logical_height_)
        return texture_;

    GlState state;
    GLint max_size = 0, max_renderbuffer_size = 0;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_size);
    glGetIntegerv(GL_MAX_RENDERBUFFER_SIZE, &max_renderbuffer_size);
    max_size = std::min(max_size, max_renderbuffer_size);
    if (width > max_size || height > max_size)
        throw std::runtime_error("La vista 3D supera la dimensione massima delle texture OpenGL.");
    glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
    if (width != width_ || height != height_)
    {
        glBindTexture(GL_TEXTURE_2D, texture_);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture_, 0);
        glBindRenderbuffer(GL_RENDERBUFFER, depth_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width, height);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_);
        checkGl("Allocazione vista 3D");
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
            throw std::runtime_error("Framebuffer della vista 3D incompleto.");
        width_ = width;
        height_ = height;
    }
    glViewport(0, 0, width, height);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_FRAMEBUFFER_SRGB);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glDepthFunc(GL_LESS);
    glDepthRange(0, 1);
    glDepthMask(GL_TRUE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glClearColor(20.0f / 255, 23.0f / 255, 28.0f / 255, 1);
    glClearDepth(1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glUseProgram(program_);
    glUniform3fv(glGetUniformLocation(program_, "center"), 1, center_.data());
    glUniform4f(glGetUniformLocation(program_, "rotation"), std::cos(yaw), std::sin(yaw),
                std::cos(pitch), std::sin(pitch));
    const float scale = std::max(0.0f, std::min(logical_width - 24, logical_height - 24)) * zoom / diameter_;
    glUniform2f(glGetUniformLocation(program_, "scale_xy"), 2 * scale / logical_width, 2 * scale / logical_height);
    glUniform2f(glGetUniformLocation(program_, "pan"), 2 * pan_x / logical_width, -2 * pan_y / logical_height);
    glUniform1f(glGetUniformLocation(program_, "diameter"), diameter_);
    glUniform1f(glGetUniformLocation(program_, "point_size"), 3 * static_cast<float>(width) / logical_width);
    glBindVertexArray(vao_);
    glEnableVertexAttribArray(0);
    for (int i = 0; i < 2; ++i)
    {
        glBindBuffer(GL_ARRAY_BUFFER, buffers_[i]);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Eigen::Vector3f), nullptr);
        if (i == 0) glUniform3f(glGetUniformLocation(program_, "color"), 50.0f / 255, 130.0f / 255, 1);
        else glUniform3f(glGetUniformLocation(program_, "color"), 1, 65.0f / 255, 50.0f / 255);
        glDrawArrays(GL_POINTS, 0, i == 0 ? floor_count_ : wall_count_);
    }
    checkGl("Rendering nuvola 3D");
    last_yaw_ = yaw; last_pitch_ = pitch; last_zoom_ = zoom;
    last_pan_x_ = pan_x; last_pan_y_ = pan_y;
    last_logical_width_ = logical_width; last_logical_height_ = logical_height;
    dirty_ = false;
    return texture_;
}

void CloudRenderer::clear()
{
    floor_count_ = wall_count_ = 0;
    dirty_ = true;
}

void CloudRenderer::shutdown()
{
    if (depth_) glDeleteRenderbuffers(1, &depth_);
    if (texture_) glDeleteTextures(1, &texture_);
    if (framebuffer_) glDeleteFramebuffers(1, &framebuffer_);
    if (buffers_[0] || buffers_[1]) glDeleteBuffers(2, buffers_);
    if (vao_) glDeleteVertexArrays(1, &vao_);
    if (program_) glDeleteProgram(program_);
    program_ = vao_ = framebuffer_ = texture_ = depth_ = 0;
    buffers_[0] = buffers_[1] = 0;
    width_ = height_ = 0;
    clear();
}
