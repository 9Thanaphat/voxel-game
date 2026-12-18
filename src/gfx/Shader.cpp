#include "gfx/Shader.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace voxel::gl {

namespace {

[[nodiscard]] std::string readFileText(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::in | std::ios::binary);
    if (!file) {
        throw std::runtime_error("Failed to open shader file: " + path.string());
    }
    std::ostringstream ss;
    ss << file.rdbuf();
    return ss.str();
}

[[nodiscard]] ShaderObj compileShader(GLenum stage, const std::string& source, const char* label) {
    ShaderObj shader{glCreateShader(stage)};
    if (!shader) {
        throw std::runtime_error(std::string("glCreateShader failed for ") + label);
    }

    const char* srcPtr = source.c_str();
    const auto srcLen = static_cast<GLint>(source.size());
    glShaderSource(shader.id(), 1, &srcPtr, &srcLen);
    glCompileShader(shader.id());

    GLint ok = GL_FALSE;
    glGetShaderiv(shader.id(), GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint logLen = 0;
        glGetShaderiv(shader.id(), GL_INFO_LOG_LENGTH, &logLen);
        std::string log(static_cast<std::size_t>(logLen > 0 ? logLen : 1), '\0');
        glGetShaderInfoLog(shader.id(), logLen, nullptr, log.data());
        throw std::runtime_error(std::string("Shader compile error (") + label + "):\n" + log);
    }
    return shader;
}

} // namespace

Program loadShaderProgram(
    const std::filesystem::path& vertPath,
    const std::filesystem::path& fragPath) {
    const std::string vertSrc = readFileText(vertPath);
    const std::string fragSrc = readFileText(fragPath);

    ShaderObj vert = compileShader(GL_VERTEX_SHADER, vertSrc, "vertex");
    ShaderObj frag = compileShader(GL_FRAGMENT_SHADER, fragSrc, "fragment");

    Program program{glCreateProgram()};
    if (!program) {
        throw std::runtime_error("glCreateProgram failed");
    }

    glAttachShader(program.id(), vert.id());
    glAttachShader(program.id(), frag.id());
    glLinkProgram(program.id());

    GLint ok = GL_FALSE;
    glGetProgramiv(program.id(), GL_LINK_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint logLen = 0;
        glGetProgramiv(program.id(), GL_INFO_LOG_LENGTH, &logLen);
        std::string log(static_cast<std::size_t>(logLen > 0 ? logLen : 1), '\0');
        glGetProgramInfoLog(program.id(), logLen, nullptr, log.data());
        throw std::runtime_error("Shader program link error:\n" + log);
    }

    glDetachShader(program.id(), vert.id());
    glDetachShader(program.id(), frag.id());
    return program;
}

} // namespace voxel::gl
