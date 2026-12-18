#pragma once

#include <glad/gl.h>

#include <cstdio>

namespace voxel::gl {

inline void GLAD_API_PTR debugMessageCallback(
    GLenum source,
    GLenum type,
    GLuint id,
    GLenum severity,
    GLsizei /*length*/,
    const GLchar* message,
    const void* /*userParam*/) {
    if (severity == GL_DEBUG_SEVERITY_NOTIFICATION) {
        return;
    }

    const char* severityStr = "INFO";
    switch (severity) {
        case GL_DEBUG_SEVERITY_HIGH:   severityStr = "HIGH"; break;
        case GL_DEBUG_SEVERITY_MEDIUM: severityStr = "MEDIUM"; break;
        case GL_DEBUG_SEVERITY_LOW:    severityStr = "LOW"; break;
        default: break;
    }

    std::fprintf(
        stderr,
        "[GL %s] source=0x%X type=0x%X id=%u: %s\n",
        severityStr,
        source,
        type,
        id,
        message);
}

inline void enableDebugOutput() noexcept {
    GLint flags = 0;
    glGetIntegerv(GL_CONTEXT_FLAGS, &flags);
    if ((flags & GL_CONTEXT_FLAG_DEBUG_BIT) != 0) {
        glEnable(GL_DEBUG_OUTPUT);
        glEnable(GL_DEBUG_OUTPUT_SYNCHRONOUS);
        glDebugMessageCallback(debugMessageCallback, nullptr);
        glDebugMessageControl(
            GL_DONT_CARE, GL_DONT_CARE, GL_DEBUG_SEVERITY_NOTIFICATION, 0, nullptr, GL_FALSE);
    }
}

} // namespace voxel::gl
