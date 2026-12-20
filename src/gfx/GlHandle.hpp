#pragma once

#include <glad/gl.h>

#include <utility>

namespace voxel::gl {

/// Generic move-only RAII owner for OpenGL object handles.
/// MUST only be created, used, and destroyed on the OpenGL main thread.
template <typename Deleter>
class UniqueHandle {
public:
    UniqueHandle() noexcept = default;
    explicit UniqueHandle(GLuint id) noexcept : id_(id) {}

    ~UniqueHandle() noexcept { reset(); }

    UniqueHandle(const UniqueHandle&) = delete;
    UniqueHandle& operator=(const UniqueHandle&) = delete;

    UniqueHandle(UniqueHandle&& other) noexcept
        : id_(std::exchange(other.id_, 0)) {}

    UniqueHandle& operator=(UniqueHandle&& other) noexcept {
        if (this != &other) {
            reset();
            id_ = std::exchange(other.id_, 0);
        }
        return *this;
    }

    void reset(GLuint newId = 0) noexcept {
        if (id_ != 0) {
            Deleter{}(id_);
        }
        id_ = newId;
    }

    [[nodiscard]] GLuint id() const noexcept { return id_; }
    [[nodiscard]] explicit operator bool() const noexcept { return id_ != 0; }

private:
    GLuint id_ = 0;
};

struct BufferDeleter {
    void operator()(GLuint id) const noexcept { glDeleteBuffers(1, &id); }
};

struct VertexArrayDeleter {
    void operator()(GLuint id) const noexcept { glDeleteVertexArrays(1, &id); }
};

struct TextureDeleter {
    void operator()(GLuint id) const noexcept { glDeleteTextures(1, &id); }
};

struct ProgramDeleter {
    void operator()(GLuint id) const noexcept { glDeleteProgram(id); }
};

struct ShaderDeleter {
    void operator()(GLuint id) const noexcept { glDeleteShader(id); }
};

struct FramebufferDeleter {
    void operator()(GLuint id) const noexcept { glDeleteFramebuffers(1, &id); }
};

using Buffer = UniqueHandle<BufferDeleter>;
using VertexArray = UniqueHandle<VertexArrayDeleter>;
using Texture = UniqueHandle<TextureDeleter>;
using Program = UniqueHandle<ProgramDeleter>;
using ShaderObj = UniqueHandle<ShaderDeleter>;
using Framebuffer = UniqueHandle<FramebufferDeleter>;

[[nodiscard]] inline Buffer createBuffer() noexcept {
    GLuint id = 0;
    glCreateBuffers(1, &id);
    return Buffer{id};
}

[[nodiscard]] inline VertexArray createVertexArray() noexcept {
    GLuint id = 0;
    glCreateVertexArrays(1, &id);
    return VertexArray{id};
}

[[nodiscard]] inline Texture createTexture(GLenum target) noexcept {
    GLuint id = 0;
    glCreateTextures(target, 1, &id);
    return Texture{id};
}

[[nodiscard]] inline Framebuffer createFramebuffer() noexcept {
    GLuint id = 0;
    glCreateFramebuffers(1, &id);
    return Framebuffer{id};
}

} // namespace voxel::gl
