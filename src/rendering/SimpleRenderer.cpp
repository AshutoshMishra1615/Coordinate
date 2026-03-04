#include "rendering/SimpleRenderer.h"

#include <glad/glad.h>

#include <cstdio>

namespace coord {

namespace {

unsigned int compileShader(unsigned int type, const char* source) {
    const unsigned int shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    int success = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetShaderInfoLog(shader, 512, nullptr, infoLog);
        std::fprintf(stderr, "Shader compilation failed: %s\n", infoLog);
        glDeleteShader(shader);
        return 0;
    }
    return shader;
}

unsigned int createProgram() {
    static const char* vertexShaderSource = R"(
        #version 330 core
        layout (location = 0) in vec3 aPos;
        layout (location = 1) in vec3 aColor;

        uniform mat4 uViewProjection;

        out vec3 vColor;

        void main() {
            gl_Position = uViewProjection * vec4(aPos, 1.0);
            vColor = aColor;
        }
    )";

    static const char* fragmentShaderSource = R"(
        #version 330 core
        in vec3 vColor;
        out vec4 FragColor;

        void main() {
            FragColor = vec4(vColor, 1.0);
        }
    )";

    const unsigned int vertexShader = compileShader(GL_VERTEX_SHADER, vertexShaderSource);
    if (vertexShader == 0) {
        return 0;
    }
    const unsigned int fragmentShader = compileShader(GL_FRAGMENT_SHADER, fragmentShaderSource);
    if (fragmentShader == 0) {
        glDeleteShader(vertexShader);
        return 0;
    }

    const unsigned int shaderProgram = glCreateProgram();
    glAttachShader(shaderProgram, vertexShader);
    glAttachShader(shaderProgram, fragmentShader);
    glLinkProgram(shaderProgram);

    int success = 0;
    glGetProgramiv(shaderProgram, GL_LINK_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetProgramInfoLog(shaderProgram, 512, nullptr, infoLog);
        std::fprintf(stderr, "Shader link failed: %s\n", infoLog);
        glDeleteProgram(shaderProgram);
        glDeleteShader(vertexShader);
        glDeleteShader(fragmentShader);
        return 0;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);
    return shaderProgram;
}

} // namespace

bool SimpleRenderer::initialize() {
    program = createProgram();
    if (program == 0) {
        return false;
    }

    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, 0, nullptr, GL_DYNAMIC_DRAW);

    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex), reinterpret_cast<void*>(0));

    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(LineVertex), reinterpret_cast<void*>(3 * sizeof(float)));

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);

    return true;
}

void SimpleRenderer::shutdown() {
    if (vbo != 0) {
        glDeleteBuffers(1, &vbo);
        vbo = 0;
    }
    if (vao != 0) {
        glDeleteVertexArrays(1, &vao);
        vao = 0;
    }
    if (program != 0) {
        glDeleteProgram(program);
        program = 0;
    }
}

void SimpleRenderer::beginFrame() {
    lineVertices.clear();
    pointVertices.clear();
}

void SimpleRenderer::addLine(const Vec3& from, const Vec3& to, const Vec3& color) {
    lineVertices.push_back({
        static_cast<float>(from.x), static_cast<float>(from.y), static_cast<float>(from.z),
        static_cast<float>(color.x), static_cast<float>(color.y), static_cast<float>(color.z)
    });
    lineVertices.push_back({
        static_cast<float>(to.x), static_cast<float>(to.y), static_cast<float>(to.z),
        static_cast<float>(color.x), static_cast<float>(color.y), static_cast<float>(color.z)
    });
}

void SimpleRenderer::addPoint(const Vec3& point, const Vec3& color) {
    pointVertices.push_back({
        static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z),
        static_cast<float>(color.x), static_cast<float>(color.y), static_cast<float>(color.z)
    });
}

void SimpleRenderer::render(const Mat4& viewProjection, float pointSize) {
    if (program == 0 || vao == 0 || vbo == 0) {
        return;
    }

    glUseProgram(program);
    const int location = glGetUniformLocation(program, "uViewProjection");
    glUniformMatrix4fv(location, 1, GL_FALSE, viewProjection.m.data());

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);

    if (!lineVertices.empty()) {
        glBufferData(
            GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(lineVertices.size() * sizeof(LineVertex)),
            lineVertices.data(),
            GL_DYNAMIC_DRAW
        );
        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(lineVertices.size()));
    }

    if (!pointVertices.empty()) {
        glPointSize(pointSize);
        glBufferData(
            GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(pointVertices.size() * sizeof(LineVertex)),
            pointVertices.data(),
            GL_DYNAMIC_DRAW
        );
        glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(pointVertices.size()));
    }

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
    glUseProgram(0);
}

} // namespace coord
