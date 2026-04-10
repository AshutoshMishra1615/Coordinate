#include "AppWindow.h"
#include <cstdio>

namespace coord {

AppWindow::AppWindow() = default;

AppWindow::~AppWindow() {
    if (window) {
        glfwDestroyWindow(window);
    }
    glfwTerminate();
}

bool AppWindow::initialize(int width, int height, const char* title) {
    if (!glfwInit()) {
        std::fprintf(stderr, "GLFW init failed\n");
        return false;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    window = glfwCreateWindow(width, height, title, nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Window creation failed\n");
        glfwTerminate();
        return false;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
        std::fprintf(stderr, "GLAD init failed\n");
        return false;
    }

    glEnable(GL_DEPTH_TEST);
    return true;
}

void AppWindow::swapBuffersAndPoll() {
    glfwSwapBuffers(window);
    glfwPollEvents();
}

bool AppWindow::shouldClose() const {
    return glfwWindowShouldClose(window);
}

} // namespace coord