#pragma once

#include <glad/glad.h>
#include <GLFW/glfw3.h>

namespace coord {

class AppWindow {
public:
    AppWindow();
    ~AppWindow();

    bool initialize(int width, int height, const char* title);
    void swapBuffersAndPoll();
    bool shouldClose() const;
    GLFWwindow* get() const { return window; }

private:
   GLFWwindow* window = nullptr;
};

} // namespace coord