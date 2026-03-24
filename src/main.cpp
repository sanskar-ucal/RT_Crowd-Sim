#include "simulation.h"
#include "renderer.h"

#include <GLFW/glfw3.h>
#include <thread>
#include <chrono>
#include <string>

int main() {
    constexpr int W = 1280, H = 720;

    Renderer renderer;
    if (!renderer.init(W, H, "RT Crowd-Sim | 1000 agents"))
        return -1;

    Simulation sim;
    sim.init(W, H);

    // ── Input callbacks ─────────────────────────────────────
    glfwSetWindowUserPointer(renderer.window(), &sim);

    glfwSetKeyCallback(renderer.window(),
        [](GLFWwindow* w, int key, int /*scan*/, int action, int /*mods*/) {
            if (action != GLFW_PRESS) return;
            auto* s = static_cast<Simulation*>(glfwGetWindowUserPointer(w));
            if (key == GLFW_KEY_Q)      s->show_quadtree = !s->show_quadtree.load();
            if (key == GLFW_KEY_P)      s->show_paths    = !s->show_paths.load();
            if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, GLFW_TRUE);
        });

    glfwSetMouseButtonCallback(renderer.window(),
        [](GLFWwindow* w, int button, int action, int /*mods*/) {
            if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS) {
                double mx, my;
                glfwGetCursorPos(w, &mx, &my);
                auto* s = static_cast<Simulation*>(glfwGetWindowUserPointer(w));
                s->addObstacle(static_cast<float>(mx), static_cast<float>(my), 40, 40);
            }
        });

    // ── Simulation thread ───────────────────────────────────
    std::thread sim_thread([&]() {
        constexpr float dt = 1.0f / 60.0f;
        while (sim.running.load()) {
            auto t0 = std::chrono::high_resolution_clock::now();
            sim.update(dt);
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::high_resolution_clock::now() - t0).count();
            if (elapsed < 16)
                std::this_thread::sleep_for(std::chrono::milliseconds(16 - elapsed));
        }
    });

    // ── Render loop ─────────────────────────────────────────
    int  frames = 0;
    double last  = glfwGetTime();

    while (!glfwWindowShouldClose(renderer.window())) {
        glfwPollEvents();
        renderer.render(sim);
        glfwSwapBuffers(renderer.window());

        ++frames;
        double now = glfwGetTime();
        if (now - last >= 1.0) {
            std::string title = "RT Crowd-Sim | agents: "
                + std::to_string(sim.agentCount())
                + " | FPS: " + std::to_string(frames);
            glfwSetWindowTitle(renderer.window(), title.c_str());
            frames = 0;
            last   = now;
        }
    }

    sim.running = false;
    sim_thread.join();
    renderer.cleanup();
}
