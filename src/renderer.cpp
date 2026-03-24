#include "renderer.h"
#include "simulation.h"

#include <GLFW/glfw3.h>
#include <cmath>

// ── Window setup ────────────────────────────────────────────
bool Renderer::init(int width, int height, const char* title) {
    if (!glfwInit()) return false;

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);

    window_ = glfwCreateWindow(width, height, title, nullptr, nullptr);
    if (!window_) { glfwTerminate(); return false; }

    glfwMakeContextCurrent(window_);
    glfwSwapInterval(1);

    width_  = width;
    height_ = height;

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, width, height, 0, -1, 1);   // top-left origin
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    return true;
}

// ── Frame ───────────────────────────────────────────────────
void Renderer::render(const Simulation& sim) {
    glClearColor(0.11f, 0.11f, 0.14f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    // Obstacles
    auto obstacles = sim.getObstacles();
    for (auto& o : obstacles)
        drawRect(o.x, o.y, o.w, o.h, 0.28f, 0.28f, 0.32f);

    // Agents
    auto agents = sim.getAgents();
    for (auto& a : agents) {
        if (a.reached_goal) continue;
        drawCircle(a.pos.x, a.pos.y, a.radius,
                   a.color.r, a.color.g, a.color.b);
    }

    // Debug: quadtree
    if (sim.show_quadtree.load()) {
        std::vector<Rect> nodes;
        sim.getQuadtreeNodes(nodes);
        for (auto& r : nodes)
            drawRectOutline(r.x, r.y, r.w, r.h, 0.18f, 0.38f, 0.18f);
    }

    // Debug: paths
    if (sim.show_paths.load()) {
        for (auto& a : agents) {
            if (a.reached_goal || a.path.empty()) continue;
            for (int k = a.waypoint_idx;
                 k < static_cast<int>(a.path.size()) - 1; ++k)
                drawLine(a.path[k].x, a.path[k].y,
                         a.path[k + 1].x, a.path[k + 1].y,
                         0.0f, 0.8f, 0.0f);
        }
    }
}

// ── Primitive helpers ───────────────────────────────────────
void Renderer::drawCircle(float cx, float cy, float r,
                           float cr, float cg, float cb, int segs) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2f(cx, cy);
    for (int i = 0; i <= segs; ++i) {
        float a = 6.2831853f * i / segs;
        glVertex2f(cx + r * std::cos(a), cy + r * std::sin(a));
    }
    glEnd();
}

void Renderer::drawRect(float x, float y, float w, float h,
                         float cr, float cg, float cb) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_QUADS);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();
}

void Renderer::drawRectOutline(float x, float y, float w, float h,
                                float cr, float cg, float cb) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_LINE_LOOP);
    glVertex2f(x, y);
    glVertex2f(x + w, y);
    glVertex2f(x + w, y + h);
    glVertex2f(x, y + h);
    glEnd();
}

void Renderer::drawLine(float x1, float y1, float x2, float y2,
                         float cr, float cg, float cb) const {
    glColor3f(cr, cg, cb);
    glBegin(GL_LINES);
    glVertex2f(x1, y1);
    glVertex2f(x2, y2);
    glEnd();
}

void Renderer::cleanup() {
    if (window_) glfwDestroyWindow(window_);
    glfwTerminate();
}
