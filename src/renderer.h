#pragma once

struct GLFWwindow;
class Simulation;

class Renderer {
public:
    bool init(int width, int height, const char* title);
    void render(const Simulation& sim);
    void cleanup();

    GLFWwindow* window() const { return window_; }

private:
    void drawCircle(float cx, float cy, float r,
                    float cr, float cg, float cb, int segs = 16) const;
    void drawRect(float x, float y, float w, float h,
                  float cr, float cg, float cb) const;
    void drawRectOutline(float x, float y, float w, float h,
                         float cr, float cg, float cb) const;
    void drawLine(float x1, float y1, float x2, float y2,
                  float cr, float cg, float cb) const;

    GLFWwindow* window_ = nullptr;
    int width_ = 0, height_ = 0;
};
