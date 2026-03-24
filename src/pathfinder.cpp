#include "pathfinder.h"
#include <queue>
#include <algorithm>
#include <cmath>

Pathfinder::Pathfinder(int grid_w, int grid_h, int cell_size)
    : grid_w_(grid_w), grid_h_(grid_h), cell_size_(cell_size),
      blocked_(grid_w * grid_h, false) {}

bool Pathfinder::inBounds(int gx, int gy) const {
    return gx >= 0 && gx < grid_w_ && gy >= 0 && gy < grid_h_;
}

bool Pathfinder::isBlocked(int gx, int gy) const {
    return !inBounds(gx, gy) || blocked_[idx(gx, gy)];
}

glm::ivec2 Pathfinder::worldToGrid(glm::vec2 p) const {
    return {static_cast<int>(p.x) / cell_size_,
            static_cast<int>(p.y) / cell_size_};
}

glm::vec2 Pathfinder::gridToWorld(int gx, int gy) const {
    return {gx * cell_size_ + cell_size_ * 0.5f,
            gy * cell_size_ + cell_size_ * 0.5f};
}

void Pathfinder::blockRect(float x, float y, float w, float h, float pad) {
    int gx0 = static_cast<int>((x - pad) / cell_size_);
    int gy0 = static_cast<int>((y - pad) / cell_size_);
    int gx1 = static_cast<int>((x + w + pad) / cell_size_);
    int gy1 = static_cast<int>((y + h + pad) / cell_size_);
    for (int gy = gy0; gy <= gy1; ++gy)
        for (int gx = gx0; gx <= gx1; ++gx)
            if (inBounds(gx, gy)) blocked_[idx(gx, gy)] = true;
}

// ── A* with 8-directional movement ──────────────────────────
std::vector<glm::vec2> Pathfinder::findPath(glm::vec2 start, glm::vec2 goal) const {
    glm::ivec2 s = glm::clamp(worldToGrid(start),
                               glm::ivec2(0), glm::ivec2(grid_w_ - 1, grid_h_ - 1));
    glm::ivec2 g = glm::clamp(worldToGrid(goal),
                               glm::ivec2(0), glm::ivec2(grid_w_ - 1, grid_h_ - 1));

    // If goal cell is blocked, find nearest unblocked cell
    if (blocked_[idx(g.x, g.y)]) {
        bool found = false;
        for (int r = 1; r < 30 && !found; ++r)
            for (int dy = -r; dy <= r && !found; ++dy)
                for (int dx = -r; dx <= r && !found; ++dx)
                    if ((std::abs(dx) == r || std::abs(dy) == r) &&
                        inBounds(g.x + dx, g.y + dy) &&
                        !blocked_[idx(g.x + dx, g.y + dy)]) {
                        g = {g.x + dx, g.y + dy};
                        found = true;
                    }
        if (!found) return {};
    }
    if (blocked_[idx(s.x, s.y)]) return {};

    struct Node {
        int x, y; float g, f;
        bool operator>(const Node& o) const { return f > o.f; }
    };

    auto heuristic = [](int x1, int y1, int x2, int y2) {
        int dx = std::abs(x1 - x2), dy = std::abs(y1 - y2);
        return static_cast<float>(dx + dy) + (1.414f - 2.0f) * std::min(dx, dy);
    };

    int total = grid_w_ * grid_h_;
    std::vector<float> g_cost(total, 1e18f);
    std::vector<int>   came_from(total, -1);
    std::vector<bool>  closed(total, false);

    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    g_cost[idx(s.x, s.y)] = 0;
    open.push({s.x, s.y, 0, heuristic(s.x, s.y, g.x, g.y)});

    constexpr int DX[] = {-1, 0, 1, -1, 1, -1, 0, 1};
    constexpr int DY[] = {-1,-1,-1,  0, 0,  1, 1, 1};
    constexpr float DC[] = {1.414f,1,1.414f,1,1,1.414f,1,1.414f};

    while (!open.empty()) {
        Node cur = open.top(); open.pop();
        int ci = idx(cur.x, cur.y);
        if (closed[ci]) continue;
        closed[ci] = true;

        if (cur.x == g.x && cur.y == g.y) {
            std::vector<glm::vec2> path;
            for (int i = ci; i != -1; i = came_from[i])
                path.push_back(gridToWorld(i % grid_w_, i / grid_w_));
            std::reverse(path.begin(), path.end());
            return path;
        }

        for (int d = 0; d < 8; ++d) {
            int nx = cur.x + DX[d], ny = cur.y + DY[d];
            if (!inBounds(nx, ny) || blocked_[idx(nx, ny)]) continue;
            // Diagonal: both adjacent cells must be free
            if (DX[d] != 0 && DY[d] != 0 &&
                (blocked_[idx(cur.x + DX[d], cur.y)] ||
                 blocked_[idx(cur.x, cur.y + DY[d])]))
                continue;

            int ni = idx(nx, ny);
            if (closed[ni]) continue;
            float ng = g_cost[ci] + DC[d];
            if (ng < g_cost[ni]) {
                g_cost[ni] = ng;
                came_from[ni] = ci;
                open.push({nx, ny, ng, ng + heuristic(nx, ny, g.x, g.y)});
            }
        }
    }
    return {};
}
