#pragma once
#include <glm/glm.hpp>
#include <vector>

class Pathfinder {
public:
    Pathfinder(int grid_w, int grid_h, int cell_size);

    void blockRect(float x, float y, float w, float h, float padding = 0.0f);
    bool isBlocked(int gx, int gy) const;

    std::vector<glm::vec2> findPath(glm::vec2 start, glm::vec2 goal) const;

    int gridW()    const { return grid_w_; }
    int gridH()    const { return grid_h_; }
    int cellSize() const { return cell_size_; }

private:
    int grid_w_, grid_h_, cell_size_;
    std::vector<bool> blocked_;

    glm::ivec2 worldToGrid(glm::vec2 p) const;
    glm::vec2  gridToWorld(int gx, int gy) const;
    int  idx(int gx, int gy) const { return gy * grid_w_ + gx; }
    bool inBounds(int gx, int gy) const;
};
