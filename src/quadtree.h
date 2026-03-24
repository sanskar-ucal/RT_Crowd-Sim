#pragma once
#include <glm/glm.hpp>
#include <vector>
#include <memory>

struct Rect {
    float x, y, w, h;

    bool contains(glm::vec2 p) const {
        return p.x >= x && p.x < x + w && p.y >= y && p.y < y + h;
    }
    bool intersects(const Rect& o) const {
        return !(o.x > x + w || o.x + o.w < x ||
                 o.y > y + h || o.y + o.h < y);
    }
};

class Quadtree {
public:
    explicit Quadtree(Rect bounds, int capacity = 8, int max_depth = 8, int depth = 0);

    void clear();
    void insert(int agent_idx, glm::vec2 pos);
    void query(Rect range, std::vector<int>& results) const;
    void collectNodes(std::vector<Rect>& out) const;

private:
    void subdivide();

    struct Entry { int idx; glm::vec2 pos; };

    Rect bounds_;
    int  capacity_;
    int  max_depth_;
    int  depth_;
    bool divided_ = false;

    std::vector<Entry> entries_;
    std::unique_ptr<Quadtree> nw_, ne_, sw_, se_;
};
