#include "quadtree.h"

Quadtree::Quadtree(Rect bounds, int capacity, int max_depth, int depth)
    : bounds_(bounds), capacity_(capacity), max_depth_(max_depth), depth_(depth) {
    entries_.reserve(capacity);
}

void Quadtree::clear() {
    entries_.clear();
    divided_ = false;
    nw_.reset(); ne_.reset(); sw_.reset(); se_.reset();
}

void Quadtree::subdivide() {
    float hw = bounds_.w * 0.5f, hh = bounds_.h * 0.5f;
    float x = bounds_.x, y = bounds_.y;
    int d = depth_ + 1;

    nw_ = std::make_unique<Quadtree>(Rect{x,      y,      hw, hh}, capacity_, max_depth_, d);
    ne_ = std::make_unique<Quadtree>(Rect{x + hw,  y,      hw, hh}, capacity_, max_depth_, d);
    sw_ = std::make_unique<Quadtree>(Rect{x,      y + hh, hw, hh}, capacity_, max_depth_, d);
    se_ = std::make_unique<Quadtree>(Rect{x + hw, y + hh, hw, hh}, capacity_, max_depth_, d);
    divided_ = true;

    for (auto& e : entries_) {
        nw_->insert(e.idx, e.pos);
        ne_->insert(e.idx, e.pos);
        sw_->insert(e.idx, e.pos);
        se_->insert(e.idx, e.pos);
    }
    entries_.clear();
}

void Quadtree::insert(int agent_idx, glm::vec2 pos) {
    if (!bounds_.contains(pos)) return;

    if (!divided_) {
        if (static_cast<int>(entries_.size()) < capacity_ || depth_ >= max_depth_) {
            entries_.push_back({agent_idx, pos});
            return;
        }
        subdivide();
    }

    nw_->insert(agent_idx, pos);
    ne_->insert(agent_idx, pos);
    sw_->insert(agent_idx, pos);
    se_->insert(agent_idx, pos);
}

void Quadtree::query(Rect range, std::vector<int>& results) const {
    if (!bounds_.intersects(range)) return;

    if (!divided_) {
        for (auto& e : entries_)
            if (range.contains(e.pos))
                results.push_back(e.idx);
        return;
    }

    nw_->query(range, results);
    ne_->query(range, results);
    sw_->query(range, results);
    se_->query(range, results);
}

void Quadtree::collectNodes(std::vector<Rect>& out) const {
    out.push_back(bounds_);
    if (divided_) {
        nw_->collectNodes(out);
        ne_->collectNodes(out);
        sw_->collectNodes(out);
        se_->collectNodes(out);
    }
}
