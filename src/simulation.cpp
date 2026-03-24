#include "simulation.h"
#include <random>
#include <algorithm>
#include <cmath>

// ── Initialisation ──────────────────────────────────────────
void Simulation::init(int width, int height) {
    world_w_ = width;
    world_h_ = height;

    int cell = 10;
    pathfinder_ = std::make_unique<Pathfinder>(width / cell, height / cell, cell);

    setupObstacles();
    spawnAgents();
    computePaths();
}

void Simulation::setupObstacles() {
    // Two vertical barriers with gaps — creates interesting bidirectional flow
    obstacles_.push_back({440, 0,   40, 250});
    obstacles_.push_back({440, 340, 40, 100});
    obstacles_.push_back({440, 530, 40, 190});

    obstacles_.push_back({800, 0,   40, 200});
    obstacles_.push_back({800, 300, 40, 200});
    obstacles_.push_back({800, 600, 40, 120});

    for (auto& o : obstacles_)
        pathfinder_->blockRect(o.x, o.y, o.w, o.h, 8.0f);
}

void Simulation::spawnAgents() {
    std::mt19937 rng(42);
    auto rf = [&](float lo, float hi) {
        return std::uniform_real_distribution<float>(lo, hi)(rng);
    };

    constexpr int PER_GROUP = 500;

    // Group 0 — blue, left → right
    for (int i = 0; i < PER_GROUP; ++i) {
        Agent a;
        a.pos   = {rf(20, 180), rf(20, static_cast<float>(world_h_ - 20))};
        a.goal  = {rf(static_cast<float>(world_w_ - 180), static_cast<float>(world_w_ - 20)),
                    rf(20, static_cast<float>(world_h_ - 20))};
        a.radius       = rf(3.5f, 5.5f);
        a.desired_speed = rf(60, 100);
        a.max_speed     = a.desired_speed * 1.5f;
        a.group_id = 0;
        a.color    = {0.2f, 0.6f, 1.0f};
        agents_.push_back(a);
    }

    // Group 1 — orange, right → left
    for (int i = 0; i < PER_GROUP; ++i) {
        Agent a;
        a.pos   = {rf(static_cast<float>(world_w_ - 180), static_cast<float>(world_w_ - 20)),
                    rf(20, static_cast<float>(world_h_ - 20))};
        a.goal  = {rf(20, 180), rf(20, static_cast<float>(world_h_ - 20))};
        a.radius       = rf(3.5f, 5.5f);
        a.desired_speed = rf(60, 100);
        a.max_speed     = a.desired_speed * 1.5f;
        a.group_id = 1;
        a.color    = {1.0f, 0.5f, 0.15f};
        agents_.push_back(a);
    }
}

void Simulation::computePaths() {
    for (auto& a : agents_) {
        if (a.needs_path && !a.reached_goal) {
            a.path = pathfinder_->findPath(a.pos, a.goal);
            a.waypoint_idx = 0;
            a.needs_path   = false;
        }
    }
}

// ── Per-frame update ────────────────────────────────────────
void Simulation::update(float dt) {
    std::lock_guard<std::mutex> lock(mutex_);

    // Rebuild quadtree
    quadtree_ = std::make_unique<Quadtree>(
        Rect{0, 0, static_cast<float>(world_w_), static_cast<float>(world_h_)});
    for (int i = 0; i < static_cast<int>(agents_.size()); ++i)
        if (!agents_[i].reached_goal)
            quadtree_->insert(i, agents_[i].pos);

    // Integrate each agent
    for (int i = 0; i < static_cast<int>(agents_.size()); ++i) {
        Agent& a = agents_[i];
        if (a.reached_goal) continue;

        a.advanceWaypoint(12.0f);

        if (glm::distance(a.pos, a.goal) < 15.0f) {
            a.reached_goal = true;
            a.vel = glm::vec2(0);
            continue;
        }

        glm::vec2 force = computeForces(i, *quadtree_);
        a.vel += (force / a.mass) * dt;

        float speed = glm::length(a.vel);
        if (speed > a.max_speed)
            a.vel *= a.max_speed / speed;

        a.pos += a.vel * dt;
        a.pos = glm::clamp(a.pos,
                            glm::vec2(a.radius),
                            glm::vec2(world_w_ - a.radius, world_h_ - a.radius));
    }

    // Periodically repath stuck agents
    static int tick = 0;
    if (++tick % 120 == 0) {
        for (auto& a : agents_)
            if (!a.reached_goal && glm::length(a.vel) < 5.0f)
                a.needs_path = true;
        computePaths();
    }
}

// ── Social-force model ──────────────────────────────────────
glm::vec2 Simulation::computeForces(int i, const Quadtree& qt) const {
    const Agent& a = agents_[i];
    glm::vec2 force(0.0f);

    // 1. Driving force toward current waypoint / goal
    glm::vec2 target = a.currentTarget();
    glm::vec2 dir_to_target = target - a.pos;
    float d = glm::length(dir_to_target);
    if (d > 0.1f) dir_to_target /= d;

    glm::vec2 desired_vel = dir_to_target * a.desired_speed;
    force += (desired_vel - a.vel) * (a.mass / kRelaxation);

    // 2. Agent-agent repulsion + group cohesion
    float qr = 50.0f;
    Rect range{a.pos.x - qr, a.pos.y - qr, qr * 2, qr * 2};
    std::vector<int> nearby;
    qt.query(range, nearby);

    for (int j : nearby) {
        if (j == i) continue;
        const Agent& b = agents_[j];
        glm::vec2 diff = a.pos - b.pos;
        float dist = glm::length(diff);
        if (dist < 0.01f) continue;
        glm::vec2 n = diff / dist;

        float overlap = a.radius + b.radius - dist;

        // Exponential repulsion
        force += n * kRepulsion * std::exp(overlap / kRepulsionRange);

        // Hard push-back on overlap
        if (overlap > 0)
            force += n * overlap * 5000.0f;

        // Group cohesion: mild attraction to same-group neighbours
        if (b.group_id == a.group_id && dist > a.radius + b.radius && dist < kCohesionRange)
            force -= n * kCohesion * (1.0f - dist / kCohesionRange);
    }

    // 3. Obstacle repulsion
    for (auto& obs : obstacles_) {
        float cx = std::max(obs.x, std::min(a.pos.x, obs.x + obs.w));
        float cy = std::max(obs.y, std::min(a.pos.y, obs.y + obs.h));
        glm::vec2 diff = a.pos - glm::vec2(cx, cy);
        float dist = glm::length(diff);
        if (dist < 0.01f) { force.y -= kWallRepulsion; continue; }
        if (dist < kWallRange * 2.0f) {
            glm::vec2 n = diff / dist;
            force += n * kWallRepulsion * std::exp(-dist / kWallRange);
            if (dist < a.radius)
                force += n * (a.radius - dist) * 8000.0f;
        }
    }

    // 4. Boundary repulsion
    auto border = [&](float v, float lo, float hi, float sign) {
        float d2 = (sign > 0) ? v - lo : hi - v;
        if (d2 < 20.0f) return sign * kWallRepulsion * std::exp(-d2 / 10.0f);
        return 0.0f;
    };
    force.x += border(a.pos.x, 0, 0, 1);
    force.x += border(a.pos.x, 0, static_cast<float>(world_w_), -1);
    force.y += border(a.pos.y, 0, 0, 1);
    force.y += border(a.pos.y, 0, static_cast<float>(world_h_), -1);

    return force;
}

// ── Dynamic obstacle placement ──────────────────────────────
void Simulation::addObstacle(float cx, float cy, float w, float h) {
    std::lock_guard<std::mutex> lock(mutex_);
    ObstacleRect obs{cx - w * 0.5f, cy - h * 0.5f, w, h};
    obstacles_.push_back(obs);
    pathfinder_->blockRect(obs.x, obs.y, obs.w, obs.h, 8.0f);

    for (auto& a : agents_)
        if (!a.reached_goal && glm::distance(a.pos, glm::vec2(cx, cy)) < 120.0f)
            a.needs_path = true;
    computePaths();
}

// ── Thread-safe accessors ───────────────────────────────────
std::vector<Agent> Simulation::getAgents() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return agents_;
}

std::vector<ObstacleRect> Simulation::getObstacles() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return obstacles_;
}

void Simulation::getQuadtreeNodes(std::vector<Rect>& out) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (quadtree_) quadtree_->collectNodes(out);
}

int Simulation::agentCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<int>(agents_.size());
}
