#pragma once
#include "agent.h"
#include "quadtree.h"
#include "pathfinder.h"
#include <vector>
#include <memory>
#include <mutex>
#include <atomic>

struct ObstacleRect { float x, y, w, h; };

class Simulation {
public:
    void init(int width, int height);
    void update(float dt);
    void addObstacle(float cx, float cy, float w, float h);

    // Thread-safe reads
    std::vector<Agent>              getAgents()    const;
    std::vector<ObstacleRect>       getObstacles() const;
    void                            getQuadtreeNodes(std::vector<Rect>& out) const;
    int                             agentCount()   const;
    const Pathfinder&               pathfinder()   const { return *pathfinder_; }

    std::atomic<bool> running       {true};
    std::atomic<bool> show_quadtree {false};
    std::atomic<bool> show_paths    {false};

private:
    void spawnAgents();
    void setupObstacles();
    void computePaths();
    glm::vec2 computeForces(int i, const Quadtree& qt) const;

    std::vector<Agent>        agents_;
    std::vector<ObstacleRect> obstacles_;
    std::unique_ptr<Pathfinder> pathfinder_;
    std::unique_ptr<Quadtree>   quadtree_;
    mutable std::mutex mutex_;

    int world_w_ = 0, world_h_ = 0;

    // Social-force parameters
    static constexpr float kRepulsion       = 3000.0f;
    static constexpr float kRepulsionRange  = 15.0f;
    static constexpr float kWallRepulsion   = 5000.0f;
    static constexpr float kWallRange       = 20.0f;
    static constexpr float kRelaxation      = 0.5f;
    static constexpr float kCohesion        = 200.0f;
    static constexpr float kCohesionRange   = 30.0f;
};
