#pragma once
#include <glm/glm.hpp>
#include <vector>

struct Agent {
    glm::vec2 pos{0.0f};
    glm::vec2 vel{0.0f};
    glm::vec2 goal{0.0f};

    float radius       = 5.0f;
    float desired_speed = 80.0f;
    float max_speed     = 120.0f;
    float mass          = 1.0f;

    int       group_id = 0;
    glm::vec3 color{0.2f, 0.6f, 1.0f};

    std::vector<glm::vec2> path;
    int  waypoint_idx = 0;
    bool needs_path   = true;
    bool reached_goal = false;

    glm::vec2 currentTarget() const {
        if (path.empty() || waypoint_idx >= static_cast<int>(path.size()))
            return goal;
        return path[waypoint_idx];
    }

    void advanceWaypoint(float threshold = 12.0f) {
        if (waypoint_idx < static_cast<int>(path.size()) &&
            glm::distance(pos, path[waypoint_idx]) < threshold)
            ++waypoint_idx;
    }
};
