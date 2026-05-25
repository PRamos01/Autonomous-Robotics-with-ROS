#include <rrt_planner/rrt_planner.h>
#include <cmath>
#include <limits>
#include <algorithm>
#include <cstdlib>

namespace rrt_planner {

    RRTPlanner::RRTPlanner(costmap_2d::Costmap2DROS *costmap, const rrt_params& params)
        : params_(params), collision_dect_(costmap) {

        costmap_ = costmap->getCostmap();
        map_width_  = costmap_->getSizeInMetersX() / 2.0;
        map_height_ = costmap_->getSizeInMetersY() / 2.0;

        random_double_x.setRange(-map_width_, map_width_);
        random_double_y.setRange(-map_height_, map_height_);

        nodes_.reserve(params_.max_num_nodes);
    }

    bool RRTPlanner::planPath() {

        // Limpar nós antigos
        nodes_.clear();

        // Nó inicial
        createNewNode(start_, -1);

        double *p_rand, *p_new;
        Node nearest_node;

        for (unsigned int k = 1; k <= params_.max_num_nodes; k++) {

            p_rand = sampleRandomPoint();
            nearest_node = nodes_[getNearestNodeId(p_rand)];
            p_new = extendTree(nearest_node.pos, p_rand); // novo ponto

            if (!collision_dect_.obstacleBetween(nearest_node.pos, p_new)) {
                createNewNode(p_new, nearest_node.node_id);
            } else {
                continue;
            }

            // Verificar se chegou ao objetivo
            if (k > params_.min_num_nodes) {

                double dx_goal = p_new[0] - goal_[0];
                double dy_goal = p_new[1] - goal_[1];
                double dist_goal = std::sqrt(dx_goal*dx_goal + dy_goal*dy_goal);

                if (dist_goal <= params_.goal_tolerance) {
                    return true; // Caminho encontrado
                }
            }
        }

        return false; // Não encontrou caminho
    }

    int RRTPlanner::getNearestNodeId(const double *point) {

        int nearest_id = 0;
        double min_dist = std::numeric_limits<double>::max();

        for (size_t i = 0; i < nodes_.size(); i++) {

            double dx = nodes_[i].pos[0] - point[0];
            double dy = nodes_[i].pos[1] - point[1];
            double dist = std::sqrt(dx*dx + dy*dy);

            if (dist < min_dist) {
                min_dist = dist;
                nearest_id = i;
            }
        }

        return nearest_id;
    }

    void RRTPlanner::createNewNode(const double* pos, int parent_node_id) {

        Node new_node;
        new_node.pos[0] = pos[0];
        new_node.pos[1] = pos[1];
        new_node.parent_id = parent_node_id;
        new_node.node_id = nodes_.size();

        nodes_.emplace_back(new_node);
    }

    double* RRTPlanner::sampleRandomPoint() {

        // 10% de chance de escolher o objetivo (goal bias)
        if ((rand() % 100) < 10) {
            rand_point_[0] = goal_[0];
            rand_point_[1] = goal_[1];
        } else {
            rand_point_[0] = random_double_x.generate();
            rand_point_[1] = random_double_y.generate();
        }

        return rand_point_;
    }

    double* RRTPlanner::extendTree(const double* point_nearest, const double* point_rand) {

        double dx = point_rand[0] - point_nearest[0];
        double dy = point_rand[1] - point_nearest[1];
        double dist = std::sqrt(dx*dx + dy*dy);

        if (dist < 1e-6) {
            candidate_point_[0] = point_nearest[0];
            candidate_point_[1] = point_nearest[1];
            return candidate_point_;
        }

        double scale = params_.step / dist;

        candidate_point_[0] = point_nearest[0] + dx * scale;
        candidate_point_[1] = point_nearest[1] + dy * scale;

        return candidate_point_;
    }

    const std::vector<Node>& RRTPlanner::getTree() {
        return nodes_;
    }

    void RRTPlanner::setStart(double *start) {
        start_[0] = start[0];
        start_[1] = start[1];
    }

    void RRTPlanner::setGoal(double *goal) {
        goal_[0] = goal[0];
        goal_[1] = goal[1];
    }

};


