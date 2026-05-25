
#include <rrt_planner/rrt_planner.h>
#include <cstdlib>
#include <ctime>

namespace rrt_planner {

    RRTPlanner::RRTPlanner(costmap_2d::Costmap2DROS *costmap, 
            const rrt_params& params) : params_(params), collision_dect_(costmap) {

        costmap_ = costmap->getCostmap();
        map_width_  = costmap_->getSizeInMetersX();
        map_height_ = costmap_->getSizeInMetersY();

        // Limites ajustados para o mundo TurtleBot3
        random_double_x.setRange(-2.5, 2.5);
        random_double_y.setRange(-2.5, 2.5);

        nodes_.reserve(params_.max_num_nodes);
        
        // Inicializar random seed
        std::srand(std::time(0));
    }

    bool RRTPlanner::planPath() {
        ROS_WARN("[RRT] === PLANNING STARTED ===");
        ROS_INFO("[RRT] Start: (%.2f, %.2f)", start_[0], start_[1]);
        ROS_INFO("[RRT] Goal: (%.2f, %.2f)", goal_[0], goal_[1]);

        nodes_.clear();
        createNewNode(start_, -1);

        double *p_rand, *p_new;
        Node nearest_node;

        for (unsigned int k = 1; k <= params_.max_num_nodes; k++) {
            p_rand = sampleRandomPoint();
            nearest_node = nodes_[getNearestNodeId(p_rand)];
            p_new = extendTree(nearest_node.pos, p_rand);

            // DEBUG: Ver pontos gerados
            if (k <= 10) {
                ROS_INFO("[RRT] Iter %d: rand(%.2f,%.2f) -> new(%.2f,%.2f)", 
                         k, p_rand[0], p_rand[1], p_new[0], p_new[1]);
            }

            if (!collision_dect_.obstacleBetween(nearest_node.pos, p_new)) {
                createNewNode(p_new, nearest_node.node_id);
            
                // DEBUG: Ver crescimento da árvore
                if (k % 500 == 0) {
                    ROS_INFO("[RRT] Iter %d: tree size = %zu", k, nodes_.size());
                }
            
            } else {
                // DEBUG: Ver colisões
                if (k <= 10) {
                    ROS_INFO("[RRT] Iter %d: COLLISION detected", k);
                }
                continue;
            }

            if(k > params_.min_num_nodes) {
                double dist_to_goal = computeDistance(p_new, goal_);
                if (dist_to_goal <= params_.goal_tolerance){
                    ROS_WARN("[RRT] === PATH FOUND at iter %d! Distance to goal: %.3f ===", k, dist_to_goal);
                    return true;
                }
            }
        }
    
        ROS_ERROR("[RRT] === PATH NOT FOUND. Final tree size: %zu ===", nodes_.size());
        return false;
    }

    int RRTPlanner::getNearestNodeId(const double *point) {
        int nearest_id = 0;
        double min_dist = std::numeric_limits<double>::max();

        for (size_t i = 0; i < nodes_.size(); i++) {
            double dx = nodes_[i].pos[0] - point[0];
            double dy = nodes_[i].pos[1] - point[1];
            double dist = sqrt(dx*dx + dy*dy);

            if (dist < min_dist) {
                min_dist = dist;
                nearest_id = i;
            }
        }

        return nearest_id;
    }

    void RRTPlanner::createNewNode(const double* pos, int parent_node_id) {
        Node new_node;

        // atribui ID sequencial
        new_node.node_id = nodes_.size();

        // copia posição
        new_node.pos[0] = pos[0];
        new_node.pos[1] = pos[1];

        // define pai
        new_node.parent_id = parent_node_id;

        nodes_.emplace_back(new_node);
    }

    double* RRTPlanner::sampleRandomPoint() {
        // Goal biasing simples - 10% chance de amostrar o goal
        double random_value = std::rand() / (double)RAND_MAX;
        
        if (random_value < 0.1) {  // 10% de bias para o goal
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
        double norm = sqrt(dx*dx + dy*dy);

        if (norm < 1e-6) {
            candidate_point_[0] = point_nearest[0];
            candidate_point_[1] = point_nearest[1];
        } else {
            candidate_point_[0] = point_nearest[0] + params_.step * (dx / norm);
            candidate_point_[1] = point_nearest[1] + params_.step * (dy / norm);
        }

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