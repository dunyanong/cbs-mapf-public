#include "cbs.hpp"
#include <algorithm>
#include <cmath>
#include <chrono>

namespace raplab {

    // ConflictDetector implementation with simplified single-pass conflict detection
    std::vector<std::unique_ptr<Conflict>> ConflictDetector::findConflicts(
        const std::vector<std::vector<long>>& paths,
        const std::vector<long>& starts,
        const std::vector<long>& goals) const {
        
        std::vector<std::unique_ptr<Conflict>> conflicts;
        int num_agents = paths.size();
        
        for (int i = 0; i < num_agents; i++) {
            for (int j = i + 1; j < num_agents; j++) {
                // Single pass to check both vertex and edge conflicts
                const int max_time = std::max(static_cast<int>(paths[i].size()), static_cast<int>(paths[j].size()));
                
                for (int t = 0; t < max_time; t++) {
                    long pos1 = (t < static_cast<int>(paths[i].size())) ? paths[i][t] : paths[i].back();
                    long pos2 = (t < static_cast<int>(paths[j].size())) ? paths[j][t] : paths[j].back();
                    
                    // Check vertex conflict
                    if (pos1 == pos2) {
                        // Handle same start position by ensuring conflict at t=1 if agents stay or move to same position
                        if (t == 0 && !paths[i].empty() && !paths[j].empty() && pos1 == paths[i][0] && pos2 == paths[j][0]) {
                            // Check next step or if agents stay at start
                            long next_pos1 = (paths[i].size() > 1) ? paths[i][1] : paths[i][0];
                            long next_pos2 = (paths[j].size() > 1) ? paths[j][1] : paths[j][0];
                            if (next_pos1 == next_pos2) {
                                conflicts.push_back(std::make_unique<VertexConflict>(i, j, next_pos1, 1));
                            }
                        } else {
                            conflicts.push_back(std::make_unique<VertexConflict>(i, j, pos1, t));
                        }
                        return conflicts; // Return first conflict found for efficiency
                    }
                    
                    // Check edge conflict (swapping positions)
                    if (t > 0 && t < std::min(static_cast<int>(paths[i].size()), static_cast<int>(paths[j].size()))) {
                        if (paths[i][t-1] == paths[j][t] && paths[i][t] == paths[j][t-1]) {
                            conflicts.push_back(std::make_unique<EdgeConflict>(i, j, paths[i][t-1], paths[i][t], t));
                            return conflicts; // Return first conflict found for efficiency
                        }
                    }
                }
            }
        }
        
        return conflicts;
    }

    ConstrainedPathPlanner::ConstrainedPathPlanner(PlannerGraph* graph, double eps) 
        : graph_(graph), eps_(eps) {}

    std::vector<long> ConstrainedPathPlanner::lowLevelPlanPath(int agent, long start, long goal,
        const std::unordered_set<std::shared_ptr<Constraint>, ConstraintHash, ConstraintEqual>& constraints,
        double time_limit) {
        
        if (!graph_) {
            return {};
        }
        
        // Setup A* planner with space-time constraints
        AstarSTGrid2d planner;
        planner.SetGraphPtr(graph_);
        planner.SetHeuWeight(eps_);
        planner.ClearConstraints();
        
        // Apply constraints for this agent using virtual method
        for (const auto& constraint : constraints) {
            if (constraint->getAgent() == agent) {
                constraint->applyConstraintToPlanner(planner);
            }
        }
        
        return planner.PathFinding(start, goal, time_limit, 0);
    }

    CBS::CBS() : MAPFPlanner(), 
                grid_width_(0),
                grid_height_(0),
                eps_(1.0), 
                max_nodes_(100000) { 
        conflict_detector_ = std::make_unique<ConflictDetector>();
    }

    CBS::~CBS() = default;

    // Compute Manhattan distance cost for a single path
    double CBS::computeManhattanPathCost(const std::vector<long>& path) const {
        if (path.empty() || grid_width_ <= 0 || grid_height_ <= 0) {
            return 0.0;
        }
        
        double path_cost = 0.0;
        for (size_t i = 1; i < path.size(); i++) {
            long prev_id = path[i-1];
            long curr_id = path[i];
            
            // Convert to grid coordinates
            int prev_x = static_cast<int>(prev_id % grid_width_);
            int prev_y = static_cast<int>(prev_id / grid_width_);
            int curr_x = static_cast<int>(curr_id % grid_width_);
            int curr_y = static_cast<int>(curr_id / grid_width_);
            
            // Calculate Manhattan distance for 4-directional movement
            path_cost += std::abs(curr_x - prev_x) + std::abs(curr_y - prev_y);
        }
        return path_cost;
    }

    void CBS::log(LogLevel level, const std::string& message) const {
        std::ostream& out = (level == LogLevel::ERROR) ? std::cerr : std::cout;
        std::string level_str;

        switch (level) {
            case LogLevel::ERROR: level_str = "ERROR"; break;
            case LogLevel::INFO:  level_str = "INFO";  break;
            case LogLevel::DEBUG: level_str = "DEBUG"; break;
        }

        out << "[" << level_str << "] CBS: " << message << std::endl;
    }

    bool CBS::isTimeExceeded(const std::chrono::high_resolution_clock::time_point& start_time, double time_limit_seconds) const {
        if (time_limit_seconds <= 0) return false;

        auto current_time = std::chrono::high_resolution_clock::now();

        std::chrono::duration<double> elapsed_duration = current_time - start_time;
        double elapsed_seconds = elapsed_duration.count();

        return elapsed_seconds > time_limit_seconds;
    }

    void CBS::saveFinalSolutionFromNode(const CBSNode& node) {
        solution_ = node.getSolution();
        solution_costs_.clear();
        solution_costs_.resize(solution_.size());
        for (size_t i = 0; i < solution_.size(); i++) {
            solution_costs_[i] = computeManhattanPathCost(solution_[i]);
        }
    }

    void CBS::initializePathPlanner() {
        if (_graph) {
            path_planner_ = std::make_unique<ConstrainedPathPlanner>(_graph, eps_);
            
            if (auto* grid_graph = dynamic_cast<Grid2d*>(_graph)) {
                auto* grid_ptr = grid_graph->GetOccuGridPtr();
                if (grid_ptr && !grid_ptr->empty()) {
                    grid_height_ = static_cast<int>(grid_ptr->size());
                    grid_width_ = static_cast<int>(grid_ptr->at(0).size());
                }
            }
        }
    }

    CBSNode CBS::generateChildNode(const CBSNode& parent, const Conflict& conflict, int child_agent) {
        CBSNode child;
        
        // Copy constraints from parent
        for (const auto& constraint : parent.getConstraints()) {
            child.addConstraint(constraint);
        }
        
        // Copy solution from parent
        child.setSolution(parent.getSolution());
        
        // Add constraint based on conflict type
        if (conflict.getType() == ConflictType::VERTEX) {
            const auto* vc = static_cast<const VertexConflict*>(&conflict);
            auto new_constraint = std::make_shared<VertexConstraint>(child_agent, vc->getVertex(), vc->getTime());
            child.addConstraint(new_constraint);
        } else if (conflict.getType() == ConflictType::EDGE) {
            const auto* ec = static_cast<const EdgeConflict*>(&conflict);
            auto new_constraint = std::make_shared<EdgeConstraint>(child_agent, ec->getVertex1(), ec->getVertex2(), ec->getTime());
            child.addConstraint(new_constraint);
            
            // Also add reverse edge constraint to prevent swapping
            auto reverse_constraint = std::make_shared<EdgeConstraint>(child_agent, ec->getVertex2(), ec->getVertex1(), ec->getTime());
            child.addConstraint(reverse_constraint);
        }
        
        // Replan path
        long start = _starts[child_agent];
        long goal = _goals[child_agent];
        
        auto new_path = path_planner_->lowLevelPlanPath(child_agent, start, goal, 
                                            child.getConstraints());
        
        if (new_path.empty()) {
            return CBSNode();
        }
        
        auto new_solution = child.getSolution();
        new_solution[child_agent] = new_path;
        child.setSolution(new_solution);
        
        double total_cost = calculateSolutionCost(new_solution);
        child.setCost(total_cost);
        
        return child;
    }

    double CBS::calculateSolutionCost(const std::vector<std::vector<long>>& paths) const {
        double total_cost = 0.0;
        for (const auto& path : paths) {
            total_cost += computeManhattanPathCost(path);
        }
        return total_cost;
    }

    // Streamlined CBS algorithm
    int CBS::Solve(std::vector<long>& starts, std::vector<long>& goals, double time_limit, double eps) {
        // Initialize solver state
        _starts = starts;
        _goals = goals;
        _time_limit = time_limit;
        eps_ = eps;
        
        if (starts.size() != goals.size()) {
            log(LogLevel::ERROR, "Mismatched number of starts and goals");
            return -1;
        }
        
        const int num_agents = static_cast<int>(starts.size());
        solution_.clear();
        solution_.resize(num_agents);
        solution_costs_.clear();
        solution_costs_.resize(num_agents, 0.0);
        next_node_id_ = 0; 
        
        // Initialize path planner and extract grid dimensions
        if (!path_planner_) {
            initializePathPlanner();
        }
        
        log(LogLevel::INFO, "Starting CBS with " + std::to_string(num_agents) + " agents");
        
        auto start_time = std::chrono::high_resolution_clock::now();
        
        // Initialize CBS search
        std::priority_queue<CBSNode, std::vector<CBSNode>, std::greater<CBSNode>> open_list;
        
        // Create and validate root node
        CBSNode root;
        std::vector<std::vector<long>> root_solution(num_agents);
        
        bool root_valid = true;
        for (int i = 0; i < num_agents && root_valid; i++) {
            auto path = path_planner_->lowLevelPlanPath(i, starts[i], goals[i], 
                                            root.getConstraints(),
                                            time_limit);
            if (path.empty()) {
                log(LogLevel::ERROR, "No initial path found for agent " + std::to_string(i));
                root_valid = false;
            } else {
                root_solution[i] = path;
            }
        }
        
        if (!root_valid) {
            return -1;
        }
        
        root.setSolution(root_solution);
        // Calculate cost only once when creating root
        double total_cost = calculateSolutionCost(root_solution);
        root.setCost(total_cost);
        root.setNodeId(next_node_id_++);
        open_list.push(root);
        
        // Main CBS loop
        int nodes_expanded = 0;
        while (!open_list.empty() && nodes_expanded < max_nodes_) {
            // Check time limit
            if (isTimeExceeded(start_time, time_limit)) {
                log(LogLevel::INFO, "Time limit exceeded");
                break;
            }
            
            CBSNode current = open_list.top();
            open_list.pop();
            nodes_expanded++;
            
            // Check for conflicts
            auto conflicts = conflict_detector_->findConflicts(current.getSolution(), _starts, _goals);
            
            if (conflicts.empty()) {
                // Solution found!
                log(LogLevel::INFO, "Solution found after expanding " + std::to_string(nodes_expanded) + " nodes");
                saveFinalSolutionFromNode(current);
                return 1;
            }
            
            // Resolve first conflict - sort agents for deterministic behavior
            std::vector<int> agents = {conflicts[0]->getAgent1(), conflicts[0]->getAgent2()};
            std::sort(agents.begin(), agents.end());

            for (int agent : agents) {
                CBSNode child = generateChildNode(current, *conflicts[0], agent);
                if (!child.getSolution().empty()) {
                    child.setNodeId(next_node_id_++);
                    open_list.push(child);
                }
            }
        }
        
        // No solution found
        log(LogLevel::INFO, "No solution found. Nodes expanded: " + std::to_string(nodes_expanded));
        return 0;
    }

    PathSet CBS::GetPlan(long nid) {
        return solution_;
    }

    CostVec CBS::GetPlanCost(long nid) {
        return solution_costs_;
    }
}