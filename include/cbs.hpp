#include "mapf_util.hpp"
#include "search_astar_st.hpp"
#include "movingai_map_parser.hpp"
#include "movingai_scen_parser.hpp"
#include <queue>
#include <unordered_set>
#include <unordered_map>
#include <chrono>
#include <memory>
#include <numeric>

namespace raplab {

    enum class LogLevel { DEBUG, INFO, ERROR };

    enum class ConstraintType { VERTEX, EDGE };

    class Constraint {
        public:
            Constraint(int agent, int time, ConstraintType type)
                : agent_(agent), time_(time), type_(type) {}
            virtual ~Constraint() = default;

            int getAgent() const { return agent_; }
            int getTime() const { return time_; }
            ConstraintType getType() const { return type_; }

            virtual bool operator==(const Constraint& other) const = 0;
            virtual size_t hash() const = 0;
            virtual void applyConstraintToPlanner(AstarSTGrid2d& planner) const = 0;

        protected:
            int agent_;
            int time_;
            ConstraintType type_;
    };

    class VertexConstraint : public Constraint {
        public:
            VertexConstraint(int agent, int vertex, int time)
                : Constraint(agent, time, ConstraintType::VERTEX), vertex_(vertex) {}

            int getVertex() const { return vertex_; }

            bool operator==(const Constraint& other) const override {
                if (other.getType() != ConstraintType::VERTEX) return false;
                const auto* vc = static_cast<const VertexConstraint*>(&other);
                return agent_ == vc->agent_ && vertex_ == vc->vertex_ && time_ == vc->time_;
            }

            size_t hash() const override {
                return std::hash<int>()(agent_) ^ (std::hash<int>()(vertex_) << 1) ^
                    (std::hash<int>()(time_) << 2);
            }

            void applyConstraintToPlanner(AstarSTGrid2d& planner) const override {
                planner.AddNodeCstr(vertex_, time_);
            }

        private:
            int vertex_;
    };

    class EdgeConstraint : public Constraint {
        public:
            EdgeConstraint(int agent, long from, long to, int time)
                : Constraint(agent, time, ConstraintType::EDGE), from_(from), to_(to) {}

            long getFrom() const { return from_; }
            long getTo() const { return to_; }

            bool operator==(const Constraint& other) const override {
                if (other.getType() != ConstraintType::EDGE) return false;
                const auto* ec = static_cast<const EdgeConstraint*>(&other);
                return agent_ == ec->agent_ && from_ == ec->from_ && to_ == ec->to_ &&
                    time_ == ec->time_;
            }

            size_t hash() const override {
                return std::hash<int>()(agent_) ^ (std::hash<long>()(from_) << 1) ^
                    (std::hash<long>()(to_) << 2) ^ (std::hash<int>()(time_) << 3);
            }

            void applyConstraintToPlanner(AstarSTGrid2d& planner) const override {
                planner.AddEdgeCstr(from_, to_, time_);
            }

        private:
            long from_;
            long to_;
        };

        struct ConstraintHash {
            size_t operator()(const std::shared_ptr<Constraint>& c) const {
                return c->hash();
            }
        };

        struct ConstraintEqual {
            bool operator()(const std::shared_ptr<Constraint>& a,
                            const std::shared_ptr<Constraint>& b) const {
                return *a == *b;
            }
    };

    enum class ConflictType { VERTEX, EDGE };

    class Conflict {
        public:
            Conflict(int agent1, int agent2, int time, ConflictType type)
                : agent1_(agent1), agent2_(agent2), time_(time), type_(type) {}
            virtual ~Conflict() = default;

            int getAgent1() const { return agent1_; }
            int getAgent2() const { return agent2_; }
            int getTime() const { return time_; }
            ConflictType getType() const { return type_; }

        protected:
            int agent1_;
            int agent2_;
            int time_;
            ConflictType type_;
    };

    class VertexConflict : public Conflict {
        public:
            VertexConflict(int agent1, int agent2, long vertex, int time)
                : Conflict(agent1, agent2, time, ConflictType::VERTEX),
                vertex_(vertex) {}

            long getVertex() const { return vertex_; }

        private:
            long vertex_;
    };

    class EdgeConflict : public Conflict {
        public:
            EdgeConflict(int agent1, int agent2, long vertex1, long vertex2, int time)
                : Conflict(agent1, agent2, time, ConflictType::EDGE),
                vertex1_(vertex1),
                vertex2_(vertex2) {}

            long getVertex1() const { return vertex1_; }
            long getVertex2() const { return vertex2_; }

        private:
            long vertex1_;
            long vertex2_;
    };

    class CBSNode {
        public:
            CBSNode() : cost_(0.0), node_id_(0) {}

            void addConstraint(std::shared_ptr<Constraint> constraint) {
                constraints_.insert(constraint);
            }

            const std::unordered_set<std::shared_ptr<Constraint>, ConstraintHash, ConstraintEqual>&
            getConstraints() const {
                return constraints_;
            }

            void setSolution(const std::vector<std::vector<long>>& solution) {
                solution_ = solution;
            }

            const std::vector<std::vector<long>>& getSolution() const {
                return solution_;
            }

            void setCost(double cost) { cost_ = cost; }
            double getCost() const { return cost_; }
            
            void setNodeId(int id) { node_id_ = id; }
            int getNodeId() const { return node_id_; }

            // Comparison operator for priority queue - FIFO for tiebreaking
            bool operator>(const CBSNode& other) const { 
                if (std::abs(cost_ - other.cost_) < 1e-9) {
                    return node_id_ > other.node_id_; 
                }
                return cost_ > other.cost_; 
            }

        private:
            std::unordered_set<std::shared_ptr<Constraint>, ConstraintHash, ConstraintEqual> constraints_;
            std::vector<std::vector<long>> solution_;
            double cost_;
            int node_id_;
    };

    class ConflictDetector {
        public:
            ConflictDetector() = default;

            std::vector<std::unique_ptr<Conflict>>
            findConflicts(const std::vector<std::vector<long>>& paths,
                        const std::vector<long>& starts,
                        const std::vector<long>& goals) const;

        private:
            bool hasVertexConflict(const std::vector<long>& path1,
                                const std::vector<long>& path2, int& time,
                                long& vertex, int agent1, int agent2) const;

            bool hasEdgeConflict(const std::vector<long>& path1,
                                const std::vector<long>& path2, int& time,
                                long& from1, long& to1, long& from2, long& to2,
                                int agent1, int agent2) const;
    };

    class ConstrainedPathPlanner {
        public:
            ConstrainedPathPlanner(PlannerGraph* graph, double eps = 1.0);

            std::vector<long>
            lowLevelPlanPath(int agent, long start, long goal,
                    const std::unordered_set<std::shared_ptr<Constraint>,
                                            ConstraintHash, ConstraintEqual>& constraints,
                    double time_limit = 30.0);

        private:
            PlannerGraph* graph_;
            double eps_;
    };

    class CBS : public MAPFPlanner {
        public:
            CBS();
            virtual ~CBS();

            int Solve(std::vector<long>& starts, std::vector<long>& goals,
                    double time_limit, double eps) override;
            PathSet GetPlan(long nid = -1) override;
            CostVec GetPlanCost(long nid = -1) override;

            void SetMaxNodes(int max_nodes) { max_nodes_ = max_nodes; }

        private:
            void initializePathPlanner();
            CBSNode generateChildNode(const CBSNode& parent, const Conflict& conflict,
                                    int child_agent);
            double
            calculateSolutionCost(const std::vector<std::vector<long>>& paths) const;
            double computeManhattanPathCost(const std::vector<long>& path) const;

            void log(LogLevel level, const std::string& message) const;
            bool isTimeExceeded(
                const std::chrono::high_resolution_clock::time_point& start_time,
                double time_limit) const;
            void saveFinalSolutionFromNode(const CBSNode& node);

            std::unique_ptr<ConflictDetector> conflict_detector_;
            std::unique_ptr<ConstrainedPathPlanner> path_planner_;

            int grid_width_;
            int grid_height_;
            std::vector<std::vector<long>> solution_;
            std::vector<double> solution_costs_;

            double eps_;
            int max_nodes_ = 100000;
            int next_node_id_ = 0;
    };
}