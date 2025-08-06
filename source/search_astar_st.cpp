/*******************************************
 * Author: Zhongqiang Richard Ren. 
 * All Rights Reserved. 
 *******************************************/

#include "search_astar_st.hpp"
#include <debug.hpp>
#include <set>
#include <limits>
#include <algorithm>
#include <unordered_set>

namespace raplab{

std::string StateST::ToStr() {
  std::string out = std::to_string(v) + "," + std::to_string(t);
  return out;
};

bool StateST::operator==(StateST& another) {
  return (v == another.v) && (t == another.t);
};

std::ostream& operator<<(std::ostream& os, StateST& s) {
  os << "{id:" << s.id << ",v:" << s.v << ",t:" << s.t << "}";
  return os;
};

/////////////////////////////////////

StateSpaceST::StateSpaceST() {};

StateSpaceST::StateSpaceST(Grid2d* ptr) {
  
};

StateSpaceST::~StateSpaceST() {};

void StateSpaceST::GetSuccs(
  StateST& s,
  std::vector<StateST>* out, 
  std::vector<std::vector<double> >* out_costs)
{
  auto uAll = Grid2d::GetSuccs(s.v);
  uAll.push_back(s.v);
  for (auto& u : uAll){
    int y = _k2r(u); // row
    int x = _k2c(u); // col
    if (!IsWithinBorder(y, x)){
      continue;
    }
    if (_occu_grid_ptr->at(y).at(x) != 0) { // a static obstacle
      continue;
    }
    size_t kth = out->size();
    out->resize(kth+1);
    out->at(kth).v = u;
    out->at(kth).t = s.t + 1;
    out_costs->resize(kth+1);
    out_costs->at(kth).resize(1);
    out_costs->at(kth)[0] = 1;
  }
  return ;
};

//////////


AstarSTGrid2d::AstarSTGrid2d() {
  _class_name = "AstarSTGrid2d";
};

AstarSTGrid2d::~AstarSTGrid2d() {

};

void AstarSTGrid2d::AddNodeCstr(long nid, long t) {
  if ( _avl_node.find(nid) == _avl_node.end() ) {
    _avl_node[nid] = raplab::AVLTree<long>();
  }
  _avl_node[nid].Add(t); // add this unsafe interval.
  // std::cout << "[DEBUG] AstarSTGrid2d::AddNodeCstr: vertex " << nid << " forbidden at time " << t << std::endl;
  if (t > _last_nc_t) {
    _last_nc_t = t;
    // std::cout << " _last_nc_t is updated to " << _last_nc_t << std::endl;
  }
  return;
};

void AstarSTGrid2d::AddEdgeCstr(long u, long v, long t) {
  if ( _avl_edge.find(u) == _avl_edge.end() ) {
    _avl_edge[u] = std::unordered_map<long, raplab::AVLTree<long> >();
  }
  if ( _avl_edge[u].find(v) == _avl_edge[u].end() ) {
    _avl_edge[u][v] = raplab::AVLTree<long>();
  }
  _avl_edge[u][v].Add(t);
  // std::cout << "[DEBUG] AstarSTGrid2d::AddEdgeCstr: edge " << u << "->" << v << " forbidden at time " << t << std::endl;
  return;
};

void AstarSTGrid2d::ClearConstraints() {
  _avl_node.clear();
  _avl_edge.clear();
  _last_nc_t = -1;
  return;
};

int AstarSTGrid2d::_search() {
  
  if (DEBUG_ASTAR_ST){
    std::cout << "[DEBUG] AstarSTGrid2d::_search, _vs = " << _vs << " _vg = " << _vg << " _mode = " 
      << _mode << " _time_limit = " << _time_limit  << " _class_name = " << _class_name << std::endl; 
  }
  if ( !(_graph->HasVertex(_vs)) ) {
    // failed, input src does not exists in the graph.
    std::cout << "[ERROR] AstarSTGrid2d, input v_start " << _vs << " does not exist !!" << std::endl;
    throw std::runtime_error( "[ERROR] AstarSTGrid2d, input v_start does not exist !!" );
    return -1;
  } 
  if ( (_mode == 0 ) && !(_graph->HasVertex(_vg)) ) {
    // failed, input goal does not exists in the graph.
    std::cout << "[ERROR] AstarSTGrid2d, input v_goal " << _vg << " does not exist !!" << std::endl;
    throw std::runtime_error( "[ERROR] AstarSTGrid2d, input v_goal does not exist !!" );
    return -2;
  }

  // Quick path check: if start equals goal, return immediately
  if (_vs == _vg && (_last_nc_t < 0 || _ts > _last_nc_t)) {
    StateST s0;
    s0.v = _vs;
    s0.t = _ts;
    s0.id = _gen_label_id();
    _states[s0.id] = s0;
    _g_all[s0.ToStr()] = 0;
    _parent[s0.id] = -1;
    _reached_goal_state_id = s0.id;
    return 1;
  }

  // Clear heuristic cache for new search
  _heuristic_cache.clear();
  
  //  initialize Dijkstra backward search for better heuristics
  _init_more();

  auto ss = dynamic_cast<StateSpaceST*>(_graph);

  // ### init ###
  SimpleTimer timer;
  timer.Start();

  // Calculate estimated path length (Manhattan distance)
  int vg_row = ss->_k2r(_vg);
  int vg_col = ss->_k2c(_vg);
  int vs_row = ss->_k2r(_vs);
  int vs_col = ss->_k2c(_vs);
  int estimated_path_length = std::abs(vs_row - vg_row) + std::abs(vs_col - vg_col);
  
  // init search
  StateST s0; // initial state
  s0.v = _vs;
  s0.t = _ts;
  s0.id = _gen_label_id();
  _states[s0.id] = s0;
  _g_all[s0.ToStr()] = 0;
  _parent[s0.id] = -1; 
  _reached_goal_state_id = -1;

  _open.push( Node(s0.id, 0, _heuristic(s0.v)) );

  long n_exp = 0;
  long n_gen = 0;
  
  // Maintain a closed list to avoid revisiting states
  std::unordered_set<std::string> closed_list; // std::to_string(v) + "," + std::to_string(t); -> "v,t" format

  // main search loop
  while(!_open.empty()){
    // Check timeout more frequently for long-running searches
    double current_time = timer.GetDurationSecond();
    if (current_time > _time_limit) {
      std::cout << "[INFO] AstarSTGrid2d::Search timeout !" << std::endl;
      break;
    }

    // ## select label l, lexicographic order ##
    auto cur = _open.top(); _open.pop();
    StateST s = _states[cur.id];
    std::string s_str = s.ToStr();
    
    // Skip if already in closed list
    if (closed_list.find(s_str) != closed_list.end()) {
      continue;
    }
    closed_list.insert(s_str);
    
    double g_s = _g_all[s_str];

    if (DEBUG_ASTAR_ST > 0) {
      std::cout << "[DEBUG] ### Pop state = " << s << " g=" << g_s << " h=" << _heuristic(s.v) << " f=" << cur.f() << std::endl;
    }
    // 
    if (_check_terminate(s)) {
      _reached_goal_state_id = s.id;
      break;
    }

    // Early exit if we're at the goal position but still have time constraints
    if (s.v == _vg && (_last_nc_t >= 0 && s.t <= _last_nc_t)) {
      // We reached the goal but need to wait for constraints to pass
      // Add a state where we wait at the goal
      StateST wait_state;
      wait_state.v = _vg;
      wait_state.t = _last_nc_t + 1;
      wait_state.id = _gen_label_id();
      _states[wait_state.id] = wait_state;
      _g_all[wait_state.ToStr()] = g_s + (_last_nc_t + 1 - s.t);
      _parent[wait_state.id] = s.id;
      _reached_goal_state_id = wait_state.id;
      break;
    }

    if (DEBUG_ASTAR_ST > 1) {
      std::cout << "[DEBUG] AstarSTGrid2d::_search: Expanding state " << s << " with g=" << g_s << " and heuristic=" << _heuristic(s.v) << std::endl;
    }

    // ## expand label l ##
    std::vector<StateST> succs;
    std::vector<std::vector<double> > cvecs;
    ss->GetSuccs(s, &succs, &cvecs);

    n_exp++;

    if (DEBUG_ASTAR_ST > 0) {
      std::cout << "[DEBUG] get " << succs.size() << " successors" << std::endl;
    }
    
    // Prepare for optimized successor processing
    std::vector<std::pair<int, double>> successor_priorities;
    
    // Compute goal direction to prioritize successors
    if (succs.size() > 1 && _vs != _vg) {
      int s_row = ss->_k2r(s.v);
      int s_col = ss->_k2c(s.v);
      int g_row = ss->_k2r(_vg);
      int g_col = ss->_k2c(_vg);
      int dy = g_row - s_row;
      int dx = g_col - s_col;
      
      // Score each successor based on alignment with goal direction
      for (int idx = 0; idx < succs.size(); idx++) {
        int ngh_row = ss->_k2r(succs[idx].v);
        int ngh_col = ss->_k2c(succs[idx].v);
        int ngh_dy = ngh_row - s_row;
        int ngh_dx = ngh_col - s_col;
        
        // Calculate dot product as score (higher is better alignment with goal direction)
        double score = (dx * ngh_dx + dy * ngh_dy);
        successor_priorities.push_back(std::make_pair(idx, score));
      }
      
      // Sort by score descending
      std::sort(successor_priorities.begin(), successor_priorities.end(), 
                [](const auto& a, const auto& b) { return a.second > b.second; });
    } else {
      // No need to sort for small number of successors
      for (int idx = 0; idx < succs.size(); idx++) {
        successor_priorities.push_back(std::make_pair(idx, 0.0));
      }
    }
    
    // Process successors in priority order
    for (const auto& pair : successor_priorities) {
      int idx = pair.first;
      auto& s2 = succs[idx];
      std::string s2_str = s2.ToStr();
      
      // Skip if already in closed list
      if (closed_list.find(s2_str) != closed_list.end()) {
        continue;
      }
      
      // Check for collisions with constraints
      if (_collide_check(s.v, s2.v, s.t)) {
        continue; // This successor conflicts with constraints
      }
      
      double g2 = g_s + cvecs[idx][0];


      if (DEBUG_ASTAR_ST > 0) {
        std::cout << "[DEBUG] --- Loop s= " << s2 << " g=" << g2 << " h=" << _heuristic(s2.v) << std::endl;
      }

      // Check if this is a better path to s2
      if (_g_all.find(s2_str) != _g_all.end()) {
        if (_g_all[s2_str] <= g2) {  // Use <= to prefer earlier discovered paths with same cost
          if (DEBUG_ASTAR_ST > 1) {
            std::cout << "[DEBUG] ----- pruned, cont..." << std::endl;
          }
          continue; // prune
        }
      }

      // New state or better path to existing state
      s2.id = _gen_label_id();
      _states[s2.id] = s2;
      _parent[s2.id] = s.id; 
      _g_all[s2_str] = g2;

      n_gen++;

      if (DEBUG_ASTAR_ST > 0) {
        std::cout << "[DEBUG] ----- Add to open..." << std::endl;
      }

      // Compute heuristic and add to open list
      auto h2 = _heuristic(s2.v);
      
      // Check if this state is the goal - if so, add with higher priority
      if (s2.v == _vg) {
        // Give goal states higher priority
        _open.push(Node(s2.id, g2, h2 * 0.5)); // Reduce heuristic to prioritize goal
      } else {
        _open.push(Node(s2.id, g2, h2));
      }
    } // end for
  } // end while

  if (DEBUG_ASTAR_ST > 1) {
    std::cout << "[DEBUG] AstarSTGrid2d::_search: Search completed with " << n_exp << " states expanded." << std::endl;
  }
  // if (DEBUG_ASTAR_ST > 0){
    std::cout << "[INFO] AstarSTGrid2d::Search exit after " << timer.GetDurationSecond() << " seconds with n_exp=" << n_exp << " n_gen=" << n_gen << std::endl;
  // }
  return 1;
};

bool AstarSTGrid2d::_check_terminate(StateST& s) {
  if (s.v == _vg) {
    // If we reached goal and there are no more time constraints or we've passed all constraints
    if (_last_nc_t < 0 || s.t > _last_nc_t) {
      return true;
    }
  }
  return false;
};

long AstarSTGrid2d::_gen_label_id() {

  long out = _label_id_gen++;

  if (_label_id_gen > __vec_alloc_total){
    __vec_alloc_total += __vec_alloc_batch;
    _states.resize(__vec_alloc_total);
    _parent.resize(__vec_alloc_total);
    if (__vec_alloc_batch < __vec_alloc_batch_max){
      __vec_alloc_batch += __vec_alloc_batch;
    }
  }

  return out;
};

/////////////

double AstarSTGrid2d::_heuristic(long v) {
  // Try to get the precomputed distance from Dijkstra
  auto out = _dijk.GetDistValue(v);
  
  // If Dijkstra value isn't available, fall back to Manhattan distance
  if (out < 0) {
    auto ss = dynamic_cast<StateSpaceST*>(_graph);
    int vg_row = ss->_k2r(_vg);
    int vg_col = ss->_k2c(_vg);
    int v_row = ss->_k2r(v);
    int v_col = ss->_k2c(v);
    
    // Manhattan distance heuristic
    out = std::abs(v_row - vg_row) + std::abs(v_col - vg_col);
    
    // Cache this heuristic value for future use
    _heuristic_cache[v] = out;
  }
  
  // Use weighted heuristic to make search more eager
  // This will make the algorithm less optimal but faster
  // For CBS, we prioritize finding a valid path quickly rather than optimality
  return out * _wh;
};

void AstarSTGrid2d::_init_more() {

  AstarGrid2d::_init_more();

  // SimpleTimer timer;
  // timer.Start();
  _dijk.SetGraphPtr(_graph);
  _dijk.ExhaustiveBackwards(_vg, std::numeric_limits<double>::infinity(), 0) ;
  // _res.rt_initHeu = timer.GetDurationSecond();
};

bool AstarSTGrid2d::_collide_check(long v1, long v2, long t) {
  // return true if in collision; return false if not in collision
  // v1 = current vertex, v2 = next vertex, t = current time
  // We're checking if moving from v1 at time t to v2 at time t+1 is allowed
  
  // If we're past the last constraint time, there's no collision possible
  if (_last_nc_t >= 0 && t > _last_nc_t) {
    return false;
  }
  
  // node constraint check - check if v2 is forbidden at time t+1
  auto node_it = _avl_node.find(v2);
  if (node_it != _avl_node.end()) {
    // 
    if (node_it->second.Find(t+1).h != 0) {
      // the vertex v2 is forbidden at time t+1
      return true;
    }
  }
  
  // edge constraint check - check if edge v1->v2 is forbidden at time t+1
  auto edge_it = _avl_edge.find(v1);
  if (edge_it != _avl_edge.end()) {
    auto edge_it2 = edge_it->second.find(v2);
    if (edge_it2 != edge_it->second.end()) {
      if (edge_it2->second.Find(t+1).h != 0) {
        // the edge v1->v2 is forbidden at time t+1
        return true;
      }
    }
  }
  
  return false;
};

std::vector<long> AstarSTGrid2d::GetPath(long v, bool do_reverse) {
  // the input v is never used here...
  if ( (_parent.size() == 0) || (_reached_goal_state_id == -1) ){
    return std::vector<long>() ;
  }
  long sid = _reached_goal_state_id;
  std::vector<long> out;
  out.push_back(_states[sid].v);
  while( _parent[sid] != -1 ) {
    out.push_back(_states[_parent[sid]].v);
    sid = _parent[sid];
  }

  if (do_reverse) {
    std::vector<long> path;
    for (size_t i = 0; i < out.size(); i++) {
      path.push_back(out[out.size()-1-i]);
    }
    return path;
  }else{
    return out;
  }
};


int RunAstarSTGrid2d(
  PlannerGraph* g, long vo, long vd, double time_limit, 
  std::vector< std::vector<long> >& ncs, std::vector< std::vector<long> >& ecs, std::vector<long>* out_path) 
{
  auto g2 = dynamic_cast<Grid2d*>(g);
  raplab::StateSpaceST ss;
  ss.SetOccuGridPtr(g2->GetOccuGridPtr());

  auto planner = raplab::AstarSTGrid2d();
  planner.SetGraphPtr(&ss);

  for (auto nc: ncs) {
    planner.AddNodeCstr(nc[0], nc[1]);
  }
  for (auto ec: ecs) {
    planner.AddEdgeCstr(ec[0], ec[1], ec[2]);
  }

  // pp.SetHeuWeight(1.2);
  *out_path = planner.PathFinding(vo, vd, time_limit);
  return out_path->size();
};

}