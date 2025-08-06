#include <opencv2/opencv.hpp>
#include <fstream>
#include <iostream>
#include <vector>
#include <string>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <filesystem>
#include "movingai_map_parser.hpp"
#include "movingai_scen_parser.hpp"
#include "search_astar_st.hpp"
#include "cbs.hpp"
#include <cstdlib>
#include "animation_opencv.hpp"

using namespace std;
using namespace cv;
using namespace movingai;
using namespace raplab;
using namespace opencv_animation;

const char* mapFile = std::getenv("MAPFILE");
const char* scenFile = std::getenv("SCENFILE");

// Define different colors for each agent
const vector<Scalar> AGENT_COLORS = {
    Scalar(0, 0, 255),    // Red for Agent 0
    Scalar(255, 0, 0),    // Blue for Agent 1
    Scalar(0, 255, 0),    // Green for Agent 2
    Scalar(255, 0, 255),  // Magenta for Agent 3
    Scalar(0, 255, 255),  // Yellow for Agent 4
    Scalar(128, 0, 128),  // Purple for Agent 5
    Scalar(255, 165, 0),  // Orange for Agent 6
    Scalar(0, 128, 128),  // Teal for Agent 7
    Scalar(255, 192, 203),  // Pink for Agent 8
    Scalar(128, 128, 0)     // Olive for Agent 9
};

int main() {
    if (!mapFile || !scenFile) {
        cerr << "Error: MAPFILE or SCENFILE environment variable is not set!" << endl;
        return -1;
    }

    gridmap grid_map(mapFile);
    scenario_manager scenMgr;
    scenMgr.load_scenario(scenFile);

    Mat img(grid_map.height_ * CELL_SIZE, grid_map.width_ * CELL_SIZE, CV_8UC3);
    namedWindow("Pathfinding Animation", WINDOW_AUTOSIZE);

    // Arena example with more agents
    // arena 49 x49 grid with 16 agents
    // vector<int> agent_indices = {0, 11, 17, 79, 95, 138, 139, 144, 151, 152, 155, 159};
    
    // toy: 8x8 grid example with 8 agents
    // vector<int> agent_indices = {0, 1, 2, 3, 4, 5, 6, 7};

    // test: 10 agents in a 32x32 grid
    vector<int> agent_indices = {0, 4, 10, 14, 18, 22, 26, 30, 34, 38, 42};

    int num_agents = agent_indices.size();
    
    vector<long> starts, goals;
    vector<State> start_states, goal_states;
    
    for (int i = 0; i < num_agents; i++) {
        auto expr = scenMgr.get_experiment(agent_indices[i]);
        if (!expr) {
            cerr << "Error: experiment " << agent_indices[i] << " is null!" << endl;
            return -1;
        }
        
        // Create state objects for start and goal positions
        State start_state = {static_cast<vid>(expr->startx()), static_cast<vid>(expr->starty())};
        State goal_state = {static_cast<vid>(expr->goalx()), static_cast<vid>(expr->goaly())};
        
        // Check if start or goal is an obstacle
        if (grid_map.is_obstacle(start_state)) {
            cerr << "Error: Agent " << i << " start position is an obstacle!" << endl;
            return -1;
        }
        if (grid_map.is_obstacle(goal_state)) {
            cerr << "Error: Agent " << i << " goal position is an obstacle!" << endl;
            return -1;
        }
        
        // Calculate node IDs
        long startId = (expr->starty()) * grid_map.width_ + (expr->startx());
        long goalId = (expr->goaly()) * grid_map.width_ + (expr->goalx());
        
        starts.push_back(startId);
        goals.push_back(goalId);
        start_states.push_back(start_state);
        goal_states.push_back(goal_state);
    }

    // Initialize occupancy grid
    vector<vector<double>> occupancyGrid = vector<vector<double>>(grid_map.height_, vector<double>(grid_map.width_, 0));
    for (int y = 0; y < grid_map.height_; y++) {
        for (int x = 0; x < grid_map.width_; x++) {
            occupancyGrid[y][x] = grid_map.is_obstacle({x, y}) ? 1.0 : 0.0;
        }
    }

    // Initialize space-time graph
    StateSpaceST graph;
    graph.SetOccuGridPtr(&occupancyGrid);
    graph.SetKNeighbor(4);

    // Initialize CBS planner
    CBS cbs_planner;
    cbs_planner.SetGraphPtr(&graph);
    cout << "Starting CBS pathfinding..." << endl;
    
    // Solve using CBS with increased time limit
    auto start_time = chrono::high_resolution_clock::now();
    int result = cbs_planner.Solve(starts, goals, 180.0, 1.0);
    auto end_time = chrono::high_resolution_clock::now();
    
    auto duration = chrono::duration_cast<chrono::milliseconds>(end_time - start_time);
    cout << "CBS Runtime: " << duration.count() / 1000.0 << " seconds" << endl;
    
    if (result <= 0) {
        cerr << "CBS failed to find a solution!" << endl;
        return -1;
    }
    
    // Get the solution
    auto solution = cbs_planner.GetPlan();
    auto costs = cbs_planner.GetPlanCost();
    
    cout << "\n=== CBS SOLUTION DETAILS ===" << endl;
    
    // Display solution summary
    for (int i = 0; i < num_agents; i++) {
        cout << "Agent " << i << ": Cost=" << costs[i] << ", Steps=" << solution[i].size() << endl;
    }
    
    // Overall statistics
    double total_cost = 0;
    int total_steps = 0;
    for (int i = 0; i < num_agents; i++) {
        total_cost += costs[i];
        total_steps += solution[i].size();
    }
    
    cout << "\n=== OVERALL STATISTICS ===" << endl;
    cout << "Total Agents: " << num_agents << endl;
    cout << "Total Combined Cost: " << total_cost << endl;
    
    // Convert paths to grid coordinates and validate
    vector<vector<State>> agent_paths(num_agents);
    for (int i = 0; i < num_agents; i++) {
        agent_paths[i] = convertPath(solution[i], grid_map.width_);
        if (agent_paths[i].empty()) {
            cerr << "Agent " << i << " pathfinding failed: No path found!" << endl;
            return -1;
        }
        
        // Basic path validation
        State path_start = agent_paths[i].front();
        State path_end = agent_paths[i].back();
        
        bool start_correct = (path_start.x == start_states[i].x && path_start.y == start_states[i].y);
        bool end_correct = (path_end.x == goal_states[i].x && path_end.y == goal_states[i].y);
        
        if (!start_correct || !end_correct) {
            cerr << "Warning: Agent " << i << " path validation failed!" << endl;
        }
    }

    // Draw initial grid
    drawGrid(grid_map, img);

    // Display the image
    imshow("Pathfinding Animation", img);
    waitKey(100);

    // Find the maximum path length for simultaneous animation
    int max_path_length = 0;
    for (int i = 0; i < num_agents; i++) {
        int path_length = static_cast<int>(agent_paths[i].size());
        max_path_length = max(max_path_length, path_length);
    }

    // Ask if user wants to record animation
    string record_animation;
    cout << "Would you like to record the animation as a GIF? (y/n): ";
    cin >> record_animation;
    
    string framesDir = "./animation_frames";
    string gifPath = "./cbs_animation.gif";
    bool isRecording = (record_animation == "y" || record_animation == "Y");
    
    if (isRecording) {
        cout << "Recording animation frames..." << endl;
        
        // Clear previous frames if they exist
        if (filesystem::exists(framesDir)) {
            for (const auto& entry : filesystem::directory_iterator(framesDir)) {
                filesystem::remove_all(entry.path());
            }
        }
    }

    // Animate all agents simultaneously
    for (int time_step = 0; time_step < max_path_length; time_step++) {
        Mat frame = img.clone();
        
        // Draw all agents at current time step
        for (int agent = 0; agent < num_agents; agent++) {
            // If this agent's path is shorter, keep it at the goal position
            State current_state;
            if (time_step < agent_paths[agent].size()) {
                current_state = agent_paths[agent][time_step];
            } else {
                // Agent has reached goal, stay there
                current_state = agent_paths[agent].back();
            }
            
            drawAgentWithLabel(current_state, frame, agent, AGENT_COLORS[agent % AGENT_COLORS.size()]);
        
            // Display agent coordinates on screen
            string agentInfo = "Agent " + to_string(agent) + ": (" + to_string(current_state.x) + "," + to_string(current_state.y) + ")";
            Point textPos(10, 40 + (agent * 20)); // Staggered text positions
            putText(frame, agentInfo, textPos, FONT_HERSHEY_SIMPLEX, 0.4, 
                    AGENT_COLORS[agent % AGENT_COLORS.size()], 1);
        }
    
        // Add time step information
        putText(
            frame, "Time Step: " + to_string(time_step), Point(10, 20), 
            FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255, 255, 255), 2);
            
        // Save frame if recording is enabled
        if (isRecording) {
            saveFrame(frame, framesDir, time_step);
        }
        
        imshow("Pathfinding Animation", frame);
        waitKey(75);
    }
    
    // Create GIF if recording was enabled
    if (isRecording) {
        cout << "Creating GIF..." << endl;
        if (createGif(framesDir, gifPath, 100)) {
            cout << "GIF created successfully at: " << gifPath << endl;
        } else {
            cout << "Failed to create GIF. Make sure ImageMagick is installed." << endl;
        }
    }

    cout << "Press any key to exit." << endl;
    waitKey(0); 
    destroyAllWindows();
    return 0;
}