#include <opencv2/opencv.hpp>
#include <fstream>
#include <iostream>
#include <vector>
#include <string>
#include "movingai_map_parser.hpp"
#include "movingai_scen_parser.hpp"
#include "search_astar_st.hpp"
#include <cstdlib>
#include "animation_opencv.hpp"

using namespace std;
using namespace cv;
using namespace movingai;
using namespace raplab;

namespace opencv_animation {

    void drawGrid(const gridmap& map, Mat& img) {
        // First, fill all cells with their base colors
        for (int y = 0; y < map.height_; y++) {
            for (int x = 0; x < map.width_; x++) {
                Rect cell(x * CELL_SIZE, y * CELL_SIZE, CELL_SIZE, CELL_SIZE);
                if (map.is_obstacle({x, y})) {
                    rectangle(img, cell, OBSTACLE_COLOR, FILLED);
                } else {
                    rectangle(img, cell, EMPTY_COLOR, FILLED);
                }
            }
        }
        
        // Add very light gray grid lines
        Scalar grid_line_color(230, 230, 230); // Very light gray (RGB: 230, 230, 230)
        
        // Draw vertical grid lines
        for (int x = 0; x <= map.width_; x++) {
            Point pt1(x * CELL_SIZE, 0);
            Point pt2(x * CELL_SIZE, map.height_ * CELL_SIZE);
            line(img, pt1, pt2, grid_line_color, 1);
        }
        
        // Draw horizontal grid lines
        for (int y = 0; y <= map.height_; y++) {
            Point pt1(0, y * CELL_SIZE);
            Point pt2(map.width_ * CELL_SIZE, y * CELL_SIZE);
            line(img, pt1, pt2, grid_line_color, 1);
        }
    }
    
    void drawPath(const vector<State>& path, Mat& img, const State& start, const State& goal) {
        for (const auto& state : path) {
            if ((state.x == start.x && state.y == start.y) ||
                (state.x == goal.x && state.y == goal.y)) {
                continue;
            }
            Rect cell(state.x * CELL_SIZE, state.y * CELL_SIZE, CELL_SIZE, CELL_SIZE);
            rectangle(img, cell, PATH_COLOR, FILLED);
        }
    }
    
    void drawPathAsLines(const vector<State>& path, Mat& img, const Scalar& color, int thickness) {
        if (path.size() < 2) return;
        
        for (size_t i = 0; i < path.size() - 1; i++) {
            // Calculate center points of consecutive cells
            Point pt1(path[i].x * CELL_SIZE + CELL_SIZE / 2, 
                     path[i].y * CELL_SIZE + CELL_SIZE / 2);
            Point pt2(path[i + 1].x * CELL_SIZE + CELL_SIZE / 2, 
                     path[i + 1].y * CELL_SIZE + CELL_SIZE / 2);
            
            // Draw line between centers
            line(img, pt1, pt2, color, thickness);
        }
    }
    
    void drawAgent(const State& agent, Mat& img) {
        Rect cell(agent.x * CELL_SIZE, agent.y * CELL_SIZE, CELL_SIZE, CELL_SIZE);
        rectangle(img, cell, AGENT_COLOR, FILLED);
    }
    
    vector<State> convertPath(const vector<long>& path, int width) {
        vector<State> result;
        for (long id : path) {
            result.push_back({static_cast<vid>(id % width), static_cast<vid>(id / width)});
        }
        return result;
    }
    
    void drawStartAndGoal(const State& start, const State& goal, Mat& img) {
        Rect startCell(start.x * CELL_SIZE, start.y * CELL_SIZE, CELL_SIZE, CELL_SIZE);
        Rect goalCell(goal.x * CELL_SIZE, goal.y * CELL_SIZE, CELL_SIZE, CELL_SIZE);
    
        rectangle(img, startCell, START_COLOR, FILLED);
        rectangle(img, startCell, Scalar(0, 0, 0), 1);
    
        rectangle(img, goalCell, GOAL_COLOR, FILLED);
        rectangle(img, goalCell, Scalar(0, 0, 0), 1);
    }

    // Function to draw agent with number label and custom color
    void drawAgentWithLabel(const State& agent, Mat& img, int agent_id, const Scalar& color) {
        // Calculate center point of the cell
        Point center(agent.x * CELL_SIZE + CELL_SIZE / 2, agent.y * CELL_SIZE + CELL_SIZE / 2);
        int radius = CELL_SIZE / 2 - 2; // Slightly smaller than cell to avoid overlap
        
        // Draw filled circle for agent
        circle(img, center, radius, color, FILLED);
        
        // Add agent number label at center
        Point text_pos(center.x - 4, center.y + 4); // Adjust for better centering
        putText(img, to_string(agent_id), text_pos, FONT_HERSHEY_SIMPLEX, 0.3, Scalar(255, 255, 255), 1);
    }

    // Function to draw path with custom color as thin lines
    void drawPathWithColor(const vector<State>& path, Mat& img, const State& start, const State& goal, const Scalar& color) {
        // Use the new line-based drawing function
        drawPathAsLines(path, img, color, 2); // thickness of 2 pixels for visibility
    }    

    // Function to save a frame as an image file
    bool saveFrame(const Mat& frame, const string& outputDir, int frameNumber) {
        // Create directory if it doesn't exist
        filesystem::path dirPath(outputDir);
        try {
            if (!filesystem::exists(dirPath)) {
                filesystem::create_directories(dirPath);
            }
            
            // Generate filename with leading zeros for proper sorting
            stringstream ss;
            ss << outputDir << "/frame_" << setw(6) << setfill('0') << frameNumber << ".png";
            string filename = ss.str();
            
            // Save the frame
            return imwrite(filename, frame);
        } catch (const exception& e) {
            cerr << "Error saving frame: " << e.what() << endl;
            return false;
        }
    }
    
    // Function to create a GIF from saved frames
    bool createGif(const string& framesDir, const string& outputFile, int delay) {
        try {
            // Build ImageMagick command to create GIF
            stringstream cmd;
            cmd << "convert -delay " << delay << " -loop 0 "
                << framesDir << "/frame_*.png "
                << outputFile;
            
            cout << "Creating GIF with command: " << cmd.str() << endl;
            
            // Execute the command
            int result = system(cmd.str().c_str());
            if (result != 0) {
                cerr << "Failed to create GIF. Make sure ImageMagick is installed." << endl;
                cerr << "You can install it with: sudo apt-get install imagemagick" << endl;
                return false;
            }
            
            cout << "GIF created successfully: " << outputFile << endl;
            return true;
        } catch (const exception& e) {
            cerr << "Error creating GIF: " << e.what() << endl;
            return false;
        }
    }
}