#pragma once 

#include <iostream>
#include <vector>
#include <map>
#include <set>
#include <utility>
#include <list>
#include <limits>
#include <algorithm>
#include <queue>
#include <fstream> 
#include <cmath>
// #include "DataStructure.hpp"
#include "DataStructure.hpp"
#include "Parser.hpp"
using namespace std ; 

int estimate_lower_bound(const vector<int>& top_pins, const vector<int>& bottom_pins) ;

extern vector<double> globalExecutionTimes ; 
extern vector<Timer> globalTimers ; 


class GreedyRouter : public RouterStructure3 {
    const TimeBudget* time_budget = nullptr;
    void check_time() const { if (time_budget) time_budget->check(); }
public:
    CostStructure route(const RouterParameter& parameters, const vector<int>& top_pins, const vector<int>& bottom_pins, 
                const vector<Constraint>& constraints, const string& output, int max_channel_width = numeric_limits<int>::max(),
                const TimeBudget* budget = nullptr) ;
        void initialalize(const RouterParameter& parameters, const vector<int>& top_pins, const vector<int>& bottom_pins, int initial_channel_width, const vector<Constraint>& constraints) ;

        void generate_pin_jogs(int column, vector<Jog>& candidates, vector<int>& failed_pins) ;
        void select_pin_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results, vector<int>& failed_pins) ;

        void generate_collapsing_jogs(int column, vector<Jog>& candidates) ;
        void select_collapsing_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results) ; 
            void permutation_selection(int column, const vector<Jog>& candidates, 
                int current, 
                int current_reducing_tracks, int& max_reducing_tracks,
                int current_jog_length, int& max_jog_length,
                vector<int>& net_counts, vector<Jog>& current_result, vector<Jog>& best_result) ;

        void generate_reducing_jogs(int column, vector<Jog>& candidates) ;
        void select_reducing_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results) ; 
        
        void generate_preference_jogs(int column, vector<Jog>& candidates) ;
        void select_preference_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results) ; 

        void extend_track_for_failed_pins(const vector<int>& failed_pins, int column, vector<Jog>& results) ;

        void end_point_extension(int column) ; 
            void fit_jogs_boundary(int column) ; 
            void select_jog_extension_position(int column) ;
        
        void generate_segements(map<int, vector<Segement>>& combined_nets) ;
        void generate_maze(vector<vector<vector<Cell>>>& maze) ;

        void segement_to_maze(map<int, vector<Segement>>& combined_nets, vector<vector<vector<Cell>>>& maze) ; 
        void maze_to_segement(vector<vector<vector<Cell>>>& maze, map<int, vector<Segement>>& combined_nets) ; 
        void post_processing() ;
            bool try_to_route(vector<vector<vector<Cell>>>& maze, int net, Segement& segement, bool recover=false) ; 
            void rip_up(vector<vector<vector<Cell>>>& maze, Segement& segement) ; 
            bool in_boundary(int x, int y) ;
        
        void generate_output(const string& output) ; 
            void norminize_output_segements(map<int, vector<Segement>>& combined_nets) ;
        
        CostStructure get_result() ;
        
        

};

