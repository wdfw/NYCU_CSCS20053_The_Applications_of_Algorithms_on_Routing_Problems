#include <iostream>
#include <algorithm>
#include <queue>
#include <limits>
#include <vector>
#include <map>
#include <set>
#include <fstream>
#include <cmath>
#include <utility>
#include <ctime>

// #include <omp.h>

#include "ispdData.h"
#include "Utils.hpp"
#include "Geometry.hpp"
#include "RoutingStruct.hpp"
#include "Parameter.hpp"


namespace GRouter {
using namespace std ;

class GlobalRouter {
private:
    ISPDParser::ispdData* data ;

    int num_of_rows ;
    int num_of_cols ;
    int num_of_layers ;
    int num_of_nets ; 
    int iterations ; 
    int NRR_label ;
    int get_net_demand(const TwoPinNet& net) const ;
    vector<bool> net_dirty_bits ;

    struct RoutingStatistics{
        int num_of_monotonic_route = 0 ;
        int num_of_maze_route = 0 ;
        int num_of_HUM_route = 0 ;
        int num_of_first_reroute = 0 ; 
        int num_of_second_reroute = 0 ; 
        int num_of_routing_nets = 0 ; 
        int fail_counts = 0 ;  
        unsigned long long total_boundary_area = 0 ;
        vector<Timer> timers = vector<Timer>(10) ; 
        vector<clock_t> times = vector<clock_t>(10, 0) ;
    } ;

    Timer executionTimer ; 
    RoutingStatistics statistics ;
public:
    RoutingParameters parameters ; 
    Graph graph_2D ; 

    unordered_map<int, unordered_map<int, Box>> boundingBoxes ; 
    unordered_map<int, vector<TwoPinNet>> twoPinNets ; // p_id -> c_id -> TwoPinNet
    unordered_map<int, vector<TwoPinNet>> ISPDTwoPinNets ; // p_id -> c_id -> TwoPinNet
    unordered_map<int, vector<Point_2d>> pins ; // p_id -> c_id -> TwoPinNet

    void Testing(Graph& graph) ; 

  
    CostType NRR_routing_cost(const Point_2d& from, Direction dir, int net_demand, const TwoPinNet& net, const Graph& routing_graph, bool check = true) ;
    CostType congestion_routing_cost(const Point_2d& from, Direction dir, int net_demand, const TwoPinNet& net, const Graph& routing_graph) ;
    CostType postprocessing_routing_cost(const Point_2d& from, Direction dir, int net_demand, const TwoPinNet& net, const Graph& routing_graph, bool check) ;

    int net_overflow_count(const TwoPinNet& net, const Graph& routing_graph, int added_demand=0) ;
    bool is_net_connect(const TwoPinNet& net, const Graph& routing_graph) ;
    
    CostType monotonic_route(   const Point_2d& source, const Point_2d& target, function<CostType(const Point_2d&, Direction)> cost_fn,  
                                const Graph& routing_graph, vector<Point_2d>& path) ;

    CostType pattern_route(   const Point_2d& source, const Point_2d& target, function<CostType(const Point_2d&, Direction)> cost_fn,  
                                const Graph& routing_graph, vector<Point_2d>& path) ;

    CostType maze_route(    const Point_2d& source, const Point_2d& target, const Box& boundary, const CostType cost_bound,
                            function<CostType(const Point_2d&, Direction)> cost_fn, const Graph& routing_graph, vector<Point_2d>& path ) ;
                                    

    CostType HUM_route(const Point_2d& from, const Point_2d& to, const Box& bounding_box, const CostType& bound, function<CostType(const Point_2d&, Direction)> cost_fn, vector<Point_2d>& path) ;
        void VMR_route(const Point_2d& from, const Point_2d& to, const Box& bounding_box, const CostType& bound, function<CostType(const Point_2d&, Direction)> cost_fn, vector<vector<TableNode>>& table) ;
        void HMR_route(const Point_2d& from, const Point_2d& to, const Box& bounding_box, const CostType& bound, function<CostType(const Point_2d&, Direction)> cost_fn, vector<vector<TableNode>>& table) ;
        void HMR_route_trans(const Point_2d& from, const Point_2d& to, const Box& bounding_box, const CostType& bound, function<CostType(const Point_2d&, Direction)> cost_fn, vector<vector<TableNode>>& table) ;
        
    void back_tracking(const Point_2d& start, const vector<vector<TableNode>>& table, vector<Point_2d>& path, const Box boundary={{0, 0}, {numeric_limits<int>::max(), numeric_limits<int>::max()}}) ;
    bool NRR_route(Graph& routing_graph, TwoPinNet& net) ;
    
    

    void route(ISPDParser::ispdData* in_data) ; 
        void initialize() ; 
        void net_decomposition() ;
        void net_decomposition_flute() ;
        void create_congestion(Graph& graph) ;
            void set_congestion_pattern(const Point_2d& source, const Point_2d& target, Graph& routing_graph, int increment=1) ;
        
        
        
        void NRR_stage(Graph& graph) ;
            void NRR_reset(Graph& graph) ; 
            Box NRR_expand_bounding_box(const Graph& graph, TwoPinNet& net) ;
            void next_iteration(Graph& graph) ;
                void update_history(Graph& graph) ;
                void update_score(Graph& graph) ;
                void update_all_edge_cost(Graph& graph) ; 

        void post_processing(Graph& graph) ; 
        void path_decomposition(Graph& graph, vector<TwoPinNet>& nets, vector<TwoPinNet>& decomposed_nets) ;
        void search_path_on_exist_edge(Graph& graph, TwoPinNet& searchingNet) ;
        void reallocate_all_pins(Graph& graph) ; 
        CostType evaluate_cost(TwoPinNet& net, function<CostType(const Point_2d&, Direction)> cost_fn) ;  
        pair<int, int> caclute_all_overflow(Graph& graph) ; 
        
    void show_statistics(Graph& graph) ;
    void reset_statistics() ; 

    void transfer_result_to_ISPD_data(Graph& graph, unordered_map<int, vector<TwoPinNet>>& twoPinNets, ISPDParser::ispdData& data) ;

    void dump_graph(const Graph& graph, const string output) const ;
void show_table(const vector<vector<TableNode>>& table, const Box& boundary, const Point_2d& source, const Point_2d& target) const ;
} ; // class GlobalRouter

} // namespace GRouter 