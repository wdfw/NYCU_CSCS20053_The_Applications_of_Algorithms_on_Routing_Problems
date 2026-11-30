#include "RoutingStruct.hpp"

using namespace GRouter ;
using namespace Geometry ;
using namespace std ;
const std::vector<Direction> Graph::flow_directions = {RIGHT, DOWN} ; 
const double EdgeType::initial_history = 1 ;

ostream& GRouter::operator<<(ostream& os, const EdgeType& edge) {
    os  << "(" << "Dem=" << edge.demand << "," 
        << "Cap=" << edge.capacity << ","
        << "Use=" << edge.used_counts->size() << ","
        << "Cost=" << edge.cost << ")" ;
    return os ; 
}
ostream& GRouter::operator<<(ostream& os, const TwoPinNet& net){
    os << net.from << " -> " << net.to << "|" ;
    for(auto& p : net.path) os << p << " " ;
    return os ;
}

// -------------------------------------------- Graph Begin --------------------------------------------
void Graph::set_edge(const Point_2d& pt, Direction dir, const EdgeType& new_edge) {
    get_edge(pt, dir) = new_edge ; 
}

void Graph::set_demand(const Point_2d& pt, Direction dir, int demand) {
    get_edge(pt, dir).demand = demand ;
}

void Graph::set_capacity(const Point_2d& pt, Direction dir, int capacity) {
    get_edge(pt, dir).capacity = capacity ;
}

void Graph::set_history(const Point_2d& pt, Direction dir, double new_history) {
    get_edge(pt, dir).history = new_history ;
}

int Graph::get_demand(const Point_2d& pt, Direction dir) const {
    return get_edge(pt, dir).demand ;
}

int Graph::get_capacity(const Point_2d& pt, Direction dir) const {
    return get_edge(pt, dir).capacity ;
}

void Graph::increase_capacity(const Point_2d& pt, Direction dir, int capacity) {
    get_edge(pt, dir).capacity += capacity ;
}

void Graph::decrease_capacity(const Point_2d& pt, Direction dir, int capacity) {
    get_edge(pt, dir).capacity -= capacity ;
}

void Graph::increase_demand(const Point_2d& pt, Direction dir, int demand) {
    get_edge(pt, dir).demand += demand ;
}

void Graph::decrease_demand(const Point_2d& pt, Direction dir, int demand) {
    get_edge(pt, dir).demand -= demand ;
}

void Graph::show() const {
    // for(auto& cells : grids){
    //     for(auto& cell : cells){
    //         cout << "[" << cell[0] << " " << cell[1] << " " << cell[2] << " " << cell[3] << "]" ;
    //         // cout << cell[1].capacity ;
    //     }
    //     cout << "\n" ; 
    // }
}

void Graph::route_net(const TwoPinNet& net, int demand, function<CostType(const Point_2d&, Direction)> update_fn){
    const vector<Point_2d>& path = net.path ; 
    int p_id = net.p_id ; 
    for(int i=0; i+1<path.size(); ++i){
        Direction dir = get_direction_2d(path[i], path[i+1]) ; 
        EdgeType& e = get_edge(path[i], dir) ; 
        
        if(!e.used_counts->count(p_id) || !e.used_counts->at(p_id)){
            increase_demand(path[i], dir, demand) ;
            if(update_fn) e.cost = update_fn(path[i], dir) ;
        }

        ++ (*e.used_counts)[p_id] ; 
    }
}


void Graph::rip_up(const TwoPinNet& net, int demand, function<CostType(const Point_2d&, Direction)> update_fn){
    const vector<Point_2d>& path = net.path ; 
    int p_id = net.p_id ; 
    for(int i=0; i+1<path.size(); ++i){
        Direction dir = get_direction_2d(path[i], path[i+1]) ; 
        EdgeType& e = get_edge(path[i], dir) ; 

        -- (*e.used_counts)[p_id] ; 
        
        if(!e.used_counts->at(p_id)){
            decrease_demand(path[i], get_direction_2d(path[i], path[i+1]), demand) ;
            e.used_counts->erase(p_id) ;
            if(update_fn) e.cost = update_fn(path[i], dir) ;
        }
    }
}

Graph::Graph(int x, int y) {
    boundary = Box({0, 0}, {x-1, y-1}) ;
    num_of_cols = x ;
    num_of_rows = y ;
    grids =     vector<vector<array<EdgeType,2>>>(y,
                vector<array<EdgeType,2>>(x, 
                array<EdgeType,2>{EdgeType(0,0), EdgeType(0,0)})) ; 
                
    // grids = vector<EdgeType>(y*x*flow_directions.size()) ;

}
// -------------------------------------------- Graph End --------------------------------------------