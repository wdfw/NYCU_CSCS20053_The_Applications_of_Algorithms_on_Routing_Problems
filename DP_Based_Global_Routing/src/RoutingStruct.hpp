#pragma once

#include <iostream>
#include <algorithm>
#include <queue>
#include <limits>
#include <vector>
#include <array>
#include <map>
#include <set>
#include <fstream>
#include <cmath>
#include <functional>

#include "Geometry.hpp"


namespace GRouter {

using namespace Geometry ; 
using namespace std ; 

// struct CostType ; // 
struct EdgeType ;
struct TableNode ; 
struct DynamicWeight ;
class EdgeKey ;
struct Net ;
struct TwoPinNet ;
struct Graph ;
struct GlobalRouter ;

// struct CostType {
//     double cost ;
//     int overflow ; 

//     CostType(double cost=0.0, int overflow=0) : cost(cost), overflow(overflow) {}
//     CostType operator+(const CostType& rhs) const { return CostType(cost+rhs.cost, overflow+rhs.overflow) ; }
//     CostType& operator+=(const CostType& rhs) {
//         cost += rhs.cost ;
//         overflow += rhs.overflow ;
//         return *this ; 
//     }
//     bool operator<(const CostType& rhs) const {
//         return  overflow<rhs.overflow || (overflow == rhs.overflow && cost < rhs.cost) ;
//     }
//     bool operator<=(const CostType& rhs) const {
//         return  overflow<=rhs.overflow || (overflow == rhs.overflow && cost <= rhs.cost) ;
//     }
//     bool operator>(const CostType& rhs) const { return rhs < *this ; }
//     bool operator>=(const CostType& rhs) const { return rhs <= *this ; }
//     bool operator==(const CostType& rhs) const { return overflow == rhs.overflow && cost == rhs.cost ; }
//     bool operator!=(const CostType& rhs) const { return overflow != rhs.overflow || cost != rhs.cost ; }
//     friend std::ostream& operator<<(std::ostream& os, const CostType& o){
//         os << "(" << o.overflow << "," << o.cost << ")" ;
//         return os ;
//     }
//     static CostType max(){
//         return CostType(numeric_limits<double>::max(), numeric_limits<int>::max()) ;
//     }
// };

using CostType = double ;
struct EdgeType{
    static const double initial_history ; 

    short int demand ; // # of occupied nets
    short int capacity ; // maxinimum # of occupied nets
    int label ; 
    double history ;
    CostType cost ; 
    unordered_map<int, int>* used_counts ; // net_id -> used_counts 

    EdgeType(int demand=0, int capacity=0) : demand(demand), capacity(capacity), history(initial_history), label(-1), used_counts(new unordered_map<int, int>) {}  ;

    bool isOverflow() const {
        return (capacity > demand);
    }
    
    bool isFull() const {
        return (capacity >= demand);
    }

    bool isPassed(int net_id) const {
        // return used_counts.contains(net_id) ; 
        return used_counts->count(net_id) ; 
    }
    
    double congestion() const {
        return double(demand)/capacity ;
    }

    int overflow() const {
        return max(0, demand - capacity) ;
    }

    // ~EdgeType(){
    //     delete used_counts ; 
    // }
}; // struct EdgeType

struct TableNode{
    static int current_label ;
    short int px ; 
    short int py ; 
    int label ; 
    CostType cost ; 

    TableNode(int px = -1, int py = -1, CostType cost = CostType()) : px(px), py(py), cost(cost), label(current_label) {} ;
    bool is_updated() { return label==current_label ; } 
    bool operator<(const TableNode& rhs) const { return cost < rhs.cost ; }
    friend std::ostream& operator<<(std::ostream& os, const TableNode& node){
        os << "(" << node.px << ", " << node.py << ", " << node.cost << ")" ;
        return os ; 
    }
};

struct TwoPinNet {
    int p_id ; // net id
    int c_id ; // group id
    int minimumWidth ;
    double cost ; 
    double score ;
    int expand_times ; 
    bool reroute ;
    bool overflow ; 
    tuple<int, int, int> ispd_from ; 
    tuple<int, int, int> ispd_to ; 

    Point_2d from ; 
    Point_2d to ; 
    vector<Point_2d> path ; 
} ; // struct TwoPinNet

class Graph {
protected:
    int num_of_rows ;
    int num_of_cols ;
    int num_of_layers ;
    Box boundary ; 
    std::vector<std::vector< std::array<EdgeType, 2> >> grids ; // 0 for LEFT, 1 for RIGHT
    // std::vector<EdgeType> grids ; // 0 for LEFT, 1 for RIGHT
    static const std::vector<Direction> flow_directions ; 
    
public:    
    friend GRouter::GlobalRouter ; 

    Graph() = default ; 
    Graph(int x, int y)  ; 
    
    bool is_valid_walk(const Point_2d& pt, Direction dir) const {
        return boundary.contain(pt + Point_2d::unit_directions_2d(dir))  ; 
    }

    int overflow(const Point_2d& pt, Direction dir) const {
       return max(0, get_edge(pt, dir).demand - get_edge(pt, dir).capacity) ;
    }

    int remain(const Point_2d& pt, Direction dir) const {
        return get_edge(pt, dir).capacity - get_edge(pt, dir).demand ;
    }
    
    void set_edge(const Point_2d& pt, Direction dir, const EdgeType& new_edge) ;
    void set_demand(const Point_2d& pt, Direction dir, int demand) ;
    void set_capacity(const Point_2d& pt, Direction dir, int capacity) ;
    void set_history(const Point_2d& pt, Direction dir, double new_history) ;

    void increase_capacity(const Point_2d& pt, Direction dir, int capacity) ;
    void increase_demand(const Point_2d& pt, Direction dir, int demand) ;
    
    void decrease_capacity(const Point_2d& pt, Direction dir, int capacity) ; 
    void decrease_demand(const Point_2d& pt, Direction dir, int demand) ; 

    
    void route_net(const TwoPinNet& net, int demand, function<CostType(const Point_2d&, Direction)> update_fn = nullptr) ;
    void rip_up(const TwoPinNet& net, int demand, function<CostType(const Point_2d&, Direction)> update_fn = nullptr) ; 

    void show() const ;

    int get_demand(const Point_2d& pt, Direction dir) const ; 
    int get_capacity(const Point_2d& pt, Direction dir) const ; 

    const EdgeType& get_edge(const Point_2d& from, const Point_2d& to) const {
        Direction dir = get_direction_2d(from, to) ;
        if(dir==LEFT || dir==UP) return get_edge(from, reversed_direction(dir)) ;
        return get_edge(from, dir) ;
    }

    EdgeType& get_edge(const Point_2d& from, const Point_2d& to) {
        return const_cast<EdgeType&>(
            static_cast<const Graph*>(this)->get_edge(from, to) 
        );
    }

    const EdgeType& get_edge(const Point_2d& pt, Direction dir) const {
        if(dir<=1) return grids[pt.y()][pt.x()][dir] ;
        else if(dir==LEFT) return grids[pt.y()][pt.x()-1][dir-2] ;
        return grids[pt.y()-1][pt.x()][dir-2] ;

        // if(dir>=2) return grids[pt.y()*num_of_cols*2 + pt.x()*2 + dir - 2] ;
        // return grids[pt.y()*num_of_cols*2 + pt.x()*2 + dir - 2] ;
    }

    EdgeType& get_edge(const Point_2d& pt, Direction dir) {
        return const_cast<EdgeType&>(
            static_cast<const Graph*>(this)->get_edge(pt, dir)
        );
    }
    
    // 判斷net是否已經繞過
    int get_used_count(const Point_2d& pt, Direction dir, const TwoPinNet& net) const {
        auto& used_counts = get_edge(pt, dir).used_counts ; 
        // if(!used_counts.count(net.p_id)) return 0 ;
        if(!used_counts->count(net.p_id)) return 0 ;
        return used_counts->at(net.p_id) ;
    }

    double get_history(const Point_2d& pt, Direction dir) const {
        return get_edge(pt, dir).history ;
    }
} ; // class Graph

std::ostream& operator<<(std::ostream& os, const EdgeType& edge) ;
std::ostream& operator<<(std::ostream& os, const TwoPinNet& net) ;
}  // namespace WDFW_GR
