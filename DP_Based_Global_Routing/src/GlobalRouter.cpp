#include "GlobalRouter.hpp"

using namespace GRouter ;
using namespace Geometry ;
using namespace std ;
int TableNode::current_label = 0 ;

vector<Timer> timers(10) ; 
vector<clock_t> times(10, 0) ; 

#define TIMEING_ACCUMULATE_REGION_us(timer, time) \
    for(bool _flag=timer.reset(); _flag; time+=timer.elapsed_us(), _flag=false)

// -------------------------------------------- GlobalRouter Begin --------------------------------------------
bool GlobalRouter::is_net_connect(const TwoPinNet& net, const Graph& routing_graph) {
    auto& path = net.path ;
    for(int i=0; i+1<path.size(); ++i){
        Direction dir = get_direction_2d(path[i], path[i+1]) ; 
        if(!routing_graph.get_used_count(path[i], dir, net)) return false ;
    }
    return true ; 
}

int GlobalRouter::net_overflow_count(const TwoPinNet& net, const Graph& routing_graph, int added_demand){
    const vector<Point_2d>& path = net.path ;
    int  overflow_count = 0.0 ;
    for(int i=0; i+1<path.size(); ++i){
        const Point_2d& cpt = path[i] ;
        const Point_2d& npt = path[i+1] ;
        Direction dir = get_direction_2d(cpt, npt) ; 
        int remain = routing_graph.remain(cpt, dir) ;
        int next_overflow = max(0, added_demand - remain) ;
        if(next_overflow) overflow_count += 1 ;
    }
    return overflow_count ;
}

int GlobalRouter::get_net_demand(const TwoPinNet& net) const {
    return max(net.minimumWidth, data->minimumWidth[0]) + data->minimumSpacing[0] ;
}

CostType GlobalRouter::congestion_routing_cost(const Point_2d& from, Direction dir, int net_demand, const TwoPinNet& net, const Graph& routing_graph) {
    if(routing_graph.get_edge(from, dir).isPassed(net.p_id)) return CostType(0) ;
    int capacity = routing_graph.get_capacity(from, dir) ;
    int next_demand = routing_graph.get_demand(from, dir) + net_demand ;
    int overusage = next_demand - capacity ; 
    double cost = 1 + parameters.parameter_h / (1 + exp((-1) * parameters.parameter_k * overusage)) ;
    return CostType(cost) ;
}

CostType GlobalRouter::postprocessing_routing_cost(const Point_2d& from, Direction dir, int net_demand, const TwoPinNet& net, const Graph& routing_graph, bool check) {
    const EdgeType& e = routing_graph.get_edge(from, dir) ; 
    
    if(check && routing_graph.get_used_count(from, dir, net)) return CostType(0.0) ;
    int capacity = routing_graph.get_capacity(from, dir) ;
    int next_demand = routing_graph.get_demand(from, dir) + net_demand ;
    int overusage = max(0, next_demand - capacity) ; 

    if(overusage) return 1e9 * overusage; 
    return parameters.wire_length_cost ; 
}

CostType GlobalRouter::NRR_routing_cost(const Point_2d& from, Direction dir, int net_demand, 
                                    const TwoPinNet& net, const Graph& routing_graph, bool check){
    
    const EdgeType& e = routing_graph.get_edge(from, dir) ; 
    
    if(check && routing_graph.get_used_count(from, dir, net)) return CostType(0.0) ;

    CostType result(0.0) ;
    int k = iterations ; 
    double history = routing_graph.get_history(from, dir) ;
    double dah_ek = history / (parameters.C1 + parameters.C2 * sqrt(k)) ;
    
    double demand = routing_graph.get_demand(from, dir) ;
    double capacity = routing_graph.get_capacity(from, dir) ;
    double next_demand = demand + net_demand ;
    double remain = capacity - next_demand ;
    double congestion_e = 1 + parameters.C3/(1 + exp(parameters.C4*remain)) ;

    double base_e = parameters.C5 + parameters.C6/(1<<k) ;
    int overflow = max(0, int(next_demand - capacity)) ;
    double factor = (1.0 - std::exp(-5 * std::exp(-(0.1 * k))));
    double WL_Cost = factor ;
    // result.cost = (1 + dah_ek)*congestion_e + base_e ;/
    // // result.overflow = overflow ; 
    double cong = (next_demand) / (1e-6 + e.capacity * (1.0 - ((e.history - 1) / (k * (1.5 + 3 * factor)))));
    result = WL_Cost + (e.history) * pow(cong, 5.0);
    // result = (1 + dah_ek)*congestion_e + base_e ;
    // result.cost = WL_Cost + (e.history) * pow(cong, 5.0);
    // cout << from << " " << dir << " " << result.cost << " " << (e.capacity * (1.0 - ((e.history - 1) / (k * (1.5 + 3 * factor))))) << " " << e.capacity << " " << ((k * (1.5 + 3 * factor))) << " " << 1.0 - ((e.history - 1) / (k * (1.5 + 3 * factor))) << "|\n" ;
    // result.overflow = 0 ;
    return result ; 
}


void GlobalRouter::VMR_route(const Point_2d& from, const Point_2d& to, const Box& bounding_box, const CostType& bound, 
                            function<CostType(const Point_2d&, Direction)> cost_fn, vector<vector<TableNode>>& table) {
    if(!bounding_box.contain(from) || !bounding_box.contain(to)) throw logic_error("[VMR_route] Start/Target point is not in bounding box.") ;

    int lx = bounding_box.upLeft().x() ;
    int rx = bounding_box.downRight().x() ;
    int uy = bounding_box.upLeft().y() ;
    int by = bounding_box.downRight().y() ;

    for(int y=uy; y<=by; ++y){
            for(int x=lx; x<=rx; ++x){
            table[y][x] = {-1, -1, numeric_limits<CostType>::max()} ;
        }
    }

    table[from.y()][from.x()] = {from.x(), from.y(), CostType(0.0)} ;

    for(int dx : {1, -1}){
        int tx = (dx==1) ? rx : lx ; 
        Direction dirx = (dx==1) ? RIGHT : LEFT ;
        for(int x=from.x()+dx; x!=tx+dx; x+=dx){
            CostType cost = table[from.y()][x-dx].cost + cost_fn({x-dx, from.y()}, dirx) ;  // cost_table[from.y()][x-dx][RIGHT] ; //
            table[from.y()][x] = {x-dx, from.y(), cost} ; 
        }
    }

    for(int dy : {1, -1}){
        int sy = from.y()+dy ; 
        int ty = (dy==1) ? by : uy ; 
        
        Direction diry = get_direction_2d({0, -dy}, {0, 0}) ;
        
        for(int y=sy; y!=ty+dy; y+=dy){
            bool bound_flag = false ; 

            for(int x=lx; x<=rx; x+=1){
                CostType cost = table[y-dy][x].cost + cost_fn({x, y-dy}, diry) ; //  cost_table[y-dy][x][DOWN] ; // 
                table[y][x] = {x, y-dy, cost} ;   

                if(x>lx){
                    CostType cost2 = table[y][x-1].cost + cost_fn({x-1, y}, RIGHT) ; // cost_table[y][x-1][RIGHT] ; 
                    if(cost < table[y][x].cost){
                        table[y][x] = {x-1, y, cost} ;   
                    }
                }
            }

            for(int x=rx-1; x>=lx; --x){
                CostType cost = table[y][x+1].cost + cost_fn({x+1, y}, LEFT) ; // cost_table[y][x][RIGHT] ;
                if(cost < table[y][x].cost){
                    table[y][x] = {x+1, y, cost} ;   
                }
            }

            for(int x=lx; x<=rx && !bound_flag; ++x) if(table[y][x].cost<bound) bound_flag = true ;
            if(!bound_flag) break;
        }
    }
}


void GlobalRouter::HMR_route(const Point_2d& from, const Point_2d& to, const Box& bounding_box, const CostType& bound, 
                            function<CostType(const Point_2d&, Direction)> cost_fn, vector<vector<TableNode>>& table) {
    if(!bounding_box.contain(from) || !bounding_box.contain(to)) throw logic_error("[HMR_route] Start/Target point is not in bounding box.") ;

    int lx = bounding_box.upLeft().x() ;
    int rx = bounding_box.downRight().x() ;
    int uy = bounding_box.upLeft().y() ;
    int by = bounding_box.downRight().y() ;

    for(int y=uy; y<=by; ++y){
        for(int x=lx; x<=rx; ++x){
            table[y][x] = {-1, -1, numeric_limits<CostType>::max()} ;
        }
    }

    table[from.y()][from.x()] = {from.x(), from.y(), CostType(0.0)} ;

    for(int dy : {1, -1}){
        int ty = (dy==1) ? by : uy ; 
        Direction diry = (dy==1) ? DOWN : UP ;
        for(int y=from.y()+dy; y!=ty+dy; y+=dy){
            CostType cost = table[y-dy][from.x()].cost + cost_fn({from.x(), y-dy}, diry) ; 
            table[y][from.x()] = {from.x(), y-dy, cost} ; 
        }
    }

    
    for(int dx : {1, -1}){
        int sx = from.x()+dx ; 
        int tx = (dx==1) ? rx : lx ; 
        Direction dirx = get_direction_2d({-dx, 0}, {0, 0}) ;
        for(int x=sx; x!=tx+dx; x+=dx){
            bool bound_flag = false ; 

            for(int y=uy; y<=by; ++y){
                CostType cost = table[y][x-dx].cost + cost_fn({x-dx, y}, dirx) ;
                table[y][x] = {x-dx, y, cost} ;   
                if(y>uy){
                    CostType cost = table[y-1][x].cost + cost_fn({x, y-1}, DOWN) ;
                    if(cost < table[y][x].cost){
                        table[y][x] = {x, y-1, cost} ;   
                    }
                }
            }

            for(int y=by-1; y>=uy; --y){
                CostType cost = table[y+1][x].cost + cost_fn({x, y+1}, UP) ;
                if(cost < table[y][x].cost){
                    table[y][x] = {x, y+1, cost} ;   
                }
            }

            for(int y=uy; y<=by && !bound_flag; ++y){
                if(table[y][x].cost<bound) bound_flag = true ;
            }
            if(!bound_flag) break;
        }
    }
}

CostType GlobalRouter::HUM_route(const Point_2d& from, const Point_2d& to, const Box& bounding_box,const CostType& bound,
                                function<CostType(const Point_2d&, Direction)> cost_fn, vector<Point_2d>& path) {
    static vector<vector<TableNode>> VS_table(num_of_rows, vector<TableNode>(num_of_cols, TableNode{-1, -1, numeric_limits<CostType>::max()})) ; 
    static vector<vector<TableNode>> HS_table(num_of_rows, vector<TableNode>(num_of_cols, TableNode{-1, -1, numeric_limits<CostType>::max()})) ; 

    static vector<vector<TableNode>> VT_table(num_of_rows, vector<TableNode>(num_of_cols, TableNode{-1, -1, numeric_limits<CostType>::max()})) ; 
    static vector<vector<TableNode>> HT_table(num_of_rows, vector<TableNode>(num_of_cols, TableNode{-1, -1, numeric_limits<CostType>::max()})) ; 


    // #pragma omp parallel
    // {
    //     // 必須加上這一行，來告訴 OpenMP 這裡有一組獨立的任務區段
    //     #pragma omp sections 
    //     {
    //         #pragma omp section 
    //         {
    //             VMR_route(from, to, bounding_box, bound, cost_fn, VS_table);
    //         }

    //         #pragma omp section
    //         {
    //             HMR_route(from, to, bounding_box, bound, cost_fn, HS_table);
    //         }

    //         #pragma omp section
    //         {
    //             VMR_route(to, from, bounding_box, bound, cost_fn, VT_table);
    //         }

    //         #pragma omp section
    //         {
    //             HMR_route(to, from, bounding_box, bound, cost_fn, HT_table);
    //         }
    //     } // sections 結束
    // } // parallel 結束

    VMR_route(from, to, bounding_box, bound, cost_fn, VS_table) ;
    HMR_route(from, to, bounding_box, bound, cost_fn, HS_table) ;

    VMR_route(to, from, bounding_box, bound, cost_fn, VT_table) ;
    HMR_route(to, from, bounding_box, bound, cost_fn, HT_table) ;

    // cout << from << "->" << to << "\n" ;
    // cout << "Boundary: " << bounding_box << "\n" ;
    // cout << "VS_table:\n" ; show_table(VS_table, bounding_box, from, to) ;
    // cout << "HS_table:\n" ; show_table(HS。_table, bounding_box, from, to) ;
    // cout << "VT_table:\n" ; show_table(VT_table, bounding_box, from, to) ;
    // cout << "HT_table:\n" ; show_table(HT_table, bounding_box, from, to) ;
    // cout << "\n" ;

    // 0 for VMR, 1 for HMR
    tuple<const vector<vector<TableNode>>*, const vector<vector<TableNode>>*, Point_2d, CostType> 
        resultTuple(nullptr, nullptr, {-1, -1}, numeric_limits<CostType>::max()) ;
   
    // if(VS_table[to.y()][to.x()].cost != numeric_limits<CostType>::max())  resultTuple = {&VS_table, &VS_table, to, VS_table[to.y()][to.x()].cost} ;
    // if(HS_table[to.y()][to.x()].cost != numeric_limits<CostType>::max()) resultTuple = {&HS_table, &HS_table, to, HS_table[to.y()][to.x()].cost} ;

    for(int y=bounding_box.upLeft().y(); y<=bounding_box.downRight().y(); ++y){
        for(int x=bounding_box.upLeft().x(); x<=bounding_box.downRight().x(); ++x){
            for(const vector<vector<TableNode>>* S_table : {&VS_table, &HS_table}){
                for(const vector<vector<TableNode>>* T_table : {&VT_table, &HT_table}){
                    if((*S_table)[y][x].cost == numeric_limits<CostType>::max() || (*T_table)[y][x].cost == numeric_limits<CostType>::max()) continue ;
                    CostType cost = (*S_table)[y][x].cost + (*T_table)[y][x].cost ;
                    // if(cost > bound) continue ;
                    if(cost < get<3>(resultTuple)){
                        resultTuple = {S_table, T_table, Point_2d{x,y}, cost} ;
                    }
                }
            }
        }
    }

    if(get<0>(resultTuple) && get<1>(resultTuple)){
        vector<Point_2d> temp ; 
        back_tracking(get<2>(resultTuple), *get<0>(resultTuple), path) ; reverse(path.begin(), path.end()) ;
        back_tracking(get<2>(resultTuple), *get<1>(resultTuple), temp) ; path.insert(path.end(), temp.begin()+1, temp.end()) ;
    }else{
        path.clear() ;
        return numeric_limits<CostType>::max() ;
    }
        

    //  for(const vector<vector<TableNode>>* S_table : {&VS_table, &HS_table}){
    //     int sx = from.x(), sy = from.y() ; 
    //     int tx = to.x(), ty = to.y() ; 
    //     CostType cost = (*S_table)[ty][tx].cost ;
    //     if(cost < get<3>(resultTuple)){
    //         resultTuple = {S_table, S_table, Point_2d{tx,ty}, cost} ;
    //     }
    // }
    // vector<Point_2d> temp ; 
    // back_tracking(get<2>(resultTuple), *get<0>(resultTuple), path) ; reverse(path.begin(), path.end()) ;

    // cout << "\n" ;
    // // cout << "VMR_route ST:\n" ;
    // for(auto& table : {VS_table, HS_table, VT_table, HT_table}){
    //     for(int y = bounding_box.upLeft().y(); y<=bounding_box.downRight().y(); ++y){
    //         for(int x = bounding_box.upLeft().x(); x<=bounding_box.downRight().x(); ++x){
    //             cout << table[y][x].cost << " " ;
    //         }
    //         cout << "\n" ;
    //     }
    //         cout << "\n" ;

    // }
    return get<3>(resultTuple) ;
}

struct greater_fn{
    bool operator()(const pair<TableNode, Point_2d>& lhs, pair<TableNode, Point_2d>& rhs){
        return lhs>rhs;
    }
};
CostType GlobalRouter::maze_route(  const Point_2d& source, const Point_2d& target, const Box& boundary, const CostType cost_bound,
                                    function<CostType(const Point_2d&, Direction)> cost_fn,  
                                    const Graph& routing_graph, vector<Point_2d>& path){

    if (!boundary.contain(source) ||!boundary.contain(target)) throw logic_error("[maze_route] Start/Target point not in boundary.") ;


    path.clear() ;                                        
    if(source.eq_2d(target)) return CostType(0.0) ;

    static vector<vector<TableNode>> table(num_of_rows, vector<TableNode>(num_of_cols, TableNode{-1, -1, CostType(0)})) ;
    static const vector<Direction> directions = {LEFT, RIGHT, UP, DOWN} ; 
    priority_queue<pair<TableNode, Point_2d>, vector<pair<TableNode, Point_2d>>, greater_fn> pq ; 
    ++ TableNode::current_label ; 

    table[source.y()][source.x()] = TableNode{source.x(), source.y(), CostType(0)} ;
    pq.push({table[source.y()][source.x()], source}) ;

    while(!pq.empty()){
        TableNode node = pq.top().first ;
        Point_2d cpt = pq.top().second ;
    
        pq.pop() ;

        int cx = cpt.x(), cy = cpt.y() ;
        
        if(node.cost != table[cy][cx].cost) continue ;
        if(cpt.eq_2d(target)) break ;
       

        for(auto dir : directions){
            if(!boundary.is_valid_walk(cpt, dir)) continue ;
            Point_2d npt = cpt + Point_2d::unit_directions_2d(dir) ;
            CostType step_cost = cost_fn(cpt, dir) ;
            CostType next_cost = node.cost + step_cost ;
            // // cout << x << " " << y << " " << nx << " " << ny << " " << step_cost << " " << demand << "\n" ;

            if(!table[npt.y()][npt.x()].is_updated()) table[npt.y()][npt.x()] = TableNode{-1, -1, numeric_limits<CostType>::max()} ; 

            if(next_cost <= cost_bound){
                if(next_cost < table[npt.y()][npt.x()].cost){
                    table[npt.y()][npt.x()].cost = next_cost ; 
                    table[npt.y()][npt.x()].px = cpt.x() ; 
                    table[npt.y()][npt.x()].py = cpt.y() ; 
                    pq.push({table[npt.y()][npt.x()], npt}) ;
                }
            }
        }
    }

    if(!table[target.y()][target.x()].is_updated()) throw runtime_error("[maze_route] No path found.") ;

    back_tracking(target, table, path, boundary) ; reverse(path.begin(), path.end()) ;
    return table[target.y()][target.x()].cost ;
}

CostType GlobalRouter::pattern_route(       const Point_2d& source, const Point_2d& target, 
                                            function<CostType(const Point_2d&, Direction)> cost_fn,  
                                            const Graph& routing_graph, vector<Point_2d>& path) {
    if (!routing_graph.boundary.contain(source) || !routing_graph.boundary.contain(source)) {
        cerr << source << " -> " << source << " | " << routing_graph.boundary << "\n" ;
        throw logic_error("[pattern_route] Start/Target point not in boundary.") ;
    }

    if(source.eq_2d(target)) return CostType(0) ;

    CostType xyCost(0) ;
    CostType yxCost(0) ;

    int dx = (target.x()>=source.x()) ? 1 : -1 ;
    int dy = (target.y()>=source.y()) ? 1 : -1 ;
    Direction dirX = (dx==1) ? RIGHT : LEFT ;
    Direction dirY = (dy==1) ? DOWN : UP ;
    Box box(source, target) ;
    const Point_2d upLeft = box.upLeft() ;
    const Point_2d downRight = box.downRight() ;


    for(int x=source.x(); x!=target.x(); x+=dx) xyCost += cost_fn({x, source.y()}, dirX) ;
    for(int y=source.y(); y!=target.y(); y+=dy) xyCost += cost_fn({target.x(), y}, dirY) ;

    for(int y=source.y(); y!=target.y(); y+=dy) yxCost += cost_fn({source.x(), y}, dirY) ;
    for(int x=source.x(); x!=target.x(); x+=dx) yxCost += cost_fn({x, target.y()}, dirX) ;

    path.clear() ;
    if(xyCost<=yxCost){
        for(int x=source.x(); x!=target.x(); x+=dx) path.push_back({x, source.y()}) ;
        for(int y=source.y(); y!=target.y(); y+=dy) path.push_back({target.x(), y}) ;
        path.push_back(target) ;
        return xyCost ;
    }
    for(int y=source.y(); y!=target.y(); y+=dy)  path.push_back({source.x(), y}) ;
    for(int x=source.x(); x!=target.x(); x+=dx)  path.push_back({x, target.y()}) ;
    path.push_back(target) ;
    return yxCost ;
}
CostType GlobalRouter::monotonic_route( const Point_2d& source, const Point_2d& target, 
                                        function<CostType(const Point_2d&, Direction)> cost_fn,  
                                        const Graph& routing_graph, vector<Point_2d>& path){
    if (!routing_graph.boundary.contain(source) ||!routing_graph.boundary.contain(target)) {
        throw logic_error("[monotonic_route] Start/Target point not in boundary.") ;
    }

    path.clear() ;                                        
    if(source.eq_2d(target)) return CostType(0.0) ;

    vector<Direction> prev_directions ;
    vector<Point_2d> prev_step ;
    int dx, dy ;
    
    static vector<vector<TableNode>> table(num_of_rows, vector<TableNode>(num_of_cols, TableNode{-1, -1, CostType(0)})) ;

    if(source.x() <= target.x() && source.y() <= target.y()){
        prev_directions = {LEFT, UP} ;
        dx = dy = 1 ;
    }else if(source.x() <= target.x() && source.y() > target.y()){
        prev_directions = {LEFT, DOWN} ;
        dx = 1 ; dy = -1 ;
    }else if(source.x() > target.x() && source.y() <= target.y()){
        prev_directions = {RIGHT, UP} ;
        dx = -1 ; dy = 1 ;
    }else{
        prev_directions = {RIGHT, DOWN} ;
        dx = -1 ; dy = -1 ;
    }

    prev_step = {   Point_2d::unit_directions_2d(prev_directions[0]), 
                    Point_2d::unit_directions_2d(prev_directions[1])} ;


    table[source.y()][source.x()] = {source.x(), source.y(), 0} ;
    for(int cy=source.y(); cy!=target.y()+dy; cy+=dy){
        for(int cx=source.x(); cx!=target.x()+dx; cx+=dx){
            if(cy!=source.y() || cx!=source.x()){
                table[cy][cx].cost = numeric_limits<CostType>::max() ; 
            }

            for(int k=0; k<prev_directions.size(); ++k){
                int px = cx + prev_step[k].x() ;                
                int py = cy + prev_step[k].y();           
                if(px==source.x()-dx) continue;
                if(py==source.y()-dy) continue;

                CostType step_cost = cost_fn({cx, cy}, prev_directions[k]) ;
                CostType total_cost = table[py][px].cost+step_cost ;
                if(total_cost < table[cy][cx].cost){
                    table[cy][cx] = {px, py, total_cost} ;
                }
            }
         
        }
    }
   
    // cout << source << " -> " << target << "\n" ;
    // cout << cx << " " << cy << "\n" ;
    // show_table(table, routing_graph.boundary, source, target) ;
    // cout << "\n" ;

    back_tracking(target, table, path, routing_graph.boundary) ;
    reverse(path.begin(), path.end()) ;
    return table[target.y()][target.x()].cost ; 
}

void GlobalRouter::back_tracking(const Point_2d& start, const vector<vector<TableNode>>& table, vector<Point_2d>& path, const Box boundary){
    Point_2d current = start ; 
    path.clear() ; 
    for(;;){
        if(!boundary.contain(current)){
            cerr << "Current Point: " << current << "\n" ;
            throw runtime_error("Out of boundary in back_tracking.") ; 
        }
        path.push_back(current) ;
        const TableNode& nextNode = table[current.y()][current.x()] ;
        Point_2d next = {nextNode.px, nextNode.py} ;
        if(current.eq_2d(next)) break;
        else current = next ;
    }
}

void GlobalRouter::show_table(const vector<vector<TableNode>>& table, const Box& boundary, const Point_2d& source, const Point_2d& target) const {
    int demand, capacity ; 
    for(int y=boundary.upLeft().y(); y<=boundary.downRight().y(); ++y){
        for(int x=boundary.upLeft().x(); x<=boundary.downRight().x(); ++x){
            
            if(source.eq_2d({x,y})) cout << " ? " << table[y][x] << " ? " ;
            else if(target.eq_2d({x,y})) cout << " ! " << table[y][x] << " ! " ;
            else cout << table[y][x] << " " ;
        }
        cout << "\n" ;
    }
}

void GlobalRouter::dump_graph(const Graph& graph, const string output) const {
    ofstream fp(output) ; 
    if(!fp.is_open()) throw runtime_error("[dump_graph] Can't open file " + output + ".") ; 
    int demand, capacity ; 
    int z = 0 ;
    for(int y=0; y<graph.num_of_rows; ++y){
        for(int x=0; x<graph.num_of_cols; ++x){
            Point_2d cpt(x, y) ;

            fp << x << ", " << y << ", " << z << ", [" ;
            for(auto& dir : {RIGHT, LEFT, DOWN, UP}){
                if(graph.is_valid_walk(cpt, dir)) demand = graph.get_demand(cpt, dir) ;
                else demand = 0 ; 
                fp << demand << " " ;
            }

            fp << "] [" ;

            for(auto& dir : {RIGHT, LEFT, DOWN, UP}){
                if(graph.is_valid_walk(cpt, dir)) capacity = graph.get_capacity(cpt, dir) ;
                else capacity = 0 ; 
                fp << capacity << " " ;
            }

            fp << "]\n" ; 
        }
    }
    fp.close() ; 
}

void GlobalRouter::NRR_reset(Graph& graph) {
    for(int y=0; y<num_of_rows; ++y){
        for(int x=0; x<num_of_cols; ++x){
            for(int i=0; i<Graph::flow_directions.size(); ++i){
                Direction dir = Direction(i) ; 
                EdgeType& e = graph.get_edge({x,y}, dir) ;
                e.history = EdgeType::initial_history ; 
            }
        }
    }
    this->iterations = 0 ; 
}

void GlobalRouter::initialize(){
    num_of_cols = data->numXGrid ; 
    num_of_rows = data->numYGrid ;
    num_of_layers = data->numLayer ;
    num_of_nets = data->numNet ; 
    iterations = 0 ;
    NRR_label = 0 ; 
    graph_2D = Graph(num_of_cols, num_of_rows) ;

    twoPinNets.clear() ; 
    boundingBoxes.clear() ;

    vector<Graph> graph_3D(num_of_layers, Graph(num_of_cols, num_of_rows)) ; 

    // Default capacity for each layers
    for(int z=0; z<num_of_layers; ++z){
        for(int y=0; y<num_of_rows; ++y){
            for(int x=0; x<num_of_cols; ++x){
                Point_2d cpt(x, y) ;
                for(auto& dir : Graph::flow_directions){
                    int capacity = is_horizontal(dir) ? data->horizontalCapacity[z] : data->verticalCapacity[z] ;
                    if(graph_3D[z].is_valid_walk(cpt, dir)) graph_3D[z].set_edge(cpt, dir, {0, capacity}) ;
                }
            }
        }
    }

    // Adjust capacity for each layers
    for(int i=0; i<data->capacityAdjs.size(); ++i){
        tuple<int, int, int> p1 = data->capacityAdjs[i]->grid1 ; 
        tuple<int, int, int> p2 = data->capacityAdjs[i]->grid2 ;
        Point_2d pt1(get<0>(p1), get<1>(p1)) ;
        Point_2d pt2(get<0>(p2), get<1>(p2)) ; 
        int z1 = get<2>(p1)-1, z2 = get<2>(p2)-1 ;  // -1 for offset !!!
        if(z1!=z2){
            throw runtime_error("Adjust points on different layers.") ; 
        }else if(z1<0 ||z1>=num_of_layers){
            throw runtime_error("Adjust points on invalid layer.") ; 
        }
        graph_3D[z1].get_edge(pt1, pt2) = EdgeType{0, data->capacityAdjs[i]->reducedCapacityLevel} ;
    }
    
    // Set capacity for 2D Graph
    for(int y=0; y<num_of_rows; ++y){
        for(int x=0; x<num_of_cols; ++x){
            Point_2d cpt(x, y) ;
            for(auto& dir : Graph::flow_directions){
                if(graph_2D.is_valid_walk(cpt, dir)){
                    int sum = 0 ; 
                    for(int z=0; z<num_of_layers; ++z){
                        sum += graph_3D[z].get_capacity({cpt.x(), cpt.y()}, dir) ;
                    }
                    graph_2D.set_edge(cpt, dir, {0, sum}) ;
                }
            }
        }
    }

    for(int i=0; i<data->nets.size(); ++i){
        ISPDParser::Net& net = *data->nets[i] ; 
        
        for(int j=0; j<net.pin2D.size(); ++j) pins[net.id].push_back(Point_2d(net.pin2D[j].x, net.pin2D[j].y)) ;

        for(int j=0; j+1<net.pin3D.size(); ++j){
            TwoPinNet ISPDTwoPinNet ;
            ISPDTwoPinNet.p_id = net.id ;
            ISPDTwoPinNet.c_id = ISPDTwoPinNets[net.id].size() ;
            ISPDTwoPinNet.minimumWidth = net.minimumWidth ;
            ISPDTwoPinNet.ispd_from = {net.pin3D[j].x, net.pin3D[j].y, net.pin3D[j].z} ; 
            ISPDTwoPinNet.ispd_to = {net.pin3D[j+1].x, net.pin3D[j+1].y, net.pin3D[j+1].z} ; 
            ISPDTwoPinNet.from = {net.pin3D[j].x, net.pin3D[j].y} ; 
            ISPDTwoPinNet.to = {net.pin3D[j+1].x, net.pin3D[j+1].y} ; 
            ISPDTwoPinNet.expand_times = 0 ;
            ISPDTwoPinNet.score = 0 ;
            ISPDTwoPinNet.reroute = false ; 
            ISPDTwoPinNet.overflow = false ; 
            ISPDTwoPinNets[net.id].push_back(ISPDTwoPinNet) ;
        }
    }
}


void GlobalRouter::net_decomposition(){
    twoPinNets.clear() ; 
    
    for(int i=0; i<data->nets.size(); ++i){
        ISPDParser::Net& net = *data->nets[i] ; 
        int N = net.pin2D.size() ;
        vector<pair<int, int>> spainning_edges ; 
        vector<int> stack = {0} ;
        vector<bool> connected(N, false) ; connected[0] = true ; 

        for(int j=0; j<stack.size(); ++j){
            int v = stack[j] ;
            pair<int, int> best_pin_dist = {numeric_limits<int>::max(), -1}; 
            for(int k=0; k<N; ++k){
                if(connected[k]) continue ;
                int dx = abs(net.pin3D[v].x - net.pin3D[k].x) ;
                int dy = abs(net.pin3D[v].y - net.pin3D[k].y) ;
                int dist = dx*dx + dy*dy ; 
                if(best_pin_dist.first>dist) best_pin_dist = {dist, k} ;
            }
            if(best_pin_dist.second!=-1){
                spainning_edges.push_back({v, best_pin_dist.second}) ;
                connected[best_pin_dist.second] = true ;
                stack.push_back(best_pin_dist.second) ;
            }
        }
      
        if(spainning_edges.size()!=N-1){
            cerr << "(" << spainning_edges.size() << ", " << N << ")\n" ;
            throw logic_error("Spanning Tree falied.") ; 
        }
        
        for(auto& edge : spainning_edges){
            Point_2d pin1 = {net.pin3D[edge.first].x, net.pin3D[edge.first].y} ;
            Point_2d pin2 = {net.pin3D[edge.second].x, net.pin3D[edge.second].y} ;
            
            TwoPinNet twoPinNet ;
            twoPinNet.p_id = net.id ;
            twoPinNet.c_id = twoPinNets[net.id].size() ;
            twoPinNet.minimumWidth = net.minimumWidth ;
            twoPinNet.ispd_from = {net.pin3D[edge.first].x, net.pin3D[edge.first].y, net.pin3D[edge.first].z} ; 
            twoPinNet.ispd_to = {net.pin3D[edge.second].x, net.pin3D[edge.second].y, net.pin3D[edge.second].z} ; 
            twoPinNet.from = pin1 ;
            twoPinNet.to = pin2 ;
            twoPinNet.expand_times = 0 ;
            twoPinNet.reroute = false ; 
            twoPinNet.overflow = false ; 

            twoPinNet.score = Box(pin1, pin2).area() ; // 一開始先以area當作排序分數
            twoPinNets[net.id].push_back(twoPinNet) ;

            boundingBoxes[twoPinNet.p_id][twoPinNet.c_id] = 
                Box({min(pin1.x(), pin2.x()), min(pin1.y(), pin2.y())}, {max(pin1.x(), pin2.x()), max(pin1.y(), pin2.y())}) ;
        }
    }

    // for(int i=0; i<data->nets.size(); ++i){
    //     ISPDParser::Net& net = *data->nets[i] ; 
    //     cout << "Net " << net.name << " " << net.id << "\n" ;
    //     for(auto& two_pin : net.twopin){
    //         cout << "(" << two_pin.from.x << ", " << two_pin.from.y << ", " << two_pin.from.z << ") -> " 
    //              << "(" << two_pin.to.x << ", " << two_pin.to.y << ", " << two_pin.to.z << ")" << "\n" ;
    //     }
    // }
}

void GlobalRouter::set_congestion_pattern(const Point_2d& source, const Point_2d& target, Graph& routing_graph, int increment) {
    Box box(source, target) ;
    const Point_2d& upLeft = box.upLeft() ; 
    const Point_2d& downRight = box.downRight() ; 
    bool is_aligned = source.is_aligned_2d(target) ; 
    for(int x = upLeft.x(); x < downRight.x(); ++x) {
        Point_2d upCpt(x, upLeft.y()), downCpt(x, downRight.y()) ;
        routing_graph.get_edge(upCpt, RIGHT).demand += increment ;
        if(!is_aligned) routing_graph.get_edge(downCpt, RIGHT).demand += increment ;
    }
    for(int y = upLeft.y(); y < downRight.y(); ++y) {
        Point_2d leftCpt(upLeft.x(), y), rightCpt(downRight.x(), y) ;
        routing_graph.get_edge(leftCpt, DOWN).demand += increment ;
        if(!is_aligned) routing_graph.get_edge(rightCpt, DOWN).demand += increment ;
    }
}

void GlobalRouter::create_congestion(Graph& congestion) {
    int net_counts = 0 ;


    // Generate initilal possiable L-pattern 
    for(auto& [p_id, nets] : twoPinNets){
        for(auto& net : nets){
            int net_demand = get_net_demand(net) ; 
          
            set_congestion_pattern(net.from, net.to, congestion, net_demand) ;
            ++net_counts ;  
        }
    }

    cout << "---------------- Set Congestion Pattern Result ----------------\n" ;
    show_statistics(congestion) ;


    // Select initilal L-pattern under previous condition
    vector<int> net_IDs ; for(auto& [p_id, _] : twoPinNets) net_IDs.push_back(p_id) ;
    unordered_map<int, Box> net_boundary_mapping ; 
    for(auto& net : data->nets){
        int lx = numeric_limits<int>::max() ;
        int rx = numeric_limits<int>::min() ;
        int uy = numeric_limits<int>::max() ;
        int by = numeric_limits<int>::min() ;
        for(auto& pin : net->pin2D){
            lx = min(lx, pin.x) ;
            rx = max(rx, pin.x) ;
            uy = min(uy, pin.y) ;
            by = max(by, pin.y) ;
        }
        net_boundary_mapping[net->id] = Box({lx, uy}, {rx, by}) ;
    }
    
    sort(net_IDs.begin(), net_IDs.end(), [&](int i1, int i2){
            return net_boundary_mapping.at(i1).area() > net_boundary_mapping.at(i2).area() ;
        }
    ) ; 

    for(auto& p_id : net_IDs){
        for(auto& net : twoPinNets.at(p_id)){
            int net_demand = get_net_demand(net) ; 
            vector<Point_2d> path ; 
            auto cost_fn = [&](const Point_2d& pt, Direction dir){ 
                return congestion_routing_cost(pt, dir, net_demand, net, congestion) ;
            } ;
            set_congestion_pattern(net.from, net.to, congestion, -net_demand) ;

            monotonic_route(net.from, net.to, cost_fn, congestion, net.path) ;
            congestion.route_net(net, net_demand) ;
        }
    }

    
    cout << "---------------- Congestion Result ----------------\n" ;
    show_statistics(congestion) ;
}

Box GlobalRouter::NRR_expand_bounding_box(const Graph& graph, TwoPinNet& net){
    // Box& box = boundingBoxes.at(net.p_id).at(net.c_id) ; 
    Box box(net.from, net.to) ; 
    
    int expand_radius = parameters.based_radius + parameters.expanded_radius*net.expand_times ;
    bool expand_hor = false ; 
    int HOEs = 0 ;
    int VOEs = 0 ; 
    for(int i=0; i+1<net.path.size(); ++i){
        Direction dir = get_direction_2d(net.path[i], net.path[i+1]) ;
        const EdgeType& e = graph.get_edge(net.path[i], dir) ;
        bool hor = (dir==RIGHT || dir==LEFT) ;
        if(e.overflow()){
            if(hor) ++ HOEs ;
            else ++ VOEs ;
        }
    }

    if(HOEs>VOEs) expand_hor = false ;
    else if(HOEs<VOEs) expand_hor = true ;
    else expand_hor = rand() % 2 ;

    int expand_x = expand_hor ? expand_radius : 0 ; 
    int expand_y = expand_hor ? 0 : expand_radius ; 


    // box.expand(expand_x, expand_y) ; 
    box.expand(expand_radius, expand_radius) ; 
    graph.boundary.clip(box) ;
    return box ; 
}

void GlobalRouter::update_history(Graph& graph) {
    for(int y=0; y<num_of_rows; ++y){
        for(int x=0; x<num_of_cols; ++x){
            for(int i=0; i<Graph::flow_directions.size(); ++i){
                Direction dir = Direction(i) ; 
                EdgeType& e = graph.get_edge({x,y}, dir) ;
                if(e.overflow()){
                    ++ e.history ;
                }
            }
        }
    }

    // for(auto& [p_id, nets] : twoPinNets){
    //     for(auto& net : nets){
    //         const vector<Point_2d>& path = net.path ;
    //         for(int i=0; i+1<path.size(); ++i){
    //             const Point_2d& cpt = path[i] ; 
    //             const Point_2d& npt = path[i+1] ; 
    //             Direction dir = get_direction_2d(cpt, npt) ;
    //             EdgeType& edge = graph.get_edge(cpt, dir) ; 
                
    //             if(edge.isOverflow() && net.reroute){
    //                 edge.history += parameters.history_increment ;
    //                 double history = graph.get_history(cpt, dir) ;
    //             }
    //         }
    //     }
    // }
}
void GlobalRouter::update_score(Graph& graph) {
    for(auto& [p_id, nets] : twoPinNets){
        for(auto& net : nets){
            net.score = net_overflow_count(net, graph)*parameters.C7 + net.path.size()*parameters.C8 ; 
            // net.score = Box(net.from, net.to).area() ;
        }
    }
}
void GlobalRouter::next_iteration(Graph& graph){
    ++ iterations ; 
    // parameters.based_radius += parameters.expanded_radius ;
    
    update_history(graph) ;
    update_score(graph) ;
    update_all_edge_cost(graph) ; 
    show_statistics(graph) ;
}

pair<int, int> GlobalRouter::caclute_all_overflow(Graph& graph){
    int overflow_counts = 0 ; 
    int max_overflow = 0 ;
    for(int y=0; y<graph.num_of_rows; ++y){
        for(int x=0; x<graph.num_of_cols; ++x){
            Point_2d pt(x, y) ;
            for(auto& dir : Graph::flow_directions){
                if(!graph.is_valid_walk(pt, dir)) continue ;
                int overflow = graph.overflow(pt, dir)  ; 
                max_overflow = max(max_overflow, overflow) ;
                overflow_counts += overflow ;
            }
        }
    }
    return {overflow_counts, max_overflow} ;
}

void GlobalRouter::show_statistics(Graph& graph){
    // Overflow
    pair<int, int> overflow = caclute_all_overflow(graph) ;
    
    cout << "Total Overflow: " << overflow.first << "\n" ;
    cout << "Maxinimum Overflow: " << overflow.second << "\n" ;

    // Elements
    size_t use_count_elements = 0 ; 
    for(int y=0; y<graph.num_of_rows; ++y){
        for(int x=0; x<graph.num_of_cols; ++x){
            Point_2d pt(x, y) ;
            for(auto& dir : Graph::flow_directions){
                if(!graph.is_valid_walk(pt, dir)) continue ;

                use_count_elements += graph.get_edge(pt, dir).used_counts->size() ; 
            }
        }
    }
    cout << "Total Use Count Elements: " << use_count_elements << "\n" ;
    cout << "Memory Usage: " << use_count_elements*sizeof(int) << "\n" ;
}

bool GlobalRouter::NRR_route(Graph& routing_graph, TwoPinNet& net) {
    int overflow ;

    statistics.num_of_routing_nets ++ ;
    
    if(!is_net_connect(net, routing_graph) || (overflow = net_overflow_count(net, routing_graph, 0)) ) {
        net.reroute = true ; 

        CostType costBound ; 
        vector<Point_2d> original_path = net.path ;
        int net_demand = get_net_demand(net) ; 
        this->NRR_label ++ ;

        auto update_cost_fn = [&](const Point_2d& pt, Direction dir){ 
            return NRR_routing_cost(pt, dir, net_demand, net, routing_graph, false) ;
        } ;

        auto foo_fn = [&](const Point_2d& pt, Direction dir){ 
            EdgeType& e = routing_graph.get_edge(pt, dir) ; 
            if(e.label!=this->NRR_label) return e.cost ;
            return 0.0 ;
        } ;

        for(auto& n : twoPinNets[net.p_id]){
            if(net.c_id == n.c_id) continue; 
            for(int i=0; i+1<n.path.size(); ++i){
                Point_2d& p1 = n.path[i] ;
                Point_2d& p2 = n.path[i+1] ;
                Direction dir = get_direction_2d(p1, p2) ;
                routing_graph.get_edge(p1, dir).label = this->NRR_label ;
            }
        }

        routing_graph.rip_up(net, net_demand, update_cost_fn) ; statistics.num_of_first_reroute ++ ; 
       
        TIMEING_ACCUMULATE_REGION_us(statistics.timers[0], statistics.times[0]){
            costBound = monotonic_route(net.from, net.to, foo_fn, routing_graph, net.path) ; 
            statistics.num_of_monotonic_route ++ ;
        }

        // TIMEING_ACCUMULATE_REGION_us(statistics.timers[2], statistics.times[2]){
        //     net.expand_times += 1 ; statistics.num_of_second_reroute ++ ;
        //     expand_bounding_box(routing_graph, net) ;
        //     costBound = HUM_route(net.from, net.to, boundingBoxes[net.p_id][net.c_id], numeric_limits<CostType>::max(), foo_fn, net.path) ; 
        //     statistics.num_of_HUM_route ++ ;
        // }
        
        if(overflow = net_overflow_count(net, routing_graph, net_demand)){
            net.expand_times += 1 ; statistics.num_of_second_reroute ++ ;

            Box routing_box =  NRR_expand_bounding_box(routing_graph, net) ;
            statistics.total_boundary_area += routing_box.area() ;//boundingBoxes[net.p_id][net.c_id].area() ; 

            TIMEING_ACCUMULATE_REGION_us(statistics.timers[1], statistics.times[1]){
                if(this->iterations>=parameters.costbound_relaxition_iteration) costBound = numeric_limits<CostType>::max() ;
                if(this->iterations>=parameters.boundary_relaxition_iteration) routing_box = routing_graph.boundary ; 

                costBound = maze_route(net.from, net.to, routing_box, costBound, foo_fn, routing_graph, net.path) ; 
                statistics.num_of_maze_route ++ ;
            }

            // TIMEING_ACCUMULATE_REGION_us(statistics.timers[2], statistics.times[2]){
            //     // costBound = numeric_limits<CostType>::max() ;
            //     costBound = HUM_route(net.from, net.to, routing_box, costBound, foo_fn, net.path) ; 
            //     statistics.num_of_HUM_route ++ ;
            // }

            if(costBound==numeric_limits<CostType>::max()){ // fail to route net with smaller cost than costBound
                net.path = move(original_path) ; 
            }
            
            if(overflow = net_overflow_count(net, routing_graph, net_demand)){
                statistics.fail_counts ++ ;
            }
        }

        routing_graph.route_net(net, net_demand, update_cost_fn) ;
        return true ; 
    }

    net.reroute = false ;
    return false ; 
}

void GlobalRouter::update_all_edge_cost(Graph& graph){
    TwoPinNet foo ; foo.p_id = -1 ; 
    for(int y=0; y<num_of_rows; ++y){
        for(int x=0; x<num_of_cols; ++x){
            for(int i=0; i<Graph::flow_directions.size(); ++i){
                Direction dir = Direction(i) ; 
                if(dir!=RIGHT && dir!=DOWN) throw logic_error("Invalid Direction in Edge Update.\n") ; 
                graph.get_edge({x,y}, dir).cost = NRR_routing_cost({x, y}, dir, 0, foo, graph, false) ; 
            }
        }
    }
}


void GlobalRouter::Testing(Graph& graph){
    cout << "---------------- Testing ----------------\n" ; 
    int testing_times = 1e3 ; 
    Box boundary = graph.boundary ; 
    CostType cost_bound = numeric_limits<CostType>::max() ;


    auto foo_fn = [&](const Point_2d& pt, Direction dir){ 
        EdgeType& e = graph.get_edge(pt, dir) ; 
        if(e.label!=this->NRR_label) return e.cost ;
        return 0.0 ;
    } ;


    TIMEING_ACCUMULATE_REGION_us(statistics.timers[7], statistics.times[7]){
        vector<Point_2d> path ;
        for(int i=0; i<testing_times; ++i){ 
            HUM_route({0, 0}, {num_of_cols-1, num_of_rows-1}, boundary, cost_bound, foo_fn, path) ; 
        }
    }

    cout << "Average HUM Route Time: " << statistics.times[7]/testing_times << " us\n" ;
}

struct _Node{
    long long vistedLabel = -1 ; 
    long long netLabel = -1 ; 
};

void GlobalRouter::path_decomposition(Graph& graph, vector<TwoPinNet>& nets, vector<TwoPinNet>& decomposed_nets){
    if(!nets.size()) return ;
    for(int i=0; i+1<nets.size(); ++i) if(nets[i].p_id!=nets[i+1].p_id) throw runtime_error("Different groups of nets.") ;
    Point_2d start = nets.front().path.front() ; 
    int p_id = nets.front().p_id ;
    static vector<vector<_Node>> vistedGrids(graph.num_of_rows, vector<_Node>(num_of_cols)) ;
    static long long curretn_visted_label = 0 ; curretn_visted_label += 10000000 ; 
    static long long current_net_label = 0 ; current_net_label += 10000000 ; 

    vistedGrids[start.y()][start.x()].vistedLabel = curretn_visted_label ;
    for(auto& pin : pins[p_id]){
        vistedGrids[pin.y()][pin.x()].netLabel = current_net_label ;
    }


    vector<vector<Point_2d>> path_stack = {{start}};
    vector<vector<Point_2d>> pin_paths ;
    const TwoPinNet& net = nets.front() ;
    for(int back_index=0; back_index<path_stack.size(); ){
        vector<Point_2d> neighbor_points ; 
        Point_2d current = path_stack[back_index].back() ; 
        if (!current.eq_2d(start) && vistedGrids[current.y()][current.x()].netLabel == current_net_label) {
            if(path_stack[back_index].size()>1) pin_paths.push_back( path_stack[back_index] ) ;
            path_stack[back_index] = {current} ;
        }

        for(auto dir : {RIGHT, UP, LEFT, DOWN}){
            if(!graph.is_valid_walk(current, dir)) continue ;
            EdgeType& e = graph.get_edge(current, dir) ;
            Point_2d next = current + Point_2d::unit_directions_2d(dir) ;
            _Node& nextNode = vistedGrids[next.y()][next.x()] ;
            
            if(nextNode.vistedLabel != curretn_visted_label && graph.get_used_count(current, dir, net)){
                // cout << "\t" << next << "\n" ;
                nextNode.vistedLabel = curretn_visted_label ; 
                neighbor_points.push_back(next) ;
            }
        }

        // cout << current << "|" << back_index << " " << neighbor_points.size() << "\n" ;
        if(neighbor_points.size()==0){
            ++ back_index ; 
        }else if(neighbor_points.size()==1){
            path_stack[back_index].push_back(neighbor_points[0]) ;
        }else{
            if(path_stack[back_index].size()>1) pin_paths.push_back( path_stack[back_index] ) ;
            for(auto& next : neighbor_points) path_stack.push_back({current, next}) ;
            ++ back_index ; 
        } 
        // cout << "END\n" ;
    }

    decomposed_nets.clear() ;
    for(int i=0; i<pin_paths.size(); ++i){
        TwoPinNet newNet ; 
        newNet.path = pin_paths[i] ;
        newNet.p_id = net.p_id ; 
        newNet.c_id = decomposed_nets.size() ; 
        newNet.from = pin_paths[i].front() ;
        newNet.to = pin_paths[i].back() ;
        newNet.minimumWidth = net.minimumWidth ;
        newNet.score = 0 ;
        newNet.cost = 0 ;
        newNet.expand_times = 0 ;
        newNet.reroute = false ;
        newNet.overflow = false ;
        newNet.ispd_from = newNet.ispd_to = {-1, -1, -1} ;
        decomposed_nets.push_back(newNet) ;
    }
    
}

void GlobalRouter::reallocate_all_pins(Graph& graph) {
    unordered_map<int, vector<TwoPinNet>> reallocated_nets ; 
    // map<pair<int, int>, bool> orginal_pins ;

    for(auto& [p_id, nets] : twoPinNets){
        bool reallocate_flag = false ; 
        for(auto& net : nets){
            if(net.reroute){
                net.reroute = false ; 
                reallocate_flag = true ; 
            }
        }

        if(!reallocate_flag) continue ;


        path_decomposition(graph, nets, reallocated_nets[p_id]) ;
        
        for(auto& net : nets){
            // if(p_id==98859){
            //     cout << "FROM: " << net.from << " " << net.to << "\n";
            //     // for(auto& p : net.path) cout << p << " " ; cout << "\n" ;
            //     orginal_pins[{net.from.x(), net.from.y()}] = orginal_pins[{net.to.x(), net.to.y()}] = true ; 
            // }
            int demand = get_net_demand(net) ;
            
            graph.rip_up(net, demand) ;
        }
        
        // if(p_id==98859) cout << "SIZE: " << reallocated_nets[p_id].size() << "\n" ;
        for(auto& net : reallocated_nets[p_id]){
            // cout << "TO: " << net.from << " " << net.to << "\n";

            // if(p_id==98859){
            //     cout << "TO: " << net.from << " " << net.to << "\n";
            //     // for(auto& p : net.path) cout << p << " " ; cout << "\n" ;
            //     orginal_pins[{net.from.x(), net.from.y()}] = orginal_pins[{net.to.x(), net.to.y()}] = false ; 
            // }

            
            int demand = get_net_demand(net) ;
            // for(auto p : net.path) cout << p << " " ; cout << "|\n" ;
            graph.route_net(net, demand) ;
        }

        // cout << nets.size() << " -> " << reallocated_nets[p_id].size() << "\n" ;
        // for(auto& net : reallocated_nets[p_id]){
        //     int demand = get_net_demand(net) ;
        //     for(int i=0; i+1<net.path.size(); ++i){
        //         Direction dir = get_direction_2d(net.path[i], net.path[i+1]) ;
        //         if(graph.get_used_count(net.path[i], dir, net) != 1){
        //             throw runtime_error("Check fail.") ; 
        //         }
        //     }
        // }
        // for(auto& [p, f] : orginal_pins){
        //     if(f){
        //         Point_2d pt(p.first, p.second) ;
        //         cout << pt << " FAIL\n" ;
        //         throw runtime_error("\n") ;
        //     }
        // }
    }

    for(auto& [p_id, nets] : reallocated_nets){
        twoPinNets.at(p_id) = nets ; 
    }

}

void GlobalRouter::NRR_stage(Graph& graph){
    this->iterations=0 ;
    
    for(int left_iteration = parameters.maxinimum_NRR_iteration; left_iteration-- && executionTimer.elapsed_sec()<parameters.time_limit_sec;){
        TIMEING_ACCUMULATE_REGION_us(statistics.timers[9], statistics.times[9]){
            if(parameters.reallocated) reallocate_all_pins(graph) ;
            next_iteration(graph) ;
            reset_statistics() ;

            vector<TwoPinNet*> sorted_nets ; for(auto& [p_id, nets] : twoPinNets) for(auto& net : nets) sorted_nets.push_back(&net) ;
            Timer period_timer ; period_timer.reset() ;

            const int chunks = 5 ;
            const int two_pin_net_counts = sorted_nets.size() ; 
            const int period = max(1, two_pin_net_counts/chunks) ;
            const int remain = two_pin_net_counts%chunks ;
            

            sort(sorted_nets.begin(), sorted_nets.end(), 
                [this](TwoPinNet* n1, TwoPinNet* n2){
                    return n1->score > n2->score ;
                    // return Box(n1->from, n1->to).area() > Box(n2->from, n2->to).area() ;
                }
            ) ;

            cout << "----------------- Iterations " << iterations << " -----------------\n" ;
            for(int i=0; i<sorted_nets.size() && executionTimer.elapsed_sec()<parameters.time_limit_sec ; ++i){
                TwoPinNet& net = *sorted_nets[i] ; 
                int net_demand = get_net_demand(net) ;
                TIMEING_ACCUMULATE_REGION_us(statistics.timers[8], statistics.times[8]){
                    bool reroute_flag = NRR_route(graph, net) ; 
                }

                if(i%period == period-1 || i+1==sorted_nets.size()){
                    clock_t NRR_route_time = statistics.times[8] ;
                    clock_t monotonic_route_time = statistics.times[0] ;
                    clock_t maze_route_time = statistics.times[1] ;
                    clock_t HUM_route_time = statistics.times[2] ;
                    clock_t period_time = period_timer.elapsed_ms() ; period_timer.reset() ; 
                    cout    << "[" << i+1 << "/" << sorted_nets.size() << "] " ;
                    cout    << "Curretion Time:" << executionTimer.elapsed_ms()/1000.0 << " sec |" ;
                    cout    << "Iteration Period: " << period_time << " ms | " ;
                    cout    << "Average NRR Route Time: " << NRR_route_time/double(statistics.num_of_first_reroute) << " us | " ;
                    if(statistics.num_of_monotonic_route)   cout    << "Average Monotonic Route Time: " << monotonic_route_time/double(statistics.num_of_monotonic_route) << " us | " ;
                    if(statistics.num_of_HUM_route)         cout    << "Average HUM Route Time: " << HUM_route_time/double(statistics.num_of_HUM_route) << " us | " ;
                    if(statistics.num_of_maze_route)        cout    << "Average Maze Route Time: " << maze_route_time/double(statistics.num_of_maze_route) << " us | " ;
                    if(statistics.num_of_monotonic_route)   cout    << "# of Monotonic Route: " << statistics.num_of_monotonic_route << " | " ;
                    if(statistics.num_of_HUM_route)         cout    << "# of HUM Route: " << statistics.num_of_HUM_route << " | " ;
                    if(statistics.num_of_maze_route)        cout    << "# of Maze Route: " << statistics.num_of_maze_route << " | " ;
                    cout    << "# of Reroute: " << statistics.num_of_first_reroute  << " | " ;
                    cout    << "# of Falied Reroute: " << statistics.fail_counts  << " | " ;
                    cout    << "Reroute Ratio: " << double(statistics.num_of_first_reroute)/statistics.num_of_routing_nets  << " | " ;
                    cout    << "Faluty Ratio: " << double(statistics.fail_counts)/statistics.num_of_second_reroute << " | " ; 
                    cout    << "Average Routing Area: " << double(statistics.total_boundary_area)/statistics.num_of_second_reroute << "\n" ;
                }
            }
        }

        pair<int, int> overflow = caclute_all_overflow(graph) ;
        int total_overflow = overflow.first ; 
        cout << "Iteration Update Time: " << statistics.times[9]/1e3 << " ms\n" ;
        cout << "Current overflow: " << total_overflow << "\n" ;

        if(total_overflow == 0){
            cout << "Remove all overflow\n" ;
            break;
        }else if(total_overflow <= parameters.maxinimum_overflow_threshold){
            cout << "Early stop when current overflow less than threshold: " << parameters.maxinimum_overflow_threshold << "\n" ;
            break;
        }else{
            cout << "Fail to remove overflow\n" ;
        }
    }
}

struct _Node2{
    long long vistedLabel = -1 ; 
    Point_2d prev = {-1, -1}; 
};

void GlobalRouter::search_path_on_exist_edge(Graph& graph, TwoPinNet& searchingNet){
    static vector<vector<_Node2>> vistedGrids(graph.num_of_rows, vector<_Node2>(num_of_cols)) ;
    static long long curretn_visted_label = 0 ; curretn_visted_label += 1 ; 

    Point_2d from = searchingNet.from ;
    Point_2d to = searchingNet.to ;

    searchingNet.path.clear() ;
    // cout << "NET " << from << "->" << to << "\n" ;
    vector<Point_2d> stack = {from} ;
    for(int i=0; i<stack.size(); ++i){
        Point_2d cpt = stack[i] ; 
        // cout << cpt << "\n" ;
        if(cpt.eq_2d(to)) break;
        for(auto dir : {RIGHT, UP, LEFT, DOWN}){
            Point_2d npt = cpt + Point_2d::unit_directions_2d(dir) ; 
            if(!graph.is_valid_walk(cpt, dir)) continue ;
            if(vistedGrids[npt.y()][npt.x()].vistedLabel!=curretn_visted_label && graph.get_used_count(cpt, dir, searchingNet)){
                // cout << "\t" << npt << "\n" ;
                stack.push_back(npt) ;
                vistedGrids[npt.y()][npt.x()].vistedLabel = curretn_visted_label ;
                vistedGrids[npt.y()][npt.x()].prev = cpt ;
            }
        }
    }
    // cout << "\n" ;
    
    Point_2d current = to ;
    for(; !current.eq_2d(from); current = vistedGrids[current.y()][current.x()].prev){
        if(vistedGrids[current.y()][current.x()].vistedLabel != curretn_visted_label){
            cerr << vistedGrids[current.y()][current.x()].prev << "\n"  ;
            cerr << "NET " << searchingNet.p_id << " | From: " << searchingNet.from << " To: " << searchingNet.to << " Fail.\n" ;
            throw runtime_error("Search Failed")  ;
        }
        searchingNet.path.push_back(current) ;
    }
    searchingNet.path.push_back(from) ;
    reverse(searchingNet.path.begin(), searchingNet.path.end()) ;
}
CostType GlobalRouter::evaluate_cost(TwoPinNet& net, function<CostType(const Point_2d&, Direction)> cost_fn){
    CostType total_cost = 0.0 ;
    for(int i=0; i+1<net.path.size(); ++i){
        Direction dir = get_direction_2d(net.path[i], net.path[i+1]) ;
        total_cost += cost_fn(net.path[i], dir) ;
    }
    return total_cost ;
}

void GlobalRouter::post_processing(Graph& graph){
    vector<TwoPinNet*> sorted_nets ; for(auto& [p_id, nets] : twoPinNets) for(auto& net : nets) sorted_nets.push_back(&net) ;
    sort(sorted_nets.begin(), sorted_nets.end(), 
        [this](TwoPinNet* n1, TwoPinNet* n2){
            return n1->path.size() > n2->path.size() ; 
        }
    ) ;

    TwoPinNet foo_net ; foo_net.p_id = -1 ;  
    for(int y=0; y<num_of_rows; ++y){
        for(int x=0; x<num_of_cols; ++x){
            for(int i=0; i<Graph::flow_directions.size(); ++i){
                Direction dir = Direction(i) ; 
                graph.get_edge({x,y}, dir).cost = postprocessing_routing_cost({x, y}, dir, 0, foo_net, graph, false) ; 
            }
        }
    }

    for(auto& netPtr : sorted_nets){
        TwoPinNet& net = *netPtr ;
        int net_demand = get_net_demand(net) ;

        this->NRR_label ++ ;
        
        for(auto& n : twoPinNets[net.p_id]){
            if(net.c_id == n.c_id) continue; 
            for(int i=0; i+1<n.path.size(); ++i){
                Point_2d& p1 = n.path[i] ;
                Point_2d& p2 = n.path[i+1] ;
                Direction dir = get_direction_2d(p1, p2) ;
                graph.get_edge(p1, dir).label = this->NRR_label ;
            }
        }

        auto cost_fn = [&](const Point_2d& pt, Direction dir){ 
            EdgeType& e = graph.get_edge(pt, dir) ; 
            if(e.label!=this->NRR_label) return postprocessing_routing_cost(pt, dir, net_demand, net, graph, false) ;
            return 0.0 ;
        } ;

        CostType originalCost = evaluate_cost(net, cost_fn) ;
        vector<Point_2d> originalPath = net.path ;
        
        graph.rip_up(net, net_demand) ; 

        CostType processedCost = maze_route(net.from, net.to, graph.boundary, numeric_limits<CostType>::max(), cost_fn, graph, net.path) ; 
        if(processedCost<1e9){
            double increment = processedCost - originalCost ;
            if(increment>0.0){
                cout << "Increase Cost in Post Processing: " << increment << "\n" ;
            }
        }else{
            net.path = originalPath ; 
        }
        graph.route_net(net, net_demand) ; 
       
        
    }
}

void GlobalRouter::transfer_result_to_ISPD_data(Graph& graph, unordered_map<int, vector<TwoPinNet>>& twoPinNets, ISPDParser::ispdData& data){
    map<int, ISPDParser::Net*> ISPD_net_mapping ; 
    for(auto& net : data.nets){
        net->twopin.clear() ; 
        ISPD_net_mapping[net->id] = net ; 
    }


    for(auto& [p_id, two_pins] : twoPinNets){
        for(auto& two_pin : two_pins){
            search_path_on_exist_edge(graph, two_pin) ;

            ISPDParser::TwoPin ispd_two_pin ; 
            ispd_two_pin.parNet = ISPD_net_mapping[p_id] ; 
            ispd_two_pin.from = {get<0>(two_pin.ispd_from), get<1>(two_pin.ispd_from), get<2>(two_pin.ispd_from)} ;
            ispd_two_pin.to = {get<0>(two_pin.ispd_to), get<1>(two_pin.ispd_to), get<2>(two_pin.ispd_to)} ;

            for(int i=0; i+1<two_pin.path.size(); ++i){
                auto& cpt = two_pin.path[i] ;
                auto& npt = two_pin.path[i+1] ;
                if(cpt.eq_2d(npt)) throw logic_error("Same points in path.") ;
                Direction dir = get_direction_2d(cpt, npt) ;
                bool hor = (dir==LEFT || dir==RIGHT) ? true : false ;
                ispd_two_pin.path.emplace_back(min(cpt.x(), npt.x()), min(cpt.y(), npt.y()), hor) ;
            }
            ISPD_net_mapping[p_id]->twopin.push_back(ispd_two_pin) ;
        }
    }
}

void GlobalRouter::reset_statistics() {
    statistics = GlobalRouter::RoutingStatistics() ; 
}

void GlobalRouter::route(ISPDParser::ispdData* in_data) {
    executionTimer.reset() ; 
    cout << sizeof(TableNode) << " " << sizeof(EdgeType) << "\n" ;
    data = in_data ;
    initialize() ; 
    net_decomposition_flute() ;
    // net_decomposition() ; 
    for(auto& [p_id, nets] : twoPinNets){
        nets.front().reroute = true ;
    }
    
    // net_decomposition() ; 
    // create_RSMT_region() ;
    
    // Create Congestion with Pattern Route 
    cout << "**************** Create Congestion Region ****************\n" ;
        
    
    TIMEING_ACCUMULATE_REGION_us(timers[0], times[0]){
        create_congestion(graph_2D) ;
    }
    cout << "Create Congestion Region Elapsed Time: " << times[0]/1e6 << " sec\n" ; 

    // reallocate_all_pins(graph_2D) ;
    // dump_graph(graph_2D, "wdfw") ;
    // transfer_result_to_ISPD_data(graph_2D, ISPDTwoPinNets, *in_data) ;
    // return ;

    // NRR Stage
    cout << "**************** NRR Stage ****************\n" ;
    NRR_stage(graph_2D) ;

    // cout << "**************** Post Processing ****************\n" ;
    // post_processing(graph_2D) ; 
    transfer_result_to_ISPD_data(graph_2D, ISPDTwoPinNets, *in_data) ;
    cout << "Total Elapsed Time: " << double(executionTimer.elapsed_us())/1e6 << " sec\n" ;
}
