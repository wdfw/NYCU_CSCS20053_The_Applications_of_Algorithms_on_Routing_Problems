#pragma once 

#include <iostream>
#include <vector>
#include <set>
#include <list>
#include <deque>
#include <map>
#include <algorithm>

using namespace std ; 

enum NetState {
    Rising, // 0
    Falling, // 1
    Steady, // 2
    Undetermined, // 3
    Fixed // 4
} ; 

enum SegementDirection {
    Horizontal, 
    Vertical
} ;

enum OccupyState {
    Unoccupied,
    Pin, 
    Temp, 
    Stable
} ; 

struct RouterParameter ;
struct Segement ;
struct Cell ;
struct Jog ;
struct RouterStructure3 ;
struct Group ;
struct CostStructure ;

ostream& operator<<(ostream& os, const NetState& state) ; 
ostream& operator<<(ostream& os, const OccupyState& ocp) ; 
ostream& operator<<(ostream& os, const Cell& cell) ; 
ostream& operator<<(ostream& os, const Jog& jog) ; 
ostream& operator<<(ostream& os, const Segement& segement) ; 
ostream& operator<<(ostream& os, const Group& group) ; 
ostream& operator<<(ostream& os, const RouterParameter& parameter) ; 
ostream& operator<<(ostream& os, const RouterStructure3& channel) ; 
ostream& operator<<(ostream& os, const CostStructure& costStructure) ; 

struct RouterParameter {
    double alpha, beta, gamma, delta, via_cost ;
    double minimum_jog_length ; 
    double minimum_jog_length2 ; 
    int initial_channel_width ; 
    int steady_net_constant ; 
    int estimated_coupling_length ; 
    bool reversed ;
    int eps ; 
} ;

struct CostStructure {
    int trackNum ;
    int viaNum ;
    int spillOverTracks ;
    double maxCouplingLengthRatio ; 
    double wireLength ;
    double cost ;
} ;

class Jog{
private:
    int _left ;
    int _right ;
    int _net ; 
    int _row ; 
    NetState _preference ; 
    void _check() const ;
public:
    Jog() = default ;
    Jog(int left, int right, int net, NetState preference=Undetermined, int row=-1) ; 
    
    void set_jog(int left, int right, int net, NetState preferenc=Undetermined, int row=-1) ; 
    int right() const ;
    int left() const ;
    int net() const ;
    int row() const ;
    NetState preference() const ;
    int length() const ;

    bool on_left(const Jog& rhs) const ;
    bool on_right(const Jog& rhs) const ;
    bool is_overlap(const Jog& rhs) const ;
    bool is_touched(const Jog& rhs) const ;
    bool is_combinable(const Jog& rhs) const ;
    bool is_preference_conflict(const Jog& rhs) const ; 
    bool operator ==(const Jog& rhs) const ;
};

struct Group : public vector<int> {
    Group() = default ; 
    Group(int net, const vector<int> array = {}, int selection = -1) : net(net), selection(selection), vector<int>(array) {}
    int net ; 
    int selection = -1 ; 
    pair<int, int> boundary ; 
};

struct Segement {
    int x ; 
    int y ; 
    int ext_xy ; 
    SegementDirection direction ; 
        
    bool is_touched(const Segement& s2) const ;
    bool is_touched_one_point(const Segement& s2) const ;
} ; 

struct Cell {
    int net ;
    OccupyState state ;
    Cell(int net=0, OccupyState state=Unoccupied) {set_cell(net, state);}
    void set_cell(int net, OccupyState state) ; 
} ;

struct Coupling {
    double current_length ; 
    double total_length ;
    Coupling(double current_length, double total_length =0.0) ;
    double ratio() const ;
} ;

struct RouterStructure3 {
protected:
    int current_column ;
    vector<deque<int>> pin_positions ; 
    RouterParameter parameters ; 

    int initial_channel_width ; 
    int initial_num_of_cols ; 
public:
    int channel_width ; 
    int num_of_cols ; 
    int num_of_nets ; 
    double max_coupling_ratio ; 
    vector<vector<Cell>> grids ; // [column col] [occupied net n] 
    vector<vector<Jog>> jogs ; // [column col] [occupied net n] 
    vector<vector<vector<Jog>>> groupJogs ; 

    vector<vector<NetState>> preferences ; 
    vector<int> top_pins ; 
    vector<int> bottom_pins ; 
    vector<Coupling> coupling_records ; // current_coupling_length, total_length

    map<int, set<int>> constraints ; 

    void initialalize(const RouterParameter& parameters,const vector<int>& top_pins, const vector<int>& bottom_pins, int initial_channel_width) ;
        int get_number_of_nets(const vector<int>& top_pins, const vector<int>& bottom_pins) ;
        void fill_pin_positions(const vector<int>& top_pins, const vector<int>& bottom_pins) ; 
        void fill_preferences(const vector<int>& top_pins, const vector<int>& bottom_pins) ; 

    void update_to_column(int column) ;
        void update_pin_positions(int column) ; 
        void update_preferences(int column) ; 

    bool is_terminated_net(int net) ; 
    bool is_valid_jog(int column, const Jog& jog) const ;
    bool is_end_pin(int column, int pin) const ;
    bool is_pin_jog(const Jog& jog) const ;

    pair<bool, bool> is_coupling(int column, int row, int net) const ;

    int search_compitable_channel_from_left_far(int net, int column, int start=0) const ; 
    int search_compitable_channel_from_right_far(int net, int column, int start=-1) const ;
    int search_compitable_channel_from_left(int net, int column, int start=0) const ;
    int search_compitable_channel_from_right(int net, int column, int start=-1) const ;

    void merge_jogs(int column, const vector<Jog>& merged_jogs) ;
    void combine_temp_jogs(int column) ; 

    void update_group(int column) ;
    void update_grid(int column, OccupyState state) ;
    void group_check(int column) ; 

    void extend_channel(int ch) ; 
    void extend_column() ; 
    void reduce_column() ; 

    void show_preferences(int column) const ; 
    void show_jogs(int column) const ; 
    void show_group(int column) const ; 
    void show_constraints(int net=-1) const ; 
    void show_groupJogs(int column) const ; 
    void show_grids(int column) const ;
};

extern bool touched_flag ;