#include "DataStructure.hpp"

ostream& operator<<(ostream& os, const NetState& state){
    if(state==Rising) os << "RISING" ; 
    else if(state==Falling) os << "FALLING" ;
    else if(state==Steady) os << "STEADY" ;
    else if(state==Fixed) os << "FIXED" ;
    else os << "Undetermined" ; 
    return os ; 
}

ostream& operator<<(ostream& os, const OccupyState& ocp){
    if(ocp==Unoccupied) os << "-" ; 
    else if(ocp==Pin) os << "P" ; 
    else if(ocp==Temp) os << "T" ; 
    else if(ocp==Stable) os << "*" ; 
    return os ;
}
ostream& operator<<(ostream& os, const Cell& cell) {
    os << "(" ;
    if(cell.net<10) os << "  " ;
    else if(cell.net<100) os << " " ;
    os << cell.net << ", " << cell.state << ")" ;
    return os ; 
}

ostream& operator<<(ostream& os, const Segement& segement) {
    int x1 = segement.x ;
    int y1 = segement.y ;
    int x2 = (segement.direction==Horizontal) ? segement.ext_xy : segement.x ;
    int y2 = (segement.direction==Horizontal) ? segement.y : segement.ext_xy ;

    os << "(" << x1 << ", " << y1 << "|" << x2 << ", " << y2 << ")" ;
    return os ; 
}

ostream& operator<<(ostream& os, const RouterParameter& parameter) {
    os << "Alpha: " << parameter.alpha << endl ; 
    os << "Beta: " << parameter.beta << endl ; 
    os << "Gamma: " << parameter.gamma << endl ; 
    os << "Delta: " << parameter.delta << endl ; 
    os << "Initial Channel Width: " << parameter.initial_channel_width << endl ; 
    os << "Minimum Jog Length: " << parameter.minimum_jog_length << endl ; 
    os << "Minimum Jog Length2: " << parameter.minimum_jog_length2 << endl ; 
    os << "Steady Net Constant: " << parameter.steady_net_constant << endl ; 
    os << "Estimated Coupling Length: " << parameter.estimated_coupling_length << endl ; 
    os << "EPS : " << parameter.eps << endl ; 
    os << "Reversed: " << parameter.reversed ; 
    return os ;     
}

ostream& operator<<(ostream& os, const Jog& jog) {
    os << "(" << jog.left() << ", " << jog.right() << ", " << jog.net() << "," << jog.preference() << ", " << jog.row() << ")" ;
    return os ; 
}

// ostream& operator<<(ostream& os, const Segement& seg) {
//     if(seg.direction==Horizontal) os << ".H " ;
//     if(seg.direction==Horizontal) os << ".V " ;
//     os << seg.x << " " << seg.y << " " << seg.ext_xy ;
//     return os ; 
// }

ostream& operator<<(ostream& os, const Group& group) {
    os << "Net: " << group.net << "| Select: " << group.selection << "\n" ;
    for(auto& e : group) os << e << " " ; 
    return os ; 
}

ostream& operator<<(ostream& os, const RouterStructure3& channel) {
    for(int i=0; i<=channel.channel_width+1; ++i){
        for(int j=0; j<channel.num_of_cols; ++j){
            os << channel.grids[j][i] << " " ;
        }
        os << "\n" ;
    }
    return os ; 
}

ostream& operator<<(ostream& os, const CostStructure& costStructure) {
    os << "Number of Tracks: " << costStructure.trackNum << "\n" ;
    os << "Number of Vias: " << costStructure.viaNum << "\n" ;
    os << "Number of Spill Over Tracks: "<< costStructure.spillOverTracks << "\n" ;
    os << "Maxinimum Coupling Length Ratio: "<< costStructure.maxCouplingLengthRatio << "\n" ;
    os << "Wire Length: " << costStructure.wireLength << "\n" ;
    os << "Total Cost: " << costStructure.cost ;
    return os ; 
}

void Cell::set_cell(int net, OccupyState state){
    if(net<0) throw logic_error("Set invalid net.") ;
    if(net==0 && (state==Temp || state==Stable)) throw logic_error("Set conflict state when net=0.") ;
    if(net>0 && state==Unoccupied) throw logic_error("Set conflict state when net>0.") ;
    this->net = net ;
    this->state = state ;
}

bool Segement::is_touched_one_point(const Segement& s2) const {
    if(direction == s2.direction) return false ; 
    auto& h_segement = (direction==Horizontal) ? *this : s2 ; 
    auto& v_segement = (direction==Horizontal) ? s2 : *this ; 

    return (h_segement.x == v_segement.x || h_segement.ext_xy == v_segement.x) && (h_segement.y == v_segement.y || h_segement.y == v_segement.ext_xy) ;
}

bool Segement::is_touched(const Segement& s2) const {
    if(direction == s2.direction) return false ; 

    auto& h_segement = (direction==Horizontal) ? *this : s2 ; 
    auto& v_segement = (direction==Horizontal) ? s2 : *this ; 
    if(h_segement.y == v_segement.y || h_segement.y == v_segement.ext_xy){
        if(h_segement.x<=v_segement.x && v_segement.x<=h_segement.ext_xy){
            return true ; 
        }
    }
    return false ; 
}

Coupling::Coupling(double current_length, double total_length){
    this->current_length = current_length ; 
    this->total_length = total_length ;
}

double Coupling::ratio() const {
    if(!total_length) return 0.0 ;
    return current_length/total_length ;
}


Jog::Jog(int left, int right, int net, NetState preference, int row){
    set_jog(left, right, net, preference, row) ; 
    _check() ; 
}

void Jog::_check() const {
    if(left()>right()) throw logic_error("Invalid Segement.\n") ;  
}

void Jog::set_jog(int left, int right, int net, NetState preference, int row){
    this->_left = left ;
    this->_right = right ;
    this->_net = net ;
    this->_preference = preference ; 
    this->_row = row ; 
}


int Jog::right() const {
    return _right;
}

int Jog::left() const {
    return _left;
}

int Jog::net() const {
    return _net;
}

NetState Jog::preference() const {
    return _preference ; 
}

int Jog::row() const {
    return _row ; 
}

int Jog::length() const {
    return _right-_left+1;
}

bool Jog::on_left(const Jog& rhs) const {
    return right()<rhs.left() ; 
}

bool Jog::on_right(const Jog& rhs) const {
    return rhs.right()<left() ; 
}

bool Jog::is_overlap(const Jog& rhs) const {
    return max(left(), rhs.left())<=min(right(), rhs.right()) ;
}

bool Jog::is_touched(const Jog& rhs) const {
    return max(left(), rhs.left())==min(right(), rhs.right()) ;
}

bool Jog::is_preference_conflict(const Jog& rhs) const {
    if(preference()==Fixed || rhs.preference()==Fixed) return true ; 
    return rhs.preference()!=Undetermined && preference()!=Undetermined && preference() != rhs.preference() ;
}

bool Jog::is_combinable(const Jog& rhs) const {
    
    return !is_overlap(rhs) || (is_touched(rhs) && net()==rhs.net() && !is_preference_conflict(rhs)) ;
}

bool Jog::operator ==(const Jog& rhs) const {
    return _left==rhs._left && _right==rhs._right && _net==rhs._net ; 
}

int RouterStructure3::get_number_of_nets(const vector<int>& top_pins, const vector<int>& bottom_pins) {
    set<int> used ; 
    int p = 0 ;
    for(auto& pins : {top_pins, bottom_pins}){
        for(auto& pin : pins){
            p = max(p, pin) ;
            if(!pin) continue; 
            used.insert(pin) ; 
        }
    }
    // cout << used.size() << "\n" ;
    return p+1 ; 
}

void RouterStructure3::fill_pin_positions(const vector<int>& top_pins, const vector<int>& bottom_pins){
    vector<int> first_position(num_of_nets+1, -1) ;
    vector<int> net_counts(num_of_nets, 0) ;
    for(int col = 0; col<num_of_cols; ++col) {
        if(first_position[top_pins[col]]==-1) first_position[top_pins[col]] = col ; 
        if(first_position[bottom_pins[col]]==-1) first_position[bottom_pins[col]] = col ; 

        coupling_records[top_pins[col]] = Coupling(0, col-first_position[top_pins[col]]) ; 
        coupling_records[bottom_pins[col]] = Coupling(0, col-first_position[bottom_pins[col]]) ; 

        grids[col][0] = {top_pins[col], Pin}  ; 
        grids[col][channel_width+1] = {bottom_pins[col], Pin} ; 

        int v1 = top_pins[col] ;  
        int v2 = bottom_pins[col] ;  

        ++net_counts[v1] ;
        ++net_counts[v2] ;
        pin_positions[v1].push_back(col) ; 
        if(v1!=v2) pin_positions[v2].push_back(col) ; 
    }

}


void RouterStructure3::update_pin_positions(int column) {
    int top_pin = top_pins[column] ;
    int bottom_pin = bottom_pins[column] ; 
    for(auto& pin : {top_pin, bottom_pin}){
        while(pin_positions[pin].size() && pin_positions[pin].front()<=column){
            pin_positions[pin].pop_front() ; 
        }
    }
}

void RouterStructure3::fill_preferences(const vector<int>& top_pins, const vector<int>& bottom_pins) {
    vector<int> top_counts(num_of_nets+1, 0) ;
    vector<int> bottom_counts(num_of_nets+1, 0) ;
    int SNC = parameters.steady_net_constant ; 
    for(int i=num_of_cols-1; i>=0; --i){
        if(i+SNC+1<num_of_cols){
            -- top_counts[top_pins[i+SNC+1]] ;
            -- bottom_counts[bottom_pins[i+SNC+1]] ;
        }
        for(int net=1; net<=num_of_nets; ++net){
            NetState state = Undetermined ;
            if(top_counts[net] && bottom_counts[net]) state = Steady ; 
            else if(top_counts[net]) state = Rising ; 
            else if(bottom_counts[net]) state = Falling ; 
            else state = Steady ; 

            // if(top_counts[net] == bottom_counts[net]) state = Steady ; 
            // else if(top_counts[net] > bottom_counts[net]) state = Rising ; 
            // else if(bottom_counts[net] < bottom_counts[net]) state = Falling ; 

            preferences[i][net] = state ;
        }
        ++ top_counts[top_pins[i]] ;
        ++ bottom_counts[bottom_pins[i]] ;
    }
}


void RouterStructure3::show_grids(int column) const {
    if(column==-1){
        for(int i=0; i<=channel_width+1; ++i){
            for(int j=0; j<num_of_cols; ++j){
                cout << grids[j][i] << " " ;
            }
            cout << "\n" ;
        }
    }else{
        for(int i=0; i<=channel_width+1; ++i) cout << grids[column][i] ; 
        cout << "\n" ;
    }
}
void RouterStructure3::show_groupJogs(int column) const {
    for(int i=1; i<=num_of_nets; ++i){
        if(groupJogs[column][i].size()){
            cout << "Net: " << i << "\n" ;
            for(auto& jog : groupJogs[column][i]) cout << jog << " " ;
            cout << "\n" ;
        }
    }
}

void RouterStructure3::show_constraints(int net) const {
    if(net!=-1){
        for(auto& net2 : constraints.at(net)){
            
            cout << "(" << net << ", " << net2 << ")\n" ;
        }
    }else{
        for(auto& [net1, constrained_nets] : constraints){
            for(auto& net2 : constrained_nets){
                cout << "(" << net1 << ", " << net2 << ")\n" ;
            }
        }
    }

}
void RouterStructure3::update_to_column(int column) {
    // update_pin_positions(column) ; 
    // update_preferences(column) ; 
}

void RouterStructure3::show_preferences(int column) const {
    for(int i=1; i<=num_of_nets; ++i){
        cout << "(" << i << ", " << preferences[column][i] << ") " ; 
    }
    cout << "\n" ;
}
void RouterStructure3::show_jogs(int column) const {
    for(auto& jog : jogs[column]) cout << jog << " " ;
    cout << "\n" ;
}


void RouterStructure3::combine_temp_jogs(int column) {
    vector<Jog> combined_jogs ; 
    
    for(auto& jog : jogs[column]){
        if(!combined_jogs.size() || !jog.is_overlap(combined_jogs.back())){
            combined_jogs.push_back(jog) ;
        }else{
            if(jog.left()<combined_jogs.back().right()){
                cerr << "Unsorted Jogs in column " << column << " | Jogs: " << combined_jogs.back() << " " << jog << endl ; 
                throw logic_error("") ; 
            }

            if(grids[column][jog.left()].state==Temp) grids[column][jog.left()].set_cell(0, Unoccupied) ; 

            NetState preferences ; 
            if(jog.is_preference_conflict(combined_jogs.back())){ // 針對Pin jog的edge case
                bool condition1 = is_pin_jog(jog) && jog.preference()!=Fixed ; 
                bool condition2 = is_pin_jog(combined_jogs.back()) && jog.preference()!=Fixed ; 
                if(condition1 && condition2){
                    preferences = Undetermined ; 
                }else if(condition1){
                    preferences = jog.preference() ; 
                }else if(condition2){
                    preferences = combined_jogs.back().preference() ; 
                }else{
                    throw logic_error("Combine differnt preference jogs.") ;
                }
            }else{
                preferences = (jog.preference()==Undetermined) ? combined_jogs.back().preference() : jog.preference() ;
            }
            combined_jogs.back().set_jog(combined_jogs.back().left(), jog.right(), jog.net(), preferences)  ;
        }
    }

    this->jogs[column] = move(combined_jogs) ; 
}


void RouterStructure3::merge_jogs(int column, const vector<Jog>& merging_jogs){
    vector<Jog> result ; 
    vector<Jog>& jogs = this->jogs[column] ; 

    for(int i=0, j=0; i<jogs.size() || j<merging_jogs.size();){
        if(i<jogs.size() && j<merging_jogs.size()){
            if(jogs[i].on_left(merging_jogs[j])){
                result.push_back(jogs[i]) ; ++i ;
            }else if(jogs[i].on_right(merging_jogs[j])){
                result.push_back(merging_jogs[j]) ; ++j ;
            }else if(jogs[i].is_touched(merging_jogs[j]) && jogs[i].net()==merging_jogs[j].net()){
                if(jogs[i].left()<merging_jogs[j].left()){
                    result.push_back(jogs[i]) ; ++i ;
                }else{
                    result.push_back(merging_jogs[j]) ; ++j ;
                }
            }else{
                cerr << "Merge overlap jogs: " << jogs[i] << " " << merging_jogs[j] << "\n" ;
                throw logic_error("") ; 
            }
        }else if(i<jogs.size()){
            result.push_back(jogs[i]) ; ++i ;
        }else{
            result.push_back(merging_jogs[j]) ; ++j ;
        }
    }
    this->jogs[column] = move(result) ; 
}


int RouterStructure3::search_compitable_channel_from_left_far(int net, int column, int start) const {
    int p = -1 ; 
    for(int i=start+1, j=0; i<=channel_width+1; ++i){
        Jog new_jog = {start, i, net} ; 
        while(j<jogs[column].size() && i<jogs[column][j].left()) ++j ; 

        bool combinable = (j>=jogs[column].size() || jogs[column][j].is_combinable(new_jog)) ;
        if(grids[column][i].state==Pin || !combinable){ //|| (grids[column][i].net!=0 && grids[column][i].net!=net)
            break;
        }else if(grids[column][i].net==0){
            p = i ; 
        }
    }
    return p ;
}

int RouterStructure3::search_compitable_channel_from_left(int net, int column, int start) const {
    for(int i=start+1, j=0; i<=channel_width+1; ++i){
        Jog new_jog = {start, i, net} ; 
        while(j<jogs[column].size() && i<jogs[column][j].left()) ++j ; 

        bool combinable = (j>=jogs[column].size() || jogs[column][j].is_combinable(new_jog)) ; 
        
        if( (!grids[column][i].net || grids[column][i].net==net) && combinable && grids[column][i].state!=Pin){
            return i ;
        }
    }
    return -1 ;
}

void RouterStructure3::group_check(int column){
    vector<vector<Jog>> currentGroup = groupJogs[column] ;
    update_group(column) ; 
    for(int i=1; i<=num_of_nets; ++i){
        if(groupJogs[column][i].size()!=currentGroup[i].size()) throw logic_error("Combin group in wrong stage.") ; 
    }
}

void RouterStructure3::update_group(int column){
    vector<Jog>& currentJogs = jogs[column] ;
    
    for(int i=0; i<=num_of_nets; ++i) groupJogs[column][i].clear() ;

    for(int i=0, j=0; i<=channel_width+1; ++i){
        while(j<currentJogs.size() && currentJogs[j].right()<i) ++j ; 

        int net = grids[column][i].net ; 
        if(j<currentJogs.size()){
            if(i==currentJogs[j].left()){
                groupJogs[column][currentJogs[j].net()].push_back(currentJogs[j]) ;
            }else if(i!=currentJogs[j].right()){
                if(net!=currentJogs[j].net() && i!=0 && i!=channel_width+1) groupJogs[column][net].push_back({i, i, net, Fixed, i}) ;
            }
        }else{
            if(i!=0 && i!=channel_width+1) groupJogs[column][net].push_back({i, i, net, Fixed, i}) ;
        }
    }
}

bool RouterStructure3::is_valid_jog(int column, const Jog& jog) const {
    for(auto& obstacle : jogs[column]){
        if(!jog.is_combinable(obstacle)) return false ; 
    }
    return jog.length()>1 ; 
}

bool RouterStructure3::is_end_pin(int column, int pin) const {
    return !pin_positions[pin].size() || pin_positions[pin].back()<column ; 
}


pair<bool, bool> RouterStructure3::is_coupling(int column, int row, int net) const {
    int up_net = 0 ;
    int bottom_net = 0 ; 
    int current_net = net ;
    int up_coupling = 0 ;
    int bottom_coupling = 0 ;
    
    // current_net = (column>=1 && (grids[column][row].net == grids[column-1][row].net)) ? grids[column][row].net : 0 ;

    if(!current_net) return {false, false} ; 
    if(constraints.find(current_net)==constraints.end()) return {false, false} ; 
    
    if(column>=1 && row-1>=1) up_net = (grids[column][row-1].net == grids[column-1][row-1].net) ? grids[column][row-1].net : 0 ; 
    if(column>=1 && row+1<=channel_width) bottom_net = (grids[column][row+1].net == grids[column-1][row+1].net) ? grids[column][row+1].net : 0 ; 

    auto& currentConstraint = constraints.at(current_net) ;

    if(up_net && (currentConstraint.find(up_net) != currentConstraint.end())) up_coupling = 1 ;
    if(bottom_net && (currentConstraint.find(bottom_net) != currentConstraint.end())) bottom_coupling = 1 ;
    return {up_coupling, bottom_coupling} ; 
}
int RouterStructure3::search_compitable_channel_from_right_far(int net, int column, int start) const {
    int p = -1;
    if(start==-1) start = channel_width+1 ;

    for(int i=start-1, j=int(jogs[column].size())-1; i>=0; --i){
        Jog new_jog = {i, start, net} ; 
        while(j>=0 && i<jogs[column][j].left()) --j ; 
        
        bool combinable = (j<0 || jogs[column][j].is_combinable(new_jog)) ;
        if(grids[column][i].state==Pin || !combinable){ //|| (grids[column][i].net!=0 && grids[column][i].net!=net)
            break;
        }else if(grids[column][i].net==0){
            p = i ; 
        }
    }
    return p ;
}

void RouterStructure3::reduce_column() {
    grids.pop_back() ;
    jogs.pop_back() ;
    groupJogs.pop_back() ; 
    top_pins.pop_back() ; 
    bottom_pins.pop_back() ; 
    preferences.pop_back() ;
    --num_of_cols ; 
}

void RouterStructure3::extend_column() {
    grids.push_back(vector<Cell>(channel_width+2, {0, Unoccupied})) ;
    jogs.push_back(vector<Jog>()) ;
    groupJogs.push_back(vector<vector<Jog>>(num_of_nets+1)) ;

    preferences.push_back(vector<NetState>(num_of_nets+1, Steady)) ;
    top_pins.push_back(0) ; 
    bottom_pins.push_back(0) ; 
    ++num_of_cols ; 
}

void RouterStructure3::extend_channel(int ch){
    ++channel_width ; 

    for(int i=0; i<num_of_cols; ++i){
        grids[i].insert(grids[i].begin()+ch, Cell(0, Unoccupied)) ; 
    }

    for(int i=0; i<num_of_cols; ++i){
        for(int j=0; j<jogs[i].size(); ++j){
            int left = jogs[i][j].left() ;
            int right = jogs[i][j].right() ;
            if(left>=ch) ++left ; 
            if(right>=ch) ++right ; 
            jogs[i][j].set_jog(left, right, jogs[i][j].net()) ; 
        }

        for(auto& jogs : groupJogs[i]){
            for(auto& jog : jogs){
                int left = jog.left() ;
                int right = jog.right() ;
                if(left>=ch) ++left ; 
                if(right>=ch) ++right ; 
                jog.set_jog(left, right, jog.net()) ; 
            }
        }
        // update_group(i) ; 
    }
}

void RouterStructure3::update_grid(int column, OccupyState state) {
    for(auto& jog : jogs[column]){
        // if(jog.length()==1) throw logic_error("Length 1 jog.") ;
        for(auto& p : {jog.left(), jog.right()}){
            if(grids[column][p].state==Unoccupied) grids[column][p].set_cell(jog.net(), state) ;
        }
    }
}

int RouterStructure3::search_compitable_channel_from_right(int net, int column, int start) const {
    if(start==-1) start = channel_width+1 ;
    for(int i=start-1, j=int(jogs[column].size())-1; i>=0; --i){
        Jog new_jog = {i, start, net} ; 
        while(j>=0 && i<jogs[column][j].left()) --j ; 

        bool combinable = (j<0 || jogs[column][j].is_combinable(new_jog)) ; 

        if( (!grids[column][i].net || grids[column][i].net==net) && combinable && grids[column][i].state!=Pin){
            return i ;
        }
    }
    return -1 ;
}

bool RouterStructure3::is_pin_jog(const Jog& jog) const {
    return jog.left()==0 || jog.right()==channel_width+1 ;
}
