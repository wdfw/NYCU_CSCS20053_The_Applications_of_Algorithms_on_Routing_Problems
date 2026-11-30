#include "DataStructure.hpp"
#include "GreedyRouter.hpp"

vector<double> globalExecutionTimes(10, 0.0) ; 
vector<Timer> globalTimers(10) ; 
// #define ACC_EXE_TIME(i, f) globalTimers[i].set_clock() ; f ; globalExecutionTimes[i] += globalTimers[i].get_duration_million_second() ;
#define ACC_EXE_TIME(i, f)  f ;


void GreedyRouter::generate_pin_jogs(int column, vector<Jog>& candidates, vector<int>& failed_pins) {
    int top_pin = top_pins[column] ; 
    int bottom_pin = bottom_pins[column] ; 

    failed_pins = {0, 0} ; 
    candidates.clear() ; 

    if(top_pin && top_pin==bottom_pin && is_end_pin(column+1, top_pin) ){
        candidates.push_back({0, channel_width+1, top_pin}) ; 
        return ;
    }

    for(const NetState& direction : {Falling, Rising}){
        int position = (direction==Falling) ? 0 : 1 ; 
        int pin = (direction==Falling) ? top_pin : bottom_pin ;
        if(!pin) continue ;

        int pin_index   = (direction==Falling) ? 0                  : channel_width+1 ;
        int start_index = (direction==Falling) ? 1                  : channel_width ;
        int end_index   = (direction==Falling) ? channel_width+1    : 0 ;
        int step        = (direction==Falling) ? 1                  : -1 ;
        int first_searched_track = -1 ;

        for(int i=start_index; i!=end_index; i+=step){
            Jog new_jog = (pin_index<i) ? Jog{pin_index, i, pin, Falling} : Jog{i, pin_index, pin, Rising}; 

            if(grids[column][i].net==0 || grids[column][i].net==pin){
                if(is_valid_jog(column, new_jog)){
                    first_searched_track = i ; 
                    break;
                }
            }
        }

        if(first_searched_track!=-1){
            if(direction==Falling) candidates.push_back({0, first_searched_track, pin}) ;
            else candidates.push_back({first_searched_track, channel_width+1, pin}) ;
        }else{
            failed_pins[position] = pin ;
        }
    }
    
    sort(candidates.begin(), candidates.end(), 
        [](const Jog& jog1, const Jog& jog2){
            return jog1.left() < jog2.left() ; 
        }
    ) ;
}


void GreedyRouter::select_pin_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results, vector<int>& failed_pins) {
    if(failed_pins.size()!=2) throw logic_error("Size of failed_pins is: " + to_string(failed_pins.size()) + ".") ;
    if(candidates.size()>=3) throw logic_error("Generate more than 2 candidates in pin connections\n") ; 

    int top_pin = top_pins[column] ; 
    int bottom_pin = bottom_pins[column] ; 
    
    results.clear() ; 
    if(candidates.size()==2){ // 當上下交錯時, 保留較長的
        if(candidates[0].net()==candidates[1].net() && candidates[0].is_touched(candidates[1])){
            results.push_back(candidates[0]) ; 
            results.push_back(candidates[1]) ; 
        }else if(!candidates[0].is_combinable(candidates[1])){
            if(candidates[0].length()<candidates[1].length()){
                results.push_back(candidates[0]) ; 
                failed_pins[1] = candidates[1].net() ; 
            }else{
                results.push_back(candidates[1]) ; 
                failed_pins[0] = candidates[0].net() ; 
            }
        }else{
            results.push_back(candidates[0]) ; 
            results.push_back(candidates[1]) ; 
        }
    }else if(candidates.size()==1){
        results.push_back(candidates[0]) ; 
    }
}


void GreedyRouter::generate_collapsing_jogs(int column, vector<Jog>& candidates){
    static vector<unsigned long long> positions(num_of_nets+1, 0) ; 
    static unsigned long long label = 1 ;

    candidates.clear() ; 
    for(int i=1; i<=channel_width; ++i){
        if(grids[column][i].net && grids[column][i].state!=Pin){ // Include temp/stable/pin
            int net = grids[column][i].net ; 
            if(positions[net]<label) positions[net] = label+i ; 
            else{
                unsigned long long prev = positions[net]-label ;
                int current = i ; 
                Jog new_jog = {int(prev), current, net, Undetermined} ;
                if(is_valid_jog(column, new_jog)) candidates.push_back(new_jog) ;
                positions[net] = label+i ;
            }
        }
    }
    
    label += channel_width+6 ;
     
    sort(candidates.begin(), candidates.end(), 
        [](const Jog& jog1, const Jog& jog2){
            return jog1.left() < jog2.left() ; 
        }
    ) ;
}

bool larger_track(int lhs_tracks, int lhs_jog_length, int rhs_tracks, int rhs_jog_length){
    return lhs_tracks>rhs_tracks || (lhs_tracks==rhs_tracks && lhs_jog_length>rhs_jog_length) ;
}
void GreedyRouter::permutation_selection(int column, const vector<Jog>& candidates, 
                int current, 
                int current_reducing_tracks, int& max_reducing_tracks,
                int current_jog_length, int& max_jog_length,
                vector<int>& net_counts, vector<Jog>& current_result, vector<Jog>& best_result){
    check_time();
    if(current>=candidates.size()){
        if(larger_track(current_reducing_tracks, current_jog_length, max_reducing_tracks, max_jog_length)){
            max_reducing_tracks = current_reducing_tracks ; 
            max_jog_length = current_jog_length ; 
            best_result = current_result ; 
        }
        return ; 
    }

    permutation_selection(column, candidates, current+1, current_reducing_tracks, max_reducing_tracks, 
                            current_jog_length, max_jog_length,
                            net_counts, current_result, best_result) ; 

    if(!current_result.size() || current_result.back().is_combinable(candidates[current])){
        int net = candidates[current].net() ; 

        ++current_reducing_tracks ; 
        if(net_counts[net]==1 && is_end_pin(column+1, net)) ++current_reducing_tracks ; 
        --net_counts[net] ; 
        
        current_result.push_back(candidates[current]) ; 
        current_jog_length += candidates[current].length() ;

        permutation_selection(column, candidates, current+1, current_reducing_tracks, max_reducing_tracks, 
                        current_jog_length, max_jog_length,
                        net_counts, current_result, best_result) ; 

        current_jog_length -= candidates[current].length() ;
        current_result.pop_back() ; 

        ++net_counts[net] ; 
        if(net_counts[net]==1 && is_end_pin(column+1, net)) --current_reducing_tracks ;
        --current_reducing_tracks ; 
    }
    
}
void GreedyRouter::select_collapsing_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results){
    results.clear() ; 

    // is_end_pin(column+1, net)
    vector<int> net_counts(num_of_nets+1, 0) ; for(auto& jog : candidates) ++net_counts[jog.net()] ; 
    vector<Jog> temp ;
    int max_reducing_tracks = 0 ;
    int max_jog_length = 0 ;
    permutation_selection(column, candidates, 0, 0, max_reducing_tracks, 0, max_jog_length, net_counts, temp, results) ; 
}


void GreedyRouter::generate_reducing_jogs(int column, vector<Jog>& candidates){
    candidates.clear() ; 
    for(int i=1; i<=num_of_nets; ++i){
        int net = i ; 
        if(groupJogs[column][net].size()<2) continue ;

        for(int i=0; i<groupJogs[column][net].size(); ++i){
            Jog& jog = groupJogs[column][net][i] ;
            int left = jog.left() ; 
            int right = jog.right() ; 
            
            if(jog.length()==1 && is_pin_jog(jog)) throw logic_error("Generate Length 1 Pin Jog.") ; 

            vector<Jog> temp ;
            for(auto direction : {Rising, Falling}){
                if(i==0 && direction==Rising) continue;
                else if(i==groupJogs[column][net].size()-1 && direction==Falling) continue;

                int jog_boundary    = (direction==Rising)   ? left      : right ;
                int start           = (direction==Rising)   ? left-1    : right+1 ;
                int target          = (direction==Rising)   ? 0         : channel_width+1 ;
                int step            = (direction==Rising)   ? -1        : 1 ; 
                int last_valid_track = -1 ; 

                if(left<=0 && direction==Rising) continue;
                else if(right>=channel_width+1 && direction==Falling) continue ;

                for(int i=start; i!=target; i+=step){
                    Jog testing_jog = (jog_boundary<i) ? Jog{jog_boundary, i, net} : Jog{i, jog_boundary, net} ;
                    if(!is_valid_jog(column, testing_jog)) break ;
                    else if(testing_jog.length()<parameters.minimum_jog_length) continue ;
                    else if(grids[column][i].net==0 || grids[column][i].net==net) last_valid_track = i ; 
                }

                if(last_valid_track==-1) continue; 
                else if(last_valid_track==0 || last_valid_track==channel_width+1) throw logic_error("Generate reducing jog on pin position.") ;
                Jog new_jog = (jog_boundary<last_valid_track) ? Jog{jog_boundary, last_valid_track, net, direction} : Jog{last_valid_track, jog_boundary, net, direction} ;               
                temp.push_back(new_jog) ;   
            }
            
            if(temp.size()==1){
                 candidates.push_back(temp[0]) ;
            }else if(temp.size()==2) {
                if(preferences[column][net]==Rising) candidates.push_back(temp[0]) ; 
                else candidates.push_back(temp[1]) ; 
            }
            candidates = candidates ;
           
            // int left_empty_track = search_compitable_channel_from_right_far(net, column, left) ;
            // int right_empty_track = search_compitable_channel_from_left_far(net, column, right) ; 
            
            // bool c1 = (i>=1 && left_empty_track!=-1 && grids[column][left_empty_track].state!=Pin && abs(left_empty_track-left)>=parameters.minimum_jog_length) ;
            // bool c2 = (i+1<groupJogs[column][net].size() && right_empty_track!=-1 && grids[column][right_empty_track].state!=Pin && abs(right_empty_track-right)>=parameters.minimum_jog_length) ;
            // if(c1 && c2){
            //     Jog new_jog1 = {left_empty_track, left, net, Rising} ;
            //     Jog new_jog2 = {right, right_empty_track, net, Falling} ;

            //     bool cc1 = is_valid_jog(column, new_jog1) ;
            //     bool cc2 = is_valid_jog(column, new_jog2) ;
                
            //     if(cc1 && cc2){
            //         if(preferences[column][net]==Rising) candidates.push_back(new_jog1) ; 
            //         else candidates.push_back(new_jog2) ; 
            //     }else if(cc1){
            //         candidates.push_back(new_jog1) ; 
            //     }else if(cc2){
            //         candidates.push_back(new_jog2) ; 
            //     }

            // }else if(c1){
            //     Jog new_jog = {left_empty_track, left, net, Rising} ;
            //     if(is_valid_jog(column, new_jog)) candidates.push_back(new_jog) ; 
            // }else if(c2){
            //     Jog new_jog = {right, right_empty_track, net, Falling} ;
            //     if(is_valid_jog(column, new_jog)) candidates.push_back(new_jog) ; 
            // }
            // if(c1){
            //         Jog new_jog = {left_empty_track, left, net, Rising} ;
            //         if(is_valid_jog(column, new_jog)) candidates.push_back(new_jog) ; 
            // }

            // if(c2){
            //     Jog new_jog = {right, right_empty_track, net, Falling} ;
            //     if(is_valid_jog(column, new_jog)) candidates.push_back(new_jog) ; 
            // }
        }
    }   
    
    sort(candidates.begin(), candidates.end(), 
        [](const Jog& jog1, const Jog& jog2){
            return jog1.left() < jog2.left() ; 
        }
    ) ;
 
}

void GreedyRouter::generate_preference_jogs(int column, vector<Jog>& candidates) {
    candidates.clear() ; 

    vector<Jog> _candidates ; 
    for(int i=1; i<=num_of_nets; ++i){
        int net = i ; 
        if(groupJogs[column][net].size()!=1) continue ;
        
        for(int i=0; i<groupJogs[column][net].size(); ++i){
            Jog& jog = groupJogs[column][net][i] ;
            NetState preference = preferences[column][net] ;

            int left = jog.left() ; 
            int right = jog.right() ; 
            int min_dist = numeric_limits<int>::max(), dist, pivot ; 
            
            int best_valid_track = -1 ; 
            
            if(jog.length()==1 && (jog.left()==0 || jog.left()==channel_width+1)) continue;
            if(preference==Steady || preference==Fixed) continue;
            else if(preference==Undetermined) throw logic_error("Undetermined preference.") ;
            int jog_boundary    = (preference==Rising) ? left   : right ; 
            int start_index     = (preference==Rising) ? left-1 : right+1 ; 
            int end_index       = (preference==Rising) ? 0      : channel_width+1 ; 
            int step            = (preference==Rising) ? -1     : 1 ;

            if(preference==Rising && left<=0) continue ;
            else if(preference==Falling && right>=channel_width+1) continue ; 

            for(int i=start_index; i!=end_index; i+=step){
                Jog testing_jog = (i<jog_boundary) ? Jog{i, jog_boundary, net} : Jog{jog_boundary, i, net} ;

                if(!is_valid_jog(column, testing_jog)) break;
                else if(testing_jog.length()<parameters.minimum_jog_length2) continue ;
                else if(grids[column][i].net==0 || grids[column][i].net==net) best_valid_track = i ; 
            }
          
            if(best_valid_track==-1) continue;
            Jog new_jog = (jog_boundary<best_valid_track) ? Jog{jog_boundary, best_valid_track, net, preference} : Jog{best_valid_track, jog_boundary, net, preference} ;               
            candidates.push_back(new_jog) ;
        }
    }   
    sort(candidates.begin(), candidates.end(), 
        [](const Jog& jog1, const Jog& jog2){
            return jog1.left() < jog2.left() ; 
        }
    ) ;


    // for(int i=1; i<=num_of_nets; ++i){
    //     int net = i ; 
    //     if(groupJogs[column][net].size()!=1) continue ;
    //     if(preferences[column][net]==Steady) continue ;

    //     for(auto& positions : groupJogs[column][net]){
    //         if(preferences[column][net]==Rising){
    //             int left = positions.left() ; 
    //             int left_empty_track = search_compitable_channel_from_right_far(net, column, left) ;
                    
    //             if(left_empty_track!=-1 && grids[column][left_empty_track].state!=Pin &&
    //                 abs(left_empty_track-left)>=parameters.minimum_jog_length2){
    //                 Jog new_jog = {left_empty_track, left, net, Rising} ;
    //                 if(is_valid_jog(column, new_jog)) candidates.push_back(new_jog) ; 
    //             }
    //         }else if(preferences[column][net]==Falling){
    //             int right = positions.right() ; 
    //             int right_empty_track = search_compitable_channel_from_left_far(net, column, right) ;

    //             if(right_empty_track!=-1 && grids[column][right_empty_track].state!=Pin &&
    //                 abs(right_empty_track-right)>=parameters.minimum_jog_length2){
    //                 Jog new_jog = {right, right_empty_track, net, Falling}   ;
    //                 if(is_valid_jog(column, new_jog)) candidates.push_back(new_jog) ; 
    //             }
    //         }
    //     }
    // }   
    
    // sort(candidates.begin(), candidates.end(), 
    //     [](const Jog& jog1, const Jog& jog2){
    //         return jog1.left() < jog2.left() ; 
    //     }
    // ) ;
}


void GreedyRouter::select_preference_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results) {
    results.clear() ; 

    for(int i=0; i<candidates.size(); ++i){
        // if(candidates[i].length()<=parameters.minimum_jog_length) throw logic_error("minimum_jog_length violation.") ;
        if(!results.size()){
            results.push_back(candidates[i]) ;
        }else{
            int net = candidates[i].net() ; 
            // if(coupling_records[net].ratio()>coupling_records[results.back().net()].ratio()){
            if(results.back().length()<candidates[i].length()){
                results.pop_back() ; 
                results.push_back(candidates[i]) ;
            }
        }
    }
}

void GreedyRouter::select_reducing_jogs(int column, const vector<Jog>& candidates, vector<Jog>& results) {
    select_preference_jogs(column, candidates, results) ; 
}


void GreedyRouter::extend_track_for_failed_pins(const vector<int>& failed_pins, int column, vector<Jog>& results) {
    results.clear() ; 
    if(failed_pins[0]){
        // cout << "TOP PIN\n" ; 
        // cout << channel << "\n--------------------\n" ;
        int target = channel_width/2 ; 
        int insertion_track = 0 ; 
        int min_dist = numeric_limits<int>::max() ; 
        int net = failed_pins[0] ; 
        for(int i=1; i<=channel_width; ++i){
            int dist = abs(i-target) ; 
            
            if(dist<min_dist){
                min_dist = dist ; 
                insertion_track = i ;
            }
            if(!is_valid_jog(column, {0, i, net})) break ;
        }
        extend_channel(insertion_track) ; 
        results.push_back({0, insertion_track, net, Falling}) ;
        grids[column][insertion_track] = {net, Stable} ;
        // cout << "Insert: " << insertion_track << "\n" ;
        // cout << channel << "\n########################\n" ;
    }
    
    if(failed_pins[1]){
        int net = failed_pins[1] ; 
        bool condtion = (results.size() && results.front().net()==failed_pins[1]) && 
                        (results.front().is_combinable({results.front().right(), channel_width+1, net, Undetermined})) &&
                        is_valid_jog(column, {results.front().right(), channel_width+1, net, Undetermined}) ;
        if(condtion){
            results.front().set_jog(0, channel_width+1, net, Undetermined) ;
        }else{
            
            // cout << "BOYYOM PIN\n" ; 
            // cout << channel << "\n--------------------\n" ;
            int target = channel_width/2 ; 
            int insertion_track = channel_width+1 ; 
            int min_dist = numeric_limits<int>::max() ; 
            
            for(int i=channel_width; i>=0; --i){
                int dist = abs(i-target) ; 
                if(results.size() && !results.front().is_combinable({i, channel_width+1, net, Undetermined})) break;
                if(!is_valid_jog(column, {i, channel_width+1, net})) break ;
                if(dist<min_dist){
                    min_dist = dist ; 
                    insertion_track = i ;
                }
            }
            extend_channel(insertion_track) ; 
            results.push_back({insertion_track, channel_width+1, net, Rising}) ;
            grids[column][insertion_track] = {net, Stable} ;
        }

        
        // cout << "Insert: " << insertion_track << "\n" ; 
        // cout << channel << "\n########################\n" ;
    }

}

// void GreedyRouter::DP_extension2(int column, vector<pair<Jog, int>>& selections){
//     int m = selections.size() ; 

//     // vector<vector<double>> table(m) ; 
//     // for(int i=0; i<m; ++i) table[i] = vector<double>(selections[i].first.length()+1, numeric_limits<double>::max()) ;

//     // for(int i=0; i<m; ++i){
//     //     for(int j=0; j<table[i].size(); ++j){
//     //         if(i==0 || )
//     //     }
//     // }



//     for(auto& selection : selections){
//         Jog group_channel = selection.first ; 
//         int net = selection.first.net() ; 
//         int extension_channel = 0 ;
//         int target = 0 ;
//         int min_dist = numeric_limits<int>::max() ;

//         NetState preference = (selection.first.preference()==Undetermined) ? preferences[column][net] : selection.first.preference() ;
        
//         if(preference==Falling) target = channel_width+1 ; 
//         else if(preference==Rising) target = 0 ; 
//         else if(preference==Steady) target = channel_width/2 ; 
    
//         for(int i=group_channel.left(); i<=group_channel.right(); ++i){
//             int dist = abs(i-target) ;

//             if(i!=0 && i!=channel_width+1 && (!grids[column][i].net || grids[column][i].net==net)){
//                 bool up_coupling = false ;
//                 bool bottom_coupling = false ;
//                 bool up_coupling2 = false ; 
//                 bool bottom_coupling2 = false ; 
                
//                 if(i>=1 && grids[column][i-1].net==grids[column+1][i-1].net){
//                     if(constraints[net].find(grids[column][i-1].net)!=constraints[net].end()){

//                         double est_length = coupling_records[net].current_length+parameters.estimated_coupling_length ; //!!!!!!!!!!!!!!!!
//                         // up_coupling = true ;
//                         if(est_length/coupling_records[net].total_length>=0.2) up_coupling = true ;
//                         else up_coupling2 = true ; 
//                     }
//                 }

//                 if(i+1<=channel_width && grids[column][i+1].net==grids[column+1][i+1].net){
//                     if(constraints[net].find(grids[column][i+1].net)!=constraints[net].end()){
//                         double est_length = coupling_records[net].current_length+parameters.estimated_coupling_length ;
//                         // bottom_coupling = true ;
//                         if(est_length/coupling_records[net].total_length>=0.2) up_coupling = true ;
//                         else up_coupling2 = true ; 
//                     }
//                 }

//                 if(up_coupling) dist += 1000 ; 
//                 if(bottom_coupling) dist += 1000 ; 
//                 if(dist<min_dist){
//                     min_dist = dist ; 
//                     extension_channel = i ;
//                 }
//             }
//         }

//         if(extension_channel!=0 && extension_channel!=channel_width+1){
//             // int i = extension_channel ;
//             // bool added = false ; 
//             // if(i>=1 && grids[column][i-1].net==grids[column+1][i-1].net){
//             //     if(constraints[net].find(grids[column][i-1].net)!=constraints[net].end()){
//             //         coupling_records[net].first += parameters.estimated_coupling_length ; 
//             //         added = true ; 
//             //     }
//             // }

//             // if(i+1<=channel_width && grids[column][i+1].net==grids[column+1][i+1].net){
//             //     if(constraints[net].find(grids[column][i+1].net)!=constraints[net].end()){
//             //         if(!added) coupling_records[net].first += parameters.estimated_coupling_length ; 
//             //     }
//             // }

//             selection.second = extension_channel ; 
//         }else{
//             throw logic_error("Err\n") ;
//         }
//     }
    
   
    
// }

// void GreedyRouter::DP_extension2(int column, vector<pair<Jog, int>>& selections){
//     int m = selections.size() ; 

//     vector<vector<pair<double, int>>> table(m) ; 
//     for(int i=0; i<m; ++i) table[i] = vector<pair<double, int>>(selections[i].first.length(), {numeric_limits<double>::max(), -1}) ;

//     for(int i=0; i<m; ++i){
//         int start = selections[i].first.left() ; 
//         int net = selections[i].first.net() ; 
//         for(int j=0; j<table[i].size(); ++j){
//             double up_coupling = 0 ;
//             double bottom_coupling = 0 ;
//             int v = start+j ; 
//             if(v>=1 && grids[column][v-1].net==grids[column+1][v-1].net){
//                 if(constraints[net].find(grids[column][i-1].net)!=constraints[net].end()){
//                     ++up_coupling ;
//                 }
//             }

//             if(v+1<=channel_width && grids[column][v+1].net==grids[column+1][v+1].net){
//                 if(constraints[net].find(grids[column][v+1].net)!=constraints[net].end()){
//                     ++bottom_coupling ;
//                 }
//             }

//             if(i>=1){
//                 const Jog& currentJog = selections[i].first ;
//                 const Jog& prevJog = selections[i-1].first ;
//                 int prev_start = prevJog.left() ; 

//                 for(int k=0; k<table[i-1].size(); ++k){
//                     int pv = prev_start+k ; 
//                     double coupling = 0 ; 
//                     if(pv+1==v && constraints[net].find(prevJog.net())!=constraints[net].end()) coupling = 1 ;

//                     if(table[i-1][k].first+coupling < table[i][j].first){
//                         table[i][j].first = table[i-1][k].first + coupling ;
//                         table[i][j].second = k ;
//                     }
//                     table[i][j].first += up_coupling + bottom_coupling ;
//                 }
//             }else{
//                 table[i][j] = {up_coupling+bottom_coupling, -1} ;
//             }
//         }
//     }

//     pair<double, int> current = *min_element(table.back().begin(), table.back().end()) ;

//     for(int i=table.size()-1; i>=0; --i){
//         int start = selections[i].first.left() ;

//         selections[i].second = 
//     }
// }

void GreedyRouter::select_jog_extension_position(int column){
    bool extension_flag = false ; 
    
    if(column+1>=grids.size()){
        extend_column() ; 
        extension_flag = true ; 
    }else{
        grids[column+1] = vector<Cell>(channel_width+2) ;
        grids[column+1].front().set_cell(top_pins[column+1], Pin) ;
        grids[column+1].back().set_cell(bottom_pins[column+1], Pin) ;
    }

    for(int net=1; net<=num_of_nets; ++net){
        auto& currentGroups = groupJogs[column][net] ;
        if(currentGroups.size()<=1 && is_end_pin(column+1, net)) continue ;
        for(auto& jog : currentGroups){
            if(jog.preference()==Fixed){
                grids[column+1][jog.row()] = {net, Stable} ; 
            }
        }
    }
    
    
    for(auto& jog : jogs[column]){
        int net = jog.net() ; 
        int extension_channel = 0 ;
        int target = 0 ;
        int min_dist = numeric_limits<int>::max() ;

        if(preferences[column][net]==Falling) target = channel_width+1 ; 
        else if(preferences[column][net]==Rising) target = 0 ; 
        else if(preferences[column][net]==Steady) target = channel_width/2 ; 
    
        for(int i=jog.left(); i<=jog.right(); ++i){
            int via_cost = 0 ;
            int dist = via_cost + abs(i-target) ;
            if(i!=0 && i!=channel_width+1 && (!grids[column][i].net || grids[column][i].net==net)){
                bool up_coupling = false ;
                bool bottom_coupling = false ;
                int constraint_violation_count = 0 ;
                pair<bool, bool> coupling = is_coupling(column, i, net) ; 
                up_coupling = coupling.first ;
                bottom_coupling = coupling.second ;
                if(up_coupling){
                    coupling_records[net].current_length += parameters.estimated_coupling_length ;
                    if(coupling_records[net].ratio()>=0.2) ++constraint_violation_count ;
                    coupling_records[net].current_length -= parameters.estimated_coupling_length ;
                }

                if(bottom_coupling){
                    coupling_records[net].current_length += parameters.estimated_coupling_length ;
                    if(coupling_records[net].ratio()>=0.2) ++constraint_violation_count ; 
                    coupling_records[net].current_length -= parameters.estimated_coupling_length ;
                }
                
                dist = dist + 1000.0*constraint_violation_count ; 
                if(dist<min_dist){
                    min_dist = dist ; 
                    extension_channel = i ;
                }
            }
        }

        if(extension_channel!=0 && extension_channel!=channel_width+1){
            jog.set_jog(jog.left(), jog.right(), jog.net(), Fixed, extension_channel)  ;
        }else{
            cerr << extension_channel << " " << min_dist << " " << jog << "\n" ; 
            throw logic_error("Err\n") ;
        }
    }
}


void GreedyRouter::fit_jogs_boundary(int column){
    for(Jog& jog : jogs[column]){
        int l = -1, r = -1; 

        for(int v=jog.left(); v<=jog.right(); ++v){
            if(jog.net()==grids[column][v].net && grids[column][v].state!=Temp){
                if(l==-1) l = v ; 
                r = v ; 
            }else if(jog.net()==grids[column][v].net && grids[column][v].state==Temp){
                grids[column][v].set_cell(0, Unoccupied) ;
            }
        }

        jog.set_jog(l, r, jog.net(), Fixed, jog.row()) ;
    }
}
void GreedyRouter::end_point_extension(int column){
    bool extend_flag = false ; 
    bool end_flag = true ; 
    if(column+1>=num_of_cols){
        extend_column() ; 
        extend_flag = true ; 
    }

    select_jog_extension_position(column) ; 
    update_group(column) ; 

    for(int net=1; net<=num_of_nets; ++net){
        auto& currentGroups = groupJogs[column][net] ;
        if(currentGroups.size()<=1 && is_end_pin(column+1, net)) continue ;
        for(auto& jog : currentGroups){
            if(jog.preference()==Fixed){
                grids[column+1][jog.row()] = grids[column][jog.row()] = {jog.net(), Stable} ; 
                end_flag = false ; 
            }
        }
    }

    fit_jogs_boundary(column) ; 
    update_group(column) ; 
    
    for(int i=1; i<=channel_width; ++i){
        if(!grids[column][i].net) continue ;
        pair<bool, bool> conditions = is_coupling(column+1, i, grids[column][i].net) ;
        Coupling& coupling = coupling_records[grids[column][i].net] ;
        if(conditions.first || conditions.second){
            coupling.current_length += 1 ;
            max_coupling_ratio = max(max_coupling_ratio, coupling.ratio()) ;
        }
    }   

    if(end_flag && extend_flag) reduce_column() ; 
}


void GreedyRouter::initialalize(const RouterParameter& parameters, const vector<int>& top_pins, const vector<int>& bottom_pins, int initial_channel_width, const vector<Constraint>& parsed_constraints) {
    if(top_pins.size()!=bottom_pins.size()) throw logic_error("Different Size of Top/Bottom Pins.\n") ; 
    this->parameters = parameters ; 
    
    this->num_of_cols = top_pins.size() ; 
    this->initial_num_of_cols = top_pins.size() ; 
    this->max_coupling_ratio = 0.0 ; 
    this->num_of_nets = get_number_of_nets(top_pins, bottom_pins) ;

    this->channel_width = initial_channel_width ; 
    this->initial_channel_width = initial_channel_width ; 

    this->top_pins = top_pins ;
    
    this->bottom_pins = bottom_pins ;
    this->current_column = -1 ; 
    grids = vector<vector<Cell>>(num_of_cols, vector<Cell>(initial_channel_width+2, {0, Unoccupied})) ; 
    jogs = vector<vector<Jog>>(num_of_cols) ; 
    coupling_records = vector<Coupling>(num_of_cols, Coupling(0, 0)) ; 

    this->groupJogs = vector<vector<vector<Jog>>>(num_of_cols, vector<vector<Jog>>(num_of_nets+1)); 

    pin_positions = vector<deque<int>>(num_of_nets+1) ;
    preferences = vector<vector<NetState>>(num_of_cols, vector<NetState>(num_of_nets+1, Steady)) ; 
    fill_pin_positions(top_pins, bottom_pins) ; 
    fill_preferences(top_pins, bottom_pins) ; 
    constraints.clear() ;
    for(auto& constraint : parsed_constraints){
        constraints[constraint.net_a].insert(constraint.net_b) ;  
        constraints[constraint.net_b].insert(constraint.net_a) ;  
    }
}

int failed_times = 0 ;
int total_times = 0 ; 
CostStructure GreedyRouter::route( const RouterParameter& parameters, const vector<int>& top_pins, const vector<int>& bottom_pins, 
                                    const vector<Constraint>& parsed_constraints, const string& output, int max_channel_width,
                                    const TimeBudget* budget) {
    time_budget = budget;
    check_time();
    vector<int> new_top_pins, new_bottom_pins ; 
    vector<Constraint> new_parsed_constraints ; 
    new_top_pins = top_pins ; new_bottom_pins = bottom_pins ; new_parsed_constraints = parsed_constraints ; 

    if(parameters.reversed){
        reverse(new_top_pins.begin(), new_top_pins.end()) ; 
        reverse(new_bottom_pins.begin(), new_bottom_pins.end()) ; 
    }

    ACC_EXE_TIME(0,
        initialalize(parameters, new_top_pins, new_bottom_pins, parameters.initial_channel_width, new_parsed_constraints) ;
    )

    // for(int i=0; i<num_of_cols; ++i) show_preferences(i) ;

    vector<Jog> candadates, selected_jogs ; 
    vector<int> failed_pins ;
    

    // ++total_times ; 
    // if(total_times%1000==0) cout << "Coupling Fail Ratio: " << double(failed_times)/total_times << "\n" ;
   
    for(int column=0; column<num_of_cols; ++column){
        check_time();
        // cout << column << " " << this->parameters.minimum_jog_length << "\n" ;
        if(column==parameters.eps){
            this->parameters.minimum_jog_length *= 4 ;
            this->parameters.minimum_jog_length2 *= 4 ;
        }
  

        int regenerate_count = 0 ;
        int current_jog_num = jogs[column].size() ;

        if( max_coupling_ratio>=0.2){
            CostStructure cost{};
            ++ failed_times ; 
            cost.trackNum = numeric_limits<int>::max() ; 
            cost.cost = numeric_limits<double>::max() ; 
            return cost ;  
        }

        ACC_EXE_TIME(1,
            generate_pin_jogs(column, candadates, failed_pins) ; // R1 
            select_pin_jogs(column, candadates, selected_jogs, failed_pins) ; // R1 
            merge_jogs(column, selected_jogs) ;
            update_grid(column, Temp) ;
        )

        // cout << "A\n" ;
        ACC_EXE_TIME(2,
            generate_collapsing_jogs(column, candadates) ; // R2 
            select_collapsing_jogs(column, candadates, selected_jogs) ; // R2
            merge_jogs(column, selected_jogs) ;
            combine_temp_jogs(column) ; 
            update_grid(column, Temp) ;
            update_group(column) ; 

        )
Remain:;
        // // cout << "B\n" ;
        ACC_EXE_TIME(3,
            generate_reducing_jogs(column, candadates) ; // R3
            select_reducing_jogs(column, candadates, selected_jogs) ; // R3
            merge_jogs(column, selected_jogs) ;
            combine_temp_jogs(column) ; 
            update_grid(column, Temp) ;
        )

        ACC_EXE_TIME(4,
            generate_preference_jogs(column, candadates) ; // R4
            select_preference_jogs(column, candadates, selected_jogs) ; // R4
            merge_jogs(column, selected_jogs) ;
            combine_temp_jogs(column) ; 
            update_grid(column, Temp) ;
        )

        ACC_EXE_TIME(5,
            extend_track_for_failed_pins(failed_pins, column, selected_jogs) ; 
            failed_pins[0] = failed_pins[1] = 0 ;
            merge_jogs(column, selected_jogs) ;
            update_grid(column, Temp) ;
            update_group(column) ;
        )

        ACC_EXE_TIME(6,
            end_point_extension(column) ;
            if(current_jog_num != jogs[column].size()){
                ++ regenerate_count ; 
                // goto Remain ; 
            }
        )
    }
    
    check_time();
    CostStructure cost = get_result() ;
    check_time();

    vector<vector<vector<Cell>>> maze ;
    generate_maze(maze) ; 
    return cost ; 
}

CostStructure GreedyRouter::get_result(){
    map<int, vector<Segement>> combined_nets ; generate_segements(combined_nets) ; 
    vector<vector<vector<int>>> net_grids(2, vector<vector<int>>(channel_width+2, vector<int>(num_of_cols, 0))) ; 
    int viaNum = 0 ;
    int wireLength = 0 ;
    int spillOverTracks = num_of_cols-initial_num_of_cols ;
    int trackNum = channel_width ;
    
    for(auto& [net, segements] : combined_nets){
        for(auto& segement : segements){
            int z = (segement.direction==Horizontal) ? 0 : 1 ;
            int x = segement.x ; 
            int y = segement.y ; 
            int& s = (segement.direction==Horizontal) ? x : y ; 
            int  t = segement.ext_xy ;

            wireLength += (t-s) ; 
            if(t<=s) throw logic_error("Invalid segement.") ;
            for(;s!=t+1; ++s){
                if(net_grids[z][y][x]!=0) throw logic_error("Net overlaping.") ;
                net_grids[z][y][x] = net ; 
            }
        }
    }

    for(int y=0; y<=channel_width+1; ++y){
        for(int x=0; x<num_of_cols; ++x){
            if(net_grids[0][y][x] && net_grids[0][y][x]==net_grids[1][y][x]) ++viaNum ; 
        }
    }

    vector<int> coupling_length(num_of_nets+1, 0) ; 
    double maxCouplingLengthRatio = 0 ; 
    double maxCouplingLengthRatio2 = 0 ; 
    for(int y=1; y<=channel_width; ++y){
        for(int x=0; x<num_of_cols-1; ++x){
            int up_net = 0 ;
            int bottom_net = 0 ; 
            int current_net = 0 ;
            int up_coupling = 0 ;
            int bottom_coupling = 0 ;
            
            if(!net_grids[0][y][x]) continue;

            if(y>=2) up_net = (net_grids[0][y-1][x] == net_grids[0][y-1][x+1]) ? net_grids[0][y-1][x] : 0 ; 
            else up_net = 0 ;

            if(y+1<=channel_width) bottom_net = (net_grids[0][y+1][x] == net_grids[0][y+1][x+1]) ? net_grids[0][y+1][x] : 0 ; 
            else bottom_net = 0 ;

            if(net_grids[0][y][x] == net_grids[0][y][x+1]) current_net = net_grids[0][y][x] ;

            if(constraints[current_net].find(up_net) != constraints[current_net].end()) up_coupling = 1 ;
            if(constraints[current_net].find(bottom_net) != constraints[current_net].end()) bottom_coupling = 1 ;
            
            if(up_coupling || bottom_coupling){
                // cout << current_net << " " << up_net << " " << bottom_net << " " << x << " " << y << "\n" ;
                 ++coupling_length[current_net] ; 
            }
        }
    }
    
    for(int i=1; i<=num_of_nets; ++i){
        // maxCouplingLengthRatio = max(maxCouplingLengthRatio, coupling_records[i].ratio()) ; 
        maxCouplingLengthRatio = max(maxCouplingLengthRatio, coupling_length[i]/coupling_records[i].total_length) ; 
    }

    double cost = parameters.alpha*exp(trackNum/parameters.delta) + parameters.beta*(wireLength + parameters.via_cost*viaNum) + parameters.gamma*spillOverTracks ; 
    
    if(fabs(maxCouplingLengthRatio-maxCouplingLengthRatio)>1e-6) throw logic_error("ERR") ;
    // cout << maxCouplingLengthRatio << " " << maxCouplingLengthRatio << "|\n" ;
    if(maxCouplingLengthRatio<0.2) cost = cost ;
    else if(maxCouplingLengthRatio<0.5) cost = cost + 10000 ; 
    else cost = cost + 20000 ; 

    if(parameters.reversed && spillOverTracks) cost += 100000 ; 
    CostStructure result ; 
    result.trackNum = trackNum ; 
    result.viaNum = viaNum ; 
    result.spillOverTracks = spillOverTracks ; 
    result.wireLength = wireLength ; 
    result.cost = cost ;
    result.maxCouplingLengthRatio = maxCouplingLengthRatio ; 

    return result ; 
}

bool GreedyRouter::try_to_route(vector<vector<vector<Cell>>>& maze, int net, Segement& segement, bool recover) {
    int z = (segement.direction==Horizontal) ? 0 : 1 ;
    int sx = segement.x ;
    int tx = (segement.direction==Horizontal) ? segement.ext_xy : segement.x ;
    int sy = segement.y ;
    int ty = (segement.direction==Horizontal) ? segement.y : segement.ext_xy ;
    bool success = false ; 
    queue<Cell> cells ; 

    for(int i=sy; i<=ty; ++i){
        for(int j=sx; j<=tx; ++j){
            if(maze[z][i][j].net!=net){
                success = false ; 
                goto Recover ;
            }
            if(recover) cells.push(maze[z][i][j]) ; 
            maze[z][i][j].set_cell(net, Stable) ; 
        }
    }

    if(recover) goto Recover ;
    return success ; 

Recover:
    for(int i=sy; i<=ty; ++i){
        for(int j=sx; j<=tx; ++j){
            Cell& top = cells.front() ; 
            maze[z][i][j].set_cell(top.net, top.state) ; 
            cells.pop() ; 
        }
    }
    return success ; 
}

void GreedyRouter::rip_up(vector<vector<vector<Cell>>>& maze, Segement& segement) {
    int z = (segement.direction==Horizontal) ? 0 : 1 ;
    int sx = segement.x ;
    int tx = (segement.direction==Horizontal) ? segement.ext_xy : segement.x ;
    int sy = segement.y ;
    int ty = (segement.direction==Horizontal) ? segement.y : segement.ext_xy ;

    for(int i=sy; i<=ty; ++i){
        for(int j=sx; j<=tx; ++j){
            maze[z][i][j].set_cell(0, Unoccupied) ; 
        }
    }

}

bool GreedyRouter::in_boundary(int x, int y){
    return x>=0 && x<num_of_cols && y>=1 && y<=channel_width ; 
} 

void GreedyRouter::post_processing(){
    vector<vector<vector<Cell>>> maze ; generate_maze(maze) ; 
    map<int, vector<Segement>> segemets ; generate_segements(segemets) ; 
    
    for(int i=1; i<=channel_width; ++i){
        for(int j=0; j<num_of_cols; ++j){
            int cx = j, cy = i ;

            for(auto dx : {1, -1}){
                for(auto dy : {1, -1}){
                    int nx = cx + dx ; 
                    int ny = cy + dy ; 
                    int rx = cx - dx ; 
                    int ry = cy - dy ; 

                    if(in_boundary(nx, ny)){
                        int rn1 = 0 ;
                        int rn2 = 0 ;
                        if(in_boundary(rx, cy)) rn1 = maze[0][cy][rx].net ;
                        if(in_boundary(cx, ry)) rn2 = maze[1][ry][cx].net ;

                        int n1 = maze[0][cy][cx].net ;
                        int n2 = maze[0][cy][nx].net ;
                        int n3 = maze[1][ny][cx].net ;

                        if(n1 && n1==n2 && n2==n3 && rn1!=n1 && rn2!=n2){
                            int vy = cy ; 
                            int vx = cx ; 
                            while (in_boundary(cx, vy+dy) && n1==maze[1][vy+dy][cx].net) vy += dy ; 
                            while (in_boundary(vx+dx, cy) && n1==maze[0][cy][vx+dx].net) vx += dx ;

                            Segement old_h_seg = {cx, cy, vx, Horizontal} ;
                            Segement old_v_seg = {cx, cy, vy, Vertical} ; 
                            Segement h_seg = {vx, vy, cx, Horizontal} ;
                            Segement v_seg = {vx, vy, cy, Vertical} ; 
                            
                            if(h_seg.x>h_seg.ext_xy) swap(h_seg.x, h_seg.ext_xy) ; 
                            if(v_seg.y>v_seg.ext_xy) swap(v_seg.y, v_seg.ext_xy) ; 

                            if(old_h_seg.x>old_h_seg.ext_xy) swap(old_h_seg.x, old_h_seg.ext_xy) ; 
                            if(old_v_seg.y>old_v_seg.ext_xy) swap(old_v_seg.y, old_v_seg.ext_xy) ; 
                            
                            bool res1 = try_to_route(maze, n1, h_seg, true) ;                            
                            bool res2 = try_to_route(maze, n1, v_seg, true) ;                            
                            if(res1 && res2){
                                rip_up(maze, old_h_seg) ;
                                rip_up(maze, old_v_seg) ;
                                try_to_route(maze, n1, h_seg, false) ;                            
                                try_to_route(maze, n1, v_seg, false) ;   
                            }
                        }
                    }
                }
            }
        }
    }


}


void GreedyRouter::generate_maze(vector<vector<vector<Cell>>>& maze) {
    
    maze = vector<vector<vector<Cell>>>(2, vector<vector<Cell>>(channel_width+2, vector<Cell>(num_of_cols, Cell(0, Unoccupied)))) ; 

    for(int i=0; i<num_of_cols; ++i){
        for(int j=0; j<=channel_width+1; ++j){
            maze[0][j][i] = grids[i][j] ; 
        }

        for(auto& jog : jogs[i]){
            for(int k=jog.left(); k<=jog.right(); ++k){
                OccupyState state = (k==0 || k==channel_width+1) ? Pin : Stable ;  
                maze[1][k][i].set_cell(jog.net(), state) ; 
            }
        }
    }

  
}


void GreedyRouter::generate_segements(map<int, vector<Segement>>& combined_nets){
    combined_nets.clear() ; 
    // map<int, vector<Segement>> combined_nets ; 

    for(int i=1; i<=channel_width; ++i){
        int prev_net = 0 ;
        int prev_column = 0 ;
        for(int column=0; column<=num_of_cols; ++column){
            if(column==num_of_cols || prev_net!=grids[column][i].net){
                if(prev_net){
                    Segement new_segement = {prev_column, i, column-1, Horizontal} ;
                    if(new_segement.ext_xy-new_segement.x){
                        combined_nets[prev_net].push_back(new_segement) ; 
                    }
                }
                if(column<num_of_cols){
                    prev_column = column ;
                    prev_net = grids[column][i].net ; 
                }
            }
        }
    }

    for(int column=0; column<num_of_cols; ++column){
        for(int net=1; net<=num_of_nets; ++net){
            for(auto& jog : groupJogs[column][net]){
                Segement new_segement = {column, jog.left(), jog.right(), Vertical} ;
                if(new_segement.ext_xy-new_segement.y){
                    combined_nets[jog.net()].push_back(new_segement) ; 
                }else{
                    // throw logic_error("Redundant segement.") ;
                }
            }
        }
    }
}

void GreedyRouter::generate_output(const string& output){
    map<int, vector<Segement>> combined_nets ;
    generate_segements(combined_nets) ; 
    norminize_output_segements(combined_nets) ; 

    ofstream fp(output) ; 
    if (!fp) throw runtime_error("Cannot open output file: " + output);
    for(auto& [net, segements] : combined_nets){
        fp << ".begin " << net << "\n" ;
        for(int i=0; i<segements.size(); ++i){
            auto& segement = segements[i] ; 
            string direction_str = (segement.direction==Horizontal) ? ".H" : ".V" ; 
            fp << direction_str << " " << segement.x << " " << segement.y << " " << segement.ext_xy << "\n";
        }
        fp << ".end\n" ;
    }
    fp.close() ; 
    if (!fp) throw runtime_error("Cannot write output file: " + output);
}

void GreedyRouter::norminize_output_segements(map<int, vector<Segement>>& combined_nets) {
    for(auto& [net, segements] : combined_nets){
        for(auto& segement : segements){
            segement.y = channel_width + 1 - segement.y  ; 
            if(segement.direction==Vertical){
                segement.ext_xy = channel_width + 1 - segement.ext_xy ; 
                if(segement.y>segement.ext_xy) swap(segement.y, segement.ext_xy) ;

                if(parameters.reversed){
                    segement.x = num_of_cols-1-segement.x ; 
                }
            }else{
                if(parameters.reversed){
                    int lx = segement.x ; 
                    int rx = segement.ext_xy ; 
                    segement.x = num_of_cols-1-rx ; 
                    segement.ext_xy = num_of_cols-1-lx ; 
                }
            }
        }
    }
}
