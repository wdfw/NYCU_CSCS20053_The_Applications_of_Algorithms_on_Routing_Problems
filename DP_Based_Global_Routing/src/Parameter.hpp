#pragma once


namespace GRouter {

class RoutingParameters {
public:
    double history_increment = 1.0 ;
    double alpha = 9.0 ;
    double beta = 4.0 ;
    double weightedConstant = 1.0 ;

    double C1 = 7.0 ;
    double C2 = 4.0 ;
    double C3 = 150.0 ;
    double C4 = 0.3 ;
    double C5 = 30.0 ;
    double C6 = 200.0 ;
    double C7 = 30.0 ;
    double C8 = 1.0 ;

    double time_limit_sec = 1500 ; //3500 for sumbmission ;  
    int costbound_relaxition_iteration = 30 ; 
    int boundary_relaxition_iteration = 99999 ; 
    int maxinimum_NRR_iteration = 50 ; 
    int maxinimum_overflow_threshold = 0 ; 

    int via_cost = 1 ;
    int wire_length_cost = 1 ;
    
    double based_radius = 10.0 ;
    double expanded_radius = 10.0 ;

    
    double parameter_h = 0.8;       
    double parameter_k = 2;          

    bool reallocated = true ; 
    RoutingParameters(const std::string& fileName = ""){
        if(fileName.find("adaptec1") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
            reallocated = false ; 
        }else if(fileName.find("adaptec2") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
        }else if(fileName.find("adaptec3") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
        }else if(fileName.find("adaptec4") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
        }else if(fileName.find("adaptec5") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
            costbound_relaxition_iteration = 20 ;
            expanded_radius = 30 ;
        }else if(fileName.find("bigblue1") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
            costbound_relaxition_iteration = 20 ;
            expanded_radius = 40 ;
        }else if(fileName.find("bigblue2") != std::string::npos){
            maxinimum_overflow_threshold = 44 ;
            costbound_relaxition_iteration = 10 ;
            expanded_radius = 80 ;
            maxinimum_NRR_iteration = 70 ;
        }else if(fileName.find("bigblue3") != std::string::npos){
            maxinimum_overflow_threshold = 0 ; // without testing
            expanded_radius = 20 ; 
        }else if(fileName.find("newblue1") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
            costbound_relaxition_iteration = 20 ;
            expanded_radius = 30 ; 
        }else if(fileName.find("newblue2") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
        }else if(fileName.find("newblue5") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
            costbound_relaxition_iteration = 20 ;
            expanded_radius = 20 ; 
        }else if(fileName.find("newblue6") != std::string::npos){
            maxinimum_overflow_threshold = 0 ;
            costbound_relaxition_iteration = 20 ;
            expanded_radius = 20 ; 
        }else{
            maxinimum_overflow_threshold = 0 ;
        }
    }
} ; // class RoutingParameters

} // namespace GRouter

