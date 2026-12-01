#pragma once 

#include <iostream>

class Configuration{
public:
    std::string encodeType = "Binary" ; // Binary, XOR
    std::string connectivityType = "ZeroTwo" ; // ZeroTwo
    std::string interpolateStrategy = "EveryKPin" ; // PinOnly, Middle, EveryKPin
    int interpolateDistance = 1 ;
    int everyKPinInterval = 100;
    int bendCost = 0 ;
    int bboxPenalty = 3 ;
    int bboxExpandRadiusX = 0 ;
    int bboxExpandRadiusY = 0 ;
    int routingTrackStrideX = 1 ;
    int routingTrackStrideY = 1 ;
    int algorithmType = 4 ; // 1 Liner, 4 WBO
    int totalRuntimeLimitSeconds = 580 ;
    bool viaCountConstraint = false ;
    bool detourConstraint = false ;

    bool solveOnly = false ; 
    bool pathChecking = true ;
    friend std::ostream& operator<<(std::ostream& os, const Configuration& config){
        os << "Encode Type: " << config.encodeType << "\n" ;
        os << "Interpolation Strategy: " << config.interpolateStrategy << "\n" ;
        os << "Interpolation Distance: " << config.interpolateDistance << "\n" ;
        // os << "Every K Pin Interval: " << config.everyKPinInterval << "\n" ;
        // os << "Bend Cost: " << config.bendCost << "\n" ;
        // os << "BBox Penalty: " << config.bboxPenalty << "\n" ;
        os << "BBox Expand Radius X: " << config.bboxExpandRadiusX << "\n" ;
        os << "BBox Expand Radius Y: " << config.bboxExpandRadiusY << "\n" ;
        os << "Routing Track Stride X: " << config.routingTrackStrideX << "\n" ;
        os << "Routing Track Stride Y: " << config.routingTrackStrideY << "\n" ;
        os << "Total Runtime Limit: " << config.totalRuntimeLimitSeconds << " seconds\n" ;
        os << "Solve Only: " << std::boolalpha << config.solveOnly << "\n" ;
        os << "Path Checking: " << std::boolalpha << config.pathChecking << "\n" ;
        return os ; 
    }
};
// 67000 71000 73000 75000 77000 80000 82000 84000 86000 89000 91000 93000 95000 97000 100000 104000 107000 110000 114000 117000 120000 123000 126000 129000 133000 
// 450000 451000 455000 458000 461000 477000 479000 481000 483000 486000 488000 490000 492000 494000 499000 501000 505000 
