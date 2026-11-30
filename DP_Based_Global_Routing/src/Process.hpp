#include <iostream>
#include <fstream>

#include "Parameter.hpp"
#include "GlobalRouter.hpp"
#include "Utils.hpp"
#include "LayerAssignment.h"
#include "ispdData.h"


namespace RoutingProcess {
using namespace std ; 
void process(const string& input_file, const string& output_file, const string& heat_map_file=""){
    GRouter::RoutingParameters parameters(input_file) ; 

    ifstream fp(input_file) ; 
    if(!fp.is_open()) throw runtime_error("Failed to open input file " + input_file) ;

    cout << "================ Parsing Stage ================\n" ; 
    ISPDParser::ispdData *ispdData = ISPDParser::parse(fp) ; ispdData->erase_unrouting_nets() ;
    fp.close();
    cout << "---------------- Parsing Result ----------------\n" ; 
    cout << "Number of Input Nets: " << ispdData->nets.size() << "\n" ;
    cout << "# of X Grids: " << ispdData->numXGrid << " | # of Y Grids:" << ispdData->numYGrid << "\n" ; 
    cout << "Total Routable Layers: " << ispdData->numLayer << "\n" ; 
    // for(auto& net : ispdData->nets) for(auto& pin : net->pin2D) cout << pin.x << " " << pin.y << "\n" ; 

    cout << "================ Global Routing ================\n" ;
    GRouter::GlobalRouter router ; 
    router.parameters = parameters ; 
    router.route(ispdData) ;

    if(heat_map_file.size()){
        cout << "================ Dump Heatmap ================\n" ;
        router.dump_graph(router.graph_2D, heat_map_file) ;
    }

    cout << "================ Layer Assignment ================\n" ;
    LayerAssignment::assign_layers(ispdData, output_file) ;

   

    cout << "================ Process Complete ================\n" ;
}
}