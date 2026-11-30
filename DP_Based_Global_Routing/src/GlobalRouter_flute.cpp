#include "GlobalRouter.hpp"
#include "flute.h"

#define ACCURACY 3  // Default accuracy

using namespace GRouter ;
using namespace std ;
using namespace Flute ;

void GlobalRouter::net_decomposition_flute(){
    static int x[1000], y[1000] ;
    readLUT();
    twoPinNets.clear() ; 

    for(int i=0; i<data->nets.size(); ++i){
        map<pair<int, int>, tuple<int, int, int>> dim_mapping ;

        ISPDParser::Net& net = *data->nets[i] ; 
        int N = net.pin2D.size() ;
        if(N>1000) throw runtime_error("Detect pin with degree > 1000.") ;

         for(int j=0; j<N; ++j){
            tuple<int, int, int> pin_3d = {net.pin3D[j].x, net.pin3D[j].y, net.pin3D[j].z} ;
            pair<int, int> pin_2d = {net.pin3D[j].x, net.pin3D[j].y} ;
            if(dim_mapping.count(pin_2d)) throw runtime_error("Same pin position on same net.") ;
            dim_mapping[pin_2d] = pin_3d ; 
            x[j] = pin_2d.first ; y[j] = pin_2d.second ;
        }

        Tree steinerTree = flute(N, x, y, ACCURACY) ;
        for(int j = 0; j < 2*steinerTree.deg - 2; j++) {
            int n1 = j ;
            int n2 = steinerTree.branch[j].n; // 另一端點的索引
            // 取得實體座標
            Point_2d pin1(steinerTree.branch[n1].x, steinerTree.branch[n1].y) ;
            Point_2d pin2(steinerTree.branch[n2].x, steinerTree.branch[n2].y) ;
            if(pin1.neq_2d(pin2)){
                TwoPinNet twoPinNet ;
                twoPinNet.p_id = net.id ;
                twoPinNet.c_id = twoPinNets[net.id].size() ;
                twoPinNet.minimumWidth = net.minimumWidth ;
                
                
                twoPinNet.ispd_from = dim_mapping[{pin1.x(), pin1.y()}] ; 
                twoPinNet.ispd_to = dim_mapping[{pin2.x(), pin2.y()}] ; 

                twoPinNet.expand_times = 0 ;
                twoPinNet.from = pin1 ;
                twoPinNet.to = pin2 ;
                twoPinNet.reroute = false ; 
                twoPinNet.overflow = false ; 

                twoPinNet.score = Box(pin1, pin2).area() ; // 一開始先以area當作排序分數
                twoPinNets[net.id].push_back(twoPinNet) ;

                boundingBoxes[twoPinNet.p_id][twoPinNet.c_id] = 
                    Box({min(pin1.x(), pin2.x()), min(pin1.y(), pin2.y())}, {max(pin1.x(), pin2.x()), max(pin1.y(), pin2.y())}) ;
            }            
        }
    }
}