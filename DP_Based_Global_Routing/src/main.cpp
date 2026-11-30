#include <iostream>

#include "Process.hpp"
using namespace std ; 

int main(int argc, char *argv[]) {
    if(argc!=3){
        cerr << "Usage: ./router <inputFile> <outputFile>" ;
        return -1 ; 
    }
    RoutingProcess::process(argv[1], argv[2]) ;
  
    return 0;
}
// make test_adaptec1 show_adaptec1 verify_adaptec1
