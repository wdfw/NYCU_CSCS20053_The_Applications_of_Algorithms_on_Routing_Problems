#pragma once 

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <sstream>
#include <limits>

#include "Utils.hpp"

using namespace std ; 

struct Constraint {
    int net_a;
    int net_b;
};

struct InputData {
    double alpha, beta, gamma, delta;
    int constraint_num;
    vector<int> top_pin_order;
    vector<int> bottom_pin_order;
    vector<Constraint> constraints;
};

class Parser {
public:
    enum State {
        PState_CostParameters,
        PState_TopPinOrder,
        PState_BottomPinOrder,
        PState_ConstraintNum, 
        PState_Constraint
    } state ; 
    int parse(const string& filename, InputData& data) ;
};

ostream& operator<<(ostream& os, const InputData& data) ; 