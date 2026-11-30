#include "Parser.hpp"

ostream& operator<<(ostream& os, const InputData& data){
    os << data.alpha << " " << data.beta << " " << data.gamma << " " << data.delta << endl ;

    for(auto& n : data.top_pin_order) os << n << " " ;
    os << endl ; 
    for(auto& n : data.bottom_pin_order) os << n << " " ;
    os << endl ; 

    os << data.constraint_num << endl ;
    for(auto& c : data.constraints){
        os << c.net_a << " " << c.net_b << endl ;
    }
    return os ; 
}


int Parser::parse(const string& filename, InputData& data)  {
    std::ifstream file(filename);
    std::string line;
    int pin;

    state = PState_CostParameters ; 

    if (!file.is_open()) {
        cerr << "Can't onepn file: " << filename << endl;
        return -1 ; 
    }

    
    for(int i=1;;++i){
        if(!getline(file, line)) break ; 
        line = trim(line) ;
        if(!line.size()) continue ;

        stringstream lineSS(line) ;
        if(state==PState_CostParameters){
            if(!(lineSS >> data.alpha >> data.beta >> data.gamma >> data.delta)){
                cerr << "[Parser] #" << i << " CostParameters error." << endl;
                return -2 ; 
            }
            state = PState_TopPinOrder ; 
            
        }else if(state==PState_TopPinOrder){
            while (lineSS >> pin) {
                data.top_pin_order.push_back(pin);
            }
            state = PState_BottomPinOrder ; 
        }else if(state==PState_BottomPinOrder){
            while (lineSS >> pin) {
                data.bottom_pin_order.push_back(pin);
            }
            state = PState_ConstraintNum ; 

        }else if(state==PState_ConstraintNum){
            if(!(lineSS >> data.constraint_num)){
                cerr << "[Parser] #" << i << " ConstraintNum error." << endl;
                return -4 ; 
            }
            state = PState_Constraint ; 

        }else if(state==PState_Constraint){
            for (int i = 0; i < data.constraint_num; ++i) {
                Constraint constraint;
                if(lineSS >> constraint.net_a >> constraint.net_b) data.constraints.push_back(constraint);
            }
        }
    }

    return 0 ;
}