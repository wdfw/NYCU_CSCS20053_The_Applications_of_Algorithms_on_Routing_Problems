#include "router.hpp"
using namespace std ; 
 
Router::Router() : _startTime(chrono::steady_clock::now()) {}

ostream& operator<<(ostream& os, const Pin& pin) {
    os << "(" << pin.x << " " << pin.y << " " << pin.z << ")" ;
    return os ; 
}

ostream& operator<<(ostream& os, const Net& net) {
    os << net.name << " " << net.id << " | " << net.source << " -> " << net.target ;
    return os ; 
}

bool Net::isPinNode(int x, int y, int z) const {
    return (source.x == x && source.y == y && source.z == z) ||
           (target.x == x && target.y == y && target.z == z) ;
}

bool Variable::operator<(const Variable& other) const {
    if (name != other.name) return name < other.name ;
    return negate < other.negate ;
}

ostream& operator<<(ostream& os, const Variable& var) {
    if (var.negate) os << "-" ; os << var.name ;
    return os ;
}

ostream& operator<<(ostream& os, const Clause& clause) {
    os << clause.cost ;
    for (const Variable& var : clause.summationTerms) os << " " << var ;
    os << " 0" ;
    return os ;
}

ostream& operator<<(ostream& os, const Direction& dir) {
    switch (dir) {
        case LEFT: os << "LEFT"; break ;
        case RIGHT: os << "RIGHT"; break ;
        case DOWN: os << "DOWN"; break ;
        case UP: os << "UP"; break ;
        case BACKWARD: os << "BACKWARD"; break ;
        case FORWARD: os << "FORWARD"; break ;
        default: throw runtime_error("Invalid direction") ;
    }
    return os ;
}

Pin Pin::to(const Direction& dir) const {
    Pin next = *this ;
    switch (dir) {
        case LEFT: --next.x; break ;
        case RIGHT: ++next.x; break ;
        case DOWN: --next.y; break ;
        case UP: ++next.y; break ;
        case BACKWARD: --next.z; break ;
        case FORWARD: ++next.z; break ;
        default: throw runtime_error("Invalid direction") ;
    }
    return next ;
}

Pin Pin::from(const Direction& dir) const {
    Pin previous = *this ;
    switch (dir) {
        case LEFT: ++previous.x; break ;
        case RIGHT: --previous.x; break ;
        case DOWN: ++previous.y; break ;
        case UP: --previous.y; break ;
        case BACKWARD: ++previous.z; break ;
        case FORWARD: --previous.z; break ;
        default: throw runtime_error("Invalid direction") ;
    }
    return previous ;
}

bool Boundary::in(const Pin& pin) const {
    return minCorner.x <= pin.x && pin.x <= maxCorner.x &&
           minCorner.y <= pin.y && pin.y <= maxCorner.y &&
           minCorner.z <= pin.z && pin.z <= maxCorner.z ;
}

vector<Variable> NetVariables::incidentEdges(int x, int y, int z, int numOfCols, int numOfRows, int numOfLayers) const {
    vector<Variable> vars ;
    const int col = x ;
    const int row = y ;
    const int layer = z ;

    if (col + 1 < numOfCols) vars.push_back(varHorizontal[layer][row][col]) ;
    if (col > 0) vars.push_back(varHorizontal[layer][row][col - 1]) ;

    if (row + 1 < numOfRows) vars.push_back(varVertical[layer][row][col]) ;
    if (row > 0) vars.push_back(varVertical[layer][row - 1][col]) ;

    if (layer + 1 < numOfLayers) vars.push_back(varVia[layer][row][col]) ;
    if (layer > 0) vars.push_back(varVia[layer - 1][row][col]) ;

    return vars ;
}

void Router::_createCoordinates() {
    _xCoordinates.clear() ;
    _yCoordinates.clear() ;

    set<int> xPins, yPins ;


    for (const Net& net : _nets) {
        xPins.insert(net.source.x) ;
        xPins.insert(net.target.x) ;
        yPins.insert(net.source.y) ;
        yPins.insert(net.target.y) ;
    }
    cout << *prev(xPins.end()) << " " << _boundary.maxCorner.x << " " << _config.interpolateDistance << "\n" ;
    if(*xPins.begin()-_boundary.minCorner.x >= _config.interpolateDistance) xPins.insert(_boundary.minCorner.x) ;
    if(_boundary.maxCorner.x - *prev(xPins.end())>= _config.interpolateDistance) xPins.insert(_boundary.maxCorner.x) ;

    if(*yPins.begin()-_boundary.minCorner.y >= _config.interpolateDistance) yPins.insert(_boundary.minCorner.y) ;
    if(_boundary.maxCorner.y - *prev(yPins.end())>= _config.interpolateDistance) yPins.insert(_boundary.maxCorner.y) ;
    auto buildCoordinates = [this](const set<int>& pinCoordinates) {
        if (_minPitchSize <= 0) throw runtime_error("min_pitch_size must be positive") ;

        vector<int> coordinates(pinCoordinates.begin(), pinCoordinates.end()) ;

        if(_config.interpolateStrategy == "PinOnly"){
            return coordinates ;
        }else if(_config.interpolateStrategy == "Middle"){
            vector<int> expanded = {coordinates.front() } ;
            for (size_t index = 1; index < coordinates.size(); ++index) {
                const int left = coordinates[index - 1], right = coordinates[index] ;
                for (int candidate = left + _config.interpolateDistance; candidate <= right - _config.interpolateDistance; candidate += _config.interpolateDistance) expanded.push_back(candidate) ;
                expanded.push_back(right) ;
            }
            return expanded ;
        }else if(_config.interpolateStrategy == "EveryKPin"){
            if (_config.everyKPinInterval <= 0) {
                throw runtime_error("everyKPinInterval must be positive for EveryKPin") ;
            }
            if (_config.interpolateDistance <= 0) {
                throw runtime_error("interpolateDistance must be positive") ;
            }

            vector<int> expanded = {coordinates.front()} ;
            int pinsUntilInsertion = _config.everyKPinInterval ;
            bool insertionPending = false ;

            for (size_t index = 0; index + 1 < coordinates.size(); ++index) {
                const int left = coordinates[index], right = coordinates[index + 1] ;

                if (!insertionPending && --pinsUntilInsertion == 0) {
                    insertionPending = true ;
                }

                const long long gap = static_cast<long long>(right) - left ;
                if (insertionPending && gap >= 2LL * _config.interpolateDistance) {
                    const int candidate = static_cast<int>(static_cast<long long>(left) + gap / 2) ;
                    expanded.push_back(candidate) ;
                    insertionPending = false ;
                    pinsUntilInsertion = _config.everyKPinInterval ;
                }

                expanded.push_back(right) ;
            }

            return expanded ;
        }else{
            throw runtime_error("Invalid interpolateStrategy: " + _config.interpolateStrategy) ;
        }
    } ;

    _xCoordinates = buildCoordinates(xPins) ;
    _yCoordinates = buildCoordinates(yPins) ; 

}
void Router::readCircuitSpec(ifstream& inputFile) {
    string keyword;
    int layers, netCount ; 

    if (!(inputFile >> keyword) || keyword != "max_layer" || !(inputFile >> layers)) {
        throw runtime_error("Failed to read max_layer");
    }

    if (!(inputFile >> keyword) || keyword != "boundary" ||
        !(inputFile >> _boundary.minCorner.x >> _boundary.minCorner.y
                    >> _boundary.maxCorner.x >> _boundary.maxCorner.y)) {
        throw runtime_error("Failed to read boundary");
    }

    if (!(inputFile >> keyword) || keyword != "min_pitch_size" || !(inputFile >> _minPitchSize)) {
        throw runtime_error("Failed to read min_pitch_size");
    }

    if (!(inputFile >> keyword) || keyword != "via_cost" || !(inputFile >> _viaCost)) {
        throw runtime_error("Failed to read via_cost");
    }

    if (!(inputFile >> keyword) || keyword != "nets" || !(inputFile >> netCount)) {
        throw runtime_error("Failed to read nets");
    }

    if (netCount < 0) {
        throw runtime_error("Invalid nets: net count cannot be negative");
    }

   
    _codeLength = (netCount==1) ? 1 : ceil(log2(netCount)) ; 

    _nets.clear() ;
    for(int i = 0; i<netCount; ++i){
        Net net;
        if (!(inputFile >> net.name >> net.source.x >> net.source.y >> net.source.z >> net.target.x >> net.target.y >> net.target.z)) {
            throw runtime_error("Failed to read net specification");
        }
        net.id = _nets.size() ;
        _nets.push_back(net) ; 
    }

    
    _config = Configuration() ; _config.interpolateDistance = _minPitchSize ;
    
    
    
    _boundary.minCorner.z = 0 ; _boundary.maxCorner.z = layers - 1 ;
    _numOfLayers = layers ; 
    _numOfNets = netCount ; 
    


    
    
    cout << "Code Length: " << _codeLength << "\n" ;
    cout << "Boundary: " << _boundary.minCorner << " " << _boundary.maxCorner << "\n" ;
    cout << "# of layers: " << _numOfLayers << "\n";
    cout << "# of pins: " << _numOfNets << "\n";
}

int Router::_getHardWeight(){
    int maxWeight = numeric_limits<int>::min() ; 
    maxWeight = max(maxWeight, _viaCost) ; 

    for(auto& coordinates : {_xCoordinates, _yCoordinates}){
        for(int i=0; i+1<coordinates.size(); ++i){
            maxWeight = max(maxWeight, coordinates[i+1]-coordinates[i]) ; 
        }
    }

    return maxWeight+1 ; // larger than via_cost and any length of any edge
}

void Router::_createVariableIDs(const vector<Clause>& clauses) {
    _var2ID.clear() ;
    _ID2Var.clear() ;

    int nextID = 1 ;
    for (const Clause& clause : clauses) {
        for (const Variable& var : clause.summationTerms) {
            const Variable baseVar{var.name, false} ;
            if (_var2ID.count(baseVar)) continue ;
            _var2ID[baseVar] = nextID ;
            _ID2Var[nextID] = baseVar ;
            ++nextID ;
        }
    }
}

void Router::_reduceRedundantClauses(const vector<Clause>& clauses, vector<Clause>& result) {
    _fixedVariableValues.clear() ;
    result = clauses ;

    bool assignmentAdded = true ;
    while (assignmentAdded) {
        assignmentAdded = false ;
        vector<Clause> reducedClauses ;

        for (const Clause& clause : result) {
            bool satisfied = false ;
            Clause reducedClause{clause.cost, {}} ;

            for (const Variable& literal : clause.summationTerms) {
                auto fixedIt = _fixedVariableValues.find(literal.name) ;
                if (fixedIt == _fixedVariableValues.end()) {
                    reducedClause.summationTerms.push_back(literal) ;
                    continue ;
                }

                const bool literalValue = literal.negate ? !fixedIt->second : fixedIt->second ;
                if (literalValue) {
                    satisfied = true ;
                    break ;
                }
            }

            if (satisfied) continue ;

            if (clause.cost >= _hardWeight) {
                if (reducedClause.summationTerms.empty()) {
                    throw runtime_error("Hard clauses are contradictory during redundant clause reduction") ;
                }

                if (reducedClause.summationTerms.size() == 1) {
                    const Variable& literal = reducedClause.summationTerms.front() ;
                    const bool fixedValue = !literal.negate ;
                    auto [fixedIt, inserted] = _fixedVariableValues.insert({literal.name, fixedValue}) ;
                    if (!inserted && fixedIt->second != fixedValue) {
                        throw runtime_error("Conflicting fixed value for variable: " + literal.name) ;
                    }
                    assignmentAdded = assignmentAdded || inserted ;
                    continue ;
                }
            }

            reducedClauses.push_back(move(reducedClause)) ;
        }

        result.swap(reducedClauses) ;
    }
}

Pin Router::_gridIndexOf(const Pin& pin) const {
    auto xIt = find(_xCoordinates.begin(), _xCoordinates.end(), pin.x) ;
    auto yIt = find(_yCoordinates.begin(), _yCoordinates.end(), pin.y) ;
    if (xIt == _xCoordinates.end() || yIt == _yCoordinates.end()) {
        throw runtime_error("Pin coordinate not found in routing grid") ;
    }
    return Pin{
        static_cast<int>(xIt - _xCoordinates.begin()),
        static_cast<int>(yIt - _yCoordinates.begin()),
        pin.z
    } ;
}

void Router::_buildNetPathByBFS(int netId, vector<Pin>& path) const {
    const Net& net = _nets[netId] ;
    const auto reportPathIssue = [this, &net](const string& message) {
        if (_config.pathChecking) {
            cerr << "[path-check] net " << net.name << ": " << message << "\n" ;
        }
    } ;

    Pin sourceIndex, targetIndex ;
    try {
        sourceIndex = _gridIndexOf(net.source) ;
        targetIndex = _gridIndexOf(net.target) ;
    } catch (const runtime_error& error) {
        reportPathIssue(error.what()) ;
        path.clear() ;
        return ;
    }

    const auto samePin = [](const Pin& lhs, const Pin& rhs) {
        return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z ;
    } ;
    const auto keyOf = [](const Pin& pin) {
        return to_string(pin.x) + "_" + to_string(pin.y) + "_" + to_string(pin.z) ;
    } ;
    const auto edgeKeyOf = [&keyOf](const Pin& lhs, const Pin& rhs) {
        const string left = keyOf(lhs), right = keyOf(rhs) ;
        return (left < right) ? left + "|" + right : right + "|" + left ;
    } ;

    map<string, Pin> nodeOf ;
    map<string, vector<Pin>> adjacency ;
    for (const auto& edge : _activeEdges[netId]) {
        nodeOf[keyOf(edge.first)] = edge.first ;
        nodeOf[keyOf(edge.second)] = edge.second ;
        adjacency[keyOf(edge.first)].push_back(edge.second) ;
        adjacency[keyOf(edge.second)].push_back(edge.first) ;
    }

    if (!nodeOf.count(keyOf(sourceIndex)) || !nodeOf.count(keyOf(targetIndex))) {
        reportPathIssue("source or target pin is not occupied by its net") ;
        path.clear() ;
        return ;
    }

    set<string> componentKeys ;
    queue<Pin> bfsQueue ;
    bfsQueue.push(sourceIndex) ;
    componentKeys.insert(keyOf(sourceIndex)) ;

    while (!bfsQueue.empty()) {
        const Pin current = bfsQueue.front() ;
        bfsQueue.pop() ;
        for (const Pin& neighbor : adjacency[keyOf(current)]) {
            const string neighborKey = keyOf(neighbor) ;
            if (componentKeys.count(neighborKey)) continue ;
            componentKeys.insert(neighborKey) ;
            bfsQueue.push(neighbor) ;
        }
    }

    if (!componentKeys.count(keyOf(targetIndex))) {
        reportPathIssue("source and target are not connected by decoded edges") ;
        path.clear() ;
        return ;
    }

    map<string, vector<Pin>> pathAdjacency ;
    size_t componentEdgeCount = 0 ;
    for (const auto& [key, neighbors] : adjacency) {
        if (!componentKeys.count(key)) continue ;
        for (const Pin& neighbor : neighbors) {
            if (!componentKeys.count(keyOf(neighbor))) continue ;
            pathAdjacency[key].push_back(neighbor) ;
        }
        componentEdgeCount += pathAdjacency[key].size() ;
    }
    componentEdgeCount /= 2 ;

    for (const auto& [key, neighbors] : pathAdjacency) {
        const Pin& node = nodeOf.at(key) ;
        const bool isEndpoint = samePin(node, sourceIndex) || samePin(node, targetIndex) ;
        const size_t degree = neighbors.size() ;
        if (isEndpoint) {
            if (degree != 1) {
                reportPathIssue("net is not a valid 2-pin path at endpoint") ;
                path.clear() ;
                return ;
            }
        } else if (degree != 2) {
            reportPathIssue("net is not a valid 2-pin path at internal node") ;
            path.clear() ;
            return ;
        }
    }

    path.clear() ;
    set<string> usedEdges ;
    Pin previous{-1, -1, -1} ;
    Pin current = sourceIndex ;
    path.push_back(Pin{_xCoordinates[current.x], _yCoordinates[current.y], current.z}) ;

    while (!samePin(current, targetIndex)) {
        const auto& neighbors = pathAdjacency[keyOf(current)] ;
        Pin next{-1, -1, -1} ;
        int candidateCount = 0 ;
        for (const Pin& neighbor : neighbors) {
            const string edgeKey = edgeKeyOf(current, neighbor) ;
            if (usedEdges.count(edgeKey)) continue ;
            if (samePin(neighbor, previous)) continue ;
            next = neighbor ;
            ++candidateCount ;
        }
        if (candidateCount != 1) {
            reportPathIssue("failed to generate ordered path from decoded edges") ;
            path.clear() ;
            return ;
        }

        usedEdges.insert(edgeKeyOf(current, next)) ;
        previous = current ;
        current = next ;
        path.push_back(Pin{_xCoordinates[current.x], _yCoordinates[current.y], current.z}) ;
    }

    if (usedEdges.size() != componentEdgeCount) {
        reportPathIssue("source-target component is not a valid ordered 2-pin path") ;
        path.clear() ;
    }
}

bool Router::_decodeEdgeVariable(const Variable& var, string& edgeType, int& col, int& row, int& layer, int& netId) const {
    vector<string> parts ;
    string part ;
    stringstream ss(var.name) ;
    while (getline(ss, part, '_')) parts.push_back(part) ;

    if (parts.size() == 6 && parts[0] == "A" && parts[1] == "via") {
        edgeType = "A_via" ;
        col = stoi(parts[2]) ;
        row = stoi(parts[3]) ;
        layer = stoi(parts[4]) ;
        netId = stoi(parts[5]) ;
        return true ;
    }

    if (parts.size() == 6 && parts[0] == "A" && (parts[1] == "h" || parts[1] == "v")) {
        edgeType = "A_" + parts[1] ;
        col = stoi(parts[2]) ;
        row = stoi(parts[3]) ;
        layer = stoi(parts[4]) ;
        netId = stoi(parts[5]) ;
        return true ;
    }

    return false ;
}

void Router::_markGridPoint(int col, int row, int layer, int netId) {
    if (layer < 0 || layer >= _numOfLayers || row < 0 || row >= _numOfRows || col < 0 || col >= _numOfCols) {
        throw runtime_error("Decoded solver coordinate out of range") ;
    }

    for (const Net& net : _nets) {
        if (!net.isPinNode(_xCoordinates[col], _yCoordinates[row], layer)) continue ;
        if (net.id != netId) {
            throw runtime_error("Occupied point conflicts with another net pin") ;
        }
    }

    if (_grids[layer][row][col] != -1 && _grids[layer][row][col] != netId) {
        throw runtime_error("Multiple nets occupy the same grid point") ;
    }
    _grids[layer][row][col] = netId ;
}

int Router::_calculateRoutingCost() const {
    int totalCost = 0 ;

    for (const Net& net : _nets) {
        for (size_t index = 1; index < net.size(); ++index) {
            const Pin& from = net[index - 1] ;
            const Pin& to = net[index] ;

            totalCost += abs(to.x - from.x) + abs(to.y - from.y) ;
            totalCost += abs(to.z - from.z) * _viaCost ;
        }
    }

    return totalCost ;
}

void Router::_writeEdgeFile(const string& filename) const {
    ofstream edgeFile(filename) ;
    if (!edgeFile.is_open()) {
        throw runtime_error("Failed to open " + filename) ;
    }

    edgeFile << "x_coors " << _xCoordinates.size() << "\n" ;
    for (size_t index = 0; index < _xCoordinates.size(); ++index) {
        if (index) edgeFile << " " ;
        edgeFile << _xCoordinates[index] ;
    }
    edgeFile << "\n" ;

    edgeFile << "y_coors " << _yCoordinates.size() << "\n" ;
    for (size_t index = 0; index < _yCoordinates.size(); ++index) {
        if (index) edgeFile << " " ;
        edgeFile << _yCoordinates[index] ;
    }
    edgeFile << "\n\n" ;

    edgeFile << _numOfCols << " " << _numOfRows << " " << _numOfLayers << "\n" ;

    auto formatPoint = [](const Pin& point) {
        return to_string(point.x) + "," + to_string(point.y) + "," + to_string(point.z) ;
    } ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const string& netName = _nets[netId].name ;
        for (const auto& edge : _activeEdges[netId]) {
            edgeFile << netName << " " << formatPoint(edge.first) << " " << formatPoint(edge.second) << "\n" ;
        }
    }
}

void Router::_writeVariableIDFile(const string& filename) const {
    ofstream idFile(filename) ;
    if (!idFile.is_open()) {
        throw runtime_error("Failed to open " + filename) ;
    }

    for (const auto& [id, var] : _ID2Var) {
        idFile << id << " " << var.name << "\n" ;
    }
}

void Router::_createSoftClauses(vector<Clause>& clauses) {
    clauses.clear() ;
    _wireLengthCostClauses(clauses) ;
    _viaCostClauses(clauses) ;
    // _bendCostClauses(clauses) ;
    // _bboxPenaltyClauses(clauses) ;
}

void Router::_wireLengthCostClauses(vector<Clause>& clauses) {
    for(auto& netVariable : _netVariables){
        auto& varHorizontal = netVariable.varHorizontal ; 
        auto& varVertical = netVariable.varVertical ; 

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col + 1 < _numOfCols; ++col) {
                    clauses.push_back(Clause{
                        _xCoordinates[col + 1] - _xCoordinates[col], {Variable{varHorizontal[layer][row][col].name, true}}
                    }) ;
                }
            }
        }

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row + 1 < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    clauses.push_back(Clause{
                        _yCoordinates[row + 1] - _yCoordinates[row], {Variable{varVertical[layer][row][col].name, true}}
                    }) ;
                }
            }
        }
    }
}

void Router::_viaCostClauses(vector<Clause>& clauses) {
    for(auto& netVariable : _netVariables){
        auto& varVia = netVariable.varVia ; 

        for (int layer = 0; layer + 1 < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    clauses.push_back(Clause{
                        _viaCost, {Variable{varVia[layer][row][col].name, true}}
                    }) ;
                }
            }
        }
    }
}

void Router::_bendCostClauses(vector<Clause>& clauses) {
    const auto edgeTypeOf = [](const Variable& var) {
        if (var.name.rfind("A_h_", 0) == 0) return string("A_h") ;
        if (var.name.rfind("A_v_", 0) == 0) return string("A_v") ;
        if (var.name.rfind("A_via_", 0) == 0) return string() ;
        return string() ;
    } ;
    const auto edgeLengthOf = [this](const Variable& var) {
        string edgeType ;
        int col = 0, row = 0, layer = 0, netId = 0 ;
        if (!_decodeEdgeVariable(var, edgeType, col, row, layer, netId)) return 0 ;

        if (edgeType == "A_h") return _xCoordinates[col + 1] - _xCoordinates[col] ;
        if (edgeType == "A_v") return _yCoordinates[row + 1] - _yCoordinates[row] ;
        return 0 ;
    } ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const NetVariables& netVariable = _netVariables[netId] ;

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    const vector<Variable> edges = netVariable.incidentEdges(col, row, layer, _numOfCols, _numOfRows, _numOfLayers) ;
                    for (size_t i = 0; i < edges.size(); ++i) {
                        const string lhsType = edgeTypeOf(edges[i]) ;
                        if (lhsType.empty()) continue ;

                        for (size_t j = i + 1; j < edges.size(); ++j) {
                            const string rhsType = edgeTypeOf(edges[j]) ;
                            if (rhsType.empty() || lhsType == rhsType) continue ;

                            const int bendCost = edgeLengthOf(edges[i]) + edgeLengthOf(edges[j]) ;
                            if (bendCost <= 0) continue ;
                            clauses.push_back(Clause{
                                bendCost,
                                {Variable{edges[i].name, true}, Variable{edges[j].name, true}}
                            }) ;
                        }
                    }
                }
            }
        }
    }
}

void Router::_bboxPenaltyClauses(vector<Clause>& clauses) {
    if (_config.bboxPenalty <= 0) return ;

    const auto inBox = [](const Pin& point, const Pin& minPoint, const Pin& maxPoint) {
        return minPoint.x <= point.x && point.x <= maxPoint.x &&
               minPoint.y <= point.y && point.y <= maxPoint.y &&
               minPoint.z <= point.z && point.z <= maxPoint.z ;
    } ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const Net& net = _nets[netId] ;
        const NetVariables& netVariable = _netVariables[netId] ;
        const Pin minPoint{
            min(net.source.x, net.target.x),
            min(net.source.y, net.target.y),
            min(net.source.z, net.target.z)
        } ;
        const Pin maxPoint{
            max(net.source.x, net.target.x),
            max(net.source.y, net.target.y),
            max(net.source.z, net.target.z)
        } ;

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col + 1 < _numOfCols; ++col) {
                    Pin start{_xCoordinates[col], _yCoordinates[row], layer} ;
                    Pin end{_xCoordinates[col + 1], _yCoordinates[row], layer} ;
                    if (inBox(start, minPoint, maxPoint) && inBox(end, minPoint, maxPoint)) continue ;
                    clauses.push_back(Clause{
                        _config.bboxPenalty,
                        {Variable{netVariable.varHorizontal[layer][row][col].name, true}}
                    }) ;
                }
            }
        }

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row + 1 < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    Pin start{_xCoordinates[col], _yCoordinates[row], layer} ;
                    Pin end{_xCoordinates[col], _yCoordinates[row + 1], layer} ;
                    if (inBox(start, minPoint, maxPoint) && inBox(end, minPoint, maxPoint)) continue ;
                    clauses.push_back(Clause{
                        _config.bboxPenalty,
                        {Variable{netVariable.varVertical[layer][row][col].name, true}}
                    }) ;
                }
            }
        }

        for (int layer = 0; layer + 1 < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    Pin start{_xCoordinates[col], _yCoordinates[row], layer} ;
                    Pin end{_xCoordinates[col], _yCoordinates[row], layer + 1} ;
                    if (inBox(start, minPoint, maxPoint) && inBox(end, minPoint, maxPoint)) continue ;
                    clauses.push_back(Clause{
                        _config.bboxPenalty,
                        {Variable{netVariable.varVia[layer][row][col].name, true}}
                    }) ;
                }
            }
        }
    }
}

void Router::_createHardClauses(vector<Clause>& clauses) {
    clauses.clear() ;

    vector<Clause> occupyClauses, connectivityClauses, pinNodeClauses, nonPinViaClauses, netBoundingBoxClauses, sparseGridClauses, detourClauses, viaCountClauses ;
    _occupyConstraint(_config, occupyClauses) ;
    _connectivityConstraint(_config, connectivityClauses) ;
    _pinNodeContraint(pinNodeClauses) ;
    _netBoundingBoxConstraint(
        netBoundingBoxClauses,
        _config.bboxExpandRadiusX,
        _config.bboxExpandRadiusY
    ) ;
    
    _sparseGridConstraint(
        sparseGridClauses,
        _config.routingTrackStrideX,
        _config.routingTrackStrideY
    ) ;

    if(_config.viaCountConstraint) _viaCountConstraint(viaCountClauses) ;
    if(_config.detourConstraint) _detourConstraint(detourClauses) ;
    

    clauses.insert(clauses.end(), occupyClauses.begin(), occupyClauses.end()) ;
    clauses.insert(clauses.end(), connectivityClauses.begin(), connectivityClauses.end()) ;
    clauses.insert(clauses.end(), pinNodeClauses.begin(), pinNodeClauses.end()) ;
    clauses.insert(clauses.end(), nonPinViaClauses.begin(), nonPinViaClauses.end()) ;
    clauses.insert(clauses.end(), netBoundingBoxClauses.begin(), netBoundingBoxClauses.end()) ;
    clauses.insert(clauses.end(), sparseGridClauses.begin(), sparseGridClauses.end()) ;
    clauses.insert(clauses.end(), detourClauses.begin(), detourClauses.end()) ;
    clauses.insert(clauses.end(), viaCountClauses.begin(), viaCountClauses.end()) ;
}

void Router::_occupyConstraint(const Configuration& config, vector<Clause>& clauses) {
    clauses.clear() ;

    if (config.encodeType == "Binary") {
        auto addBitImplication = [this, &clauses](const Variable& edgeVar, int x, int y, int z, const vector<bool>& binStr) {
            for (int bit = 0; bit < _codeLength; ++bit) {
                clauses.push_back(Clause{
                    _hardWeight,
                    {
                        Variable{edgeVar.name, true},
                        Variable{_binVariable[z][y][x][bit].name, !binStr[bit]}
                    }
                }) ;
            }
        } ;

        for (const NetVariables& netVariable : _netVariables) {
            const vector<bool>& binStr = netVariable.binStr ;

            for (int z = 0; z < _numOfLayers; ++z) {
                for (int y = 0; y < _numOfRows; ++y) {
                    for (int x = 0; x + 1 < _numOfCols; ++x) {
                        const Variable& edgeVar = netVariable.varHorizontal[z][y][x] ;
                        addBitImplication(edgeVar, x, y, z, binStr) ;
                        addBitImplication(edgeVar, x + 1, y, z, binStr) ;
                    }
                }
            }

            for (int z = 0; z < _numOfLayers; ++z) {
                for (int y = 0; y + 1 < _numOfRows; ++y) {
                    for (int x = 0; x < _numOfCols; ++x) {
                        const Variable& edgeVar = netVariable.varVertical[z][y][x] ;
                        addBitImplication(edgeVar, x, y, z, binStr) ;
                        addBitImplication(edgeVar, x, y + 1, z, binStr) ;
                    }
                }
            }

            for (int z = 0; z + 1 < _numOfLayers; ++z) {
                for (int y = 0; y < _numOfRows; ++y) {
                    for (int x = 0; x < _numOfCols; ++x) {
                        const Variable& edgeVar = netVariable.varVia[z][y][x] ;
                        addBitImplication(edgeVar, x, y, z, binStr) ;
                        addBitImplication(edgeVar, x, y, z + 1, binStr) ;
                    }
                }
            }
        }

    }else if (config.encodeType == "XOR") {

        set<pair<string, string>> usedPairs ;
        auto addMutex = [this, &clauses, &usedPairs](const Variable& lhs, const Variable& rhs) {
            string first = lhs.name ;
            string second = rhs.name ;
            if (first == second) return ;
            if (first > second) swap(first, second) ;
            if (!usedPairs.insert({first, second}).second) return ;

            clauses.push_back(Clause{
                _hardWeight,
                {Variable{lhs.name, true}, Variable{rhs.name, true}}
            }) ;
        } ;

        for (int z = 0; z < _numOfLayers; ++z) {
            for (int y = 0; y < _numOfRows; ++y) {
                for (int x = 0; x < _numOfCols; ++x) {
                    for (int lhsNet = 0; lhsNet < _numOfNets; ++lhsNet) {
                        const vector<Variable> lhsEdges = _netVariables[lhsNet].incidentEdges(x, y, z, _numOfCols, _numOfRows, _numOfLayers) ;
                        for (int rhsNet = lhsNet + 1; rhsNet < _numOfNets; ++rhsNet) {
                            const vector<Variable> rhsEdges = _netVariables[rhsNet].incidentEdges(x, y, z, _numOfCols, _numOfRows, _numOfLayers) ;
                            for (const Variable& lhsEdge : lhsEdges) {
                                for (const Variable& rhsEdge : rhsEdges) {
                                    addMutex(lhsEdge, rhsEdge) ;
                                }
                            }
                        }
                    }
                }
            }
        }
    }else{
        throw runtime_error("Invalid encodeType: " + config.encodeType) ;
    }
}

void Router::_connectivityConstraint(const Configuration& config, vector<Clause>& clauses) {
    clauses.clear() ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const Net& net = _nets[netId] ;
        const NetVariables& netVariable = _netVariables[netId] ;

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    if (net.isPinNode(_xCoordinates[col], _yCoordinates[row], layer)) continue ;

                    const vector<Variable> edges = netVariable.incidentEdges(col, row, layer, _numOfCols, _numOfRows, _numOfLayers) ;
                    if (edges.empty()) continue ;

                    if (edges.size() == 1) {
                        clauses.push_back(Clause{
                            _hardWeight,
                            {Variable{edges[0].name, true}}
                        }) ;
                        continue ;
                    }

                    for (size_t i = 0; i < edges.size(); ++i) {
                        Clause clause{_hardWeight, {Variable{edges[i].name, true}}} ;
                        for (size_t j = 0; j < edges.size(); ++j) {
                            if (i == j) continue ;
                            clause.summationTerms.push_back(edges[j]) ;
                        }
                        clauses.push_back(clause) ;
                    }

                    for (size_t i = 0; i < edges.size(); ++i) {
                        for (size_t j = i + 1; j < edges.size(); ++j) {
                            for (size_t k = j + 1; k < edges.size(); ++k) {
                                clauses.push_back(Clause{
                                    _hardWeight,
                                    {
                                        Variable{edges[i].name, true},
                                        Variable{edges[j].name, true},
                                        Variable{edges[k].name, true}
                                    }
                                }) ;
                            }
                        }
                    }
                }
            }
        }
    }
}

void Router::_pinNodeContraint(vector<Clause>& clauses) {
    clauses.clear() ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const Net& net = _nets[netId] ;
        const NetVariables& netVariable = _netVariables[netId] ;

        for (const Pin& pin : {net.source, net.target}) {
            auto xIt = find(_xCoordinates.begin(), _xCoordinates.end(), pin.x) ;
            auto yIt = find(_yCoordinates.begin(), _yCoordinates.end(), pin.y) ;
            if (xIt == _xCoordinates.end() || yIt == _yCoordinates.end()) {
                throw runtime_error("Pin coordinate not found in routing grid") ;
            }
            const int col = static_cast<int>(xIt - _xCoordinates.begin()) ;
            const int row = static_cast<int>(yIt - _yCoordinates.begin()) ;
            const int layer = pin.z ;
            const vector<Variable> edges = netVariable.incidentEdges(col, row, layer, _numOfCols, _numOfRows, _numOfLayers) ;
            if (edges.empty()) throw runtime_error("Pin node has no incident edge") ;

            clauses.push_back(Clause{_hardWeight, edges}) ;

            for (size_t i = 0; i < edges.size(); ++i) {
                for (size_t j = i + 1; j < edges.size(); ++j) {
                    clauses.push_back(Clause{_hardWeight, {Variable{edges[i].name, true}, Variable{edges[j].name, true}}}) ;
                }
            }
        }
    }
}

void Router::_nonPinViaConstraint(vector<Clause>& clauses) {
    clauses.clear() ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const Net& net = _nets[netId] ;
        const NetVariables& netVariable = _netVariables[netId] ;

        for (int row = 0; row < _numOfRows; ++row) {
            for (int col = 0; col < _numOfCols; ++col) {
                const int x = _xCoordinates[col] ;
                const int y = _yCoordinates[row] ;
                const bool containsPin =
                    (net.source.x == x && net.source.y == y) ||
                    (net.target.x == x && net.target.y == y) ;
                if (containsPin) continue ;

                for (int layer = 0; layer + 1 < _numOfLayers; ++layer) {
                    clauses.push_back(Clause{
                        _hardWeight,
                        {Variable{netVariable.varVia[layer][row][col].name, true}}
                    }) ;
                }
            }
        }
    }
}

void Router::_netBoundingBoxConstraint(vector<Clause>& clauses, int expandRadiusX, int expandRadiusY) {
    clauses.clear() ;

    if (expandRadiusX < 0 || expandRadiusY < 0) {
        throw runtime_error("bboxExpandRadiusX and bboxExpandRadiusY cannot be negative") ;
    }

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const Net& net = _nets[netId] ;
        const NetVariables& netVariable = _netVariables[netId] ;
        const Pin sourceIndex = _gridIndexOf(net.source) ;
        const Pin targetIndex = _gridIndexOf(net.target) ;
        const int minCol = max(0, min(sourceIndex.x, targetIndex.x) - expandRadiusX) ;
        const int maxCol = min(_numOfCols - 1, max(sourceIndex.x, targetIndex.x) + expandRadiusX) ;
        const int minRow = max(0, min(sourceIndex.y, targetIndex.y) - expandRadiusY) ;
        const int maxRow = min(_numOfRows - 1, max(sourceIndex.y, targetIndex.y) + expandRadiusY) ;

        const auto inBoundingBox = [minCol, maxCol, minRow, maxRow](int col, int row) {
            return minCol <= col && col <= maxCol && minRow <= row && row <= maxRow ;
        } ;

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col + 1 < _numOfCols; ++col) {
                    const bool allowed =
                        inBoundingBox(col, row) &&
                        inBoundingBox(col + 1, row) ;
                    if (allowed) continue ;

                    clauses.push_back(Clause{
                        _hardWeight,
                        {Variable{netVariable.varHorizontal[layer][row][col].name, true}}
                    }) ;
                }
            }
        }

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row + 1 < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    const bool allowed =
                        inBoundingBox(col, row) &&
                        inBoundingBox(col, row + 1) ;
                    if (allowed) continue ;

                    clauses.push_back(Clause{
                        _hardWeight,
                        {Variable{netVariable.varVertical[layer][row][col].name, true}}
                    }) ;
                }
            }
        }

        for (int layer = 0; layer + 1 < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    if (inBoundingBox(col, row)) continue ;

                    clauses.push_back(Clause{
                        _hardWeight,
                        {Variable{netVariable.varVia[layer][row][col].name, true}}
                    }) ;
                }
            }
        }
    }
}

void Router::_sparseGridConstraint(vector<Clause>& clauses, int trackStrideX, int trackStrideY) {
    clauses.clear() ;

    if (trackStrideX <= 0 || trackStrideY <= 0) {
        throw runtime_error("routingTrackStrideX and routingTrackStrideY must be positive") ;
    }
    if (trackStrideX == 1 && trackStrideY == 1) return ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const Net& net = _nets[netId] ;
        const NetVariables& netVariable = _netVariables[netId] ;
        const Pin sourceIndex = _gridIndexOf(net.source) ;
        const Pin targetIndex = _gridIndexOf(net.target) ;
        const int minCol = max(0, min(sourceIndex.x, targetIndex.x)) ;
        const int maxCol = min(_numOfCols - 1, max(sourceIndex.x, targetIndex.x)) ;
        const int minRow = max(0, min(sourceIndex.y, targetIndex.y)) ;
        const int maxRow = min(_numOfRows - 1, max(sourceIndex.y, targetIndex.y)) ;

        const auto keepCol = [=](int col) {
            return col == sourceIndex.x || col == targetIndex.x ||
                   (minCol <= col && col <= maxCol && (col - minCol) % trackStrideX == 0) ;
        } ;
        const auto keepRow = [=](int row) {
            return row == sourceIndex.y || row == targetIndex.y ||
                   (minRow <= row && row <= maxRow && (row - minRow) % trackStrideY == 0) ;
        } ;

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = minRow; row <= maxRow; ++row) {
                if (keepRow(row)) continue ;
                for (int col = minCol; col < maxCol; ++col) {
                    clauses.push_back(Clause{
                        _hardWeight,
                        {Variable{netVariable.varHorizontal[layer][row][col].name, true}}
                    }) ;
                }
            }
        }

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int col = minCol; col <= maxCol; ++col) {
                if (keepCol(col)) continue ;
                for (int row = minRow; row < maxRow; ++row) {
                    clauses.push_back(Clause{
                        _hardWeight,
                        {Variable{netVariable.varVertical[layer][row][col].name, true}}
                    }) ;
                }
            }
        }

        for (int layer = 0; layer + 1 < _numOfLayers; ++layer) {
            for (int row = minRow; row <= maxRow; ++row) {
                for (int col = minCol; col <= maxCol; ++col) {
                    if (keepRow(row) && keepCol(col)) continue ;
                    clauses.push_back(Clause{
                        _hardWeight,
                        {Variable{netVariable.varVia[layer][row][col].name, true}}
                    }) ;
                }
            }
        }
    }
}

void Router::_detourConstraint(vector<Clause>& clauses) {
    clauses.clear() ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const NetVariables& netVariable = _netVariables[netId] ;

        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row + 1 < _numOfRows; ++row) {
                for (int lhsCol = 0; lhsCol < _numOfCols; ++lhsCol) {
                    for (int rhsCol = lhsCol + 1; rhsCol < _numOfCols; ++rhsCol) {
                        clauses.push_back(Clause{
                            _hardWeight,
                            {
                                Variable{netVariable.varVertical[layer][row][lhsCol].name, true},
                                Variable{netVariable.varVertical[layer][row][rhsCol].name, true}
                            }
                        }) ;
                    }
                }
            }

            for (int col = 0; col + 1 < _numOfCols; ++col) {
                for (int lhsRow = 0; lhsRow < _numOfRows; ++lhsRow) {
                    for (int rhsRow = lhsRow + 1; rhsRow < _numOfRows; ++rhsRow) {
                        clauses.push_back(Clause{
                            _hardWeight,
                            {
                                Variable{netVariable.varHorizontal[layer][lhsRow][col].name, true},
                                Variable{netVariable.varHorizontal[layer][rhsRow][col].name, true}
                            }
                        }) ;
                    }
                }
            }
        }
    }
}

void Router::_viaCountConstraint(vector<Clause>& clauses) {
    clauses.clear() ;

    for (int netId = 0; netId < _numOfNets; ++netId) {
        const NetVariables& netVariable = _netVariables[netId] ;

        for (int layer = 0; layer + 1 < _numOfLayers; ++layer) {
            vector<Variable> viaVariables ;
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    viaVariables.push_back(netVariable.varVia[layer][row][col]) ;
                }
            }

            const size_t viaCount = viaVariables.size() ;
            if (viaCount <= 2) continue ;

            vector<vector<Variable>> counter(viaCount - 1, vector<Variable>(2)) ;
            for (size_t index = 0; index + 1 < viaCount; ++index) {
                for (int count = 0; count < 2; ++count) {
                    counter[index][count] = Variable{
                        "via_count_" + to_string(netId) + "_" +
                        to_string(layer) + "_" + to_string(index) + "_" +
                        to_string(count + 1)
                    } ;
                }
            }

            for (size_t index = 0; index + 1 < viaCount; ++index) {
                clauses.push_back(Clause{
                    _hardWeight,
                    {
                        Variable{viaVariables[index].name, true},
                        counter[index][0]
                    }
                }) ;
            }

            clauses.push_back(Clause{
                _hardWeight,
                {Variable{counter[0][1].name, true}}
            }) ;

            for (size_t index = 1; index + 1 < viaCount; ++index) {
                clauses.push_back(Clause{
                    _hardWeight,
                    {
                        Variable{counter[index - 1][0].name, true},
                        counter[index][0]
                    }
                }) ;
                clauses.push_back(Clause{
                    _hardWeight,
                    {
                        Variable{counter[index - 1][1].name, true},
                        counter[index][1]
                    }
                }) ;
                clauses.push_back(Clause{
                    _hardWeight,
                    {
                        Variable{viaVariables[index].name, true},
                        Variable{counter[index - 1][0].name, true},
                        counter[index][1]
                    }
                }) ;
            }

            for (size_t index = 1; index < viaCount; ++index) {
                clauses.push_back(Clause{
                    _hardWeight,
                    {
                        Variable{viaVariables[index].name, true},
                        Variable{counter[index - 1][1].name, true}
                    }
                }) ;
            }
        }
    }
}

void Router::generateGraph() {
    cout << "-------------------- " << _callStatus << " th iteration --------------------\n" ;

    ++ _callStatus ; // start from 0
    static const vector<int> trackRatios = {2, 3, 4, 100} ;
    const int pinOnlyStatus = 1 ; 
    int trackRatio = 1000 ; 

    for(int i = 0; i<_nets.size(); ++i) _nets[i].clear() ; 
    _netVariables = vector<NetVariables>(_nets.size()) ; for(int i=0; i<_nets.size(); ++i) _netVariables[i].nid = i ; 
    
    // // via + unique
    // _config.interpolateStrategy = "PinOnly" ; 
    // _createCoordinates() ;
    // _config.viaCountConstraint = _config.detourConstraint = true ;
    // _config.algorithmType = 1 ; 
    // _config.bboxExpandRadiusX = _config.bboxExpandRadiusY = 1 ;
    // _config.routingTrackStrideX = _config.routingTrackStrideY = 1 ;
    if(_callStatus==1){
        _config.interpolateStrategy = "Middle" ; 
        _createCoordinates() ;
        _config.viaCountConstraint = _config.detourConstraint = true ;
        _config.algorithmType = 1 ; 
        _config.bboxExpandRadiusX = _config.bboxExpandRadiusY = 0 ;
        _config.routingTrackStrideX = _config.routingTrackStrideY = 2 ;
    }else if(_callStatus==2){ 
        _config.interpolateStrategy = "PinOnly" ; 
        _createCoordinates() ;
        _config.viaCountConstraint = _config.detourConstraint = true ;
        _config.algorithmType = 1 ; 
        _config.bboxExpandRadiusX = _config.bboxExpandRadiusY = 1 ;
        _config.routingTrackStrideX = _config.routingTrackStrideY = 1 ;
    }else if(max(_config.bboxExpandRadiusX, _config.bboxExpandRadiusY) <= 2){
        _config.interpolateStrategy = "Middle" ; _createCoordinates() ;
        int size = int(min(_xCoordinates.size(), _yCoordinates.size())) ;
        const int offset = _callStatus - 3 ;
        const int expandRadius = offset / size ;
        _config.bboxExpandRadiusX = expandRadius ;
        _config.bboxExpandRadiusY = expandRadius ;
        _config.routingTrackStrideX = int(_xCoordinates.size()) - offset % size ;
        _config.routingTrackStrideY = int(_yCoordinates.size()) - offset % size ;
        _config.viaCountConstraint = _config.detourConstraint = true ;
    }else{
        _config.interpolateStrategy = "Middle" ; _createCoordinates() ;
        int size = int(min(_xCoordinates.size(), _yCoordinates.size())) ;
        const int offset = _callStatus - 3 ;
        const int expandRadius = offset / size ;
        _config.bboxExpandRadiusX = expandRadius ;
        _config.bboxExpandRadiusY = expandRadius ;
        _config.routingTrackStrideX = int(_xCoordinates.size()) - offset % size ;
        _config.routingTrackStrideY = int(_yCoordinates.size()) - offset % size ;
        _config.viaCountConstraint = _config.detourConstraint = false ;
    }
    
    _numOfCols = _xCoordinates.size() ; _numOfRows = _yCoordinates.size() ; 
    _hardWeight =  _getHardWeight() ; //

    cout << "Status: " << _callStatus << "\n" ;
    cout << "Configuration:\n" << _config ; 
    cout << "X coordinates:\n" ; for (int x : _xCoordinates) cout << x << " " ; cout << "\n" ;
    cout << "Y coordinates:\n" ; for (int y : _yCoordinates) cout << y << " " ; cout << "\n";
    cout << "Dimension : (" << _xCoordinates.size() << " x " << _yCoordinates.size() << " x " << _numOfLayers << ")\n" ;

    _grids = vector<vector<vector<int>>>(_numOfLayers, vector<vector<int>>(_numOfRows, vector<int>(_numOfCols, -1))) ;
    _binVariable = vector<vector<vector<vector<Variable>>>>(
        _numOfLayers,
        vector<vector<vector<Variable>>>(
            _numOfRows,
            vector<vector<Variable>>(
                _numOfCols,
                vector<Variable>(_codeLength)
            )
        )
    ) ;

    auto makeVariable = [](const string& prefix, int nid, int x, int y, int z) {
        return Variable{prefix + to_string(x) + "_" + to_string(y) + "_" + to_string(z) + "_" + to_string(nid)} ;
    } ;

    auto makeGridBitVariable = [](int x, int y, int z, int bit) {
        return Variable{"b_" + to_string(x) + "_" + to_string(y) + "_" + to_string(z) + "_" + to_string(bit)} ;
    } ;

    for (int layer = 0; layer < _numOfLayers; ++layer) {
        for (int row = 0; row < _numOfRows; ++row) {
            for (int col = 0; col < _numOfCols; ++col) {
                for (int bit = 0; bit < _codeLength; ++bit) {
                    _binVariable[layer][row][col][bit] = makeGridBitVariable(col, row, layer, bit) ;
                }
            }
        }
    }
    for(int i=0; i<_netVariables.size(); ++i){
        int nid = _netVariables[i].nid ; 
        auto& varHorizontal = _netVariables[i].varHorizontal ;
        auto& varVertical = _netVariables[i].varVertical ;
        auto& varVia = _netVariables[i].varVia ;
        auto& binStr = _netVariables[i].binStr ;

        varHorizontal = vector<vector<vector<Variable>>>(_numOfLayers, vector<vector<Variable>>(_numOfRows, vector<Variable>(max(0, _numOfCols - 1)))) ;
        varVertical = vector<vector<vector<Variable>>>(_numOfLayers, vector<vector<Variable>>(max(0, _numOfRows - 1), vector<Variable>(_numOfCols))) ;
        varVia = vector<vector<vector<Variable>>>(max(0, _numOfLayers - 1), vector<vector<Variable>>(_numOfRows, vector<Variable>(_numOfCols))) ;
        binStr = vector<bool>(_codeLength, false) ; 
        
        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col + 1 < _numOfCols; ++col) {
                    varHorizontal[layer][row][col] = makeVariable("A_h_", nid, col, row, layer) ;
                }
            }
        }
        
        for (int layer = 0; layer < _numOfLayers; ++layer) {
            for (int row = 0; row + 1 < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    varVertical[layer][row][col] = makeVariable("A_v_", nid, col, row, layer) ;
                }
            }
        }
        
        for (int layer = 0; layer + 1 < _numOfLayers; ++layer) {
            for (int row = 0; row < _numOfRows; ++row) {
                for (int col = 0; col < _numOfCols; ++col) {
                    varVia[layer][row][col] = makeVariable("A_via_", nid, col, row, layer) ;
                }
            }
        }

        for (int bit = 0; bit < _codeLength; ++bit) {
            binStr[bit] = ((nid >> bit) & 1) ;
        }
    }
}


void Router::generateClauses(std::ofstream& outputFile){
    vector<Clause> softClauses, hardClauses, allClauses, reducedClauses ; 

    _createSoftClauses(softClauses) ;
    _createHardClauses(hardClauses) ;

    allClauses = softClauses ; allClauses.insert(allClauses.end(), hardClauses.begin(), hardClauses.end()) ;
    _reduceRedundantClauses(allClauses, reducedClauses) ;
    _createVariableIDs(reducedClauses) ;

    const int varCount = static_cast<int>(_var2ID.size()) ;
    outputFile << "p wcnf " << varCount << ' ' << reducedClauses.size() << ' ' << _hardWeight << '\n';
    auto writeClause = [this, &outputFile](const Clause& clause) {
        outputFile << clause.cost ;
        for (const Variable& var : clause.summationTerms) {
            int literal = _var2ID.at(Variable{var.name, false}) ;
            if (var.negate) literal = -literal ;
            outputFile << " " << literal ;
        }
        outputFile << " 0\n" ;
    } ;

    for (const Clause& clause : reducedClauses) writeClause(clause) ;
    
}

string Router::getSysCommand(int i){
    if (_config.totalRuntimeLimitSeconds <= 0) {
        throw runtime_error("totalRuntimeLimitSeconds must be positive") ;
    }

    const auto elapsed = chrono::duration_cast<chrono::milliseconds>(
        chrono::steady_clock::now() - _startTime
    ) ;
    const long long totalMilliseconds =
        static_cast<long long>(_config.totalRuntimeLimitSeconds) * 1000 ;
    const long long remainingMilliseconds =
        max(1LL, totalMilliseconds - elapsed.count()) ;

    ostringstream timeoutDuration ;
    timeoutDuration << fixed << setprecision(3)
                    << remainingMilliseconds / 1000.0 << "s" ;

    // "LD_LIBRARY_PATH=/tmp/mcell-gmp-compat stdbuf -oL -eL timeout --foreground " +
    const string command = "./open-wbo -algorithm=" + to_string(_config.algorithmType) + " -cpu-lim=" + timeoutDuration.str() + " clause.sat > sat_result.txt 2>&1" ;

    // const string executable = "LD_LIBRARY_PATH=/tmp/mcell-gmp-compat stdbuf -oL -eL timeout --foreground 550s ./open-wbo -algorithm=4 clause.sat" ;
    // const string outputPath = "sat_result.txt" ;
    // string command = executable + " 2>&1 | tee " + outputPath ;
    cout << "Command: " << command << "\n" ;
    return command ; 
}

bool Router::readSolverResult(ifstream& inputFile, int iteration){
    string token ;
    string status ;
    string line ;
    vector<Variable> activeVariables ;

    while (inputFile >> token) {
        if (token == "c" || token == "o") {
            getline(inputFile, line) ; continue ;
        }

        if (token == "s") {
            getline(inputFile, status) ; continue ;
        }

        if (token != "v") {
            getline(inputFile, line) ; continue ;
        }

        int literal = 0 ;
        while (inputFile >> literal) {
            if (literal == 0) break ;
            const int variableID = abs(literal) ;
            auto it = _ID2Var.find(variableID) ;
            if (it == _ID2Var.end()) throw runtime_error("Unknown solver variable id: " + to_string(variableID)) ;
            Variable newVar = it->second ; newVar.negate = (literal < 0) ; 
            activeVariables.push_back(newVar) ;
        }
    }

    if (status.find("UNSATISFIABLE") != string::npos){
        return false ;
    }else if(status.find("OPTIMUM FOUND") == string::npos && status.find("SATISFIABLE") == string::npos){
        // throw runtime_error("Unexpected solver status:" + status) ;
        throw runtime_error("Time out but SATISFIABLE not found.") ;
    }

    for (const auto& [name, value] : _fixedVariableValues) {
        activeVariables.push_back(Variable{name, !value}) ;
    }

    // cout << "Iteration " << iteration << " active variables:\n" ;
    // for (const Variable& var : activeVariables) cout << var << "\n" ;

    for (Net& net : _nets) net.clear() ;
    _activeEdges = vector<vector<pair<Pin, Pin>>>(_numOfNets) ;

    for (const Variable& var : activeVariables) {
        if (var.negate) continue ;

        string edgeType ;
        int col = 0, row = 0, layer = 0, netId = 0 ;
        if (!_decodeEdgeVariable(var, edgeType, col, row, layer, netId)) continue ;

        Pin start{col, row, layer}, end{col, row, layer} ;
        _markGridPoint(col, row, layer, netId) ;
        if (edgeType == "A_h") {
            end = Pin{col + 1, row, layer} ;
            _markGridPoint(end.x, end.y, end.z, netId) ;
        } else if (edgeType == "A_v") {
            end = Pin{col, row + 1, layer} ;
            _markGridPoint(end.x, end.y, end.z, netId) ;
        } else if (edgeType == "A_via") {
            end = Pin{col, row, layer + 1} ;
            _markGridPoint(end.x, end.y, end.z, netId) ;
        }
        _activeEdges[netId].push_back({start, end}) ;
    }

    for (Net& net : _nets) _buildNetPathByBFS(net.id, net) ;

    return true ;
}

void Router::printRoutingResult(ofstream& outputFile){
    outputFile << "x_coors " << _xCoordinates.size() << "\n" ;
    for (size_t index = 0; index < _xCoordinates.size(); ++index) {
        if (index) outputFile << " " ;
        outputFile << _xCoordinates[index] ;
    }
    outputFile << "\n" ;

    outputFile << "y_coors " << _yCoordinates.size() << "\n" ;
    for (size_t index = 0; index < _yCoordinates.size(); ++index) {
        if (index) outputFile << " " ;
        outputFile << _yCoordinates[index] ;
    }
    outputFile << "\n\n" ;

    

    for (const Net& net : _nets) {
        outputFile << net.name << " " << net.size() << "\n" ;
        for (const Pin& pin : net) {
            const Pin gridIndex = _gridIndexOf(pin) ;
            outputFile << gridIndex.x << " " << gridIndex.y << " " << gridIndex.z << "\n" ;
        }
        outputFile << "\n" ;
    }

    _writeEdgeFile("clause.edge") ;
    _writeVariableIDFile("clause.var") ;
    cout << "total_cost " << _calculateRoutingCost() << "\n\n" ;
}
