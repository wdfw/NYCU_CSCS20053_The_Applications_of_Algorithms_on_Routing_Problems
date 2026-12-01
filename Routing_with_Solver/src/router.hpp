#pragma once 
#include <iostream>
#include <fstream>
#include <algorithm>
#include <utility>
#include <string>
#include <cassert>
#include <vector>
#include <set>
#include <map>
#include <queue>
#include <string>
#include <cmath>
#include <limits>
#include <sstream>
#include <chrono>
#include <iomanip>

#include "configuration.hpp"

struct Pin ;
struct Boundary ;
struct Net ;
struct Variable ;
struct Clause ;
class Router ;

enum Direction {
    LEFT,      // -X
    RIGHT,     // +X
    DOWN,      // -Y
    UP,        // +Y
    BACKWARD,  // -Z
    FORWARD    // +Z
} ;

std::ostream& operator<<(std::ostream& os, const Net& net) ;
std::ostream& operator<<(std::ostream& os, const Pin& pin) ;
std::ostream& operator<<(std::ostream& os, const Direction& dir) ;
std::ostream& operator<<(std::ostream& os, const Variable& var) ; 
std::ostream& operator<<(std::ostream& os, const Clause& clause) ;

struct Pin {
    int x = 0 ;
    int y = 0 ;
    int z = 0 ;
    Pin to(const Direction& dir) const ;
    Pin from(const Direction& dir) const ;
};

struct Net : public std::vector<Pin> {
    std::string name ;
    int id ; // id for index 
    Pin source ;
    Pin target ;
    bool isPinNode(int x, int y, int z) const ;
};

struct Boundary {
    Pin minCorner ; 
    Pin maxCorner ; 
    bool in(const Pin& pin) const ; 
};

struct Variable {
    std::string name ;
    bool negate = false ;
    bool operator<(const Variable& other) const ;
};

struct Clause {
    int cost ; 
    std::vector<Variable> summationTerms ; 
} ;

struct NetVariables{
    int nid ; 
    std::vector<bool> binStr ; 
    std::vector<std::vector<std::vector<Variable>>> varHorizontal ; // A_h_X_Y_Z_N, (X, Y, Z) is coordinate on grid
    std::vector<std::vector<std::vector<Variable>>> varVertical ; // A_v_X_Y_Z_N, (X, Y, Z) is coordinate on grid
    std::vector<std::vector<std::vector<Variable>>> varVia ; // A_via_X_Y_Z_N, (X, Y, Z) is coordinate on grid
    std::vector<Variable> incidentEdges(int x, int y, int z, int numOfCols, int numOfRows, int numOfLayers) const ;
};

class Router {
private:
    std::vector<std::vector<std::vector<int>>> _grids ; 

    std::vector<NetVariables> _netVariables ; 
    std::vector<std::vector<std::vector<std::vector<Variable>>>> _binVariable ; 
    std::map<Variable, int> _var2ID ; 
    std::map<int, Variable> _ID2Var ; 
    std::map<std::string, bool> _fixedVariableValues ;
    std::vector<std::vector<std::pair<Pin, Pin>>> _activeEdges ;

    std::vector<Net> _nets ; 

    Boundary _boundary ;
    std::vector<int> _xCoordinates, _yCoordinates ;

    int _callStatus = 0 ; // first call with pinOnly, others call with middle
    int _numOfNets ; 
    int _numOfCols ; 
    int _numOfRows ; 
    int _numOfLayers ; 
    int _minPitchSize ; 
    int _viaCost ; 
    int _hardWeight ; 
    int _codeLength ; 
    Configuration _config ; 
    std::chrono::steady_clock::time_point _startTime ;
    
    void _createCoordinates() ;

    void _createSoftClauses(std::vector<Clause>& clauses) ;
        void _wireLengthCostClauses(std::vector<Clause>& clauses) ;
        void _viaCostClauses(std::vector<Clause>& clauses) ;
        void _bendCostClauses(std::vector<Clause>& clauses) ;
        void _bboxPenaltyClauses(std::vector<Clause>& clauses) ;

    void _createHardClauses(std::vector<Clause>& clauses) ;
        void _occupyConstraint(const Configuration& config, std::vector<Clause>& clauses) ; 
        void _connectivityConstraint(const Configuration& config, std::vector<Clause>& clauses) ; 
        void _pinNodeContraint(std::vector<Clause>& clauses) ; 
        void _nonPinViaConstraint(std::vector<Clause>& clauses) ;
        void _netBoundingBoxConstraint(std::vector<Clause>& clauses, int expandRadiusX, int expandRadiusY) ;
        void _sparseGridConstraint(std::vector<Clause>& clauses, int trackStrideX, int trackStrideY) ;
        void _viaCountConstraint(std::vector<Clause>& clauses) ;
        void _detourConstraint(std::vector<Clause>& clauses) ;
    
    void _reduceRedundantClauses(const std::vector<Clause>& clauses, std::vector<Clause>& result) ; 
    void _createVariableIDs(const std::vector<Clause>& clauses) ;
    bool _decodeEdgeVariable(const Variable& var, std::string& edgeType, int& col, int& row, int& layer, int& netId) const ;
    void _markGridPoint(int col, int row, int layer, int netId) ;
    Pin _gridIndexOf(const Pin& pin) const ;
    void _buildNetPathByBFS(int netId, std::vector<Pin>& path) const ;
    int _calculateRoutingCost() const ;
    void _writeEdgeFile(const std::string& filename) const ;
    void _writeVariableIDFile(const std::string& filename) const ;

    int _getHardWeight() ;
public:
    Router() ;
    void readCircuitSpec(std::ifstream& inputFile);
    void generateGraph();
    std::string getSysCommand(int);
    void generateClauses(std::ofstream& outputFile) ; 
    bool readSolverResult(std::ifstream& inputFile, int);
    void printRoutingResult(std::ofstream& outputFile);
};
