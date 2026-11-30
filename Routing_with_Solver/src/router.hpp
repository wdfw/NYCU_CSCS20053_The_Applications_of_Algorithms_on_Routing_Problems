#ifndef ROUTER_HPP
#define ROUTER_HPP 1

#include <array>
#include <cstddef>
#include <fstream>
#include <map>
#include <string>
#include <vector>
#include <iostream>
#include <cmath>

class RouterParameters {
public:
    std::string specFileName;
    std::vector<int> xaxis;
    std::vector<int> yaxis;
    std::vector<char> xAxisHasPin;
    std::vector<char> yAxisHasPin;
    std::string simplificationMode = "none";
    int pinWindowK = 1;
    std::map<std::size_t, std::vector<int>> allowedLayersByNet;

    static std::vector<int> build_axis(int minCoor,
                                       int maxCoor,
                                       int pitch,
                                       const std::vector<int>& requiredCoors);
    static std::vector<int> build_axis2(int minCoor,
                                        int maxCoor,
                                        int pitch,
                                        const std::vector<int>& requiredCoors);
    static std::vector<int> build_axis(const std::vector<int>& axis,
                                       const std::vector<int>& requiredCoors);
    void assignLayerRestrict(const std::vector<std::size_t>& netIds,
                             const std::vector<std::vector<int>>& allowedLayers);
    void initialize(const std::string& fileName,
                    const std::array<int, 4>& boundary,
                    int minPitchSize,
                    const std::vector<int>& requiredXCoors,
                    const std::vector<int>& requiredYCoors);
};

class Router {
private:
    enum {
        EMPTY_NET = -1
    };

    struct Pin {
        int x = 0;
        int y = 0;
        int layer = 0;
    };

    struct Net {
        std::string name;
        Pin source;
        Pin target;
    };

    struct EdgeOccupancy {
        int xEdgeNet = EMPTY_NET;
        int yEdgeNet = EMPTY_NET;
        int viaEdgeNet = EMPTY_NET;
    };

    struct GraphNode {
        std::size_t xIndex = 0;
        std::size_t yIndex = 0;
        std::size_t layerIndex = 0;
    };

    struct GraphEdge {
        std::size_t fromNode = 0;
        std::size_t toNode = 0;
        int cost = 0;
    };

    typedef std::vector<std::vector<std::vector<int>>> PointOccupancyGrid;
    typedef std::vector<std::vector<std::vector<char>>> EdgeAvailabilityGrid;
    typedef std::vector<std::vector<std::vector<EdgeOccupancy>>> EdgeOccupancyGrid;
    typedef std::vector<std::vector<std::size_t>> AdjacencyList;
    typedef std::vector<std::vector<std::vector<std::vector<int>>>> GridVarIdTable;

    int _maxLayer = 0;
    int _minPitchSize = 0;
    int _viaCost = 0;
    int _codeLength = 0 ;
    std::array<int, 4> _boundary = {{0, 0, 0, 0}};
    RouterParameters _parameters;

    std::vector<int> _xCoors;
    std::vector<int> _yCoors;
    std::map<int, std::size_t> _xIndexByCoor;
    std::map<int, std::size_t> _yIndexByCoor;

    std::vector<Net> _nets;
    PointOccupancyGrid _pointOccupiedNet;
    PointOccupancyGrid _binEncodedNet;
    EdgeOccupancyGrid _edgeOccupiedNet;
    EdgeAvailabilityGrid _horEdgeAvailable;
    EdgeAvailabilityGrid _verEdgeAvailable;
    EdgeAvailabilityGrid _viaEdgeAvailable;
    std::vector<GraphNode> _graphNodes;
    std::vector<GraphEdge> _graphEdges;
    AdjacencyList _adjacentEdgeIds;
    std::vector<std::vector<Pin>> _routingPaths;

    GridVarIdTable _binStrIds;
    GridVarIdTable _horIds;
    GridVarIdTable _verIds;
    GridVarIdTable _viaIds;

    int _maxSatVarCount = 0;

    static std::vector<int> build_grid_coordinates(int minCoor,
                                                   int maxCoor,
                                                   int pitch,
                                                   const std::vector<int>& requiredCoors);
    static std::map<int, std::size_t> build_coordinate_index(const std::vector<int>& coors);
    void allocate_occupancy_grids();
    void clear_occupancy_grids();
    std::size_t get_node_id(std::size_t layerIndex, std::size_t xIndex, std::size_t yIndex) const;
    std::size_t get_pin_node_id(const Pin& pin) const;
    bool find_graph_edge_id(std::size_t fromNode, std::size_t toNode, std::size_t& edgeId) const;
    void add_graph_edge(std::size_t fromNode, std::size_t toNode, int cost);
    void mark_pin_occupancy(std::size_t netId, const Pin& pin);
    Pin get_node_pin(std::size_t nodeId) const;
    bool mark_node_occupancy(std::size_t netId, std::size_t nodeId);
    bool mark_edge_occupancy(std::size_t netId, std::size_t edgeId);
    bool build_path_from_selected_edges(std::size_t netId,
                                        const std::vector<char>& selectedEdges,
                                        std::vector<Pin>& path) const;
    bool selected_edges_satisfy_accept_condition(std::size_t netId,
                                                 const std::vector<char>& selectedEdges,
                                                 const std::vector<char>& selectedNodes,
                                                 std::vector<Pin>& path) const;
    std::vector<Pin> build_preview_path(const Net& net) const;
    int get_bit(unsigned int th, int net) const ;
public:
    Router() = default;
    void readCircuitSpec(std::ifstream& inputFile);
    void readCircuitSpec(std::ifstream& inputFile, const std::string& specFileName);
    void assignLayerRestrict(const std::vector<std::size_t>& netIds,
                             const std::vector<std::vector<int>>& allowedLayers);
    void generateGraph();
    std::string getSysCommand(int);
    void generateClauses(std::ofstream& outputFile);
    bool readSolverResult(std::ifstream& inputFile, int);
    bool validateAndReportRouting() const;
    void printRoutingResult(std::ofstream& outputFile);
};
#endif
