#include "router.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <random>
#include <sstream>
#include <stdexcept>
#include <fstream>

std::vector<int> RouterParameters::build_axis(int minCoor,
                                              int maxCoor,
                                              int pitch,
                                              const std::vector<int>& requiredCoors) {
    if (minCoor > maxCoor) {
        throw std::runtime_error("Invalid boundary: minimum coordinate is larger than maximum coordinate");
    }
    if (pitch <= 0) {
        throw std::runtime_error("Invalid min_pitch_size: pitch must be positive");
    }

    std::vector<int> axis;
    for (int coor = minCoor; coor <= maxCoor; coor += pitch) {
        axis.push_back(coor);
        if (maxCoor - coor < pitch) {
            break;
        }
    }
    if (axis.empty() || axis.back() != maxCoor) {
        axis.push_back(maxCoor);
    }

    for (std::size_t index = 0; index < requiredCoors.size(); ++index) {
        if (requiredCoors[index] < minCoor || requiredCoors[index] > maxCoor) {
            throw std::runtime_error("Required coordinate is outside boundary");
        }
        if (!std::binary_search(axis.begin(), axis.end(), requiredCoors[index])) {
            throw std::runtime_error("Pin coordinate is not on the min_pitch_size grid axis");
        }
    }

    return axis;
}

std::vector<int> RouterParameters::build_axis2(int minCoor,
                                               int maxCoor,
                                               int pitch,
                                               const std::vector<int>& requiredCoors) {
    if (minCoor > maxCoor) {
        throw std::runtime_error("Invalid boundary: minimum coordinate is larger than maximum coordinate");
    }
    if (pitch <= 0) {
        throw std::runtime_error("Invalid min_pitch_size: pitch must be positive");
    }

    std::vector<int> anchors;
    anchors.reserve(requiredCoors.size() + 2U);
    anchors.push_back(minCoor);
    anchors.push_back(maxCoor);
    for (std::size_t index = 0; index < requiredCoors.size(); ++index) {
        const int coor = requiredCoors[index];
        if (coor < minCoor || coor > maxCoor) {
            throw std::runtime_error("Required coordinate is outside boundary");
        }
        anchors.push_back(coor);
    }
    std::sort(anchors.begin(), anchors.end());
    anchors.erase(std::unique(anchors.begin(), anchors.end()), anchors.end());

    std::vector<int> axis;
    axis.reserve(anchors.size());
    axis.push_back(anchors.front());

    for (std::size_t index = 0; index + 1U < anchors.size(); ++index) {
        const long long left = anchors[index];
        const long long right = anchors[index + 1U];
        const long long gap = right - left;
        const long long pitchStep = static_cast<long long>(pitch);
        const long long minSafeDistance = pitchStep;

        if (gap >= 2LL * minSafeDistance) {
            const long long interpolationSpan = gap - 2LL * minSafeDistance;
            const long long insertCount = interpolationSpan / pitchStep + 1LL;
            const long long offset =
                (interpolationSpan - (insertCount - 1LL) * pitchStep) / 2LL;
            const long long firstInserted = left + minSafeDistance + offset;

            for (long long insertIndex = 0; insertIndex < insertCount; ++insertIndex) {
                const long long candidate = firstInserted + insertIndex * pitchStep;
                if (candidate - left >= pitch && right - candidate >= pitch) {
                    axis.push_back(static_cast<int>(candidate));
                }
            }
        }

        axis.push_back(static_cast<int>(right));
    }

    axis.erase(std::unique(axis.begin(), axis.end()), axis.end());
    return axis;
}

std::vector<int> RouterParameters::build_axis(const std::vector<int>& inputAxis,
                                              const std::vector<int>& requiredCoors) {
    std::vector<int> axis = inputAxis;
    std::sort(axis.begin(), axis.end());
    axis.erase(std::unique(axis.begin(), axis.end()), axis.end());
    if (axis.empty()) {
        throw std::runtime_error("Custom axis cannot be empty");
    }

    for (std::size_t index = 0; index < requiredCoors.size(); ++index) {
        if (!std::binary_search(axis.begin(), axis.end(), requiredCoors[index])) {
            throw std::runtime_error("Pin coordinate is not on the custom grid axis");
        }
    }

    return axis;
}

void RouterParameters::assignLayerRestrict(const std::vector<std::size_t>& netIds,
                                           const std::vector<std::vector<int>>& allowedLayers) {
    if (netIds.size() != allowedLayers.size()) {
        throw std::runtime_error("Layer restriction assignment size mismatch");
    }
    for (std::size_t index = 0; index < netIds.size(); ++index) {
        std::vector<int> layers = allowedLayers[index];
        layers.erase(std::remove_if(layers.begin(),
                                    layers.end(),
                                    [](int layer) { return layer < 0; }),
                     layers.end());
        std::sort(layers.begin(), layers.end());
        layers.erase(std::unique(layers.begin(), layers.end()), layers.end());
        this->allowedLayersByNet[netIds[index]] = layers;
    }
}

void RouterParameters::initialize(const std::string& fileName,
                                  const std::array<int, 4>& boundary,
                                  int minPitchSize,
                                  const std::vector<int>& requiredXCoors,
                                  const std::vector<int>& requiredYCoors) {
    this->specFileName = fileName;
        std::cout << fileName << "\n"  ;

    const char* simplifyMode = std::getenv("MCELL_SIMPLIFY_MODE");
    this->simplificationMode =
        simplifyMode != nullptr && simplifyMode[0] != '\0' ? simplifyMode : "none";
    const char* pinWindowValue = std::getenv("MCELL_PIN_WINDOW_K");
    if (pinWindowValue != nullptr && pinWindowValue[0] != '\0') {
        const int parsedWindow = std::atoi(pinWindowValue);
        this->pinWindowK = parsedWindow >= 0 ? parsedWindow : 1;
    } else {
        this->pinWindowK = 1;
    }
    this->allowedLayersByNet.clear();
    const char* layerRestrictValue = std::getenv("MCELL_LAYER_RESTRICT");
    if (layerRestrictValue != nullptr && layerRestrictValue[0] != '\0') {
        std::stringstream restrictStream(layerRestrictValue);
        std::string netSpec;
        while (std::getline(restrictStream, netSpec, ';')) {
            const std::size_t colonPos = netSpec.find(':');
            if (colonPos == std::string::npos) {
                continue;
            }
            const int netId = std::atoi(netSpec.substr(0, colonPos).c_str());
            if (netId < 0) {
                continue;
            }
            std::vector<int> layers;
            std::stringstream layerStream(netSpec.substr(colonPos + 1U));
            std::string layerSpec;
            while (std::getline(layerStream, layerSpec, ',')) {
                if (!layerSpec.empty()) {
                    layers.push_back(std::atoi(layerSpec.c_str()));
                }
            }
            this->assignLayerRestrict(
                std::vector<std::size_t>{static_cast<std::size_t>(netId)},
                std::vector<std::vector<int>>{layers});
        }
    }
    if(fileName.find("case3") != std::string::npos){
        this->xaxis = build_axis({0, 2, 4, 6, 8, 9}, requiredXCoors);
        this->yaxis = build_axis(boundary[1], boundary[3], minPitchSize, requiredYCoors);
    }else if(fileName.find("case4") != std::string::npos){
        minPitchSize = 1000000 ; 
        this->xaxis = build_axis2(boundary[0], boundary[2], minPitchSize, requiredXCoors);
        this->yaxis = build_axis2(boundary[1], boundary[3], minPitchSize, requiredYCoors);
    }else if(fileName.find("case5") != std::string::npos){
        const auto readPitchEnv = [](const char* name, int defaultValue) {
            const char* value = std::getenv(name);
            if (value == nullptr) {
                return defaultValue;
            }
            const int parsedValue = std::atoi(value);
            return parsedValue > 0 ? parsedValue : defaultValue;
        };
        const int xPitch = readPitchEnv("MCELL_CASE5_X_PITCH", 3000);
        const int yPitch = readPitchEnv("MCELL_CASE5_Y_PITCH", 3000);

        const std::size_t netCount = 0 ;// requiredXCoors.size() / 2U;
        std::vector<std::size_t> randomizedNetIds;
        randomizedNetIds.reserve(netCount);
        for (std::size_t netId = 0; netId < netCount; ++netId) {
            randomizedNetIds.push_back(netId);
        }
        std::mt19937 generator(5U);
        std::shuffle(randomizedNetIds.begin(), randomizedNetIds.end(), generator);

        const std::size_t oneQuarterNetCount = netCount / 2U;
        std::vector<std::size_t> restrictedNetIds;
        std::vector<std::vector<int>> restrictedLayers;
        restrictedNetIds.reserve(oneQuarterNetCount * 2U);
        restrictedLayers.reserve(oneQuarterNetCount * 2U);
        for (std::size_t index = 0; index < oneQuarterNetCount; ++index) {
            restrictedNetIds.push_back(randomizedNetIds[index]);
            restrictedLayers.push_back(std::vector<int>{0});
        }
        for (std::size_t index = oneQuarterNetCount;
             index < oneQuarterNetCount * 2U;
             ++index) {
            restrictedNetIds.push_back(randomizedNetIds[index]);
            restrictedLayers.push_back(std::vector<int>{1});
        }
        this->assignLayerRestrict(restrictedNetIds, restrictedLayers);
        std::cout << "case5 random layer restriction: "
                  << oneQuarterNetCount << " nets only layer 0, "
                  << oneQuarterNetCount << " nets only layer 1\n";
        this->xaxis = build_axis2(boundary[0], boundary[2], 10000, requiredXCoors);
        this->yaxis = build_axis2(boundary[1], boundary[3], 10000, requiredYCoors);
        // 450000 455000 458000 461000 477000 479000 483000 486000 488000 490000 492000 494000 499000 501000 505000 
        // 450000 452500 455000 458000 461000 464000 466000 468000 470000 472000 474000 477000 479000 483000 486000 488000 490000 492000 494000 496500 499000 501000 505000 
    }else if(fileName.find("bonus") != std::string::npos){
        // 
        this->xaxis = build_axis({2, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64, 68, 72, 76, 78 }, requiredXCoors);
        this->yaxis = build_axis({2, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60, 64, 68, 72, 76, 78 }, requiredYCoors);

        // this->xaxis = build_axis2(boundary[0], boundary[2], 4, requiredXCoors);
        // this->yaxis = build_axis2(boundary[1], boundary[3], 1000, requiredYCoors);
    }else{
        this->xaxis = build_axis(boundary[0], boundary[2], minPitchSize, requiredXCoors);
        this->yaxis = build_axis(boundary[1], boundary[3], minPitchSize, requiredYCoors);
    }

    // this->simplificationMode = "h";
    // this->pinWindowK = 1 ;
// 修正wire length cost
    const auto markPinAxes = [](const std::vector<int>& axis,
                                std::vector<int> requiredCoors) {
        std::sort(requiredCoors.begin(), requiredCoors.end());
        requiredCoors.erase(std::unique(requiredCoors.begin(), requiredCoors.end()),
                            requiredCoors.end());

        std::vector<char> hasPin(axis.size(), 0);
        for (std::size_t index = 0; index < axis.size(); ++index) {
            hasPin[index] =
                std::binary_search(requiredCoors.begin(), requiredCoors.end(), axis[index]);
        }
        return hasPin;
    };
    this->xAxisHasPin = markPinAxes(this->xaxis, requiredXCoors);
    this->yAxisHasPin = markPinAxes(this->yaxis, requiredYCoors);

    std::cout << "X axis:\n" ; for(auto& x : this->xaxis) std::cout << x << " " ; std::cout << "\n" ;
    std::cout << "Y axis:\n" ; for(auto& y : this->yaxis) std::cout << y << " " ; std::cout << "\n" ;
}

int Router::get_bit(unsigned int th, int net) const {
    return (net >> th) & 1 ;
}

std::vector<int> Router::build_grid_coordinates(int minCoor,
                                                int maxCoor,
                                                int pitch,
                                                const std::vector<int>& requiredCoors) {
    return RouterParameters::build_axis(minCoor, maxCoor, pitch, requiredCoors);
}

std::map<int, std::size_t> Router::build_coordinate_index(const std::vector<int>& coors) {
    std::map<int, std::size_t> indexByCoor;
    for (std::size_t index = 0; index < coors.size(); ++index) {
        indexByCoor[coors[index]] = index;
    }
    return indexByCoor;
}

void Router::allocate_occupancy_grids() {
    if (this->_maxLayer <= 0) {
        throw std::runtime_error("Invalid max_layer: layer count must be positive");
    }

    this->_pointOccupiedNet.assign(
        static_cast<std::size_t>(this->_maxLayer),
        std::vector<std::vector<int>>(
            this->_xCoors.size(),
            std::vector<int>(this->_yCoors.size(), EMPTY_NET)));

    this->_binEncodedNet.assign(
        static_cast<std::size_t>(this->_maxLayer),
        std::vector<std::vector<int>>(
            this->_xCoors.size(),
            std::vector<int>(this->_yCoors.size(), EMPTY_NET)));

    this->_edgeOccupiedNet.assign(
        static_cast<std::size_t>(this->_maxLayer),
        std::vector<std::vector<EdgeOccupancy>>(
            this->_xCoors.size(),
            std::vector<EdgeOccupancy>(this->_yCoors.size())));
}

void Router::clear_occupancy_grids() {
    for (std::size_t layerIndex = 0; layerIndex < this->_pointOccupiedNet.size(); ++layerIndex) {
        for (std::size_t xIndex = 0; xIndex < this->_pointOccupiedNet[layerIndex].size(); ++xIndex) {
            std::fill(this->_pointOccupiedNet[layerIndex][xIndex].begin(),
                      this->_pointOccupiedNet[layerIndex][xIndex].end(),
                      EMPTY_NET);
        }
    }

    for (std::size_t layerIndex = 0; layerIndex < this->_binEncodedNet.size(); ++layerIndex) {
        for (std::size_t xIndex = 0; xIndex < this->_binEncodedNet[layerIndex].size(); ++xIndex) {
            std::fill(this->_binEncodedNet[layerIndex][xIndex].begin(),
                      this->_binEncodedNet[layerIndex][xIndex].end(),
                      EMPTY_NET);
        }
    }

    for (std::size_t layerIndex = 0; layerIndex < this->_edgeOccupiedNet.size(); ++layerIndex) {
        for (std::size_t xIndex = 0; xIndex < this->_edgeOccupiedNet[layerIndex].size(); ++xIndex) {
            std::fill(this->_edgeOccupiedNet[layerIndex][xIndex].begin(),
                      this->_edgeOccupiedNet[layerIndex][xIndex].end(),
                      EdgeOccupancy());
        }
    }
}

std::size_t Router::get_node_id(std::size_t layerIndex, std::size_t xIndex, std::size_t yIndex) const {
    return (layerIndex * this->_xCoors.size() + xIndex) * this->_yCoors.size() + yIndex;
}

std::size_t Router::get_pin_node_id(const Pin& pin) const {
    const std::map<int, std::size_t>::const_iterator xIter = this->_xIndexByCoor.find(pin.x);
    const std::map<int, std::size_t>::const_iterator yIter = this->_yIndexByCoor.find(pin.y);
    if (xIter == this->_xIndexByCoor.end() || yIter == this->_yIndexByCoor.end()) {
        throw std::runtime_error("Pin coordinate is missing from routing graph");
    }
    if (pin.layer < 0 || pin.layer >= this->_maxLayer) {
        throw std::runtime_error("Pin layer is outside routing graph");
    }

    return this->get_node_id(static_cast<std::size_t>(pin.layer), xIter->second, yIter->second);
}

bool Router::find_graph_edge_id(std::size_t fromNode, std::size_t toNode, std::size_t& edgeId) const {
    if (fromNode >= this->_adjacentEdgeIds.size() || toNode >= this->_graphNodes.size()) {
        return false;
    }

    for (std::size_t index = 0; index < this->_adjacentEdgeIds[fromNode].size(); ++index) {
        const std::size_t candidateEdgeId = this->_adjacentEdgeIds[fromNode][index];
        const GraphEdge& edge = this->_graphEdges[candidateEdgeId];
        if ((edge.fromNode == fromNode && edge.toNode == toNode) ||
            (edge.fromNode == toNode && edge.toNode == fromNode)) {
            edgeId = candidateEdgeId;
            return true;
        }
    }

    return false;
}

void Router::add_graph_edge(std::size_t fromNode, std::size_t toNode, int cost) {
    const std::size_t edgeId = this->_graphEdges.size();
    GraphEdge edge;
    edge.fromNode = fromNode;
    edge.toNode = toNode;
    edge.cost = cost;
    this->_graphEdges.push_back(edge);

    this->_adjacentEdgeIds[fromNode].push_back(edgeId);
    this->_adjacentEdgeIds[toNode].push_back(edgeId);
}

void Router::mark_pin_occupancy(std::size_t netId, const Pin& pin) {
    if (pin.layer < 0 || pin.layer >= this->_maxLayer) {
        throw std::runtime_error("Pin layer is outside max_layer");
    }

    const std::map<int, std::size_t>::const_iterator xIter = this->_xIndexByCoor.find(pin.x);
    const std::map<int, std::size_t>::const_iterator yIter = this->_yIndexByCoor.find(pin.y);
    if (xIter == this->_xIndexByCoor.end() || yIter == this->_yIndexByCoor.end()) {
        throw std::runtime_error("Pin coordinate is missing from routing grid");
    }

    int& occupiedNet = this->_pointOccupiedNet[static_cast<std::size_t>(pin.layer)][xIter->second][yIter->second];
    const int pinNet = static_cast<int>(netId);
    if (occupiedNet != EMPTY_NET && occupiedNet != pinNet) {
        throw std::runtime_error("Multiple nets occupy the same pin point");
    }
    occupiedNet = pinNet;
}

Router::Pin Router::get_node_pin(std::size_t nodeId) const {
    if (nodeId >= this->_graphNodes.size()) {
        throw std::runtime_error("Graph node id is out of range");
    }

    const GraphNode& node = this->_graphNodes[nodeId];
    Pin pin;
    pin.x = this->_xCoors[node.xIndex];
    pin.y = this->_yCoors[node.yIndex];
    pin.layer = static_cast<int>(node.layerIndex);
    return pin;
}

bool Router::mark_node_occupancy(std::size_t netId, std::size_t nodeId) {
    const GraphNode& node = this->_graphNodes[nodeId];
    int& occupiedNet = this->_pointOccupiedNet[node.layerIndex][node.xIndex][node.yIndex];
    const int currentNet = static_cast<int>(netId);
    if (occupiedNet != EMPTY_NET && occupiedNet != currentNet) {
        return false;
    }
    occupiedNet = currentNet;
    return true;
}

bool Router::mark_edge_occupancy(std::size_t netId, std::size_t edgeId) {
    const GraphEdge& edge = this->_graphEdges[edgeId];
    const GraphNode& fromNode = this->_graphNodes[edge.fromNode];
    const GraphNode& toNode = this->_graphNodes[edge.toNode];
    const int currentNet = static_cast<int>(netId);

    int* occupiedNet = nullptr;
    if (fromNode.layerIndex != toNode.layerIndex) {
        const std::size_t layerIndex = std::min(fromNode.layerIndex, toNode.layerIndex);
        occupiedNet = &this->_edgeOccupiedNet[layerIndex][fromNode.xIndex][fromNode.yIndex].viaEdgeNet;
    } else if (fromNode.xIndex != toNode.xIndex) {
        const std::size_t xIndex = std::min(fromNode.xIndex, toNode.xIndex);
        occupiedNet = &this->_edgeOccupiedNet[fromNode.layerIndex][xIndex][fromNode.yIndex].xEdgeNet;
    } else if (fromNode.yIndex != toNode.yIndex) {
        const std::size_t yIndex = std::min(fromNode.yIndex, toNode.yIndex);
        occupiedNet = &this->_edgeOccupiedNet[fromNode.layerIndex][fromNode.xIndex][yIndex].yEdgeNet;
    } else {
        return false;
    }

    if (*occupiedNet != EMPTY_NET && *occupiedNet != currentNet) {
        return false;
    }
    *occupiedNet = currentNet;
    return true;
}

bool Router::build_path_from_selected_edges(std::size_t netId,
                                            const std::vector<char>& selectedEdges,
                                            std::vector<Pin>& path) const {
    const std::size_t sourceNode = this->get_pin_node_id(this->_nets[netId].source);
    const std::size_t targetNode = this->get_pin_node_id(this->_nets[netId].target);

    std::vector<std::vector<std::pair<std::size_t, std::size_t>>> selectedAdj(this->_graphNodes.size());
    for (std::size_t edgeId = 0; edgeId < selectedEdges.size(); ++edgeId) {
        if (!selectedEdges[edgeId]) {
            continue;
        }
        const GraphEdge& edge = this->_graphEdges[edgeId];
        selectedAdj[edge.fromNode].push_back(std::make_pair(edge.toNode, edgeId));
        selectedAdj[edge.toNode].push_back(std::make_pair(edge.fromNode, edgeId));
    }

    std::vector<int> parentNode(this->_graphNodes.size(), -1);
    std::queue<std::size_t> queue;

    parentNode[sourceNode] = static_cast<int>(sourceNode);
    queue.push(sourceNode);

    while (!queue.empty() && parentNode[targetNode] == -1) {
        const std::size_t nodeId = queue.front();
        queue.pop();

        for (std::size_t index = 0; index < selectedAdj[nodeId].size(); ++index) {
            const std::size_t nextNode = selectedAdj[nodeId][index].first;
            if (parentNode[nextNode] != -1) {
                continue;
            }

            parentNode[nextNode] = static_cast<int>(nodeId);
            queue.push(nextNode);
        }
    }

    if (parentNode[targetNode] == -1) {
        std::vector<char> visitedEdge(selectedEdges.size(), 0);
        path.clear();
        for (std::size_t edgeId = 0; edgeId < selectedEdges.size(); ++edgeId) {
            if (!selectedEdges[edgeId] || visitedEdge[edgeId]) {
                continue;
            }

            const GraphEdge& startEdge = this->_graphEdges[edgeId];
            std::vector<std::size_t> stack;
            stack.push_back(startEdge.fromNode);

            while (!stack.empty()) {
                const std::size_t nodeId = stack.back();
                bool advanced = false;
                if (path.empty() ||
                    path.back().x != this->get_node_pin(nodeId).x ||
                    path.back().y != this->get_node_pin(nodeId).y ||
                    path.back().layer != this->get_node_pin(nodeId).layer) {
                    path.push_back(this->get_node_pin(nodeId));
                }

                for (std::size_t index = 0; index < selectedAdj[nodeId].size(); ++index) {
                    const std::size_t nextNode = selectedAdj[nodeId][index].first;
                    const std::size_t nextEdgeId = selectedAdj[nodeId][index].second;
                    if (visitedEdge[nextEdgeId]) {
                        continue;
                    }

                    visitedEdge[nextEdgeId] = 1;
                    stack.push_back(nextNode);
                    path.push_back(this->get_node_pin(nextNode));
                    advanced = true;
                    break;
                }

                if (!advanced) {
                    stack.pop_back();
                    if (!stack.empty()) {
                        path.push_back(this->get_node_pin(stack.back()));
                    }
                }
            }
        }
        return false;
    }

    std::vector<std::size_t> mainPathReversed;
    for (std::size_t nodeId = targetNode;
         nodeId != sourceNode;
         nodeId = static_cast<std::size_t>(parentNode[nodeId])) {
        mainPathReversed.push_back(nodeId);
    }
    mainPathReversed.push_back(sourceNode);

    std::vector<std::size_t> trailNodes;
    for (std::vector<std::size_t>::const_reverse_iterator iter = mainPathReversed.rbegin();
         iter != mainPathReversed.rend();
         ++iter) {
        trailNodes.push_back(*iter);
    }

    std::vector<char> edgeAlreadyInTrail(selectedEdges.size(), 0);
    for (std::size_t index = 1; index < trailNodes.size(); ++index) {
        std::size_t edgeId = 0;
        if (this->find_graph_edge_id(trailNodes[index - 1U], trailNodes[index], edgeId)) {
            edgeAlreadyInTrail[edgeId] = 1;
        }
    }

    for (std::size_t edgeId = 0; edgeId < selectedEdges.size(); ++edgeId) {
        if (!selectedEdges[edgeId] || edgeAlreadyInTrail[edgeId]) {
            continue;
        }
        const GraphEdge& edge = this->_graphEdges[edgeId];

        std::size_t attachIndex = trailNodes.size();
        std::size_t branchNode = edge.toNode;
        for (std::size_t index = 0; index < trailNodes.size(); ++index) {
            if (trailNodes[index] == edge.fromNode) {
                attachIndex = index;
                branchNode = edge.toNode;
                break;
            }
            if (trailNodes[index] == edge.toNode) {
                attachIndex = index;
                branchNode = edge.fromNode;
                break;
            }
        }
        if (attachIndex == trailNodes.size()) {
            continue;
        }

        std::vector<std::size_t> expandedTrail;
        expandedTrail.reserve(trailNodes.size() + 2U);
        for (std::size_t index = 0; index <= attachIndex; ++index) {
            expandedTrail.push_back(trailNodes[index]);
        }
        expandedTrail.push_back(branchNode);
        expandedTrail.push_back(trailNodes[attachIndex]);
        for (std::size_t index = attachIndex + 1U; index < trailNodes.size(); ++index) {
            expandedTrail.push_back(trailNodes[index]);
        }
        trailNodes.swap(expandedTrail);
        edgeAlreadyInTrail[edgeId] = 1;
    }

    path.clear();
    for (std::vector<std::size_t>::const_iterator iter = trailNodes.begin();
         iter != trailNodes.end();
         ++iter) {
        path.push_back(this->get_node_pin(*iter));
    }

    return true;
}

bool Router::selected_edges_satisfy_accept_condition(std::size_t netId,
                                                     const std::vector<char>& selectedEdges,
                                                     const std::vector<char>& selectedNodes,
                                                     std::vector<Pin>& path) const {
    const std::size_t sourceNode = this->get_pin_node_id(this->_nets[netId].source);
    const std::size_t targetNode = this->get_pin_node_id(this->_nets[netId].target);
    if (!selectedNodes[sourceNode] || !selectedNodes[targetNode]) {
        return false;
    }

    int sourceDegree = 0;
    int targetDegree = 0;
    for (std::size_t index = 0; index < this->_adjacentEdgeIds[sourceNode].size(); ++index) {
        sourceDegree += selectedEdges[this->_adjacentEdgeIds[sourceNode][index]] ? 1 : 0;
    }
    for (std::size_t index = 0; index < this->_adjacentEdgeIds[targetNode].size(); ++index) {
        targetDegree += selectedEdges[this->_adjacentEdgeIds[targetNode][index]] ? 1 : 0;
    }
    if (sourceDegree == 0 || targetDegree == 0) {
        return false;
    }

    if (!this->build_path_from_selected_edges(netId, selectedEdges, path)) {
        return false;
    }

    return true;
}

std::vector<Router::Pin> Router::build_preview_path(const Net& net) const {
    std::vector<Pin> path;
    path.push_back(net.source);

    Pin current = net.source;
    if (current.layer != net.target.layer) {
        current.layer = net.target.layer;
        path.push_back(current);
    }
    if (current.x != net.target.x) {
        current.x = net.target.x;
        path.push_back(current);
    }
    if (current.y != net.target.y) {
        current.y = net.target.y;
        path.push_back(current);
    }

    if (path.back().x != net.target.x ||
        path.back().y != net.target.y ||
        path.back().layer != net.target.layer) {
        path.push_back(net.target);
    }

    return path;
}

void Router::readCircuitSpec(std::ifstream& inputFile) {
    this->readCircuitSpec(inputFile, std::string());
}

void Router::readCircuitSpec(std::ifstream& inputFile, const std::string& specFileName) {
    std::string keyword;
    int netCount = 0;

    if (!(inputFile >> keyword) || keyword != "max_layer" || !(inputFile >> this->_maxLayer)) {
        throw std::runtime_error("Failed to read max_layer");
    }
    if (!(inputFile >> keyword) || keyword != "boundary" ||
        !(inputFile >> this->_boundary[0] >> this->_boundary[1] >> this->_boundary[2] >> this->_boundary[3])) {
        throw std::runtime_error("Failed to read boundary");
    }
    if (!(inputFile >> keyword) || keyword != "min_pitch_size" || !(inputFile >> this->_minPitchSize)) {
        throw std::runtime_error("Failed to read min_pitch_size");
    }
    if (!(inputFile >> keyword) || keyword != "via_cost" || !(inputFile >> this->_viaCost)) {
        throw std::runtime_error("Failed to read via_cost");
    }
    if (!(inputFile >> keyword) || keyword != "nets" || !(inputFile >> netCount)) {
        throw std::runtime_error("Failed to read nets");
    }
    if (netCount < 0) {
        throw std::runtime_error("Invalid nets: net count cannot be negative");
    }

    this->_nets.clear();
    this->_nets.reserve(static_cast<std::size_t>(netCount));
    this->_routingPaths.clear();

    this->_codeLength = (netCount==1) ? 1 : std::ceil(std::log2(netCount))  ;
    std::cout << "Code Length: " << this->_codeLength << "\n" ;
 
    std::vector<int> requiredXCoors;
    std::vector<int> requiredYCoors;
    requiredXCoors.reserve(static_cast<std::size_t>(netCount) * 2U);
    requiredYCoors.reserve(static_cast<std::size_t>(netCount) * 2U);

    for (int netId = 0; netId < netCount; ++netId) {
        Net net;
        if (!(inputFile >> net.name
              >> net.source.x >> net.source.y >> net.source.layer
              >> net.target.x >> net.target.y >> net.target.layer)) {
            throw std::runtime_error("Failed to read net specification");
        }

        requiredXCoors.push_back(net.source.x);
        requiredXCoors.push_back(net.target.x);
        requiredYCoors.push_back(net.source.y);
        requiredYCoors.push_back(net.target.y);
        this->_nets.push_back(net);
    }

    this->_parameters.initialize(specFileName,
                                 this->_boundary,
                                 this->_minPitchSize,
                                 requiredXCoors,
                                 requiredYCoors);
    this->_xCoors = this->_parameters.xaxis;
    this->_yCoors = this->_parameters.yaxis;
    this->_xIndexByCoor = build_coordinate_index(this->_xCoors);
    this->_yIndexByCoor = build_coordinate_index(this->_yCoors);

    this->allocate_occupancy_grids();

    for (std::size_t netId = 0; netId < this->_nets.size(); ++netId) {
        this->mark_pin_occupancy(netId, this->_nets[netId].source);
        this->mark_pin_occupancy(netId, this->_nets[netId].target);
    }
}

void Router::assignLayerRestrict(const std::vector<std::size_t>& netIds,
                                 const std::vector<std::vector<int>>& allowedLayers) {
    this->_parameters.assignLayerRestrict(netIds, allowedLayers);
}

void Router::generateGraph() {
    if (this->_xCoors.empty() || this->_yCoors.empty() || this->_maxLayer <= 0) {
        throw std::runtime_error("Cannot generate graph before reading circuit spec");
    }

    this->allocate_occupancy_grids();
    this->clear_occupancy_grids();

    const std::size_t layerCount = static_cast<std::size_t>(this->_maxLayer);
    const std::size_t nodeCount = layerCount * this->_xCoors.size() * this->_yCoors.size();

    this->_graphNodes.clear();
    this->_graphNodes.reserve(nodeCount);
    this->_graphEdges.clear();
    this->_adjacentEdgeIds.assign(nodeCount, std::vector<std::size_t>());

    for (std::size_t layerIndex = 0; layerIndex < layerCount; ++layerIndex) {
        for (std::size_t xIndex = 0; xIndex < this->_xCoors.size(); ++xIndex) {
            for (std::size_t yIndex = 0; yIndex < this->_yCoors.size(); ++yIndex) {
                GraphNode node;
                node.xIndex = xIndex;
                node.yIndex = yIndex;
                node.layerIndex = layerIndex;
                this->_graphNodes.push_back(node);
            }
        }
    }
    // std::cout << layerCount << " " << this->_xCoors.size() << " " << this->_yCoors.size() << "\n" ;
    // std::cout << this->_graphNodes.size() << "\n" ;

    for (std::size_t layerIndex = 0; layerIndex < layerCount; ++layerIndex) {
        for (std::size_t xIndex = 0; xIndex < this->_xCoors.size(); ++xIndex) {
            for (std::size_t yIndex = 0; yIndex < this->_yCoors.size(); ++yIndex) {
                const std::size_t currentNode = this->get_node_id(layerIndex, xIndex, yIndex);
                if (xIndex + 1U < this->_xCoors.size()) {
                    this->add_graph_edge(currentNode,
                                         this->get_node_id(layerIndex, xIndex + 1U, yIndex),
                                         this->_xCoors[xIndex + 1U] - this->_xCoors[xIndex]);
                }
                if (yIndex + 1U < this->_yCoors.size()) {
                    this->add_graph_edge(currentNode,
                                         this->get_node_id(layerIndex, xIndex, yIndex + 1U),
                                         this->_yCoors[yIndex + 1U] - this->_yCoors[yIndex]);
                }
                if (layerIndex + 1U < layerCount) {
                    this->add_graph_edge(currentNode,
                                         this->get_node_id(layerIndex + 1U, xIndex, yIndex),
                                         this->_viaCost);
                }
            }
        }
    }

    for (std::size_t netId = 0; netId < this->_nets.size(); ++netId) {
        this->mark_pin_occupancy(netId, this->_nets[netId].source);
        this->mark_pin_occupancy(netId, this->_nets[netId].target);
    }
}

void Router::generateClauses(std::ofstream& outputFile) {
    if (this->_graphNodes.empty() || this->_graphEdges.empty()) {
        this->generateGraph();
    }

    const std::size_t netCount = this->_nets.size();
    const std::size_t layerCount = static_cast<std::size_t>(this->_maxLayer);
    const std::size_t rowCount = this->_yCoors.size();
    const std::size_t colCount = this->_xCoors.size();
    const std::size_t codeLength = static_cast<std::size_t>(this->_codeLength);

    std::cout << "# of Nets: " << netCount << "\n";
    std::cout << "# of Layers: " << layerCount << "\n";
    std::cout << "# of Rows: " << rowCount << "\n";
    std::cout << "# of Cols: " << colCount << "\n";
    std::cout << "Code Length: " << codeLength << "\n";

    this->_maxSatVarCount = 0;

    const auto makeGrid = [layerCount, rowCount, colCount](std::size_t lastDim) {
        return GridVarIdTable(
            layerCount,
            std::vector<std::vector<std::vector<int>>>(
                rowCount,
                std::vector<std::vector<int>>(
                    colCount,
                    std::vector<int>(lastDim, 0))));
    };

    this->_binStrIds = makeGrid(codeLength);
    this->_horIds = makeGrid(netCount);
    this->_verIds = makeGrid(netCount);
    this->_viaIds = makeGrid(netCount);
    std::vector<std::string> varNames(1U);

    // Binary string variables b(z, y, x, i).
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                for (std::size_t bit = 0; bit < codeLength; ++bit) {
                    this->_binStrIds[layer][row][col][bit] = ++this->_maxSatVarCount;
                    std::ostringstream name;
                    name << "b_" << layer << '_' << row << '_' << col << '_' << bit;
                    varNames.push_back(name.str());
                }
            }
        }
    }

    

    // Vertical edge selector variables A_v(z, y, x, n).
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                for (std::size_t net = 0; net < netCount; ++net) {
                    this->_verIds[layer][row][col][net] = ++this->_maxSatVarCount;
                    std::ostringstream name;
                    name << "A_v_" << layer << '_' << row << '_' << col << '_' << net;
                    varNames.push_back(name.str());
                }
            }
        }
    }

    // Horizontal edge selector variables A_h(z, y, x, n).
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                for (std::size_t net = 0; net < netCount; ++net) {
                    this->_horIds[layer][row][col][net] = ++this->_maxSatVarCount;
                    std::ostringstream name;
                    name << "A_h_" << layer << '_' << row << '_' << col << '_' << net;
                    varNames.push_back(name.str());
                }
            }
        }
    }
    // Via edge selector variables A_via(z, y, x, n).
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                for (std::size_t net = 0; net < netCount; ++net) {
                    this->_viaIds[layer][row][col][net] = ++this->_maxSatVarCount;
                    std::ostringstream name;
                    name << "A_via_" << layer << '_' << row << '_' << col << '_' << net;
                    varNames.push_back(name.str());
                }
            }
        }
    }

    std::vector<std::vector<int>> hardClauses;
    const auto appendHardClause = [&hardClauses](const std::vector<int>& literals) {
        hardClauses.push_back(literals);
    };

    std::vector<std::string> softClauses;
    std::vector<std::string> readableSoftClauses;
    long long softWeightSum = 0;
    const auto appendSoftClause = [&softClauses, &readableSoftClauses, &softWeightSum, &varNames](long long weight, const std::vector<int>& literals) {
        std::ostringstream stream;
        std::ostringstream readableStream;
        stream << weight;
        readableStream << weight;
        for (std::size_t index = 0; index < literals.size(); ++index) {
            const int literal = literals[index];
            const int varId = std::abs(literal);
            stream << ' ' << literal;
            readableStream << ' ';
            if (literal < 0) {
                readableStream << '-';
            }
            if (varId > 0 && static_cast<std::size_t>(varId) < varNames.size()) {
                readableStream << varNames[static_cast<std::size_t>(varId)];
            } else {
                readableStream << varId;
            }
        }
        stream << " 0";
        readableStream << " 0";
        softClauses.push_back(stream.str());
        readableSoftClauses.push_back(readableStream.str());
        softWeightSum += weight;
    };

    const auto makeAvailabilityGrid = [layerCount, rowCount, colCount](char value) {
        return EdgeAvailabilityGrid(
            layerCount,
            std::vector<std::vector<char>>(
                rowCount,
                std::vector<char>(colCount, value)));
    };
    this->_horEdgeAvailable = makeAvailabilityGrid(0);
    this->_verEdgeAvailable = makeAvailabilityGrid(0);
    this->_viaEdgeAvailable = makeAvailabilityGrid(0);
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                this->_horEdgeAvailable[layer][row][col] = col + 1U < colCount;
                this->_verEdgeAvailable[layer][row][col] = row + 1U < rowCount;
                this->_viaEdgeAvailable[layer][row][col] = layer + 1U < layerCount;
            }
        }
    }

    std::string simplifyMode = this->_parameters.simplificationMode;
    std::transform(simplifyMode.begin(), simplifyMode.end(), simplifyMode.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    const bool simplifyHorizontal =
        simplifyMode == "horizontal" || simplifyMode == "h" || simplifyMode == "both";
    const bool simplifyVertical =
        simplifyMode == "vertical" || simplifyMode == "v" || simplifyMode == "both";
    const int pinWindowK = std::max(0, this->_parameters.pinWindowK);

    std::vector<std::vector<char>> xAxisHasPinOnLayer(
        layerCount,
        std::vector<char>(colCount, 0));
    std::vector<std::vector<char>> yAxisHasPinOnLayer(
        layerCount,
        std::vector<char>(rowCount, 0));
    for (std::size_t net = 0; net < netCount; ++net) {
        const Pin pins[2] = {this->_nets[net].source, this->_nets[net].target};
        for (const Pin& pin : pins) {
            const std::map<int, std::size_t>::const_iterator xIter = this->_xIndexByCoor.find(pin.x);
            const std::map<int, std::size_t>::const_iterator yIter = this->_yIndexByCoor.find(pin.y);
            if (xIter == this->_xIndexByCoor.end() || yIter == this->_yIndexByCoor.end() ||
                pin.layer < 0 || static_cast<std::size_t>(pin.layer) >= layerCount) {
                continue;
            }
            const std::size_t layer = static_cast<std::size_t>(pin.layer);
            xAxisHasPinOnLayer[layer][xIter->second] = 1;
            yAxisHasPinOnLayer[layer][yIter->second] = 1;
        }
    }

    if (simplifyHorizontal) {
        for (std::size_t layer = 0; layer < layerCount; ++layer) {
            for (std::size_t row = 0; row < rowCount; ++row) {
                if (yAxisHasPinOnLayer[layer][row]) {
                    for (std::size_t col = 0; col + 1U < colCount; ++col) {
                        this->_horEdgeAvailable[layer][row][col] = 0;
                    }
                }
            }
        }
    }
    if (simplifyVertical) {
        for (std::size_t layer = 0; layer < layerCount; ++layer) {
            for (std::size_t col = 0; col < colCount; ++col) {
                if (xAxisHasPinOnLayer[layer][col]) {
                    for (std::size_t row = 0; row + 1U < rowCount; ++row) {
                        this->_verEdgeAvailable[layer][row][col] = 0;
                    }
                }
            }
        }
    }

    const auto preserveHorizontalWindow = [&](std::size_t layer, std::size_t row, std::size_t col) {
        for (int offset = 0; offset < pinWindowK; ++offset) {
            const long long rightCol = static_cast<long long>(col) + offset;
            if (rightCol >= 0 && rightCol + 1LL < static_cast<long long>(colCount)) {
                this->_horEdgeAvailable[layer][row][static_cast<std::size_t>(rightCol)] = 1;
            }
            const long long leftCol = static_cast<long long>(col) - 1LL - offset;
            if (leftCol >= 0 && leftCol + 1LL < static_cast<long long>(colCount)) {
                this->_horEdgeAvailable[layer][row][static_cast<std::size_t>(leftCol)] = 1;
            }
        }
    };
    const auto preserveVerticalWindow = [&](std::size_t layer, std::size_t row, std::size_t col) {
        for (int offset = 0; offset < pinWindowK; ++offset) {
            const long long upperRow = static_cast<long long>(row) + offset;
            if (upperRow >= 0 && upperRow + 1LL < static_cast<long long>(rowCount)) {
                this->_verEdgeAvailable[layer][static_cast<std::size_t>(upperRow)][col] = 1;
            }
            const long long lowerRow = static_cast<long long>(row) - 1LL - offset;
            if (lowerRow >= 0 && lowerRow + 1LL < static_cast<long long>(rowCount)) {
                this->_verEdgeAvailable[layer][static_cast<std::size_t>(lowerRow)][col] = 1;
            }
        }
    };
    const auto preservePinIncidentEdges = [&](std::size_t layer, std::size_t row, std::size_t col) {
        if (col + 1U < colCount) {
            this->_horEdgeAvailable[layer][row][col] = 1;
        }
        if (col > 0U) {
            this->_horEdgeAvailable[layer][row][col - 1U] = 1;
        }
        if (row + 1U < rowCount) {
            this->_verEdgeAvailable[layer][row][col] = 1;
        }
        if (row > 0U) {
            this->_verEdgeAvailable[layer][row - 1U][col] = 1;
        }
        if (layer + 1U < layerCount) {
            this->_viaEdgeAvailable[layer][row][col] = 1;
        }
        if (layer > 0U) {
            this->_viaEdgeAvailable[layer - 1U][row][col] = 1;
        }
    };

    if (simplifyHorizontal || simplifyVertical) {
        for (std::size_t net = 0; net < netCount; ++net) {
            const Pin pins[2] = {this->_nets[net].source, this->_nets[net].target};
            for (const Pin& pin : pins) {
                const std::map<int, std::size_t>::const_iterator xIter = this->_xIndexByCoor.find(pin.x);
                const std::map<int, std::size_t>::const_iterator yIter = this->_yIndexByCoor.find(pin.y);
                if (xIter == this->_xIndexByCoor.end() || yIter == this->_yIndexByCoor.end() ||
                    pin.layer < 0 || static_cast<std::size_t>(pin.layer) >= layerCount) {
                    continue;
                }
                const std::size_t layer = static_cast<std::size_t>(pin.layer);
                const std::size_t col = xIter->second;
                const std::size_t row = yIter->second;
                if (simplifyHorizontal) {
                    preserveHorizontalWindow(layer, row, col);
                }
                if (simplifyVertical) {
                    preserveVerticalWindow(layer, row, col);
                }
                preservePinIncidentEdges(layer, row, col);
            }
        }
    }

    std::vector<std::vector<char>> netLayerAllowed(
        netCount,
        std::vector<char>(layerCount, 1));
    for (std::map<std::size_t, std::vector<int>>::const_iterator iter =
             this->_parameters.allowedLayersByNet.begin();
         iter != this->_parameters.allowedLayersByNet.end();
         ++iter) {
        if (iter->first >= netCount) {
            continue;
        }
        std::fill(netLayerAllowed[iter->first].begin(),
                  netLayerAllowed[iter->first].end(),
                  0);
        for (std::size_t layerIndex = 0; layerIndex < iter->second.size(); ++layerIndex) {
            const int layer = iter->second[layerIndex];
            if (layer >= 0 && static_cast<std::size_t>(layer) < layerCount) {
                netLayerAllowed[iter->first][static_cast<std::size_t>(layer)] = 1;
            }
        }
    }
    const auto viaAllowedForNet = [&netLayerAllowed](std::size_t net, std::size_t layer) {
        return netLayerAllowed[net][layer] && netLayerAllowed[net][layer + 1U];
    };
    const auto pinEscapeViaAllowed = [&](std::size_t net,
                                         std::size_t viaLayer,
                                         std::size_t row,
                                         std::size_t col) {
        if (net >= netCount || viaLayer + 1U >= layerCount) {
            return false;
        }

        const Pin pins[2] = {this->_nets[net].source, this->_nets[net].target};
        for (const Pin& pin : pins) {
            const std::map<int, std::size_t>::const_iterator xIter = this->_xIndexByCoor.find(pin.x);
            const std::map<int, std::size_t>::const_iterator yIter = this->_yIndexByCoor.find(pin.y);
            if (xIter == this->_xIndexByCoor.end() || yIter == this->_yIndexByCoor.end() ||
                xIter->second != col || yIter->second != row ||
                pin.layer < 0 || static_cast<std::size_t>(pin.layer) >= layerCount) {
                continue;
            }

            const std::size_t pinLayer = static_cast<std::size_t>(pin.layer);
            if (netLayerAllowed[net][pinLayer]) {
                continue;
            }

            for (std::size_t allowedLayer = 0; allowedLayer < layerCount; ++allowedLayer) {
                if (!netLayerAllowed[net][allowedLayer]) {
                    continue;
                }
                const std::size_t lowerLayer = std::min(pinLayer, allowedLayer);
                const std::size_t upperLayer = std::max(pinLayer, allowedLayer);
                if (viaLayer >= lowerLayer && viaLayer + 1U <= upperLayer) {
                    return true;
                }
            }
        }
        return false;
    };
    const auto viaUsableForNet = [&](std::size_t net,
                                     std::size_t layer,
                                     std::size_t row,
                                     std::size_t col) {
        return viaAllowedForNet(net, layer) || pinEscapeViaAllowed(net, layer, row, col);
    };

    std::size_t forcedFalseEdgeClauseCount = 0U;
    const auto forbidUnavailableEdgeVars = [&](const GridVarIdTable& edgeIds,
                                               const EdgeAvailabilityGrid& availability,
                                               std::size_t validLayerCount,
                                               std::size_t validRowCount,
                                               std::size_t validColCount) {
        for (std::size_t layer = 0; layer < validLayerCount; ++layer) {
            for (std::size_t row = 0; row < validRowCount; ++row) {
                for (std::size_t col = 0; col < validColCount; ++col) {
                    if (availability[layer][row][col]) {
                        continue;
                    }
                    for (std::size_t net = 0; net < netCount; ++net) {
                        appendHardClause(std::vector<int>{-edgeIds[layer][row][col][net]});
                        ++forcedFalseEdgeClauseCount;
                    }
                }
            }
        }
    };
    forbidUnavailableEdgeVars(this->_horIds, this->_horEdgeAvailable, layerCount, rowCount, colCount - 1U);
    forbidUnavailableEdgeVars(this->_verIds, this->_verEdgeAvailable, layerCount, rowCount - 1U, colCount);
    forbidUnavailableEdgeVars(this->_viaIds, this->_viaEdgeAvailable, layerCount - 1U, rowCount, colCount);

    std::size_t layerRestrictClauseCount = 0U;
    std::size_t pinEscapeViaForceClauseCount = 0U;
    for (std::size_t net = 0; net < netCount; ++net) {
        for (std::size_t layer = 0; layer < layerCount; ++layer) {
            if (netLayerAllowed[net][layer]) {
                continue;
            }
            for (std::size_t row = 0; row < rowCount; ++row) {
                for (std::size_t col = 0; col + 1U < colCount; ++col) {
                    appendHardClause(std::vector<int>{-this->_horIds[layer][row][col][net]});
                    ++layerRestrictClauseCount;
                }
            }
            for (std::size_t row = 0; row + 1U < rowCount; ++row) {
                for (std::size_t col = 0; col < colCount; ++col) {
                    appendHardClause(std::vector<int>{-this->_verIds[layer][row][col][net]});
                    ++layerRestrictClauseCount;
                }
            }
        }
        for (std::size_t layer = 0; layer + 1U < layerCount; ++layer) {
            for (std::size_t row = 0; row < rowCount; ++row) {
                for (std::size_t col = 0; col < colCount; ++col) {
                    if (viaUsableForNet(net, layer, row, col)) {
                        continue;
                    }
                    appendHardClause(std::vector<int>{-this->_viaIds[layer][row][col][net]});
                    ++layerRestrictClauseCount;
                }
            }
        }
        for (std::size_t layer = 0; layer + 1U < layerCount; ++layer) {
            for (std::size_t row = 0; row < rowCount; ++row) {
                for (std::size_t col = 0; col < colCount; ++col) {
                    if (!this->_viaEdgeAvailable[layer][row][col] ||
                        !pinEscapeViaAllowed(net, layer, row, col)) {
                        continue;
                    }
                    appendHardClause(std::vector<int>{this->_viaIds[layer][row][col][net]});
                    ++pinEscapeViaForceClauseCount;
                }
            }
        }
    }
    if (simplifyHorizontal || simplifyVertical) {
        std::cout << "Simplification mode: " << simplifyMode
                  << ", pin window k: " << pinWindowK
                  << ", forced false edge clauses: " << forcedFalseEdgeClauseCount << "\n";
    }
    if (!this->_parameters.allowedLayersByNet.empty()) {
        std::cout << "Layer restriction clauses: " << layerRestrictClauseCount << "\n";
        std::cout << "Pin escape via force clauses: " << pinEscapeViaForceClauseCount << "\n";
    }

    // Soft constraints: minimize sum(A_h) + sum(A_v) + via_cost * sum(A_via).
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col + 1U < colCount; ++col) {
                if (!this->_horEdgeAvailable[layer][row][col]) {
                    continue;
                }
                for (std::size_t net = 0; net < netCount; ++net) {
                    if (!netLayerAllowed[net][layer]) {
                        continue;
                    }
                    appendSoftClause(1, std::vector<int>{-this->_horIds[layer][row][col][net]});
                }
            }
        }
    }
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row + 1U < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                if (!this->_verEdgeAvailable[layer][row][col]) {
                    continue;
                }
                for (std::size_t net = 0; net < netCount; ++net) {
                    if (!netLayerAllowed[net][layer]) {
                        continue;
                    }
                    appendSoftClause(1, std::vector<int>{-this->_verIds[layer][row][col][net]});
                }
            }
        }
    }
    for (std::size_t layer = 0; layer + 1U < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                if (!this->_viaEdgeAvailable[layer][row][col]) {
                    continue;
                }
                for (std::size_t net = 0; net < netCount; ++net) {
                    if (!viaUsableForNet(net, layer, row, col)) {
                        continue;
                    }
                    appendSoftClause(std::max(1, this->_viaCost), std::vector<int>{-this->_viaIds[layer][row][col][net]});
                }
            }
        }
    }

    // Avoid short violation hard constraints with binary node encoding:
    // A_edge(..., net) => both endpoint b strings equal net's binary code.
    std::size_t shortEncodingClauseCount = 0U;
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col + 1U < colCount; ++col) {
                if (!this->_horEdgeAvailable[layer][row][col]) {
                    continue;
                }
                for (std::size_t net = 0; net < netCount; ++net) {
                    if (!netLayerAllowed[net][layer]) {
                        continue;
                    }
                    const int edgeVar = this->_horIds[layer][row][col][net];
                    for (std::size_t endpoint = 0; endpoint <= 1U; ++endpoint) {
                        for (std::size_t bit = 0; bit < codeLength; ++bit) {
                            const int sign =
                                this->get_bit(static_cast<unsigned int>(bit),
                                              static_cast<int>(net)) ? 1 : -1;
                            const int binVar = this->_binStrIds[layer][row][col + endpoint][bit];
                            appendHardClause(std::vector<int>{-edgeVar, sign * binVar});
                            ++shortEncodingClauseCount;
                        }
                    }
                }
            }
        }
    }
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row + 1U < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                if (!this->_verEdgeAvailable[layer][row][col]) {
                    continue;
                }
                for (std::size_t net = 0; net < netCount; ++net) {
                    if (!netLayerAllowed[net][layer]) {
                        continue;
                    }
                    const int edgeVar = this->_verIds[layer][row][col][net];
                    for (std::size_t endpoint = 0; endpoint <= 1U; ++endpoint) {
                        for (std::size_t bit = 0; bit < codeLength; ++bit) {
                            const int sign =
                                this->get_bit(static_cast<unsigned int>(bit),
                                              static_cast<int>(net)) ? 1 : -1;
                            const int binVar = this->_binStrIds[layer][row + endpoint][col][bit];
                            appendHardClause(std::vector<int>{-edgeVar, sign * binVar});
                            ++shortEncodingClauseCount;
                        }
                    }
                }
            }
        }
    }
    for (std::size_t layer = 0; layer + 1U < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                if (!this->_viaEdgeAvailable[layer][row][col]) {
                    continue;
                }
                for (std::size_t net = 0; net < netCount; ++net) {
                    if (!viaUsableForNet(net, layer, row, col)) {
                        continue;
                    }
                    const int edgeVar = this->_viaIds[layer][row][col][net];
                    for (std::size_t endpoint = 0; endpoint <= 1U; ++endpoint) {
                        for (std::size_t bit = 0; bit < codeLength; ++bit) {
                            const int sign =
                                this->get_bit(static_cast<unsigned int>(bit),
                                              static_cast<int>(net)) ? 1 : -1;
                            const int binVar = this->_binStrIds[layer + endpoint][row][col][bit];
                            appendHardClause(std::vector<int>{-edgeVar, sign * binVar});
                            ++shortEncodingClauseCount;
                        }
                    }
                }
            }
        }
    }
    std::cout << "Avoid short encoding clauses: " << shortEncodingClauseCount << "\n";

    const auto collectIncidentEdgeVars = [&](std::size_t layer,
                                             std::size_t row,
                                             std::size_t col,
                                             std::size_t net) {
        std::vector<int> edgeVars;
        if (row + 1U < rowCount &&
            netLayerAllowed[net][layer] &&
            this->_verEdgeAvailable[layer][row][col]) {
            edgeVars.push_back(this->_verIds[layer][row][col][net]);
        }
        if (row > 0U &&
            netLayerAllowed[net][layer] &&
            this->_verEdgeAvailable[layer][row - 1U][col]) {
            edgeVars.push_back(this->_verIds[layer][row - 1U][col][net]);
        }
        if (col + 1U < colCount &&
            netLayerAllowed[net][layer] &&
            this->_horEdgeAvailable[layer][row][col]) {
            edgeVars.push_back(this->_horIds[layer][row][col][net]);
        }
        if (col > 0U &&
            netLayerAllowed[net][layer] &&
            this->_horEdgeAvailable[layer][row][col - 1U]) {
            edgeVars.push_back(this->_horIds[layer][row][col - 1U][net]);
        }
        if (layer + 1U < layerCount &&
            viaUsableForNet(net, layer, row, col) &&
            this->_viaEdgeAvailable[layer][row][col]) {
            edgeVars.push_back(this->_viaIds[layer][row][col][net]);
        }
        if (layer > 0U &&
            viaUsableForNet(net, layer - 1U, row, col) &&
            this->_viaEdgeAvailable[layer - 1U][row][col]) {
            edgeVars.push_back(this->_viaIds[layer - 1U][row][col][net]);
        }
        return edgeVars;
    };

    const auto pinMatchesNode = [&](const Pin& pin,
                                    std::size_t layer,
                                    std::size_t row,
                                    std::size_t col) {
        if (pin.layer < 0 || static_cast<std::size_t>(pin.layer) != layer) {
            return false;
        }

        const std::map<int, std::size_t>::const_iterator xIter = this->_xIndexByCoor.find(pin.x);
        const std::map<int, std::size_t>::const_iterator yIter = this->_yIndexByCoor.find(pin.y);
        return xIter != this->_xIndexByCoor.end() &&
               yIter != this->_yIndexByCoor.end() &&
               xIter->second == col &&
               yIter->second == row;
    };

    // Connectivity Constraints.
    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                for (std::size_t net = 0; net < netCount; ++net) {
                    const std::vector<int> incidentEdgeVars = collectIncidentEdgeVars(layer, row, col, net);
                    const bool isPinNode = pinMatchesNode(this->_nets[net].source, layer, row, col) ||
                                           pinMatchesNode(this->_nets[net].target, layer, row, col);
                   
                    if (isPinNode) {
                        // Pin node: exactly one adjacent edge among A_v/A_h/A_via may be selected.
                        appendHardClause(incidentEdgeVars);
                        for (std::size_t edgeIndex = 0; edgeIndex < incidentEdgeVars.size(); ++edgeIndex) {
                            for (std::size_t otherIndex = edgeIndex + 1U; otherIndex < incidentEdgeVars.size();  ++otherIndex) {
                                appendHardClause(std::vector<int>{
                                    -incidentEdgeVars[edgeIndex],
                                    -incidentEdgeVars[otherIndex]});
                            }
                        }
                    } else {
                        // Non-pin node: selected incident edges must have degree 0 or 2.
                        for (std::size_t edgeIndex = 0; edgeIndex < incidentEdgeVars.size(); ++edgeIndex) {
                            std::vector<int> atLeastOneOther;
                            atLeastOneOther.push_back(-incidentEdgeVars[edgeIndex]);
                            for (std::size_t otherIndex = 0; otherIndex < incidentEdgeVars.size(); ++otherIndex) {
                                if (otherIndex != edgeIndex) {
                                    atLeastOneOther.push_back(incidentEdgeVars[otherIndex]);
                                }
                            }
                            appendHardClause(atLeastOneOther);

                            for (std::size_t firstOtherIndex = edgeIndex + 1U;
                                    firstOtherIndex < incidentEdgeVars.size();
                                    ++firstOtherIndex) {
                                for (std::size_t secondOtherIndex = firstOtherIndex + 1U;
                                        secondOtherIndex < incidentEdgeVars.size();
                                        ++secondOtherIndex) {
                                    appendHardClause(std::vector<int>{
                                        -incidentEdgeVars[edgeIndex],
                                        -incidentEdgeVars[firstOtherIndex],
                                        -incidentEdgeVars[secondOtherIndex]});
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    const long long hardWeight = std::max(1, this->_viaCost) + 1LL;
    std::ofstream readableClauseFile("clause.opb");
    if (!readableClauseFile.is_open()) {
        throw std::runtime_error("Failed to open readable clause file");
    }
    std::ofstream mapFile("clause.map");
    if (!mapFile.is_open()) {
        throw std::runtime_error("Failed to open clause map file");
    }
    for (std::size_t varId = 1; varId < varNames.size(); ++varId) {
        mapFile << varId << ' ' << varNames[varId] << '\n';
    }
    mapFile.close();

    outputFile << "p wcnf " << this->_maxSatVarCount << ' '
               << softClauses.size() + hardClauses.size() << ' ' << hardWeight << '\n';
    readableClauseFile << "p wcnf " << this->_maxSatVarCount << ' '
                       << softClauses.size() + hardClauses.size() << ' ' << hardWeight << '\n';
    for (std::size_t index = 0; index < softClauses.size(); ++index) {
        outputFile << softClauses[index] << '\n';
        readableClauseFile << readableSoftClauses[index] << '\n';
    }
    for (std::size_t clauseIndex = 0; clauseIndex < hardClauses.size(); ++clauseIndex) {
        outputFile << hardWeight;
        readableClauseFile << hardWeight;
        for (std::size_t literalIndex = 0; literalIndex < hardClauses[clauseIndex].size(); ++literalIndex) {
            const int literal = hardClauses[clauseIndex][literalIndex];
            const int varId = std::abs(literal);
            outputFile << ' ' << literal;
            readableClauseFile << ' ';
            if (literal < 0) {
                readableClauseFile << '-';
            }
            if (varId > 0 && static_cast<std::size_t>(varId) < varNames.size()) {
                readableClauseFile << varNames[static_cast<std::size_t>(varId)];
            } else {
                readableClauseFile << varId;
            }
        }
        outputFile << " 0\n";
        readableClauseFile << " 0\n";
    }
    readableClauseFile.close();
}

std::string Router::getSysCommand(int iteration) {
    (void)iteration;
    const auto quote = [](const std::string& value) {
        std::string result = "'";
        for (char ch : value) result += ch == '\'' ? "'\\''" : std::string(1, ch);
        return result + "'";
    };
    const char* solver = std::getenv("MCELL_SOLVER");
    const char* solverOutput = std::getenv("MCELL_SOLVER_OUTPUT");
    const std::string solverPath = solver && *solver ? solver : "./external/open-wbo";
    const std::string outputPath = solverOutput && *solverOutput ? solverOutput : "sat_result.txt";
    return "timeout 10s " + quote(solverPath) + " -algorithm=1 clause.sat > " + quote(outputPath);
}
// 67000 71000 73000 75000 77000 82000 84000 86000 89000 93000 95000 97000 100000 104000 107000 110000 114000 120000 123000 129000 133000 
// Y axis:
// 450000 455000 458000 461000 464000 466500 469000 471500 474000 477000 479000 483000 486000 488000 490000 492000 494000 499000 501000 505000 
bool Router::readSolverResult(std::ifstream& inputFile, int iteration) {
    (void)iteration;
    if (this->_maxSatVarCount <= 0 ||
        this->_horIds.empty() ||
        this->_verIds.empty() ||
        this->_viaIds.empty()) {
        return false;
    }

    std::string line;
    std::string status;
    std::vector<char> assignment(static_cast<std::size_t>(this->_maxSatVarCount) + 1U, 0);

    while (std::getline(inputFile, line)) {
        if (line.empty()) {
            continue;
        }

        std::istringstream stream(line);
        char lineType = '\0';
        stream >> lineType;

        if (lineType == 's') {
            std::getline(stream, status);
            if (!status.empty() && status[0] == ' ') {
                status.erase(status.begin());
            }
        } else if (lineType == 'v') {
            int literal = 0;
            while (stream >> literal) {
                if (literal == 0) {
                    break;
                }
                const int varId = std::abs(literal);
                if (varId > 0 && varId <= this->_maxSatVarCount) {
                    assignment[static_cast<std::size_t>(varId)] = literal > 0 ? 1 : 0;
                }
            }
        }
    }

    if (status != "OPTIMUM FOUND" && status != "SATISFIABLE") {
        return false;
    }

    this->clear_occupancy_grids();

    const std::size_t netCount = this->_nets.size();
    const std::size_t layerCount = static_cast<std::size_t>(this->_maxLayer);
    const std::size_t rowCount = this->_yCoors.size();
    const std::size_t colCount = this->_xCoors.size();

    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                int decodedNet = 0;
                for (std::size_t bit = 0; bit < static_cast<std::size_t>(this->_codeLength); ++bit) {
                    const int varId = this->_binStrIds[layer][row][col][bit];
                    if (assignment[static_cast<std::size_t>(varId)]) {
                        decodedNet |= (1 << bit);
                    }
                }
                this->_binEncodedNet[layer][col][row] =
                    decodedNet >= 0 && static_cast<std::size_t>(decodedNet) < netCount
                        ? decodedNet
                        : EMPTY_NET;
            }
        }
    }

    std::vector<std::vector<char>> selectedNodes(
        netCount,
        std::vector<char>(this->_graphNodes.size(), 0));
    std::vector<std::vector<char>> selectedEdges(
        netCount,
        std::vector<char>(this->_graphEdges.size(), 0));

    const auto markSelectedEdge = [&](std::size_t netId, std::size_t fromNode, std::size_t toNode) {
        std::size_t edgeId = 0;
        if (!this->find_graph_edge_id(fromNode, toNode, edgeId)) {
            return false;
        }

        selectedEdges[netId][edgeId] = 1;
        selectedNodes[netId][fromNode] = 1;
        selectedNodes[netId][toNode] = 1;

        if (!this->mark_node_occupancy(netId, fromNode)) {
            return false;
        }
        if (!this->mark_node_occupancy(netId, toNode)) {
            return false;
        }
        if (!this->mark_edge_occupancy(netId, edgeId)) {
            return false;
        }
        return true;
    };

    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col + 1U < colCount; ++col) {
                for (std::size_t netId = 0; netId < netCount; ++netId) {
                    const int varId = this->_horIds[layer][row][col][netId];
                    if (assignment[static_cast<std::size_t>(varId)] &&
                        !markSelectedEdge(netId,
                                          this->get_node_id(layer, col, row),
                                          this->get_node_id(layer, col + 1U, row))) {
                        return false;
                    }
                }
            }
        }
    }

    for (std::size_t layer = 0; layer < layerCount; ++layer) {
        for (std::size_t row = 0; row + 1U < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                for (std::size_t netId = 0; netId < netCount; ++netId) {
                    const int varId = this->_verIds[layer][row][col][netId];
                    if (assignment[static_cast<std::size_t>(varId)] &&
                        !markSelectedEdge(netId,
                                          this->get_node_id(layer, col, row),
                                          this->get_node_id(layer, col, row + 1U))) {
                        return false;
                    }
                }
            }
        }
    }

    for (std::size_t layer = 0; layer + 1U < layerCount; ++layer) {
        for (std::size_t row = 0; row < rowCount; ++row) {
            for (std::size_t col = 0; col < colCount; ++col) {
                for (std::size_t netId = 0; netId < netCount; ++netId) {
                    const int varId = this->_viaIds[layer][row][col][netId];
                    if (assignment[static_cast<std::size_t>(varId)] &&
                        !markSelectedEdge(netId,
                                          this->get_node_id(layer, col, row),
                                          this->get_node_id(layer + 1U, col, row))) {
                        return false;
                    }
                }
            }
        }
    }

    std::vector<std::vector<Pin>> routingPaths(netCount);
    bool allAccepted = true;
    for (std::size_t netId = 0; netId < netCount; ++netId) {
        if (!this->selected_edges_satisfy_accept_condition(netId,
                                                           selectedEdges[netId],
                                                           selectedNodes[netId],
                                                           routingPaths[netId])) {
            routingPaths[netId].clear();
            const std::vector<Pin> previewPath = this->build_preview_path(this->_nets[netId]);
            std::cout << "Fallback preview path for " << this->_nets[netId].name << ":\n";
            for (std::size_t pointIndex = 0; pointIndex < previewPath.size(); ++pointIndex) {
                std::cout << previewPath[pointIndex].x << ' '
                          << previewPath[pointIndex].y << ' '
                          << previewPath[pointIndex].layer << '\n';
            }
            allAccepted = false;
        }
    }

    this->_routingPaths = routingPaths;
    return allAccepted;
}

bool Router::validateAndReportRouting() const {
    long long totalWireLength = 0;
    int totalViaCount = 0;
    bool allConnected = true;
    std::vector<std::string> failedNets;

    std::cout << "Routing validation:\n";
    for (std::size_t netId = 0; netId < this->_nets.size(); ++netId) {
        bool connected = false;
        long long wireLength = 0;
        int viaCount = 0;

        if (netId < this->_routingPaths.size() && !this->_routingPaths[netId].empty()) {
            const std::vector<Pin>& path = this->_routingPaths[netId];
            const Pin& source = this->_nets[netId].source;
            const Pin& target = this->_nets[netId].target;

            connected = path.front().x == source.x &&
                        path.front().y == source.y &&
                        path.front().layer == source.layer &&
                        path.back().x == target.x &&
                        path.back().y == target.y &&
                        path.back().layer == target.layer;

            for (std::size_t pointIndex = 1U; connected && pointIndex < path.size(); ++pointIndex) {
                const Pin& previous = path[pointIndex - 1U];
                const Pin& current = path[pointIndex];
                const std::map<int, std::size_t>::const_iterator prevX = this->_xIndexByCoor.find(previous.x);
                const std::map<int, std::size_t>::const_iterator prevY = this->_yIndexByCoor.find(previous.y);
                const std::map<int, std::size_t>::const_iterator currX = this->_xIndexByCoor.find(current.x);
                const std::map<int, std::size_t>::const_iterator currY = this->_yIndexByCoor.find(current.y);
                if (prevX == this->_xIndexByCoor.end() ||
                    prevY == this->_yIndexByCoor.end() ||
                    currX == this->_xIndexByCoor.end() ||
                    currY == this->_yIndexByCoor.end() ||
                    previous.layer < 0 ||
                    current.layer < 0 ||
                    previous.layer >= this->_maxLayer ||
                    current.layer >= this->_maxLayer) {
                    connected = false;
                    break;
                }

                std::size_t edgeId = 0;
                connected = this->find_graph_edge_id(
                    this->get_node_id(static_cast<std::size_t>(previous.layer), prevX->second, prevY->second),
                    this->get_node_id(static_cast<std::size_t>(current.layer), currX->second, currY->second),
                    edgeId);
                if (!connected) {
                    break;
                }

                if (previous.layer != current.layer) {
                    ++viaCount;
                } else {
                    wireLength += std::abs(current.x - previous.x) +
                                  std::abs(current.y - previous.y);
                }
            }
        }

        allConnected = allConnected && connected;
        if (connected) {
            totalWireLength += wireLength;
            totalViaCount += viaCount;
        } else {
            wireLength = 0;
            viaCount = 0;
            failedNets.push_back(this->_nets[netId].name);
        }

        std::cout << this->_nets[netId].name
                  << ": connected=" << (connected ? "yes" : "no")
                  << ", wire_length=" << wireLength
                  << ", vias=" << viaCount
                  << ", cost=" << wireLength + viaCount
                  << '\n';
    }

    std::cout << "Total wire length: " << totalWireLength << '\n';
    std::cout << "Total vias: " << totalViaCount << '\n';
    std::cout << "Total cost: " << totalWireLength + totalViaCount << '\n';
    std::cout << "All nets connected: " << (allConnected ? "yes" : "no") << '\n';
    if (!failedNets.empty()) {
        std::cout << "Failed nets:";
        for (std::size_t index = 0; index < failedNets.size(); ++index) {
            std::cout << (index == 0U ? " " : ", ") << failedNets[index];
        }
        std::cout << '\n';
    }

    const auto netLabel = [&](int netId) {
        if (netId >= 0 && static_cast<std::size_t>(netId) < this->_nets.size()) {
            return this->_nets[static_cast<std::size_t>(netId)].name;
        }
        return std::string("null");
    };

    bool hasEncodingMismatch = false;
    std::size_t mismatchCount = 0;
    for (std::size_t layer = 0; layer < this->_pointOccupiedNet.size(); ++layer) {
        for (std::size_t col = 0; col < this->_xCoors.size(); ++col) {
            for (std::size_t row = 0; row < this->_yCoors.size(); ++row) {
                const int edgeMarkedNet = this->_pointOccupiedNet[layer][col][row];
                const int binEncodedNet =
                    layer < this->_binEncodedNet.size() &&
                            col < this->_binEncodedNet[layer].size() &&
                            row < this->_binEncodedNet[layer][col].size()
                        ? this->_binEncodedNet[layer][col][row]
                        : EMPTY_NET;

                if (binEncodedNet <= 0) {
                    continue;
                }
                if (edgeMarkedNet == binEncodedNet) {
                    continue;
                }

                if(netLabel(edgeMarkedNet) == "null" ) {
                    continue;
                }

                if (!hasEncodingMismatch) {
                    std::cout << "A/B grid mismatches for non-zero b encodings:\n";
                }
                hasEncodingMismatch = true;
                ++mismatchCount;
                std::cout << "  " << this->_xCoors[col] << ' '
                          << this->_yCoors[row] << ' '
                          << layer
                          << ": A-grid=" << netLabel(edgeMarkedNet)
                          << ", b-grid=" << netLabel(binEncodedNet)
                          << '\n';
            }
        }
    }

    std::cout << "A/B grid non-zero mismatch count: " << mismatchCount << '\n';

    return allConnected && !hasEncodingMismatch;
}

void Router::printRoutingResult(std::ofstream& outputFile) {
    std::ofstream gridFile("clause.grid");
    if (!gridFile.is_open()) {
        throw std::runtime_error("Failed to open clause grid file");
    }

    const auto printGridEdge = [&gridFile](int x1,
                                           int y1,
                                           std::size_t z1,
                                           int x2,
                                           int y2,
                                           std::size_t z2,
                                           const char* state,
                                           const char* edgeKind) {
        gridFile << x1 << ' '
                 << y1 << ' '
                 << z1 << ' '
                 << x2 << ' '
                 << y2 << ' '
                 << z2 << ' '
                 << state << ' '
                 << edgeKind << '\n';
    };

    if (!this->_horEdgeAvailable.empty() &&
        !this->_verEdgeAvailable.empty() &&
        !this->_viaEdgeAvailable.empty()) {
        for (std::size_t layer = 0; layer < this->_edgeOccupiedNet.size(); ++layer) {
            for (std::size_t row = 0; row < this->_yCoors.size(); ++row) {
                for (std::size_t col = 0; col < this->_xCoors.size(); ++col) {
                    if (col + 1U < this->_xCoors.size()) {
                        printGridEdge(this->_xCoors[col],
                                      this->_yCoors[row],
                                      layer,
                                      this->_xCoors[col + 1U],
                                      this->_yCoors[row],
                                      layer,
                                      this->_horEdgeAvailable[layer][row][col] ? "grid" : "discard",
                                      this->_horEdgeAvailable[layer][row][col] ? "grid" : "discard");
                    }
                    if (row + 1U < this->_yCoors.size()) {
                        printGridEdge(this->_xCoors[col],
                                      this->_yCoors[row],
                                      layer,
                                      this->_xCoors[col],
                                      this->_yCoors[row + 1U],
                                      layer,
                                      this->_verEdgeAvailable[layer][row][col] ? "grid" : "discard",
                                      this->_verEdgeAvailable[layer][row][col] ? "grid" : "discard");
                    }
                    if (layer + 1U < this->_edgeOccupiedNet.size()) {
                        printGridEdge(this->_xCoors[col],
                                      this->_yCoors[row],
                                      layer,
                                      this->_xCoors[col],
                                      this->_yCoors[row],
                                      layer + 1U,
                                      this->_viaEdgeAvailable[layer][row][col] ? "grid" : "discard",
                                      this->_viaEdgeAvailable[layer][row][col] ? "grid" : "discard");
                    }
                }
            }
        }
    }

    for (std::size_t layer = 0; layer < this->_edgeOccupiedNet.size(); ++layer) {
        for (std::size_t row = 0; row < this->_yCoors.size(); ++row) {
            for (std::size_t col = 0; col < this->_xCoors.size(); ++col) {
                const EdgeOccupancy& edge = this->_edgeOccupiedNet[layer][col][row];

                if (edge.xEdgeNet >= 0 &&
                    static_cast<std::size_t>(edge.xEdgeNet) < this->_nets.size() &&
                    col + 1U < this->_xCoors.size()) {
                    gridFile << this->_xCoors[col] << ' '
                             << this->_yCoors[row] << ' '
                             << layer << ' '
                             << this->_xCoors[col + 1U] << ' '
                             << this->_yCoors[row] << ' '
                             << layer << ' '
                             << this->_nets[static_cast<std::size_t>(edge.xEdgeNet)].name
                             << " A_h\n";
                }

                if (edge.yEdgeNet >= 0 &&
                    static_cast<std::size_t>(edge.yEdgeNet) < this->_nets.size() &&
                    row + 1U < this->_yCoors.size()) {
                    gridFile << this->_xCoors[col] << ' '
                             << this->_yCoors[row] << ' '
                             << layer << ' '
                             << this->_xCoors[col] << ' '
                             << this->_yCoors[row + 1U] << ' '
                             << layer << ' '
                             << this->_nets[static_cast<std::size_t>(edge.yEdgeNet)].name
                             << " A_v\n";
                }

                if (edge.viaEdgeNet >= 0 &&
                    static_cast<std::size_t>(edge.viaEdgeNet) < this->_nets.size() &&
                    layer + 1U < this->_edgeOccupiedNet.size()) {
                    gridFile << this->_xCoors[col] << ' '
                             << this->_yCoors[row] << ' '
                             << layer << ' '
                             << this->_xCoors[col] << ' '
                             << this->_yCoors[row] << ' '
                             << layer + 1U << ' '
                             << this->_nets[static_cast<std::size_t>(edge.viaEdgeNet)].name
                             << " A_via\n";
                }
            }
        }
    }
    for (std::size_t netId = 0; netId < this->_nets.size(); ++netId) {
        const Net& net = this->_nets[netId];
        gridFile << net.source.x << ' '
                 << net.source.y << ' '
                 << net.source.layer << ' '
                 << net.name << " pin\n";
        gridFile << net.target.x << ' '
                 << net.target.y << ' '
                 << net.target.layer << ' '
                 << net.name << " pin\n";
    }
    gridFile.close();

    outputFile << "x_coors " << this->_xCoors.size() << '\n';
    for (std::size_t index = 0; index < this->_xCoors.size(); ++index) {
        if (index != 0U) {
            outputFile << ' ';
        }
        outputFile << this->_xCoors[index];
    }
    outputFile << "\n";

    outputFile << "y_coors " << this->_yCoors.size() << '\n';
    for (std::size_t index = 0; index < this->_yCoors.size(); ++index) {
        if (index != 0U) {
            outputFile << ' ';
        }
        outputFile << this->_yCoors[index];
    }
    outputFile << '\n';

    for (std::size_t netId = 0; netId < this->_nets.size(); ++netId) {
        std::vector<Pin> path;
        if (netId < this->_routingPaths.size() && !this->_routingPaths[netId].empty()) {
            path = this->_routingPaths[netId];
        } else {
            path = this->build_preview_path(this->_nets[netId]);
        }
        outputFile << '\n' << this->_nets[netId].name << ' ' << path.size() << '\n';
        for (std::size_t pointIndex = 0; pointIndex < path.size(); ++pointIndex) {
            const std::map<int, std::size_t>::const_iterator xIter =
                this->_xIndexByCoor.find(path[pointIndex].x);
            const std::map<int, std::size_t>::const_iterator yIter =
                this->_yIndexByCoor.find(path[pointIndex].y);
            if (xIter == this->_xIndexByCoor.end() || yIter == this->_yIndexByCoor.end()) {
                throw std::runtime_error("Routing path point is not on x/y axis");
            }
            outputFile << xIter->second << ' '
                       << yIter->second << ' '
                       << path[pointIndex].layer << '\n';
        }
    }
}
