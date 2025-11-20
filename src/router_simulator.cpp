#include <iostream>
#include <vector>
#include <map>
#include <queue>
#include <limits>
#include <algorithm>
#include <set>
#include <string>
#include <iomanip>
#include <cmath>
#include <tuple>

using namespace std;

const int INF = numeric_limits<int>::max();

struct Edge {
    string to;
    int latency;
    int cost;
    int reliability;
};

struct Router {
    string id;
    int x, y;
    bool visited;
    int distance;
    string previous;
};

class AdvancedRouterNetwork {
private:
    map<string, vector<Edge>> graph;
    map<string, Router> routers;
    
public:
    AdvancedRouterNetwork() {
        initializeRouters();
    }
    
    void initializeRouters() {
        routers["A"] = {"A", 2, 5, false, INF, ""};
        routers["B"] = {"B", 6, 2, false, INF, ""};
        routers["C"] = {"C", 6, 8, false, INF, ""};
        routers["D"] = {"D", 10, 5, false, INF, ""};
        routers["E"] = {"E", 14, 2, false, INF, ""};
        routers["F"] = {"F", 14, 8, false, INF, ""};
        routers["G"] = {"G", 18, 5, false, INF, ""};
        
        for (auto& r : routers) {
            graph[r.first] = {};
        }
    }
    
    void addEdge(string from, string to, int latency, int cost, int reliability = 95) {
        graph[from].push_back({to, latency, cost, reliability});
        graph[to].push_back({from, latency, cost, reliability});
    }
    
    void buildNetwork() {
        addEdge("A", "B", 10, 5, 98);
        addEdge("A", "C", 15, 3, 95);
        addEdge("B", "D", 12, 4, 97);
        addEdge("B", "E", 20, 6, 92);
        addEdge("C", "D", 8, 2, 99);
        addEdge("C", "F", 18, 5, 94);
        addEdge("D", "G", 14, 3, 96);
        addEdge("E", "G", 16, 4, 93);
        addEdge("F", "G", 10, 2, 98);
    }
    
    struct AlgorithmStep {
        string current;
        map<string, int> distances;
        vector<string> visited;
        vector<string> path;
        string algorithm;
    };
    
    vector<AlgorithmStep> dijkstraWithSteps(string start, string end, int metricType) {
        vector<AlgorithmStep> steps;
        map<string, int> dist;
        map<string, string> prev;
        
        auto cmp = [](const pair<int, string>& a, const pair<int, string>& b) {
            return a.first > b.first;
        };
        priority_queue<pair<int, string>, vector<pair<int, string>>, decltype(cmp)> pq(cmp);
        
        for (auto& r : routers) dist[r.first] = INF;
        dist[start] = 0;
        pq.push({0, start});
        
        while (!pq.empty()) {
            auto currentPair = pq.top();
            int currentDist = currentPair.first;
            string u = currentPair.second;
            pq.pop();
            
            if (currentDist > dist[u]) continue;
            
            AlgorithmStep step;
            step.current = u;
            step.distances = dist;
            step.algorithm = "Dijkstra";
            
            vector<string> currentPath;
            string temp = u;
            while (!temp.empty()) {
                currentPath.push_back(temp);
                if (prev.find(temp) != prev.end()) {
                    temp = prev[temp];
                } else {
                    temp = "";
                }
            }
            reverse(currentPath.begin(), currentPath.end());
            step.path = currentPath;
            
            for (auto& d : dist) {
                if (d.second != INF) {
                    step.visited.push_back(d.first);
                }
            }
            
            steps.push_back(step);
            if (u == end) break;
            
            for (auto& edge : graph[u]) {
                int weight = getWeight(edge, metricType);
                if (dist[u] != INF && dist[u] + weight < dist[edge.to]) {
                    dist[edge.to] = dist[u] + weight;
                    prev[edge.to] = u;
                    pq.push({dist[edge.to], edge.to});
                }
            }
        }
        return steps;
    }
    
    vector<AlgorithmStep> aStarWithSteps(string start, string end, int metricType) {
        vector<AlgorithmStep> steps;
        map<string, int> gScore;
        map<string, int> fScore;
        map<string, string> prev;
        
        auto heuristic = [&](const string& a, const string& b) {
            Router ra = routers[a];
            Router rb = routers[b];
            return abs(ra.x - rb.x) + abs(ra.y - rb.y);
        };
        
        auto cmp = [&](const pair<int, string>& a, const pair<int, string>& b) {
            return a.first > b.first;
        };
        priority_queue<pair<int, string>, vector<pair<int, string>>, decltype(cmp)> pq(cmp);
        
        for (auto& r : routers) {
            gScore[r.first] = INF;
            fScore[r.first] = INF;
        }
        
        gScore[start] = 0;
        fScore[start] = heuristic(start, end);
        pq.push({fScore[start], start});
        
        while (!pq.empty()) {
            auto currentPair = pq.top();
            pq.pop();
            string current = currentPair.second;
            
            AlgorithmStep step;
            step.current = current;
            step.algorithm = "A*";
            step.distances = gScore;
            
            vector<string> currentPath;
            string temp = current;
            while (!temp.empty()) {
                currentPath.push_back(temp);
                if (prev.find(temp) != prev.end()) {
                    temp = prev[temp];
                } else {
                    temp = "";
                }
            }
            reverse(currentPath.begin(), currentPath.end());
            step.path = currentPath;
            
            for (auto& d : gScore) {
                if (d.second != INF) {
                    step.visited.push_back(d.first);
                }
            }
            
            steps.push_back(step);
            if (current == end) break;
            
            for (auto& edge : graph[current]) {
                int tentativeG = gScore[current] + getWeight(edge, metricType);
                if (tentativeG < gScore[edge.to]) {
                    prev[edge.to] = current;
                    gScore[edge.to] = tentativeG;
                    fScore[edge.to] = tentativeG + heuristic(edge.to, end);
                    pq.push({fScore[edge.to], edge.to});
                }
            }
        }
        return steps;
    }
    
    int getWeight(const Edge& edge, int metricType) {
        switch(metricType) {
            case 1: return edge.latency;
            case 2: return edge.cost;
            case 3: return 100 - edge.reliability;
            default: return edge.latency;
        }
    }
    
    string getMetricName(int metricType) {
        switch(metricType) {
            case 1: return "Latency";
            case 2: return "Cost";
            case 3: return "Reliability";
            default: return "Latency";
        }
    }
    
    string getMetricUnit(int metricType) {
        switch(metricType) {
            case 1: return "ms";
            case 2: return "$";
            case 3: return "%";
            default: return "ms";
        }
    }
    
    void drawEnhancedTopology(const AlgorithmStep* currentStep = nullptr, 
                            const vector<string>* finalPath = nullptr) {
        cout << "\n";
        cout << "    NETWORK TOPOLOGY MAP\n";
        cout << "    ====================\n\n";
        
        vector<vector<string>> grid(12, vector<string>(22, " . "));
        
        for (auto& router : routers) {
            int x = router.second.x;
            int y = router.second.y;
            if (x < 22 && y < 12) {
                grid[y][x] = " " + router.first + " ";
            }
        }
        
        set<string> drawnConnections;
        for (auto& routerPair : graph) {
            string from = routerPair.first;
            for (auto& edge : routerPair.second) {
                string connection = (from < edge.to) ? from + edge.to : edge.to + from;
                if (drawnConnections.find(connection) == drawnConnections.end()) {
                    drawWeightedConnection(grid, from, edge.to);
                    drawnConnections.insert(connection);
                }
            }
        }
        
        cout << "     ";
        for (int x = 0; x < 22; x++) cout << "---";
        cout << "\n";
        
        for (int y = 0; y < 12; y++) {
            cout << "     |";
            for (int x = 0; x < 22; x++) {
                string cell = grid[y][x];
                
                if (finalPath && cell.length() >= 3) {
                    string routerId = cell.substr(1, 1);
                    bool inPath = false;
                    for (auto& node : *finalPath) {
                        if (node == routerId) {
                            inPath = true;
                            break;
                        }
                    }
                    if (inPath) {
                        cout << "\033[1;32m" << cell << "\033[0m";
                        continue;
                    }
                }
                
                if (currentStep && cell.length() >= 3) {
                    string routerId = cell.substr(1, 1);
                    if (routerId == currentStep->current) {
                        cout << "\033[1;31m" << cell << "\033[0m";
                        continue;
                    }
                    bool visited = false;
                    for (auto& visitedNode : currentStep->visited) {
                        if (visitedNode == routerId) {
                            visited = true;
                            break;
                        }
                    }
                    if (visited) {
                        cout << "\033[1;33m" << cell << "\033[0m";
                        continue;
                    }
                }
                
                cout << cell;
            }
            cout << "|\n";
        }
        
        cout << "     ";
        for (int x = 0; x < 22; x++) cout << "---";
        cout << "\n";
        
        cout << "\nLEGEND: ";
        cout << "\033[1;31m[Current]\033[0m ";
        cout << "\033[1;33m[Visited]\033[0m ";
        cout << "\033[1;32m[Optimal Path]\033[0m\n";
    }
    
    void drawWeightedConnection(vector<vector<string>>& grid, string from, string to) {
        Router r1 = routers[from];
        Router r2 = routers[to];
        
        Edge edge;
        bool found = false;
        for (auto& e : graph[from]) {
            if (e.to == to) {
                edge = e;
                found = true;
                break;
            }
        }
        if (!found) return;
        
        int x1 = r1.x, y1 = r1.y;
        int x2 = r2.x, y2 = r2.y;
        
        if (x1 == x2) {
            for (int y = min(y1, y2) + 1; y < max(y1, y2); y++) {
                if (grid[y][x1] == " . ") grid[y][x1] = " | ";
            }
        } else if (y1 == y2) {
            for (int x = min(x1, x2) + 1; x < max(x1, x2); x++) {
                if (grid[y1][x] == " . ") grid[y1][x] = "---";
            }
        }
    }
    
    void displayAlgorithmComparison(string start, string end, int metricType) {
        cout << "\n" << string(70, '=') << "\n";
        cout << "         ALGORITHM PERFORMANCE COMPARISON\n";
        cout << string(70, '=') << "\n";
        
        auto dijkstraSteps = dijkstraWithSteps(start, end, metricType);
        auto aStarSteps = aStarWithSteps(start, end, metricType);
        
        cout << "\nMETRIC: " << getMetricName(metricType) << "\n";
        cout << "ROUTE: " << start << " -> " << end << "\n\n";
        
        cout << "+-------------+------------+----------------+----------------+\n";
        cout << "| Algorithm   | Steps      | Path Length    | Efficiency     |\n";
        cout << "+-------------+------------+----------------+----------------+\n";
        
        int dijkstraPathLen = INF;
        int aStarPathLen = INF;
        if (!dijkstraSteps.empty()) {
            auto it = dijkstraSteps.back().distances.find(end);
            if (it != dijkstraSteps.back().distances.end()) dijkstraPathLen = it->second;
        }
        if (!aStarSteps.empty()) {
            auto it2 = aStarSteps.back().distances.find(end);
            if (it2 != aStarSteps.back().distances.end()) aStarPathLen = it2->second;
        }
        
        string dijkstraPathStr = (dijkstraPathLen == INF) ? "No Path" : to_string(dijkstraPathLen);
        string aStarPathStr = (aStarPathLen == INF) ? "No Path" : to_string(aStarPathLen);
        
        printf("| Dijkstra    | %-10lu | %-14s | %-14s |\n", 
               dijkstraSteps.size(), dijkstraPathStr.c_str(), "Guaranteed Optimal");
        printf("| A*          | %-10lu | %-14s | %-14s |\n", 
               aStarSteps.size(), aStarPathStr.c_str(), "Heuristic Based");
        
        cout << "+-------------+------------+----------------+----------------+\n";
        
        if (!dijkstraSteps.empty() && !aStarSteps.empty()) {
            string bestAlgo = (aStarSteps.size() < dijkstraSteps.size()) ? "A*" : "Dijkstra";
            cout << "\nBEST ALGORITHM: " << bestAlgo << " (Fewer steps required)\n";
        }
    }
    
    void displayEnhancedStep(const AlgorithmStep& step, int stepNumber, int metricType) {
        cout << "\n" << string(60, '=') << "\n";
        cout << " STEP " << stepNumber << " : " << step.algorithm << " Algorithm\n";
        cout << string(60, '=') << "\n";
        
        cout << "\nCURRENT: [" << step.current << "]\n";
        
        cout << "\nDISTANCE TABLE:\n";
        cout << "+-------+-------------+----------+\n";
        cout << "| Router| Distance    | Status   |\n";
        cout << "+-------+-------------+----------+\n";
        
        for (auto& router : routers) {
            auto it = step.distances.find(router.first);
            int distVal = (it == step.distances.end()) ? INF : it->second;
            string distStr = (distVal == INF) ? "INF" : to_string(distVal) + getMetricUnit(metricType);
            string status;
            if (router.first == step.current) {
                status = "PROCESSING";
            } else {
                bool visited = false;
                for (auto& v : step.visited) {
                    if (v == router.first) {
                        visited = true;
                        break;
                    }
                }
                status = visited ? "VISITED" : "UNVISITED";
            }
            
            printf("|   %s   | %-11s | %-8s |\n", 
                   router.first.c_str(), distStr.c_str(), status.c_str());
        }
        cout << "+-------+-------------+----------+\n";
        
        cout << "\nCURRENT PATH: ";
        for (size_t i = 0; i < step.path.size(); i++) {
            if (i > 0) cout << " -> ";
            cout << step.path[i];
        }
        cout << "\n";
        
        cout << "\nPROGRESS: " << step.visited.size() << "/" << routers.size() << " routers explored\n";
    }
    
    void displayNetworkAnalysis() {
        cout << "\n" << string(60, '=') << "\n";
        cout << "         NETWORK ANALYSIS REPORT\n";
        cout << string(60, '=') << "\n";
        
        int totalNodes = routers.size();
        int totalEdges = 0;
        int totalLatency = 0;
        int totalCost = 0;
        double avgReliability = 0;
        
        set<string> countedEdges;
        for (auto& routerPair : graph) {
            for (auto& edge : routerPair.second) {
                string connection = (routerPair.first < edge.to) ? routerPair.first + edge.to : edge.to + routerPair.first;
                if (countedEdges.find(connection) == countedEdges.end()) {
                    totalEdges++;
                    totalLatency += edge.latency;
                    totalCost += edge.cost;
                    avgReliability += edge.reliability;
                    countedEdges.insert(connection);
                }
            }
        }
        if (totalEdges > 0) avgReliability /= totalEdges;
        
        int maxDegree = 0;
        string busiestRouter;
        for (auto& routerPair : graph) {
            if (routerPair.second.size() > (size_t)maxDegree) {
                maxDegree = routerPair.second.size();
                busiestRouter = routerPair.first;
            }
        }
        
        cout << "\nNETWORK METRICS:\n";
        cout << "• Total Routers: " << totalNodes << "\n";
        cout << "• Total Connections: " << totalEdges << "\n";
        double density = (totalNodes > 1) ? (2.0 * totalEdges / (totalNodes * (totalNodes - 1))) * 100 : 0.0;
        cout << "• Network Density: " << fixed << setprecision(1) << density << "%\n";
        if (totalEdges > 0) {
            cout << "• Average Latency: " << totalLatency / totalEdges << "ms\n";
            cout << "• Average Cost: $" << totalCost / totalEdges << "\n";
            cout << "• Average Reliability: " << avgReliability << "%\n";
        }
        cout << "• Busiest Router: " << busiestRouter << " (" << maxDegree << " connections)\n";
    }
    
    bool isValidRouter(const string& router) {
        return routers.find(router) != routers.end();
    }
};

int main() {
    AdvancedRouterNetwork network;
    network.buildNetwork();
    
    cout << "\n" << string(70, '=') << "\n";
    cout << "        ADVANCED NETWORK ROUTING SIMULATOR\n";
    cout << "     Multiple Algorithms + Enhanced Visualization\n";
    cout << string(70, '=') << "\n";
    
    network.displayNetworkAnalysis();
    network.drawEnhancedTopology();
    
    while (true) {
        cout << "\n" << string(50, '=') << "\n";
        cout << "           PATH FINDING SIMULATION\n";
        cout << string(50, '=') << "\n";
        
        cout << "\nAvailable Routers: A, B, C, D, E, F, G\n\n";
        
        string start, end, algoChoice, metricChoice, visualizationChoice;
        
        cout << "Enter source router (or 'quit' to exit): ";
        cin >> start;
        if (start == "quit" || start == "q") break;
        
        cout << "Enter destination router: ";
        cin >> end;
        
        cout << "Choose algorithm (1=Dijkstra, 2=A*): ";
        cin >> algoChoice;
        
        cout << "Optimize for (1=Latency, 2=Cost, 3=Reliability): ";
        cin >> metricChoice;
        
        cout << "Show step-by-step? (y/n): ";
        cin >> visualizationChoice;
        
        if (!network.isValidRouter(start) || !network.isValidRouter(end)) {
            cout << "Error: Invalid router names!\n";
            continue;
        }
        
        int algoType = stoi(algoChoice);
        int metricType = stoi(metricChoice);
        bool showSteps = (visualizationChoice == "y" || visualizationChoice == "Y");
        
        network.displayAlgorithmComparison(start, end, metricType);
        
        vector<AdvancedRouterNetwork::AlgorithmStep> steps;
        string algoName;
        
        if (algoType == 1) {
            steps = network.dijkstraWithSteps(start, end, metricType);
            algoName = "Dijkstra";
        } else {
            steps = network.aStarWithSteps(start, end, metricType);
            algoName = "A*";
        }
        
        if (showSteps) {
            for (size_t i = 0; i < steps.size(); i++) {
                network.displayEnhancedStep(steps[i], (int)i + 1, metricType);
                network.drawEnhancedTopology(&steps[i]);
                
                if (i < steps.size() - 1) {
                    cout << "\nPress Enter for next step...";
                    cin.ignore();
                    cin.get();
                }
            }
        }
        
        if (!steps.empty()) {
            auto& finalStep = steps.back();
            int finalDist = INF;
            auto it = finalStep.distances.find(end);
            if (it != finalStep.distances.end()) finalDist = it->second;
            
            if (finalDist != INF) {
                vector<string> finalPath = finalStep.path;
                
                cout << "\n" << string(60, '=') << "\n";
                cout << "             OPTIMAL PATH FOUND!\n";
                cout << string(60, '=') << "\n";
                
                cout << "\nROUTE: " << start << " -> " << end << "\n";
                cout << "TOTAL " << network.getMetricName(metricType) << ": " 
                     << finalDist << network.getMetricUnit(metricType) << "\n";
                cout << "PATH: ";
                for (size_t i = 0; i < finalPath.size(); i++) {
                    if (i > 0) cout << " -> ";
                    cout << finalPath[i];
                }
                cout << "\n";
                cout << "EFFICIENCY: " << steps.size() << " steps required\n";
                
                network.drawEnhancedTopology(nullptr, &finalPath);
            } else {
                cout << "\nNo path exists between " << start << " and " << end << "!\n";
            }
        } else {
            cout << "\nNo path exists between " << start << " and " << end << "!\n";
        }
    }
    
    cout << "\n" << string(50, '=') << "\n";
    cout << "   Thank you for using Advanced Routing Simulator!\n";
    cout << string(50, '=') << "\n";
    
    return 0;
}
