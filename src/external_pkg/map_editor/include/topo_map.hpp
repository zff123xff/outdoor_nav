/**
******************************************************************************
*
* @file       topo_map.hpp
* @author     Wei Wang -> shaxikai@outlook.com
* @date       2026.4.10
* @version    V1.0.0
* @brief      路网拓扑图（map/node/edge 文本段）解析、序列化与图算法辅助。
*
*****************************************************************************/

#include <cctype>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <cmath>
#include <algorithm>
#include <limits>
#include <iomanip>

class TopoMap
{
public:
    /// WGS84 近似地球半径（米），与平面 LLA→ENU 小范围公式一致
    static constexpr double kWgs84RadiusM = 6378137.0;

    static void llaToEnu(double latDeg, double lonDeg, double altM, double lat0Deg, double lon0Deg,
                         double alt0M, double *eastM, double *northM, double *upM)
    {
        const double kPi = 3.14159265358979323846;
        const double latR = latDeg * kPi / 180.0;
        const double lonR = lonDeg * kPi / 180.0;
        const double lat0R = lat0Deg * kPi / 180.0;
        const double lon0R = lon0Deg * kPi / 180.0;
        const double dlat = latR - lat0R;
        const double dlon = lonR - lon0R;
        *northM = kWgs84RadiusM * dlat;
        *eastM = kWgs84RadiusM * dlon * std::cos(lat0R);
        *upM = altM - alt0M;
    }

    /// `llaToEnu` 的逆：东/北/上（米）→ 纬度/经度（度）与椭球高（米）；与 `applyEnuFromLla` 使用同一原点
    static void enuToLla(double eastM, double northM, double upM, double lat0Deg, double lon0Deg, double alt0M,
                         double *latDeg, double *lonDeg, double *altM)
    {
        const double kPi = 3.14159265358979323846;
        const double lat0R = lat0Deg * kPi / 180.0;
        const double cos0 = std::cos(lat0R);
        const double dlat = northM / kWgs84RadiusM;
        const double dlon = (std::abs(cos0) > 1e-15) ? (eastM / (kWgs84RadiusM * cos0)) : 0.0;
        *latDeg = lat0Deg + dlat * 180.0 / kPi;
        *lonDeg = lon0Deg + dlon * 180.0 / kPi;
        *altM = alt0M + upM;
    }

    enum class NodeType {
        Waypoint = 0,
        Elevator = 1,
        Stair = 2,
        Entrance = 3,
    };

    enum class EdgeType {
        Bidirectional = 0,
        Unidirectional = 1
    };

    struct Node {
        int id;
        NodeType type;
        int mapId;
        float x, y, z;
        /// WGS84 纬度/经度（度）、椭球高（米）；无效时为 NaN（旧文件仅 xyz 时保持 NaN）
        double latDeg = std::numeric_limits<double>::quiet_NaN();
        double lonDeg = std::numeric_limits<double>::quiet_NaN();
        double altM = std::numeric_limits<double>::quiet_NaN();
    };

    struct Edge {
        int id = -1;                     // 默认无效id
        EdgeType type = EdgeType::Bidirectional;
        int mapId = -1;
        int nodeId1 = -1;
        int nodeId2 = -1;
        int obt = 0;
        float cost = 0.0f;

        Edge() = default;

        Edge(int id_, EdgeType type_, int mapId_, int n1, int n2, int obt_, float cost_)
            : id(id_), type(type_), mapId(mapId_), nodeId1(n1), nodeId2(n2), obt(obt_), cost(cost_) {}
    };

    struct SubMap {
        int id;
        std::string name;
    };
    
    std::vector<SubMap> subMaps;
    std::vector<Node>   nodes;
    std::vector<Edge>   edges;

    /// 是否启用经纬度 + ENU 工作流（写入 lla_mode:；关闭时仅用手动平面坐标，不弹原点、编辑里不显示经纬高）
    bool useLlaCoordinates = false;

    /// 局部 ENU 原点（与 origin: 段一致）；仅在 useLlaCoordinates 为真时参与保存与换算
    bool refLlaValid = false;
    double refLatDeg = 0.0;
    double refLonDeg = 0.0;
    double refAltM = 0.0;

    /// 若原点有效且节点经纬高均为有限值，则写入 n.x/y/z（东、北、上，米）
    bool applyEnuFromLla(Node &n) const
    {
        if (!useLlaCoordinates || !refLlaValid)
            return false;
        if (!std::isfinite(n.latDeg) || !std::isfinite(n.lonDeg) || !std::isfinite(n.altM))
            return false;
        double east, north, up;
        llaToEnu(n.latDeg, n.lonDeg, n.altM, refLatDeg, refLonDeg, refAltM, &east, &north, &up);
        n.x = static_cast<float>(east);
        n.y = static_cast<float>(north);
        n.z = static_cast<float>(up);
        return true;
    }

    /// 由 ENU（`n.x` 东、`n.y` 北、`n.z` 上，米）反算并写入 `latDeg/lonDeg/altM`；需已启用经纬度模式且原点有效
    bool applyLlaFromEnu(Node &n) const
    {
        if (!useLlaCoordinates || !refLlaValid)
            return false;
        double la, lo, al;
        enuToLla(static_cast<double>(n.x), static_cast<double>(n.y), static_cast<double>(n.z), refLatDeg, refLonDeg,
                 refAltM, &la, &lo, &al);
        n.latDeg = la;
        n.lonDeg = lo;
        n.altM = al;
        return true;
    }

    /// 按无向图统计连通分量个数（节点为顶点，边连接两端；无边相连的孤立节点各算一个分量）。无节点时为 0。
    int countUndirectedTopoComponents() const
    {
        const std::size_t n = nodes.size();
        if (n == 0)
            return 0;
        std::unordered_map<int, std::size_t> idToIdx;
        idToIdx.reserve(n);
        for (std::size_t i = 0; i < n; ++i)
            idToIdx[nodes[i].id] = i;
        std::vector<std::vector<std::size_t>> adj(n);
        for (const auto &e : edges) {
            const auto it1 = idToIdx.find(e.nodeId1);
            const auto it2 = idToIdx.find(e.nodeId2);
            if (it1 == idToIdx.end() || it2 == idToIdx.end())
                continue;
            const std::size_t a = it1->second;
            const std::size_t b = it2->second;
            if (a == b)
                continue;
            adj[a].push_back(b);
            adj[b].push_back(a);
        }
        std::vector<bool> vis(n, false);
        int comp = 0;
        for (std::size_t i = 0; i < n; ++i) {
            if (vis[i])
                continue;
            ++comp;
            std::queue<std::size_t> q;
            q.push(i);
            vis[i] = true;
            while (!q.empty()) {
                const std::size_t u = q.front();
                q.pop();
                for (std::size_t v : adj[u]) {
                    if (!vis[v]) {
                        vis[v] = true;
                        q.push(v);
                    }
                }
            }
        }
        return comp;
    }

    /// 无向意义下是否全图单一连通（无节点时视为无需检查）
    bool isUndirectedTopoConnected() const { return nodes.empty() || countUndirectedTopoComponents() <= 1; }

    static void trimTopoLine(std::string &line)
    {
        while (!line.empty() && std::isspace(static_cast<unsigned char>(line.front())))
            line.erase(line.begin());
        while (!line.empty() && std::isspace(static_cast<unsigned char>(line.back())))
            line.pop_back();
    }

    template <typename Stream>
    bool parseTopoStream(Stream &in)
    {
        subMaps.clear();
        nodes.clear();
        edges.clear();
        useLlaCoordinates = false;
        refLlaValid = false;
        refLatDeg = refLonDeg = refAltM = 0.0;
        bool llaModeParsed = false;

        std::string line;
        enum Section { NONE, MAP, LLA_MODE, ORIGIN, NODE, EDGE };
        Section current = NONE;

        while (std::getline(in, line)) {
            const auto hash = line.find('#');
            if (hash != std::string::npos)
                line = line.substr(0, hash);
            trimTopoLine(line);
            if (line.empty())
                continue;
            if (line.rfind("map:", 0) == 0) {
                current = MAP;
                continue;
            }
            if (line.rfind("lla_mode:", 0) == 0) {
                current = LLA_MODE;
                continue;
            }
            if (line.rfind("origin:", 0) == 0) {
                current = ORIGIN;
                continue;
            }
            if (line.rfind("node:", 0) == 0) {
                current = NODE;
                continue;
            }
            if (line.rfind("edge:", 0) == 0) {
                current = EDGE;
                continue;
            }

            std::istringstream iss(line);
            if (current == MAP) {
                int id;
                std::string name;
                if (iss >> id >> name) {
                    subMaps.push_back({id, name});
                }
            } else if (current == LLA_MODE) {
                int v;
                if (iss >> v) {
                    useLlaCoordinates = (v != 0);
                    llaModeParsed = true;
                }
            } else if (current == ORIGIN) {
                double la, lo, al;
                if (iss >> la >> lo >> al) {
                    refLatDeg = la;
                    refLonDeg = lo;
                    refAltM = al;
                    refLlaValid = true;
                }
            } else if (current == NODE) {
                int id, type, mapId;
                float x, y, z;
                if (iss >> id >> type >> mapId >> x >> y >> z) {
                    Node n{id, static_cast<NodeType>(type), mapId, x, y, z};
                    double la, lo, al;
                    if (iss >> la >> lo >> al) {
                        n.latDeg = la;
                        n.lonDeg = lo;
                        n.altM = al;
                    }
                    nodes.push_back(n);
                }
            } else if (current == EDGE) {
                int id, type, mapId, from, to, obt;
                if (iss >> id >> type >> mapId >> from >> to >> obt) {
                    Edge tmp = {id, static_cast<EdgeType>(type), mapId, from, to, obt, 0.0f};
                    edgeCost(tmp);
                    edges.push_back(tmp);
                }
            }
        }

        if (!llaModeParsed && refLlaValid)
            useLlaCoordinates = true;

        std::cout << "Loaded " << subMaps.size() << " maps, "
                  << nodes.size() << " nodes, "
                  << edges.size() << " edges\n";
        return true;
    }

    bool loadTopoMapFromString(const std::string &text)
    {
        std::istringstream iss(text);
        return parseTopoStream(iss);
    }

    bool loadTopoMap(const std::string &path)
    {
        std::ifstream file(path);
        if (!file.is_open()) {
            std::cerr << "Failed to open map file: " << path << std::endl;
            return false;
        }
        return parseTopoStream(file);
    }

    std::string serializeTopoText() const
    {
        std::ostringstream oss;
        oss << std::setprecision(15);
        oss << "map:\n";
        for (const auto &sm : subMaps)
            oss << sm.id << ' ' << sm.name << '\n';
        oss << "lla_mode:\n" << (useLlaCoordinates ? 1 : 0) << '\n';
        if (useLlaCoordinates && refLlaValid) {
            oss << "origin:\n";
            oss << refLatDeg << ' ' << refLonDeg << ' ' << refAltM << '\n';
        }
        oss << "node:\n";
        for (const auto &n : nodes) {
            oss << n.id << ' ' << static_cast<int>(n.type) << ' ' << n.mapId << ' ' << n.x << ' ' << n.y << ' '
                << n.z;
            if (std::isfinite(n.latDeg) && std::isfinite(n.lonDeg) && std::isfinite(n.altM))
                oss << ' ' << n.latDeg << ' ' << n.lonDeg << ' ' << n.altM;
            else
                oss << " nan nan nan";
            oss << '\n';
        }
        oss << "edge:\n";
        for (const auto &e : edges)
            oss << e.id << ' ' << static_cast<int>(e.type) << ' ' << e.mapId << ' ' << e.nodeId1 << ' '
                << e.nodeId2 << ' ' << e.obt << '\n';
        return oss.str();
    }

    bool empty() const { return subMaps.empty() && nodes.empty() && edges.empty(); }

    // 返回对应edge，找不到返回默认构造的edge(id==-1表示无效)
    Edge getEdgeByNodeId(int nodeId1, int nodeId2) const 
    {
        for (const auto& edge : edges) {
            if ((edge.nodeId1 == nodeId1 && edge.nodeId2 == nodeId2) ||
                (edge.nodeId1 == nodeId2 && edge.nodeId2 == nodeId1)) {
                return edge;
            }
        }
        return Edge{};  // 默认构造的edge
    }

    void edgeCost(Edge &e)
    {
        float dis = nodeDis(e.nodeId1, e.nodeId2);
        e.cost = dis;
    }

    float nodeDis(int id1, int id2) const
    {
        const Node *pa = nullptr;
        const Node *pb = nullptr;
        for (const auto &n : nodes) {
            if (n.id == id1)
                pa = &n;
            if (n.id == id2)
                pb = &n;
        }
        if (!pa || !pb)
            return 0.0f;
        float dx = pa->x - pb->x;
        float dy = pa->y - pb->y;
        float dz = pa->z - pb->z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    bool nearestNode(double x, double y, double z, Node &nearest, double &minDist) const
    {
        if (nodes.empty()) {
            return false;
        }

        minDist = std::numeric_limits<double>::max();
        bool found = false;

        for (const auto &node : nodes) {
            double dx = node.x - x;
            double dy = node.y - y;
            double dz = node.z - z;
            double dist = std::sqrt(dx * dx + dy * dy + dz * dz);

            if (dist < minDist) {
                minDist = dist;
                nearest = node;
                found = true;
            }
        }

        return found;
    }

    std::vector<int> astar(int startId, int goalId) const
    {
        std::unordered_map<int, std::vector<std::pair<int, float>>> adj;
        buildAdjacency(edges, adj);

        std::unordered_map<int, Node> nodeMap;
        for (const auto& node : nodes)
            nodeMap[node.id] = node;

        std::unordered_map<int, float> gScore;
        std::unordered_map<int, float> fScore;
        std::unordered_map<int, int> cameFrom;

        auto cmp = [&](int a, int b) { return fScore[a] > fScore[b]; };
        std::priority_queue<int, std::vector<int>, decltype(cmp)> openSet(cmp);

        for (const auto& node : nodes) {
            gScore[node.id] = std::numeric_limits<float>::infinity();
            fScore[node.id] = std::numeric_limits<float>::infinity();
        }

        gScore[startId] = 0.0f;
        fScore[startId] = heuristic(nodeMap[startId], nodeMap[goalId]);
        openSet.push(startId);

        std::unordered_set<int> openSetLookup{startId};

        while (!openSet.empty()) {
            int current = openSet.top();
            openSet.pop();
            openSetLookup.erase(current);

            if (current == goalId) {
                std::vector<int> path;
                while (cameFrom.count(current)) {
                    path.push_back(current);
                    current = cameFrom[current];
                }
                path.push_back(startId);
                std::reverse(path.begin(), path.end());
                std::cerr << path.size() << std::endl;
                return path;
            }

            for (const auto& [neighbor, cost] : adj[current]) {
                float tentativeG = gScore[current] + cost;
                if (tentativeG < gScore[neighbor]) {
                    cameFrom[neighbor] = current;
                    gScore[neighbor] = tentativeG;
                    fScore[neighbor] = tentativeG + heuristic(nodeMap[neighbor], nodeMap[goalId]);
                    if (!openSetLookup.count(neighbor)) {
                        openSet.push(neighbor);
                        openSetLookup.insert(neighbor);
                    }
                }
            }
        }

        return {};
    }

private:
    void buildAdjacency(const std::vector<Edge>& edges,
                        std::unordered_map<int, std::vector<std::pair<int, float>>>& adj) const
    {
        adj.clear();
        for (const auto& edge : edges) {
            adj[edge.nodeId1].emplace_back(edge.nodeId2, edge.cost);
            if (edge.type == EdgeType::Bidirectional) {
                adj[edge.nodeId2].emplace_back(edge.nodeId1, edge.cost);
            }
        }
    }

    float heuristic(const Node& a, const Node& b) const
    {
        float dx = a.x - b.x;
        float dy = a.y - b.y;
        float dz = a.z - b.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }
};
