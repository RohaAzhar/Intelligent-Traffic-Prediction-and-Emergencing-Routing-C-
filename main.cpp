#include <SFML/Graphics.hpp>
#include <iostream>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <cmath>
#include <cstring>
#include <new>
#include "DataStructures.h"

using namespace std;
using namespace sf;

// Interactive Intelligent Traffic Prediction & Emergency Routing Simulator
// SFML 2.6 / C++17. No STL containers or STL algorithms are used.

const int NODE_COUNT = 8;
const int MAX_CARS = 180;
const int MAX_ROUTE_NODES = 16;
const float PI_VALUE = 3.14159265f;

struct TrafficCar
{
    int edgeId;
    int direction; // 1 = fromNode to toNode, -1 = toNode to fromNode
    float progress;
    float speed;
    Color color;
    bool active;
};

struct Button
{
    FloatRect bounds;
    const char* caption;
    int id;
};

struct AppState
{
    DirectedWeightedGraph* graph;
    MaxHeap* hotspotHeap;
    TrafficBST* roadBST;
    DisjointSet* connectivity;

    TrafficCar cars[MAX_CARS];

    int carCount;
    int startNode;
    int targetNode;
    int selectedEdge;

    int route[MAX_ROUTE_NODES];
    int routeLength;

    float routeETA;

    bool routeFound;
    bool autoTraffic;
    bool ambulanceMoving;

    int ambulanceStep;

    float ambulanceProgress;
    float ambulanceX;
    float ambulanceY;

    int selectionMode;
    int totalAccidents;

    char status[160];

    AppState()
    {
        graph = new DirectedWeightedGraph(NODE_COUNT);
        hotspotHeap = new MaxHeap(64);
        roadBST = new TrafficBST();
        connectivity = new DisjointSet(NODE_COUNT);

        carCount = 0;

        startNode = 0;
        targetNode = 7;
        selectedEdge = -1;

        routeLength = 0;
        routeETA = -1.0f;
        routeFound = false;

        autoTraffic = false;
        ambulanceMoving = false;

        ambulanceStep = 0;
        ambulanceProgress = 0.0f;

        ambulanceX = 115.0f;
        ambulanceY = 145.0f;

        selectionMode = 0;
        totalAccidents = 0;

        strcpy(
            status,
            "Select a road, then deploy traffic or report an incident."
        );
    }

    ~AppState()
    {
        delete graph;
        delete hotspotHeap;
        delete roadBST;
        delete connectivity;
    }
};

Font appFont;

// ==========================================
// STATUS MESSAGE
// ==========================================

void setStatus(AppState& s, const char* message)
{
    strncpy(s.status, message, sizeof(s.status) - 1);
    s.status[sizeof(s.status) - 1] = '\0';
}

// ==========================================
// BUILD CITY NETWORK
// ==========================================

void buildNetwork(AppState& s)
{
    s.graph->setNode(0, "N0 Ambulance Station", 115, 145, false);
    s.graph->setNode(1, "N1 North Plaza", 355, 115, false);
    s.graph->setNode(2, "N2 Tech Square", 625, 140, false);
    s.graph->setNode(3, "N3 West Market", 125, 385, false);
    s.graph->setNode(4, "N4 Central Hub", 380, 360, false);
    s.graph->setNode(5, "N5 East Bridge", 645, 375, false);
    s.graph->setNode(6, "N6 South Gate", 235, 605, false);
    s.graph->setNode(7, "N7 City Hospital", 615, 605, true);

    s.graph->addDirectedEdge(0, 1, "R0 North Blvd", 4.0f, 0.25f);
    s.graph->addDirectedEdge(0, 3, "R1 West Ave", 5.0f, 0.20f);
    s.graph->addDirectedEdge(1, 2, "R2 Skyline Hwy", 5.0f, 0.45f);
    s.graph->addDirectedEdge(1, 4, "R3 Civic Link", 3.5f, 0.68f);
    s.graph->addDirectedEdge(3, 4, "R4 Market St", 4.0f, 0.30f);
    s.graph->addDirectedEdge(3, 6, "R5 South Trail", 6.0f, 0.15f);
    s.graph->addDirectedEdge(4, 2, "R6 Metro Bypass", 4.5f, 0.35f);
    s.graph->addDirectedEdge(4, 5, "R7 Central Exp", 4.0f, 0.72f);
    s.graph->addDirectedEdge(4, 6, "R8 Park Rd", 4.5f, 0.25f);
    s.graph->addDirectedEdge(2, 5, "R9 River Rd", 4.0f, 0.40f);
    s.graph->addDirectedEdge(5, 7, "R10 Med Corridor", 3.5f, 0.55f);
    s.graph->addDirectedEdge(6, 7, "R11 South Ring", 6.5f, 0.20f);
    s.graph->addDirectedEdge(6, 4, "R12 Park North", 4.5f, 0.20f);
    s.graph->addDirectedEdge(5, 4, "R13 Central West", 4.0f, 0.30f);

    s.ambulanceX = s.graph->getNode(s.startNode).x;
    s.ambulanceY = s.graph->getNode(s.startNode).y;
}

// ==========================================
// CLAMP CONGESTION VALUE
// ==========================================

float clamp01(float v)
{
    if (v < 0.05f)
    {
        return 0.05f;
    }

    if (v > 0.98f)
    {
        return 0.98f;
    }

    return v;
}

// ==========================================
// REBUILD ANALYTICS AND CALCULATE ROUTE
// ==========================================

void rebuildAnalytics(AppState& s)
{
    s.hotspotHeap->clear();
    s.roadBST->clear();
    s.connectivity->reset();

    for (int u = 0; u < NODE_COUNT; u++)
    {
        RoadEdge* e = s.graph->getNode(u).head;

        while (e)
        {
            e->predictedCongestion = e->history->predictNextLoad();

            s.hotspotHeap->push(
                e->edgeId,
                e->roadName,
                e->isBlocked ? 1.0f : e->predictedCongestion
            );

            if (!e->isBlocked)
            {
                s.connectivity->unionSets(e->fromNode, e->toNode);

                s.roadBST->insert(
                    e->getPredictedWeight(),
                    e->edgeId,
                    e->roadName
                );
            }

            e = e->next;
        }
    }

    // Disjoint Set gives a weak-connectivity diagnostic.
    // Dijkstra checks actual directed reachability and determines the route.

    float dist[NODE_COUNT];
    int parent[NODE_COUNT];
    bool visited[NODE_COUNT];

    for (int i = 0; i < NODE_COUNT; i++)
    {
        dist[i] = 1.0e9f;
        parent[i] = -1;
        visited[i] = false;
    }

    MinHeap queue(128);

    dist[s.startNode] = 0.0f;
    queue.push(s.startNode, 0.0f);

    while (!queue.isEmpty())
    {
        MinHeapNode item = queue.pop();

        int u = item.vertex;

        if (u < 0 || u >= NODE_COUNT || visited[u])
        {
            continue;
        }

        visited[u] = true;

        // Scan all roads because a two-way road can also be entered
        // through its toNode end.
        for (int roadNode = 0; roadNode < NODE_COUNT; roadNode++)
        {
            RoadEdge* e = s.graph->getNode(roadNode).head;
            while (e)
            {
                int v = -1;
                if (e->fromNode == u) v = e->toNode;
                else if (e->isBidirectional && e->toNode == u) v = e->fromNode;

                if (v >= 0 && !e->isBlocked)
                {
                    float w = e->getPredictedWeight();
                    if (dist[u] + w < dist[v])
                    {
                        dist[v] = dist[u] + w;
                        parent[v] = u;
                        queue.push(v, dist[v]);
                    }
                }
                e = e->next;
            }
        }
    }

    s.routeLength = 0;
    s.routeETA = -1.0f;
    s.routeFound = false;

    if (dist[s.targetNode] < 1.0e8f)
    {
        int reversePath[MAX_ROUTE_NODES];

        int count = 0;
        int cur = s.targetNode;

        while (cur != -1 && count < MAX_ROUTE_NODES)
        {
            reversePath[count++] = cur;
            cur = parent[cur];
        }

        for (int i = 0; i < count; i++)
        {
            s.route[i] = reversePath[count - 1 - i];
        }

        s.routeLength = count;
        s.routeETA = dist[s.targetNode];
        s.routeFound = true;
    }
}

// ==========================================
// MANUALLY DEPLOY VEHICLES
// ==========================================

void addVehicles(AppState& s, int amount)
{
    if (s.selectedEdge < 0)
    {
        setStatus(s, "First click a road on the map to select it.");
        return;
    }

    RoadEdge* e = s.graph->findEdgeById(s.selectedEdge);

    if (!e)
    {
        return;
    }

    if (e->isBlocked)
    {
        setStatus(s, "That road is blocked. Reopen it before deploying traffic.");
        return;
    }

    int added = 0;

    for (int i = 0; i < amount && s.carCount < MAX_CARS; i++)
    {
        TrafficCar& c = s.cars[s.carCount++];

        c.edgeId = e->edgeId;
        c.direction = (e->isBidirectional && rand() % 2 == 0) ? -1 : 1;
        c.progress = 0.05f + (float)(rand() % 80) / 100.0f;
        c.speed = 48.0f + (float)(rand() % 35);

        int palette = rand() % 5;

        c.color = palette == 0 ? Color(245, 245, 245) :
                  palette == 1 ? Color(255, 198, 55) :
                  palette == 2 ? Color(95, 175, 245) :
                  palette == 3 ? Color(255, 130, 100) :
                                 Color(120, 210, 160);

        c.active = true;
        added++;
    }

    e->currentCongestion = clamp01(
        e->currentCongestion + 0.035f * added
    );

    e->history->enqueue(e->currentCongestion);

    rebuildAnalytics(s);

    char msg[150];

    snprintf(
        msg,
        sizeof(msg),
        "Deployed %d vehicle(s) on %s.",
        added,
        e->roadName
    );

    setStatus(s, msg);
}

// ==========================================
// REPORT TRAFFIC INCIDENT
// ==========================================

void reportIncident(AppState& s)
{
    if (s.selectedEdge < 0)
    {
        setStatus(s, "Select a road first, then report an incident.");
        return;
    }

    RoadEdge* e = s.graph->findEdgeById(s.selectedEdge);

    if (!e)
    {
        return;
    }

    if (e->isBlocked)
    {
        setStatus(s, "This road is already closed. Reopen it to clear the incident.");
        return;
    }

    e->currentCongestion = clamp01(
        e->currentCongestion + 0.38f
    );

    e->history->enqueue(e->currentCongestion);

    s.totalAccidents++;

    rebuildAnalytics(s);

    setStatus(
        s,
        "Incident reported: congestion increased. Route has been recalculated."
    );
}

// ==========================================
// BLOCK OR REOPEN ROAD
// ==========================================

void toggleRoadBlock(AppState& s)
{
    if (s.selectedEdge < 0)
    {
        setStatus(s, "Select a road first, then block or reopen it.");
        return;
    }

    RoadEdge* e = s.graph->findEdgeById(s.selectedEdge);

    if (!e)
    {
        return;
    }

    e->isBlocked = !e->isBlocked;

    if (e->isBlocked)
    {
        setStatus(
            s,
            "Road closed. Emergency route recalculated around the closure."
        );
    }
    else
    {
        e->currentCongestion = 0.35f;
        e->history->enqueue(e->currentCongestion);

        setStatus(s, "Road reopened and traffic flow restored.");
    }

    rebuildAnalytics(s);
}

// ==========================================
// TOGGLE SELECTED ROAD DIRECTION
// ==========================================

void toggleRoadDirection(AppState& s)
{
    if (s.selectedEdge < 0)
    {
        setStatus(s, "Select a road first, then change its direction.");
        return;
    }

    RoadEdge* e = s.graph->findEdgeById(s.selectedEdge);
    if (!e) return;

    e->isBidirectional = !e->isBidirectional;
    s.ambulanceMoving = false;
    rebuildAnalytics(s);

    char message[150];
    snprintf(message, sizeof(message), "%s is now %s.", e->roadName,
             e->isBidirectional ? "TWO-WAY" : "ONE-WAY");
    setStatus(s, message);
}

// ==========================================
// AUTOMATIC TRAFFIC DEPLOYMENT
// ==========================================

void autoDeployTraffic(AppState& s)
{
    // Automatic mode continuously introduces vehicles onto open roads.

    RoadEdge* available[32];

    int count = 0;

    for (int u = 0; u < NODE_COUNT; u++)
    {
        RoadEdge* e = s.graph->getNode(u).head;

        while (e && count < 32)
        {
            if (!e->isBlocked)
            {
                available[count++] = e;
            }

            e = e->next;
        }
    }

    if (count == 0 || s.carCount >= MAX_CARS)
    {
        return;
    }

    int waves = 2 + rand() % 3;

    for (int v = 0; v < waves && s.carCount < MAX_CARS; v++)
    {
        RoadEdge* e = available[rand() % count];

        TrafficCar& c = s.cars[s.carCount++];

        c.edgeId = e->edgeId;
        c.direction = (e->isBidirectional && rand() % 2 == 0) ? -1 : 1;
        c.progress = 0.02f;
        c.speed = 48.0f + (float)(rand() % 35);

        int palette = rand() % 5;

        c.color = palette == 0 ? Color(245, 245, 245) :
                  palette == 1 ? Color(255, 198, 55) :
                  palette == 2 ? Color(95, 175, 245) :
                  palette == 3 ? Color(255, 130, 100) :
                                 Color(120, 210, 160);

        c.active = true;

        e->currentCongestion = clamp01(
            e->currentCongestion + 0.018f
        );

        e->history->enqueue(e->currentCongestion);
    }

    rebuildAnalytics(s);
}

// ==========================================
// UPDATE TRAFFIC CONDITIONS
// ==========================================

void advanceTraffic(AppState& s)
{
    for (int u = 0; u < NODE_COUNT; u++)
    {
        RoadEdge* e = s.graph->getNode(u).head;

        while (e)
        {
            if (!e->isBlocked)
            {
                float randomChange = ((rand() % 21) - 10) / 100.0f;

                // Vehicle count also influences traffic load.

                int onRoad = 0;

                for (int i = 0; i < s.carCount; i++)
                {
                    if (s.cars[i].active && s.cars[i].edgeId == e->edgeId)
                    {
                        onRoad++;
                    }
                }

                e->currentCongestion = clamp01(
                    e->currentCongestion +
                    randomChange +
                    (onRoad > 8 ? 0.025f : 0.0f)
                );

                e->history->enqueue(e->currentCongestion);
            }

            e = e->next;
        }
    }

    rebuildAnalytics(s);

    setStatus(
        s,
        "Traffic conditions updated. Forecasts and route costs refreshed."
    );
}

// ==========================================
// UPDATE VEHICLE POSITIONS
// ==========================================

void updateCars(AppState& s, float dt)
{
    for (int i = 0; i < s.carCount; i++)
    {
        TrafficCar& c = s.cars[i];
        if (!c.active) continue;

        RoadEdge* e = s.graph->findEdgeById(c.edgeId);
        if (!e || e->isBlocked) continue;

        int startNode = (c.direction == 1) ? e->fromNode : e->toNode;
        int endNode = (c.direction == 1) ? e->toNode : e->fromNode;

        float dx = s.graph->getNode(endNode).x - s.graph->getNode(startNode).x;
        float dy = s.graph->getNode(endNode).y - s.graph->getNode(startNode).y;
        float length = sqrt(dx * dx + dy * dy);
        if (length < 1.0f) length = 1.0f;

        float factor = 1.05f - e->predictedCongestion * 0.78f;
        if (factor < 0.18f) factor = 0.18f;
        c.progress += (c.speed * factor * dt) / length;

        if (c.progress >= 1.0f)
        {
            int currentNode = endNode;
            RoadEdge* candidates[28];
            int directions[28];
            int count = 0;

            for (int n = 0; n < NODE_COUNT; n++)
            {
                RoadEdge* next = s.graph->getNode(n).head;
                while (next && count < 28)
                {
                    if (!next->isBlocked && next->edgeId != e->edgeId)
                    {
                        if (next->fromNode == currentNode)
                        {
                            candidates[count] = next;
                            directions[count++] = 1;
                        }
                        else if (next->isBidirectional && next->toNode == currentNode)
                        {
                            candidates[count] = next;
                            directions[count++] = -1;
                        }
                    }
                    next = next->next;
                }
            }

            if (count > 0)
            {
                int choice = rand() % count;
                c.edgeId = candidates[choice]->edgeId;
                c.direction = directions[choice];
                c.progress = 0.0f;
            }
            else c.active = false;
        }
    }
}

// ==========================================
// DISPATCH AMBULANCE
// ==========================================

void dispatchAmbulance(AppState& s)
{
    if (!s.routeFound || s.routeLength < 2)
    {
        setStatus(
            s,
            "No available directed route. Reopen a connecting road or choose another destination."
        );

        return;
    }

    s.ambulanceMoving = true;
    s.ambulanceStep = 0;
    s.ambulanceProgress = 0.0f;

    s.ambulanceX = s.graph->getNode(s.startNode).x;
    s.ambulanceY = s.graph->getNode(s.startNode).y;

    setStatus(
        s,
        "Ambulance dispatched. Emergency route is highlighted in cyan."
    );
}

// ==========================================
// UPDATE AMBULANCE POSITION
// ==========================================

void updateAmbulance(AppState& s, float dt)
{
    if (!s.ambulanceMoving)
    {
        return;
    }

    if (s.ambulanceStep >= s.routeLength - 1)
    {
        s.ambulanceMoving = false;

        setStatus(
            s,
            "Mission complete: ambulance reached its destination."
        );

        return;
    }

    int u = s.route[s.ambulanceStep];
    int v = s.route[s.ambulanceStep + 1];

    RoadEdge* chosen = nullptr;
    for (int n = 0; n < NODE_COUNT && !chosen; n++)
    {
        RoadEdge* e = s.graph->getNode(n).head;
        while (e)
        {
            if (!e->isBlocked &&
                ((e->fromNode == u && e->toNode == v) ||
                 (e->isBidirectional && e->fromNode == v && e->toNode == u)))
            {
                chosen = e;
                break;
            }
            e = e->next;
        }
    }

    if (!chosen)
    {
        s.ambulanceMoving = false;

        rebuildAnalytics(s);

        setStatus(
            s,
            "Route changed or blocked. Calculate and dispatch again."
        );

        return;
    }

    float x1 = s.graph->getNode(u).x;
    float y1 = s.graph->getNode(u).y;

    float x2 = s.graph->getNode(v).x;
    float y2 = s.graph->getNode(v).y;

    s.ambulanceProgress += dt * (
        0.34f + 0.55f * (1.0f - chosen->predictedCongestion)
    );

    if (s.ambulanceProgress >= 1.0f)
    {
        s.ambulanceProgress = 0;
        s.ambulanceStep++;

        s.ambulanceX = x2;
        s.ambulanceY = y2;

        if (s.ambulanceStep >= s.routeLength - 1)
        {
            s.ambulanceMoving = false;

            setStatus(
                s,
                "Mission complete: ambulance reached its destination."
            );
        }
    }
    else
    {
        s.ambulanceX = x1 + (x2 - x1) * s.ambulanceProgress;
        s.ambulanceY = y1 + (y2 - y1) * s.ambulanceProgress;
    }
}

// ==========================================
// DISTANCE BETWEEN POINT AND ROAD
// ==========================================

float pointSegmentDistance(
    float px,
    float py,
    float x1,
    float y1,
    float x2,
    float y2
)
{
    float dx = x2 - x1;
    float dy = y2 - y1;

    float len = dx * dx + dy * dy;

    if (len == 0)
    {
        return 99999;
    }

    float t = ((px - x1) * dx + (py - y1) * dy) / len;

    if (t < 0)
    {
        t = 0;
    }

    if (t > 1)
    {
        t = 1;
    }

    float qx = x1 + t * dx;
    float qy = y1 + t * dy;

    return sqrt((px - qx) * (px - qx) + (py - qy) * (py - qy));
}

// ==========================================
// FIND NODE AT MOUSE POSITION
// ==========================================

int findNodeAt(AppState& s, float x, float y)
{
    for (int i = 0; i < NODE_COUNT; i++)
    {
        float dx = x - s.graph->getNode(i).x;
        float dy = y - s.graph->getNode(i).y;

        if (dx * dx + dy * dy < 30 * 30)
        {
            return i;
        }
    }

    return -1;
}

// ==========================================
// FIND ROAD AT MOUSE POSITION
// ==========================================

int findRoadAt(AppState& s, float x, float y)
{
    int found = -1;
    float best = 15.0f;

    for (int u = 0; u < NODE_COUNT; u++)
    {
        RoadEdge* e = s.graph->getNode(u).head;

        while (e)
        {
            float d = pointSegmentDistance(
                x,
                y,
                s.graph->getNode(e->fromNode).x,
                s.graph->getNode(e->fromNode).y,
                s.graph->getNode(e->toNode).x,
                s.graph->getNode(e->toNode).y
            );

            if (d < best)
            {
                best = d;
                found = e->edgeId;
            }

            e = e->next;
        }
    }

    return found;
}

// ==========================================
// CHECK WHETHER ROAD IS IN ROUTE
// ==========================================

bool routeEdge(AppState& s, int u, int v)
{
    for (int i = 0; i < s.routeLength - 1; i++)
    {
        if ((s.route[i] == u && s.route[i + 1] == v) ||
            (s.route[i] == v && s.route[i + 1] == u))
        {
            return true;
        }
    }

    return false;
}

// ==========================================
// DRAW TEXT
// ==========================================

void drawText(
    RenderWindow& w,
    const char* str,
    float x,
    float y,
    unsigned size,
    Color color = Color(225, 233, 245)
)
{
    Text t;

    t.setFont(appFont);
    t.setString(str);
    t.setCharacterSize(size);
    t.setFillColor(color);
    t.setPosition(x, y);

    w.draw(t);
}

// ==========================================
// DRAW BUTTON
// ==========================================

void drawButton(RenderWindow& w, const Button& b, bool active = false, bool hovered = false)
{
    RectangleShape r(
        Vector2f(b.bounds.width, b.bounds.height)
    );

    r.setPosition(b.bounds.left, b.bounds.top);

    // Hover uses a brighter shade. Active buttons keep their active color.
    if (active)
    {
        r.setFillColor(Color(0, 105, 135));
        r.setOutlineColor(Color(0, 220, 245));
    }
    else if (hovered)
    {
        r.setFillColor(Color(58, 82, 112));
        r.setOutlineColor(Color(100, 220, 245));
    }
    else
    {
        r.setFillColor(Color(39, 51, 72));
        r.setOutlineColor(Color(83, 105, 140));
    }

    r.setOutlineThickness(hovered ? 2.0f : 1.2f);

    w.draw(r);

    Text t;

    t.setFont(appFont);
    t.setString(b.caption);
    t.setCharacterSize(13);
    t.setStyle(Text::Bold);
    t.setFillColor(Color::White);

    FloatRect tb = t.getLocalBounds();

    t.setPosition(
        b.bounds.left + (b.bounds.width - tb.width) / 2.0f,
        b.bounds.top + 8
    );

    w.draw(t);
}

// ==========================================
// DRAW CITY MAP
// ==========================================

void drawMap(RenderWindow& w, AppState& s, float timer)
{
    RectangleShape bg(Vector2f(780, 710));

    bg.setPosition(15, 15);
    bg.setFillColor(Color(20, 26, 37));
    bg.setOutlineThickness(2);
    bg.setOutlineColor(Color(57, 72, 98));

    w.draw(bg);

    // City blocks and green spaces.

    const float blocks[6][4] =
    {
        {45, 45, 165, 55},
        {185, 185, 130, 120},
        {445, 195, 125, 110},
        {45, 455, 125, 145},
        {255, 445, 145, 105},
        {445, 435, 125, 115}
    };

    for (int i = 0; i < 6; i++)
    {
        RectangleShape b(
            Vector2f(blocks[i][2], blocks[i][3])
        );

        b.setPosition(blocks[i][0], blocks[i][1]);

        b.setFillColor(
            i == 3 ? Color(24, 53, 46) : Color(28, 35, 48)
        );

        b.setOutlineThickness(1);
        b.setOutlineColor(Color(44, 55, 73));

        w.draw(b);
    }

    // Roads

    for (int u = 0; u < NODE_COUNT; u++)
    {
        RoadEdge* e = s.graph->getNode(u).head;

        while (e)
        {
            float x1 = s.graph->getNode(e->fromNode).x;
            float y1 = s.graph->getNode(e->fromNode).y;

            float x2 = s.graph->getNode(e->toNode).x;
            float y2 = s.graph->getNode(e->toNode).y;

            float dx = x2 - x1;
            float dy = y2 - y1;

            float len = sqrt(dx * dx + dy * dy);
            float angle = atan2(dy, dx) * 180 / PI_VALUE;

            bool onPath = routeEdge(s, e->fromNode, e->toNode);

            RectangleShape road(
                Vector2f(len, e->fromNode > e->toNode ? 13 : 17)
            );

            road.setOrigin(0, road.getSize().y / 2);
            road.setPosition(x1, y1);
            road.setRotation(angle);
            road.setFillColor(Color(47, 54, 67));

            w.draw(road);

            RectangleShape line(Vector2f(len, 4));

            line.setOrigin(0, 1.5f);
            line.setPosition(x1, y1);
            line.setRotation(angle);

            Color status = e->isBlocked ? Color(240, 55, 65) :
                           onPath ? Color(0, 225, 255) :
                           e->predictedCongestion > 0.65f ? Color(250, 90, 65) :
                           e->predictedCongestion > 0.4f ? Color(245, 195, 60) :
                                                           Color(70, 210, 125);

            line.setFillColor(status);

            w.draw(line);

            for (float d = 25; d < len - 20; d += 25)
            {
                RectangleShape dash(Vector2f(10, 1.3f));

                dash.setOrigin(0, 0.6f);
                dash.setPosition(
                    x1 + dx * d / len,
                    y1 + dy * d / len
                );

                dash.setRotation(angle);
                dash.setFillColor(Color(220, 225, 235, 160));

                w.draw(dash);
            }

            if (e->isBlocked)
            {
                RectangleShape barrier(Vector2f(7, 26));

                barrier.setOrigin(3.5f, 13);
                barrier.setPosition((x1 + x2) / 2, (y1 + y2) / 2);
                barrier.setRotation(angle);
                barrier.setFillColor(Color(235, 50, 55));

                w.draw(barrier);
            }

            if (e->edgeId == s.selectedEdge)
            {
                CircleShape ring(8);

                ring.setOrigin(8, 8);
                ring.setPosition((x1 + x2) / 2, (y1 + y2) / 2);
                ring.setFillColor(Color::Transparent);
                ring.setOutlineThickness(2);
                ring.setOutlineColor(Color::Yellow);

                w.draw(ring);
            }

            char label[48];

            snprintf(
                label,
                sizeof(label),
                "R%d %.1fm",
                e->edgeId,
                e->getPredictedWeight()
            );

            drawText(
                w,
                label,
                (x1 + x2) / 2 - 25,
                (y1 + y2) / 2 - 17,
                10,
                e->isBlocked ? Color(255, 105, 105) : Color(220, 230, 245)
            );

            // Small directional marker: > for one-way, <> for two-way.
            drawText(w, e->isBidirectional ? "< >" : ">",
                     (x1 + x2) / 2 - 9, (y1 + y2) / 2 + 3,
                     10, Color(245, 225, 120));

            e = e->next;
        }
    }

    // Cars

    for (int i = 0; i < s.carCount; i++)
    {
        TrafficCar& c = s.cars[i];

        if (!c.active)
        {
            continue;
        }

        RoadEdge* e = s.graph->findEdgeById(c.edgeId);

        if (!e)
        {
            continue;
        }

        int carStart = (c.direction == 1) ? e->fromNode : e->toNode;
        int carEnd = (c.direction == 1) ? e->toNode : e->fromNode;
        float x1 = s.graph->getNode(carStart).x;
        float y1 = s.graph->getNode(carStart).y;
        float x2 = s.graph->getNode(carEnd).x;
        float y2 = s.graph->getNode(carEnd).y;

        float x = x1 + (x2 - x1) * c.progress;
        float y = y1 + (y2 - y1) * c.progress;

        float angle = atan2(y2 - y1, x2 - x1) * 180 / PI_VALUE;

        RectangleShape car(Vector2f(13, 7));

        car.setOrigin(6.5f, 3.5f);
        car.setPosition(x, y);
        car.setRotation(angle);
        car.setFillColor(c.color);
        car.setOutlineThickness(1);
        car.setOutlineColor(Color(20, 24, 30));

        w.draw(car);
    }

    // Route nodes and intersections

    for (int i = 0; i < NODE_COUNT; i++)
    {
        const CityNode& n = s.graph->getNode(i);

        CircleShape dot(19);

        dot.setOrigin(19, 19);
        dot.setPosition(n.x, n.y);
        dot.setFillColor(Color(48, 57, 75));
        dot.setOutlineThickness(3);

        dot.setOutlineColor(
            i == s.startNode ? Color(0, 220, 245) :
            i == s.targetNode ? Color(245, 70, 80) :
                                Color(120, 140, 170)
        );

        w.draw(dot);

        char id[8];

        snprintf(id, sizeof(id), "N%d", i);

        Text tx;

        tx.setFont(appFont);
        tx.setString(id);
        tx.setCharacterSize(14);
        tx.setStyle(Text::Bold);
        tx.setFillColor(Color::White);
        tx.setPosition(n.x - 12, n.y - 11);

        w.draw(tx);

        drawText(
            w,
            n.isHospital ? "HOSPITAL" :
            (i == 0 ? "AMB STATION" : "INTERSECTION"),
            n.x - 35,
            n.y + 23,
            8,
            Color(170, 185, 205)
        );
    }

    // Ambulance

    CircleShape halo(15);

    halo.setOrigin(15, 15);
    halo.setPosition(s.ambulanceX, s.ambulanceY);
    halo.setFillColor(Color(255, 50, 60, 75));

    w.draw(halo);

    RectangleShape amb(Vector2f(23, 12));

    amb.setOrigin(11.5f, 6);
    amb.setPosition(s.ambulanceX, s.ambulanceY);
    amb.setFillColor(Color::White);
    amb.setOutlineThickness(2);
    amb.setOutlineColor(Color(230, 45, 55));

    w.draw(amb);

    CircleShape light(3);

    light.setOrigin(3, 3);
    light.setPosition(s.ambulanceX, s.ambulanceY);

    light.setFillColor(
        ((int)(timer * 7) % 2) ? Color::Red : Color::Cyan
    );

    w.draw(light);

    drawText(
        w,
        "MAP: click a road to select it | node selection uses the mode buttons",
        35,
        704,
        11,
        Color(165, 180, 205)
    );
}

// ==========================================
// MAIN FUNCTION
// ==========================================

int main()
{
    srand((unsigned)time(nullptr));

    if (!appFont.loadFromFile("Arial.ttf") &&
        !appFont.loadFromFile("C:/Windows/Fonts/arial.ttf"))
    {
        cerr << "Font not found. Place Arial.ttf beside the executable or use Windows Arial.\n";
        return 1;
    }

    RenderWindow window(
        VideoMode(1280, 760),
        "Intelligent Traffic Prediction & Emergency Routing Simulator",
        Style::Titlebar | Style::Close
    );

    window.setFramerateLimit(60);

    AppState sim;

    buildNetwork(sim);

    // Initial traffic is intentionally empty.
    rebuildAnalytics(sim);

    Button buttons[] =
    {
        {{830, 125, 190, 38}, "SELECT START NODE", 1},
        {{1030, 125, 220, 38}, "SELECT DESTINATION", 2},

        {{830, 173, 130, 38}, "DEPLOY +5", 3},
        {{970, 173, 130, 38}, "DEPLOY +15", 4},
        {{1110, 173, 140, 38}, "DEPLOY +30", 5},

        {{830, 221, 200, 38}, "REPORT INCIDENT", 6},
        {{1040, 221, 210, 38}, "BLOCK / REOPEN ROAD", 7},

        {{830, 269, 420, 38}, "AUTO TRAFFIC: OFF", 9},

        {{830, 317, 200, 38}, "CALCULATE ROUTE", 10},
        {{1040, 317, 210, 38}, "DISPATCH AMBULANCE", 11},

        {{830, 365, 205, 38}, "TOGGLE DIRECTION", 13},
        {{1045, 365, 205, 38}, "RESET CITY", 12}
    };

    Clock clock;

    float globalTimer = 0;
    float autoSpawnTimer = 0;

    while (window.isOpen())
    {
        float dt = clock.restart().asSeconds();

        if (dt > 0.05f)
        {
            dt = 0.05f;
        }

        globalTimer += dt;

        Event event;

        while (window.pollEvent(event))
        {
            if (event.type == Event::Closed)
            {
                window.close();
            }

            if (event.type == Event::KeyPressed)
            {
                if (event.key.code == Keyboard::Escape)
                {
                    window.close();
                }

                if (event.key.code == Keyboard::T)
                {
                    advanceTraffic(sim);
                }

                if (event.key.code == Keyboard::A)
                {
                    sim.autoTraffic = !sim.autoTraffic;

                    globalTimer = 0;
                    autoSpawnTimer = 0;

                    setStatus(
                        sim,
                        sim.autoTraffic ?
                        "AUTO TRAFFIC ON: vehicles will deploy automatically." :
                        "Automatic traffic mode disabled."
                    );
                }

                if (event.key.code == Keyboard::D)
                {
                    dispatchAmbulance(sim);
                }

                if (event.key.code == Keyboard::B)
                {
                    toggleRoadBlock(sim);
                }

                if (event.key.code == Keyboard::I)
                {
                    reportIncident(sim);
                }
            }

            if (event.type == Event::MouseButtonPressed)
            {
                float mx = (float)event.mouseButton.x;
                float my = (float)event.mouseButton.y;

                if (event.mouseButton.button == Mouse::Left)
                {
                    bool clicked = false;

                    for (unsigned i = 0; i < sizeof(buttons) / sizeof(buttons[0]); i++)
                    {
                        if (buttons[i].bounds.contains(mx, my))
                        {
                            clicked = true;

                            int id = buttons[i].id;

                            if (id == 1)
                            {
                                sim.selectionMode = 1;

                                setStatus(
                                    sim,
                                    "START mode: click an intersection on the map."
                                );
                            }
                            else if (id == 2)
                            {
                                sim.selectionMode = 2;

                                setStatus(
                                    sim,
                                    "DESTINATION mode: click an intersection on the map."
                                );
                            }
                            else if (id == 3)
                            {
                                addVehicles(sim, 5);
                            }
                            else if (id == 4)
                            {
                                addVehicles(sim, 15);
                            }
                            else if (id == 5)
                            {
                                addVehicles(sim, 30);
                            }
                            else if (id == 6)
                            {
                                reportIncident(sim);
                            }
                            else if (id == 7)
                            {
                                toggleRoadBlock(sim);
                            }
                            else if (id == 8)
                            {
                                advanceTraffic(sim);
                            }
                            else if (id == 9)
                            {
                                sim.autoTraffic = !sim.autoTraffic;

                                globalTimer = 0;
                                autoSpawnTimer = 0;

                                setStatus(
                                    sim,
                                    sim.autoTraffic ?
                                    "AUTO TRAFFIC ON: vehicles will deploy automatically." :
                                    "Automatic traffic mode disabled."
                                );
                            }
                            else if (id == 10)
                            {
                                rebuildAnalytics(sim);

                                setStatus(
                                    sim,
                                    sim.routeFound ?
                                    "Best available route calculated using Dijkstra + Min Heap." :
                                    "No directed route is available for these nodes."
                                );
                            }
                            else if (id == 11)
                            {
                                dispatchAmbulance(sim);
                            }
                            else if (id == 13)
                            {
                                toggleRoadDirection(sim);
                            }
                            else if (id == 12)
                            {
                                sim.~AppState();

                                new(&sim) AppState();

                                buildNetwork(sim);
                                rebuildAnalytics(sim);

                                setStatus(
                                    sim,
                                    "City reset. Deploy traffic to begin a new scenario."
                                );
                            }

                            break;
                        }
                    }

                    if (!clicked && mx < 805)
                    {
                        int node = findNodeAt(sim, mx, my);

                        if (node >= 0 && sim.selectionMode == 1)
                        {
                            sim.startNode = node;
                            sim.ambulanceMoving = false;

                            sim.ambulanceX = sim.graph->getNode(node).x;
                            sim.ambulanceY = sim.graph->getNode(node).y;

                            sim.selectionMode = 0;

                            rebuildAnalytics(sim);

                            setStatus(
                                sim,
                                "Ambulance starting node updated. Calculate a route."
                            );
                        }
                        else if (node >= 0 && sim.selectionMode == 2)
                        {
                            sim.targetNode = node;
                            sim.selectionMode = 0;

                            rebuildAnalytics(sim);

                            setStatus(
                                sim,
                                "Emergency destination updated. Calculate a route."
                            );
                        }
                        else
                        {
                            int road = findRoadAt(sim, mx, my);

                            if (road >= 0)
                            {
                                sim.selectedEdge = road;

                                RoadEdge* e = sim.graph->findEdgeById(road);

                                char msg[140];

                                snprintf(
                                    msg,
                                    sizeof(msg),
                                    "Selected %s | %s | load %.0f%% | forecast %.0f%%",
                                    e->roadName,
                                    e->isBidirectional ? "TWO-WAY" : "ONE-WAY",
                                    e->currentCongestion * 100,
                                    e->predictedCongestion * 100
                                );

                                setStatus(sim, msg);
                            }
                        }
                    }
                }
            }
        }

        if (sim.autoTraffic)
        {
            if (globalTimer > 0.9f)
            {
                advanceTraffic(sim);
                globalTimer = 0;
            }

            autoSpawnTimer += dt;

            if (autoSpawnTimer > 2.2f)
            {
                autoDeployTraffic(sim);
                autoSpawnTimer = 0;
            }
        }
        else
        {
            autoSpawnTimer = 0;
        }

        updateCars(sim, dt);
        updateAmbulance(sim, dt);

        window.clear(Color(13, 18, 27));

        drawMap(window, sim, clock.getElapsedTime().asSeconds());

        RectangleShape panel(Vector2f(440, 710));

        panel.setPosition(820, 15);
        panel.setFillColor(Color(21, 27, 39));
        panel.setOutlineThickness(2);
        panel.setOutlineColor(Color(57, 72, 98));

        window.draw(panel);

        drawText(
            window,
            "CITY TRAFFIC COMMAND CENTER",
            840,
            28,
            21,
            Color(0, 225, 245)
        );

        drawText(
            window,
            "OPERATOR CONTROLS",
            840,
            76,
            14,
            Color(255, 205, 75)
        );

        buttons[7].caption = sim.autoTraffic ?
                             "AUTO TRAFFIC: ON" :
                             "AUTO TRAFFIC: OFF";

        // Get the current mouse position in window coordinates.
        Vector2i mousePixel = Mouse::getPosition(window);
        Vector2f mousePosition = window.mapPixelToCoords(mousePixel);

        for (unsigned i = 0; i < sizeof(buttons) / sizeof(buttons[0]); i++)
        {
            bool active =
                (buttons[i].id == 1 && sim.selectionMode == 1) ||
                (buttons[i].id == 2 && sim.selectionMode == 2) ||
                (buttons[i].id == 9 && sim.autoTraffic);

            bool hovered = buttons[i].bounds.contains(
                mousePosition.x,
                mousePosition.y
            );

            drawButton(window, buttons[i], active, hovered);
        }

        // Live selected road / scenario data

        drawText(
            window,
            "SCENARIO STATUS",
            840,
            420,
            14,
            Color(0, 225, 245)
        );

        if (sim.selectedEdge >= 0)
        {
            RoadEdge* e = sim.graph->findEdgeById(sim.selectedEdge);

            if (e)
            {
                char a[120];

                snprintf(
                    a,
                    sizeof(a),
                    "Selected: %s",
                    e->roadName
                );

                drawText(window, a, 840, 445, 12);

                snprintf(
                    a,
                    sizeof(a),
                    "Load: %.0f%% | Forecast: %.0f%% | %s | %s",
                    e->currentCongestion * 100,
                    e->predictedCongestion * 100,
                    e->isBlocked ? "CLOSED" : "OPEN",
                    e->isBidirectional ? "TWO-WAY" : "ONE-WAY"
                );

                drawText(
                    window,
                    a,
                    840,
                    466,
                    11,
                    Color(190, 205, 225)
                );
            }
        }

        char routeInfo[140];

        snprintf(
            routeInfo,
            sizeof(routeInfo),
            "Emergency: N%d  ->  N%d",
            sim.startNode,
            sim.targetNode
        );

        drawText(
            window,
            routeInfo,
            840,
            500,
            14,
            Color(255, 255, 255)
        );

        if (sim.routeFound)
        {
            char a[140];

            snprintf(
                a,
                sizeof(a),
                "Predicted ETA: %.2f min | Route:",
                sim.routeETA
            );

            drawText(
                window,
                a,
                840,
                524,
                12,
                Color(100, 230, 160)
            );

            char path[120] = "";

            for (int i = 0; i < sim.routeLength; i++)
            {
                char n[12];

                snprintf(
                    n,
                    sizeof(n),
                    "N%d%s",
                    sim.route[i],
                    i < sim.routeLength - 1 ? " -> " : ""
                );

                strcat(path, n);
            }

            drawText(
                window,
                path,
                840,
                545,
                11,
                Color(190, 215, 235)
            );
        }
        else
        {
            drawText(
                window,
                "No route available - check road closures.",
                840,
                524,
                12,
                Color(255, 105, 105)
            );
        }

        char counts[130];

        int blocked = 0;

        for (int u = 0; u < NODE_COUNT; u++)
        {
            RoadEdge* e = sim.graph->getNode(u).head;

            while (e)
            {
                if (e->isBlocked)
                {
                    blocked++;
                }

                e = e->next;
            }
        }

        snprintf(
            counts,
            sizeof(counts),
            "Vehicles: %d / %d     Blocked roads: %d     Incidents: %d",
            sim.carCount,
            MAX_CARS,
            blocked,
            sim.totalAccidents
        );

        drawText(
            window,
            counts,
            840,
            578,
            11,
            Color(190, 205, 225)
        );

        // Max Heap: show top congestion entry.

        MaxHeap displayHeap(64);

        for (int u = 0; u < NODE_COUNT; u++)
        {
            RoadEdge* e = sim.graph->getNode(u).head;

            while (e)
            {
                displayHeap.push(
                    e->edgeId,
                    e->roadName,
                    e->isBlocked ? 1.0f : e->predictedCongestion
                );

                e = e->next;
            }
        }

        drawText(
            window,
            "MAX-HEAP: TOP CONGESTION HOTSPOT",
            840,
            610,
            11,
            Color(255, 145, 100)
        );

        if (!displayHeap.isEmpty())
        {
            HotspotEntry h = displayHeap.pop();

            char a[120];

            snprintf(
                a,
                sizeof(a),
                "%s - %.0f%%",
                h.roadName,
                h.predictedCongestion * 100
            );

            drawText(window, a, 840, 630, 12);
        }

        BSTNode* sorted[20];

        int sortedCount = sim.roadBST->getSortedRoads(sorted, 20);

        if (sortedCount > 0)
        {
            char a[120];

            snprintf(
                a,
                sizeof(a),
                "BST fastest open road: %s (%.1f min)",
                sorted[0]->roadName,
                sorted[0]->predictedTime
            );

            drawText(
                window,
                a,
                840,
                654,
                10,
                Color(120, 215, 245)
            );
        }

        drawText(
            window,
            "EVENT LOG",
            840,
            680,
            11,
            Color(255, 205, 75)
        );

        drawText(
            window,
            sim.status,
            840,
            699,
            10,
            Color(205, 215, 230)
        );

        drawText(
            window,
            "Keys: T=step | A=auto | B=block | I=incident | D=dispatch | ESC=exit",
            840,
            735,
            9,
            Color(135, 150, 175)
        );

        window.display();
    }

    return 0;
}