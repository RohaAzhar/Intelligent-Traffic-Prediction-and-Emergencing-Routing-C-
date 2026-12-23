# Interactive Intelligent Traffic Prediction and Emergency Routing Simulator

**Faculty of Computing and AI | Air University**  
**CS-216 Data Structures | Semester Project | Fall 2026**

---

## 1. Short Description

The Interactive Intelligent Traffic Prediction and Emergency Routing Simulator is a C++ application developed using SFML 2.6. It simulates a city road network, monitors traffic congestion, predicts future traffic conditions, and calculates efficient routes for emergency vehicles.

The project demonstrates the practical application of fundamental data structures in smart transportation systems, particularly traffic management and emergency route planning.

## 2. Features

- **Interactive City Map:** Displays eight intersections connected through a directed road network.
- **Node Selection:** Allows users to select any intersection as the ambulance's starting point and destination.
- **Road Selection:** Select roads directly by clicking them on the map.
- **Vehicle Deployment:** Deploy 5, 15, or 30 civilian vehicles on a selected road.
- **Incident Reporting:** Simulate road incidents by increasing congestion.
- **Road Management:** Block or reopen selected roads.
- **Manual Traffic Control:** Update traffic conditions using the Step Traffic feature.
- **Automatic Traffic Mode:** Automatically introduces vehicles and updates traffic conditions.
- **Route Calculation:** Uses Dijkstra's algorithm with a Min Heap to calculate the lowest-cost available route.
- **Ambulance Dispatch:** Simulates ambulance movement along the calculated route.
- **Live Traffic Information:** Displays current congestion, predicted congestion, and estimated travel time.
- **Congestion Hotspot Detection:** Identifies the road with the highest predicted congestion using a Max Heap.
- **Fastest Road Identification:** Uses a Binary Search Tree to organize roads by predicted travel time.
- **City Reset:** Restores the simulation to its initial state.

## 3. DSA Concepts Used

The project implements six data structures using custom classes, arrays, pointers, and linked structures instead of STL containers or STL algorithms.

### 3.1 Circular Queue (Linear Data Structure)

**Purpose:** Stores recent traffic congestion readings for each road.

- Maintains a fixed-size history of the latest six congestion readings.
- Uses a circular arrangement to reuse available memory.
- Calculates the moving average of traffic conditions.
- Predicts the next congestion level using a simple trend-based formula.

### 3.2 Directed Weighted Graph (Non-Linear Data Structure)

**Purpose:** Represents the city's road network.

- Intersections are represented as vertices.
- Roads are represented as directed, weighted edges.
- Each road stores its distance, congestion, predicted congestion, and blocked status.
- An adjacency list represents connections between intersections.
- Supports route calculation and road closure management.

### 3.3 Min Heap (Non-Linear Data Structure)

**Purpose:** Supports efficient shortest-path calculation.

- Stores intersections with their current estimated route costs.
- Helps Dijkstra's algorithm select the intersection with the lowest cost.
- Supports emergency route calculation while avoiding blocked roads.

### 3.4 Max Heap (Non-Linear Data Structure)

**Purpose:** Identifies traffic congestion hotspots.

- Stores roads according to their predicted congestion levels.
- Places the road with the highest congestion at the top.
- Helps identify the most congested road in the network.

### 3.5 Binary Search Tree (Non-Linear Data Structure)

**Purpose:** Organizes roads according to predicted travel time.

- Stores each open road using its predicted travel time as the key.
- Uses in-order traversal to retrieve roads in ascending order.
- Helps identify the fastest available road.

### 3.6 Disjoint Set (Non-Linear Data Structure)

**Purpose:** Analyzes network connectivity.

- Maintains connectivity information between intersections.
- Uses path compression and union by rank.
- Helps identify whether intersections remain connected when roads are blocked.
- Provides a weak-connectivity diagnostic for the road network.

**Note:** The Disjoint Set treats connections as undirected for connectivity analysis. Actual directed route availability is checked separately using Dijkstra's algorithm.

## 4. Installation / How to Run

### Requirements

- C++ compiler supporting C++17.
- CLion IDE or another compatible C++ development environment.
- SFML 2.6 (MinGW version matching the compiler).
- CMake.
- Arial font file (`Arial.ttf`) or access to the Windows Arial font.

### Project Files

The project contains the following main files:

| File | Description |
|---|---|
| `main.cpp` | Main application, simulation logic, SFML graphics, and user interaction. |
| `DataStructures.h` | Custom implementations of the six data structures. |
| `CMakeLists.txt` | CMake configuration for building the project. |
| `Arial.ttf` | Font file used by the application (optional if Windows Arial is available). |

### Steps to Run

1. Install CLion and configure a C++17-compatible MinGW compiler.
2. Download and install SFML 2.6.
3. Open the project folder in CLion.
4. Configure `SFML_DIR` to point to the directory containing `SFMLConfig.cmake` if CMake cannot locate SFML automatically.
5. Ensure that the SFML libraries match the compiler architecture and version.
6. Place `Arial.ttf` beside the executable or project files. The application also attempts to load `C:/Windows/Fonts/arial.ttf`.
7. Build and run the project.

### Build Using CMake (Optional)

If the CMake configuration is set up correctly, the project can also be built from a terminal:

```bash
cmake -S . -B build
cmake --build build
```

Run the generated executable from the build directory. Its exact location depends on the compiler and CMake configuration.

## 5. Input Format

The application uses a graphical user interface, so users do not enter data through the console.

Input is provided through mouse clicks and keyboard shortcuts.

### Mouse Controls

| Action | Operation |
|---|---|
| Select Start Node | Click the button, then click an intersection. |
| Select Destination | Click the button, then click an intersection. |
| Select Road | Click any road on the map. |
| Deploy +5 | Deploy five vehicles on the selected road. |
| Deploy +15 | Deploy fifteen vehicles on the selected road. |
| Deploy +30 | Deploy thirty vehicles on the selected road. |
| Report Incident | Increase congestion on the selected road. |
| Block / Reopen Road | Change the selected road's availability. |
| Step Traffic | Manually update traffic conditions. |
| Auto Traffic | Enable or disable automatic traffic simulation. |
| Calculate Route | Calculate the lowest-cost available route. |
| Dispatch Ambulance | Start ambulance movement along the calculated route. |
| Reset City | Restore the initial simulation state. |

### Keyboard Shortcuts

| Key | Function |
|---|---|
| T | Step traffic |
| A | Toggle automatic traffic |
| I | Report incident |
| B | Block or reopen selected road |
| D | Dispatch ambulance |
| ESC | Exit application |

### Sample Input Scenario

The following is an example of user interaction:

1. Select **N0 Ambulance Station** as the starting node.
2. Select **N7 City Hospital** as the destination.
3. Click road **R3 Civic Link**.
4. Deploy 15 vehicles on the selected road.
5. Report an incident on R3.
6. Block R3 to simulate a road closure.
7. Click **CALCULATE ROUTE**.
8. Click **DISPATCH AMBULANCE**.

The application processes these actions and updates the traffic information and emergency route accordingly.

## 6. Output Format

The application displays its results through an interactive SFML window.

### Expected Output

- A graphical city map containing eight intersections and fourteen directed roads.
- Civilian vehicles moving along available roads.
- Road colours representing predicted congestion:
  - **Green:** Lower predicted congestion.
  - **Yellow:** Moderate predicted congestion.
  - **Red:** High predicted congestion.
  - **Cyan:** Selected emergency route.
  - **Red closure indicator:** Blocked road.
- A yellow marker indicating the currently selected road.
- An ambulance moving along the calculated route.
- A command-center dashboard displaying traffic and emergency information.

### Dashboard Information

| Information | Description |
|---|---|
| Selected Road | Currently selected road name. |
| Load | Current simulated congestion. |
| Forecast | Predicted congestion for the next step. |
| Emergency Route | Selected starting and destination intersections. |
| Predicted ETA | Estimated travel time along the calculated route. |
| Vehicles | Total deployed vehicles. |
| Blocked Roads | Number of closed roads. |
| Incidents | Total reported incidents. |
| Max-Heap Hotspot | Road with the highest predicted congestion. |
| BST Fastest Road | Open road with the lowest predicted travel time. |
| Event Log | Displays the latest simulation event or action. |

### Sample Output (Illustrative)

After performing the sample input scenario, the dashboard may display information similar to:

```text
CITY TRAFFIC COMMAND CENTER

SCENARIO STATUS

Selected: R3 Civic Link
Load: 95% | Forecast: 100% | CLOSED

Emergency: N0 -> N7
Predicted ETA: 18.45 min
Route: N0 -> N3 -> N6 -> N7

Vehicles: 15 / 180
Blocked roads: 1
Incidents: 1

MAX-HEAP: TOP CONGESTION HOTSPOT
R3 Civic Link - 100%

BST fastest open road:
R5 South Trail (7.5 min)

EVENT LOG
Ambulance dispatched. Emergency route is highlighted in cyan.
```

*Note: The values above are illustrative. Actual congestion, predicted ETA, and route information depend on simulation activity and road conditions.*

## 7. Code Highlights

### 7.1 Traffic Prediction Using Circular Queue

The Circular Queue stores recent congestion readings and predicts the next traffic load using their average and trend.

```cpp
float predictNextLoad() const
{
    if (count == 0)
    {
        return 0.1f;
    }

    if (count == 1)
    {
        return buffer[frontIdx];
    }

    float avg = getMovingAverage();

    float newest = buffer[rearIdx];
    float oldest = buffer[frontIdx];

    float trend = (newest - oldest) / (float)count;

    float predicted = avg + trend * 1.5f;

    if (predicted < 0.05f)
    {
        predicted = 0.05f;
    }

    if (predicted > 1.0f)
    {
        predicted = 1.0f;
    }

    return predicted;
}
```

### 7.2 Graph Representation

Each road is represented as a directed edge containing information about its endpoints, distance, and congestion.

```cpp
void addDirectedEdge(
    int u,
    int v,
    const char* roadName,
    float dist,
    float initLoad
)
{
    if (u < 0 || u >= numVertices ||
        v < 0 || v >= numVertices)
    {
        return;
    }

    RoadEdge* newEdge = new RoadEdge(
        totalEdges++,
        u,
        v,
        roadName,
        dist,
        initLoad
    );

    newEdge->next = nodes[u].head;
    nodes[u].head = newEdge;
}
```

### 7.3 Emergency Route Calculation

Dijkstra's algorithm uses the Min Heap to find the lowest-cost directed route while ignoring blocked roads.

```cpp
while (!queue.isEmpty())
{
    MinHeapNode item = queue.pop();

    int u = item.vertex;

    if (u < 0 || u >= NODE_COUNT || visited[u])
    {
        continue;
    }

    visited[u] = true;

    RoadEdge* e = s.graph->getNode(u).head;

    while (e)
    {
        if (!e->isBlocked)
        {
            int v = e->toNode;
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
```

### 7.4 Congestion Hotspot Detection

The Max Heap organizes roads according to their predicted congestion.

```cpp
s.hotspotHeap->push(
    e->edgeId,
    e->roadName,
    e->isBlocked ? 1.0f : e->predictedCongestion
);
```

The highest-priority entry can then be retrieved using:

```cpp
HotspotEntry h = displayHeap.pop();
```

## 8. Future Improvements

The project can be extended with the following features:

- **Real-Time Traffic Data:** Integrate external traffic APIs to use actual road conditions.
- **Machine Learning Prediction:** Replace the basic trend-based forecasting method with a trained machine learning model.
- **Advanced Route Optimization:** Include additional factors such as road distance, vehicle speed, and emergency priority.
- **Multiple Emergency Vehicles:** Support multiple ambulances and emergency destinations.
- **Traffic Visualization:** Add graphs and charts showing congestion changes over time.
- **Accident Management:** Introduce more detailed incident types and recovery mechanisms.
- **Larger Road Networks:** Expand the city map with additional intersections and roads.
- **Simulation Reports:** Generate summaries of traffic conditions, incidents, and emergency response performance.

---

## 9. Project Note

The congestion prediction system uses a lightweight moving-window average and trend-based forecasting method over simulated traffic data. It is not a trained machine learning model and does not use a live traffic feed.

The project demonstrates how custom data structures and graph algorithms can be combined to build a practical traffic management and emergency routing simulation.
