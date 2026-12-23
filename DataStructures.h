#ifndef DATASTRUCTURES_H
#define DATASTRUCTURES_H

#include <iostream>
#include <cstring>
#include <cmath>

using namespace std;

// ==========================================
// 1. CIRCULAR QUEUE (Traffic History Window)
// ==========================================
class CircularQueue {
private:
    float* buffer;
    int capacity;
    int frontIdx;
    int rearIdx;
    int count;

public:
    CircularQueue(int cap = 6) {
        capacity = cap;
        buffer = new float[capacity];
        frontIdx = 0;
        rearIdx = -1;
        count = 0;
        for (int i = 0; i < capacity; i++) buffer[i] = 0.0f;
    }

    ~CircularQueue() {
        delete[] buffer;
    }

    bool isEmpty() const { return count == 0; }
    bool isFull() const { return count == capacity; }
    int size() const { return count; }

    void enqueue(float value) {
        if (isFull()) {
            // Overwrite oldest sample for sliding window
            frontIdx = (frontIdx + 1) % capacity;
            count--;
        }
        rearIdx = (rearIdx + 1) % capacity;
        buffer[rearIdx] = value;
        count++;
    }

    float getMovingAverage() const {
        if (isEmpty()) return 0.0f;
        float sum = 0.0f;
        for (int i = 0; i < count; i++) {
            int idx = (frontIdx + i) % capacity;
            sum += buffer[idx];
        }
        return sum / count;
    }

    // Linear trend prediction: next step = average + weighted recent delta
    float predictNextLoad() const {
        if (count == 0) return 0.1f;
        if (count == 1) return buffer[frontIdx];
        float avg = getMovingAverage();
        float newest = buffer[rearIdx];
        float oldest = buffer[frontIdx];
        float trend = (newest - oldest) / (float)count;
        float predicted = avg + trend * 1.5f;
        if (predicted < 0.05f) predicted = 0.05f;
        if (predicted > 1.0f) predicted = 1.0f;
        return predicted;
    }

    float getSampleAt(int offset) const {
        if (offset < 0 || offset >= count) return 0.0f;
        return buffer[(frontIdx + offset) % capacity];
    }
};

// ==========================================
// 2. DIRECTED WEIGHTED GRAPH (Adjacency List)
// ==========================================
struct RoadEdge {
    int edgeId;
    int fromNode;
    int toNode;
    char roadName[32];
    float baseDistance;       // Base travel time in minutes
    float currentCongestion;  // 0.0 to 1.0
    float predictedCongestion;// Forecasted congestion from CircularQueue
    bool isBlocked;           // Accident / road closure flag
    bool isBidirectional;     // false = one-way, true = two-way
    CircularQueue* history;
    RoadEdge* next;

    RoadEdge(int id, int u, int v, const char* name, float dist, float initLoad) {
        edgeId = id;
        fromNode = u;
        toNode = v;
        strncpy(roadName, name, 31);
        roadName[31] = '\0';
        baseDistance = dist;
        currentCongestion = initLoad;
        predictedCongestion = initLoad;
        isBlocked = false;
        isBidirectional = false;
        history = new CircularQueue(6);
        for (int i = 0; i < 6; i++) history->enqueue(initLoad);
        next = nullptr;
    }

    ~RoadEdge() {
        delete history;
    }

    float getPredictedWeight() const {
        if (isBlocked) return 1e9f;
        return baseDistance * (1.0f + predictedCongestion * 2.5f);
    }
};

struct CityNode {
    int id;
    char label[24];
    float x;
    float y;
    bool isHospital;
    RoadEdge* head;
};

class DirectedWeightedGraph {
private:
    CityNode* nodes;
    int numVertices;
    int totalEdges;

public:
    DirectedWeightedGraph(int n) {
        numVertices = n;
        totalEdges = 0;
        nodes = new CityNode[numVertices];
        for (int i = 0; i < numVertices; i++) {
            nodes[i].id = i;
            nodes[i].label[0] = '\0';
            nodes[i].x = 0.0f;
            nodes[i].y = 0.0f;
            nodes[i].isHospital = false;
            nodes[i].head = nullptr;
        }
    }

    ~DirectedWeightedGraph() {
        for (int i = 0; i < numVertices; i++) {
            RoadEdge* curr = nodes[i].head;
            while (curr != nullptr) {
                RoadEdge* temp = curr;
                curr = curr->next;
                delete temp;
            }
        }
        delete[] nodes;
    }

    void setNode(int id, const char* name, float x, float y, bool hospital = false) {
        if (id < 0 || id >= numVertices) return;
        strncpy(nodes[id].label, name, 23);
        nodes[id].label[23] = '\0';
        nodes[id].x = x;
        nodes[id].y = y;
        nodes[id].isHospital = hospital;
    }

    void addDirectedEdge(int u, int v, const char* roadName, float dist, float initLoad) {
        if (u < 0 || u >= numVertices || v < 0 || v >= numVertices) return;
        RoadEdge* newEdge = new RoadEdge(totalEdges++, u, v, roadName, dist, initLoad);
        newEdge->next = nodes[u].head;
        nodes[u].head = newEdge;
    }

    int getVertexCount() const { return numVertices; }
    int getEdgeCount() const { return totalEdges; }
    CityNode& getNode(int id) { return nodes[id]; }
    const CityNode& getNode(int id) const { return nodes[id]; }

    RoadEdge* findEdgeById(int edgeId) {
        for (int i = 0; i < numVertices; i++) {
            RoadEdge* curr = nodes[i].head;
            while (curr != nullptr) {
                if (curr->edgeId == edgeId) return curr;
                curr = curr->next;
            }
        }
        return nullptr;
    }
};

// ==========================================
// 3A. MIN-HEAP (For Dijkstra Shortest Path)
// ==========================================
struct MinHeapNode {
    int vertex;
    float cost;
};

class MinHeap {
private:
    MinHeapNode* heap;
    int capacity;
    int heapSize;

    void swapNodes(int i, int j) {
        MinHeapNode temp = heap[i];
        heap[i] = heap[j];
        heap[j] = temp;
    }

    void heapifyUp(int idx) {
        while (idx > 0) {
            int parent = (idx - 1) / 2;
            if (heap[idx].cost < heap[parent].cost) {
                swapNodes(idx, parent);
                idx = parent;
            } else break;
        }
    }

    void heapifyDown(int idx) {
        while (true) {
            int left = 2 * idx + 1;
            int right = 2 * idx + 2;
            int smallest = idx;

            if (left < heapSize && heap[left].cost < heap[smallest].cost)
                smallest = left;
            if (right < heapSize && heap[right].cost < heap[smallest].cost)
                smallest = right;

            if (smallest != idx) {
                swapNodes(idx, smallest);
                idx = smallest;
            } else break;
        }
    }

public:
    MinHeap(int cap = 128) {
        capacity = cap;
        heap = new MinHeapNode[capacity];
        heapSize = 0;
    }

    ~MinHeap() { delete[] heap; }

    bool isEmpty() const { return heapSize == 0; }

    void push(int vertex, float cost) {
        if (heapSize >= capacity) return;
        heap[heapSize].vertex = vertex;
        heap[heapSize].cost = cost;
        heapifyUp(heapSize);
        heapSize++;
    }

    MinHeapNode pop() {
        MinHeapNode top = heap[0];
        heapSize--;
        if (heapSize > 0) {
            heap[0] = heap[heapSize];
            heapifyDown(0);
        }
        return top;
    }
};

// ==========================================
// 3B. MAX-HEAP (Top Congestion Hotspots)
// ==========================================
struct HotspotEntry {
    int edgeId;
    char roadName[32];
    float predictedCongestion;
};

class MaxHeap {
private:
    HotspotEntry* heap;
    int capacity;
    int heapSize;

    void swapEntries(int i, int j) {
        HotspotEntry temp = heap[i];
        heap[i] = heap[j];
        heap[j] = temp;
    }

    void heapifyUp(int idx) {
        while (idx > 0) {
            int parent = (idx - 1) / 2;
            if (heap[idx].predictedCongestion > heap[parent].predictedCongestion) {
                swapEntries(idx, parent);
                idx = parent;
            } else break;
        }
    }

    void heapifyDown(int idx) {
        while (true) {
            int left = 2 * idx + 1;
            int right = 2 * idx + 2;
            int largest = idx;

            if (left < heapSize && heap[left].predictedCongestion > heap[largest].predictedCongestion)
                largest = left;
            if (right < heapSize && heap[right].predictedCongestion > heap[largest].predictedCongestion)
                largest = right;

            if (largest != idx) {
                swapEntries(idx, largest);
                idx = largest;
            } else break;
        }
    }

public:
    MaxHeap(int cap = 64) {
        capacity = cap;
        heap = new HotspotEntry[capacity];
        heapSize = 0;
    }

    ~MaxHeap() { delete[] heap; }

    void clear() { heapSize = 0; }
    bool isEmpty() const { return heapSize == 0; }
    int size() const { return heapSize; }

    void push(int edgeId, const char* name, float congestion) {
        if (heapSize >= capacity) return;
        heap[heapSize].edgeId = edgeId;
        strncpy(heap[heapSize].roadName, name, 31);
        heap[heapSize].roadName[31] = '\0';
        heap[heapSize].predictedCongestion = congestion;
        heapifyUp(heapSize);
        heapSize++;
    }

    HotspotEntry pop() {
        HotspotEntry top = heap[0];
        heapSize--;
        if (heapSize > 0) {
            heap[0] = heap[heapSize];
            heapifyDown(0);
        }
        return top;
    }
};

// ==========================================
// 4. BINARY SEARCH TREE (Sorted Road Index)
// ==========================================
struct BSTNode {
    float predictedTime;
    int edgeId;
    char roadName[32];
    BSTNode* left;
    BSTNode* right;

    BSTNode(float timeVal, int id, const char* name) {
        predictedTime = timeVal;
        edgeId = id;
        strncpy(roadName, name, 31);
        roadName[31] = '\0';
        left = nullptr;
        right = nullptr;
    }
};

class TrafficBST {
private:
    BSTNode* root;

    BSTNode* insertRec(BSTNode* node, float timeVal, int edgeId, const char* name) {
        if (node == nullptr) return new BSTNode(timeVal, edgeId, name);
        if (timeVal < node->predictedTime)
            node->left = insertRec(node->left, timeVal, edgeId, name);
        else
            node->right = insertRec(node->right, timeVal, edgeId, name);
        return node;
    }

    void destroyRec(BSTNode* node) {
        if (node == nullptr) return;
        destroyRec(node->left);
        destroyRec(node->right);
        delete node;
    }

    void collectInOrderRec(BSTNode* node, BSTNode** outArray, int& count, int maxCount) const {
        if (node == nullptr || count >= maxCount) return;
        collectInOrderRec(node->left, outArray, count, maxCount);
        if (count < maxCount) {
            outArray[count++] = node;
        }
        collectInOrderRec(node->right, outArray, count, maxCount);
    }

public:
    TrafficBST() { root = nullptr; }
    ~TrafficBST() { destroyRec(root); }

    void clear() {
        destroyRec(root);
        root = nullptr;
    }

    void insert(float timeVal, int edgeId, const char* name) {
        root = insertRec(root, timeVal, edgeId, name);
    }

    // Fills outArray in ascending order of predicted travel time
    int getSortedRoads(BSTNode** outArray, int maxCount) const {
        int count = 0;
        collectInOrderRec(root, outArray, count, maxCount);
        return count;
    }
};

// ==========================================
// 5. DISJOINT SET (Network Connectivity)
// ==========================================
class DisjointSet {
private:
    int* parent;
    int* rankArr;
    int n;

public:
    DisjointSet(int size) {
        n = size;
        parent = new int[n];
        rankArr = new int[n];
        reset();
    }

    ~DisjointSet() {
        delete[] parent;
        delete[] rankArr;
    }

    void reset() {
        for (int i = 0; i < n; i++) {
            parent[i] = i;
            rankArr[i] = 0;
        }
    }

    int findSet(int x) {
        if (parent[x] != x) {
            parent[x] = findSet(parent[x]); // Path compression
        }
        return parent[x];
    }

    void unionSets(int x, int y) {
        int rootX = findSet(x);
        int rootY = findSet(y);
        if (rootX == rootY) return;

        if (rankArr[rootX] < rankArr[rootY]) {
            parent[rootX] = rootY;
        } else if (rankArr[rootX] > rankArr[rootY]) {
            parent[rootY] = rootX;
        } else {
            parent[rootY] = rootX;
            rankArr[rootX]++;
        }
    }

    bool isConnected(int x, int y) {
        return findSet(x) == findSet(y);
    }
};

#endif