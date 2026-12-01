
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <time.h>
#include <float.h>

#define MAX_NODES 64
#define MAX_HOSPITALS 16
#define MAX_NAME_LEN 64
#define INF 1e9
#define EARTH_RADIUS_KM 6371.0
#define PI 3.14159265358979323846
#define REGIONAL_RADIUS_KM 50.0

typedef struct Edge {
    int to;
    double distance_km;        /* Geographic distance along road segment */
    double speed_limit_kmh;    /* Expressway: 90-100, Arterial: 50-60, Local: 30 */
    double traffic_multiplier; /* 1.0 = Free flow, 2.5 = Moderate, 4.0+ = Gridlock */
    double road_condition;     /* 1.0 = Optimal asphalt, 0.7 = Rough, 0.4 = Flood */
    bool is_blocked;           /* Collision / Roadblock / Submerged */
    char road_name[64];
    struct Edge* next;
} Edge;

typedef struct Node {
    int id;
    char name[MAX_NAME_LEN];
    double lat;
    double lon;
    char category[32];         /* Dispatch, Hospital, Expressway, Toll, Rotary */
    int hospital_index;        /* -1 if not a hospital, else index in hospital array */
    Edge* head;
} Node;

typedef struct Hospital {
    int node_id;
    char name[MAX_NAME_LEN];
    char tier[32];             /* Level 1 Trauma, Level 2, Super Specialty */
    int total_icu_beds;
    int available_icu_beds;
    bool has_air_ambulance;
    double straight_distance_km;
    double dynamic_eta_min;
    bool is_reachable;
} Hospital;

typedef struct Graph {
    int num_nodes;
    Node nodes[MAX_NODES];
    Hospital hospitals[MAX_HOSPITALS];
    int num_hospitals;
    double center_lat;
    double center_lon;
} Graph;

/* Benchmarking Result for Search Algorithms */
typedef struct RouteResult {
    char algo_name[32];
    int path[MAX_NODES];
    int path_length;
    double total_distance_km;
    double total_travel_time_min;
    int nodes_explored;
    double execution_time_us;
    bool path_found;
} RouteResult;

/* -------------------------------------------------------------
 * Mathematics: Haversine & Admissible Heuristics
 * ------------------------------------------------------------- */
static double deg2rad(double deg) {
    return deg * (PI / 180.0);
}

double calculate_haversine_km(double lat1, double lon1, double lat2, double lon2) {
    double dlat = deg2rad(lat2 - lat1);
    double dlon = deg2rad(lon2 - lon1);
    double a = sin(dlat / 2.0) * sin(dlat / 2.0) +
               cos(deg2rad(lat1)) * cos(deg2rad(lat2)) *
               sin(dlon / 2.0) * sin(dlon / 2.0);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    return EARTH_RADIUS_KM * c;
}

/* Admissible Travel Time Heuristic: Straight line at max emergency speed (100 km/h) */
double heuristic_travel_time_min(Graph* g, int current_id, int target_id) {
    double dist = calculate_haversine_km(
        g->nodes[current_id].lat, g->nodes[current_id].lon,
        g->nodes[target_id].lat,  g->nodes[target_id].lon
    );
    const double max_emergency_speed_kmh = 100.0;
    return (dist / max_emergency_speed_kmh) * 60.0;
}

double heuristic_distance_km(Graph* g, int current_id, int target_id) {
    return calculate_haversine_km(
        g->nodes[current_id].lat, g->nodes[current_id].lon,
        g->nodes[target_id].lat,  g->nodes[target_id].lon
    );
}

double compute_edge_travel_time_min(Edge* e) {
    if (e->is_blocked) return INF;
    double effective_speed = (e->speed_limit_kmh / e->traffic_multiplier) * e->road_condition;
    if (effective_speed < 8.0) effective_speed = 8.0; /* Baseline crawling speed */
    return (e->distance_km / effective_speed) * 60.0;
}

/* -------------------------------------------------------------
 * Graph & Hospital Initialization
 * ------------------------------------------------------------- */
void init_graph(Graph* g) {
    g->num_nodes = 0;
    g->num_hospitals = 0;
    g->center_lat = 30.9010; /* Regional Center: Ludhiana / Punjab Medical Hub */
    g->center_lon = 75.8573;
    for (int i = 0; i < MAX_NODES; i++) {
        g->nodes[i].id = i;
        g->nodes[i].name[0] = '\0';
        g->nodes[i].hospital_index = -1;
        g->nodes[i].head = NULL;
    }
}

void add_node(Graph* g, int id, const char* name, double lat, double lon, const char* category) {
    if (id >= MAX_NODES) return;
    g->nodes[id].id = id;
    strncpy(g->nodes[id].name, name, MAX_NAME_LEN - 1);
    g->nodes[id].lat = lat;
    g->nodes[id].lon = lon;
    strncpy(g->nodes[id].category, category, sizeof(g->nodes[id].category) - 1);
    g->nodes[id].hospital_index = -1;
    if (id >= g->num_nodes) {
        g->num_nodes = id + 1;
    }
}

void add_hospital(Graph* g, int node_id, const char* name, const char* tier,
                  int total_icu, int avail_icu, bool air_amb) {
    if (g->num_hospitals >= MAX_HOSPITALS || node_id >= MAX_NODES) return;
    int idx = g->num_hospitals++;
    g->hospitals[idx].node_id = node_id;
    strncpy(g->hospitals[idx].name, name, MAX_NAME_LEN - 1);
    strncpy(g->hospitals[idx].tier, tier, sizeof(g->hospitals[idx].tier) - 1);
    g->hospitals[idx].total_icu_beds = total_icu;
    g->hospitals[idx].available_icu_beds = avail_icu;
    g->hospitals[idx].has_air_ambulance = air_amb;
    g->hospitals[idx].straight_distance_km = 0.0;
    g->hospitals[idx].dynamic_eta_min = INF;
    g->hospitals[idx].is_reachable = false;
    g->nodes[node_id].hospital_index = idx;
}

void add_edge(Graph* g, int u, int v, double dist_km, double speed_limit,
              double traffic_mult, double condition, const char* road_name, bool bidirectional) {
    Edge* e1 = (Edge*)malloc(sizeof(Edge));
    e1->to = v;
    e1->distance_km = dist_km;
    e1->speed_limit_kmh = speed_limit;
    e1->traffic_multiplier = traffic_mult;
    e1->road_condition = condition;
    e1->is_blocked = false;
    strncpy(e1->road_name, road_name, sizeof(e1->road_name) - 1);
    e1->next = g->nodes[u].head;
    g->nodes[u].head = e1;

    if (bidirectional) {
        Edge* e2 = (Edge*)malloc(sizeof(Edge));
        e2->to = u;
        e2->distance_km = dist_km;
        e2->speed_limit_kmh = speed_limit;
        e2->traffic_multiplier = traffic_mult;
        e2->road_condition = condition;
        e2->is_blocked = false;
        strncpy(e2->road_name, road_name, sizeof(e2->road_name) - 1);
        e2->next = g->nodes[v].head;
        g->nodes[v].head = e2;
    }
}

/* -------------------------------------------------------------
 * Queues, Stacks & Priority Min-Heap
 * ------------------------------------------------------------- */
typedef struct { int data[MAX_NODES * 4]; int front; int rear; } Queue;
void init_queue(Queue* q) { q->front = 0; q->rear = 0; }
bool is_queue_empty(Queue* q) { return q->front == q->rear; }
void enqueue(Queue* q, int val) { q->data[q->rear++] = val; }
int dequeue(Queue* q) { return q->data[q->front++]; }

typedef struct { int data[MAX_NODES * 4]; int top; } Stack;
void init_stack(Stack* s) { s->top = -1; }
bool is_stack_empty(Stack* s) { return s->top == -1; }
void push(Stack* s, int val) { s->data[++(s->top)] = val; }
int pop(Stack* s) { return s->data[(s->top)--]; }

typedef struct { int node_id; double priority; } HeapElement;
typedef struct { HeapElement elements[MAX_NODES * 8]; int size; } MinHeap;
void init_min_heap(MinHeap* h) { h->size = 0; }
bool is_heap_empty(MinHeap* h) { return h->size == 0; }

void heap_push(MinHeap* h, int node_id, double priority) {
    int i = h->size++;
    h->elements[i].node_id = node_id;
    h->elements[i].priority = priority;
    while (i > 0) {
        int p = (i - 1) / 2;
        if (h->elements[p].priority <= h->elements[i].priority) break;
        HeapElement tmp = h->elements[i];
        h->elements[i] = h->elements[p];
        h->elements[p] = tmp;
        i = p;
    }
}

HeapElement heap_pop(MinHeap* h) {
    HeapElement top = h->elements[0];
    h->elements[0] = h->elements[--h->size];
    int i = 0;
    while (2 * i + 1 < h->size) {
        int left = 2 * i + 1;
        int right = 2 * i + 2;
        int sm = left;
        if (right < h->size && h->elements[right].priority < h->elements[left].priority) sm = right;
        if (h->elements[i].priority <= h->elements[sm].priority) break;
        HeapElement tmp = h->elements[i];
        h->elements[i] = h->elements[sm];
        h->elements[sm] = tmp;
        i = sm;
    }
    return top;
}

/* -------------------------------------------------------------
 * Route Reconstruction
 * ------------------------------------------------------------- */
void reconstruct_route(Graph* g, int* parent, int start, int target, RouteResult* res) {
    if (start == target) {
        res->path[0] = start;
        res->path_length = 1;
        res->total_distance_km = 0.0;
        res->total_travel_time_min = 0.0;
        res->path_found = true;
        return;
    }
    if (parent[target] == -1) {
        res->path_found = false;
        res->path_length = 0;
        return;
    }
    int temp[MAX_NODES], count = 0, curr = target;
    while (curr != -1) {
        temp[count++] = curr;
        if (curr == start) break;
        curr = parent[curr];
    }
    res->path_length = count;
    for (int i = 0; i < count; i++) {
        res->path[i] = temp[count - 1 - i];
    }
    res->total_distance_km = 0.0;
    res->total_travel_time_min = 0.0;
    for (int i = 0; i < count - 1; i++) {
        int u = res->path[i];
        int v = res->path[i + 1];
        Edge* cur_e = g->nodes[u].head;
        while (cur_e != NULL) {
            if (cur_e->to == v) {
                res->total_distance_km += cur_e->distance_km;
                res->total_travel_time_min += compute_edge_travel_time_min(cur_e);
                break;
            }
            cur_e = cur_e->next;
        }
    }
    res->path_found = true;
}

/* -------------------------------------------------------------
 * Algorithm 1: Breadth-First Search (BFS)
 * ------------------------------------------------------------- */
RouteResult run_bfs(Graph* g, int start, int target) {
    RouteResult res;
    strncpy(res.algo_name, "BFS (Hop Count)", sizeof(res.algo_name));
    res.nodes_explored = 0;
    clock_t t0 = clock();

    bool visited[MAX_NODES] = {false};
    int parent[MAX_NODES];
    for (int i = 0; i < MAX_NODES; i++) parent[i] = -1;

    Queue q;
    init_queue(&q);
    visited[start] = true;
    enqueue(&q, start);

    bool found = false;
    while (!is_queue_empty(&q)) {
        int curr = dequeue(&q);
        res.nodes_explored++;
        if (curr == target) { found = true; break; }

        Edge* e = g->nodes[curr].head;
        while (e != NULL) {
            if (!e->is_blocked && !visited[e->to]) {
                visited[e->to] = true;
                parent[e->to] = curr;
                enqueue(&q, e->to);
            }
            e = e->next;
        }
    }
    clock_t t1 = clock();
    res.execution_time_us = ((double)(t1 - t0) / CLOCKS_PER_SEC) * 1000000.0;
    if (found) reconstruct_route(g, parent, start, target, &res);
    else { res.path_found = false; res.path_length = 0; res.total_distance_km = 0; res.total_travel_time_min = 0; }
    return res;
}

/* -------------------------------------------------------------
 * Algorithm 2: Depth-First Search (DFS)
 * ------------------------------------------------------------- */
RouteResult run_dfs(Graph* g, int start, int target) {
    RouteResult res;
    strncpy(res.algo_name, "DFS (Deep Crawl)", sizeof(res.algo_name));
    res.nodes_explored = 0;
    clock_t t0 = clock();

    bool visited[MAX_NODES] = {false};
    int parent[MAX_NODES];
    for (int i = 0; i < MAX_NODES; i++) parent[i] = -1;

    Stack s;
    init_stack(&s);
    push(&s, start);

    bool found = false;
    while (!is_stack_empty(&s)) {
        int curr = pop(&s);
        if (visited[curr]) continue;
        visited[curr] = true;
        res.nodes_explored++;
        if (curr == target) { found = true; break; }

        Edge* e = g->nodes[curr].head;
        while (e != NULL) {
            if (!e->is_blocked && !visited[e->to]) {
                parent[e->to] = curr;
                push(&s, e->to);
            }
            e = e->next;
        }
    }
    clock_t t1 = clock();
    res.execution_time_us = ((double)(t1 - t0) / CLOCKS_PER_SEC) * 1000000.0;
    if (found) reconstruct_route(g, parent, start, target, &res);
    else { res.path_found = false; res.path_length = 0; res.total_distance_km = 0; res.total_travel_time_min = 0; }
    return res;
}

/* -------------------------------------------------------------
 * Algorithm 3: Greedy Best-First Search (GBFS)
 * ------------------------------------------------------------- */
RouteResult run_greedy_best_first(Graph* g, int start, int target) {
    RouteResult res;
    strncpy(res.algo_name, "Greedy Best-First", sizeof(res.algo_name));
    res.nodes_explored = 0;
    clock_t t0 = clock();

    bool visited[MAX_NODES] = {false};
    int parent[MAX_NODES];
    for (int i = 0; i < MAX_NODES; i++) parent[i] = -1;

    MinHeap pq;
    init_min_heap(&pq);
    heap_push(&pq, start, heuristic_distance_km(g, start, target));

    bool found = false;
    while (!is_heap_empty(&pq)) {
        HeapElement top = heap_pop(&pq);
        int curr = top.node_id;
        if (visited[curr]) continue;
        visited[curr] = true;
        res.nodes_explored++;
        if (curr == target) { found = true; break; }

        Edge* e = g->nodes[curr].head;
        while (e != NULL) {
            if (!e->is_blocked && !visited[e->to]) {
                parent[e->to] = curr;
                heap_push(&pq, e->to, heuristic_distance_km(g, e->to, target));
            }
            e = e->next;
        }
    }
    clock_t t1 = clock();
    res.execution_time_us = ((double)(t1 - t0) / CLOCKS_PER_SEC) * 1000000.0;
    if (found) reconstruct_route(g, parent, start, target, &res);
    else { res.path_found = false; res.path_length = 0; res.total_distance_km = 0; res.total_travel_time_min = 0; }
    return res;
}

/* -------------------------------------------------------------
 * Algorithm 4: A* Search (Optimal Dynamic Travel Time)
 * ------------------------------------------------------------- */
RouteResult run_a_star(Graph* g, int start, int target) {
    RouteResult res;
    strncpy(res.algo_name, "A* Search (Optimal)", sizeof(res.algo_name));
    res.nodes_explored = 0;
    clock_t t0 = clock();

    double g_score[MAX_NODES];
    double f_score[MAX_NODES];
    int parent[MAX_NODES];
    bool closed[MAX_NODES] = {false};

    for (int i = 0; i < MAX_NODES; i++) {
        g_score[i] = INF;
        f_score[i] = INF;
        parent[i] = -1;
    }

    MinHeap open;
    init_min_heap(&open);
    g_score[start] = 0.0;
    f_score[start] = heuristic_travel_time_min(g, start, target);
    heap_push(&open, start, f_score[start]);

    bool found = false;
    while (!is_heap_empty(&open)) {
        HeapElement top = heap_pop(&open);
        int curr = top.node_id;

        if (curr == target) { found = true; break; }
        if (closed[curr]) continue;
        closed[curr] = true;
        res.nodes_explored++;

        Edge* e = g->nodes[curr].head;
        while (e != NULL) {
            if (!e->is_blocked) {
                int neighbor = e->to;
                double edge_time = compute_edge_travel_time_min(e);
                double tentative_g = g_score[curr] + edge_time;
                if (tentative_g < g_score[neighbor]) {
                    parent[neighbor] = curr;
                    g_score[neighbor] = tentative_g;
                    f_score[neighbor] = tentative_g + heuristic_travel_time_min(g, neighbor, target);
                    heap_push(&open, neighbor, f_score[neighbor]);
                }
            }
            e = e->next;
        }
    }
    clock_t t1 = clock();
    res.execution_time_us = ((double)(t1 - t0) / CLOCKS_PER_SEC) * 1000000.0;
    if (found) reconstruct_route(g, parent, start, target, &res);
    else { res.path_found = false; res.path_length = 0; res.total_distance_km = 0; res.total_travel_time_min = 0; }
    return res;
}

/* -------------------------------------------------------------
 * 50 KM Regional OpenStreetMap Road Network Builder
 * Real coordinates spanning 50 km radius across Punjab Medical Network
 * Ludhiana, Jalandhar, Phagwara, Khanna, Doraha, Sahnewal, Mohali
 * ------------------------------------------------------------- */
void load_50km_osm_dataset(Graph* g) {
    init_graph(g);

    /* ---------------- Central Emergency & City Hubs (Punjab Corridor) ---------------- */
    add_node(g, 0,  "Punjab Central Emergency Hub (Bharat Nagar)", 30.9010, 75.8395, "Dispatch");
    add_node(g, 1,  "Clock Tower (Ghanta Ghar) Chowk",             30.9125, 75.8545, "Rotary");
    add_node(g, 2,  "Jalandhar Bypass Interchange (NH-44)",        30.9385, 75.8315, "Interchange");
    add_node(g, 3,  "Samrala Chowk (NH-5 Chandigarh Road)",        30.9105, 75.8825, "Rotary");
    add_node(g, 4,  "Sherpur Chowk (GT Road Industrial)",          30.8865, 75.8915, "Chokepoint");
    add_node(g, 5,  "Gill Chowk (Malerkotla Arterial)",            30.8875, 75.8585, "Arterial");

    /* ---------------- Major Highway & Bypass Interchanges (Punjab) ---------------- */
    add_node(g, 6,  "Ferozepur Road Elevated Junction (NH-703)",   30.8935, 75.8125, "Expressway");
    add_node(g, 7,  "Southern Bypass Expressway Interchange",      30.8625, 75.8115, "Expressway");
    add_node(g, 8,  "Dhandari Kalan Industrial Toll (NH-44)",      30.8675, 75.9385, "TollPlaza");
    add_node(g, 9,  "Sahnewal Airport & Highway Junction",         30.8495, 75.9985, "Expressway");
    add_node(g, 10, "Doraha Canal Toll Plaza (NH-44)",             30.8125, 76.0355, "TollPlaza");
    add_node(g, 11, "Khanna GT Road Interchange (Asia Grain Hub)", 30.7065, 76.2185, "Interchange");
    add_node(g, 12, "Ladhowal Sutlej Toll Plaza (NH-44 North)",    30.9785, 75.7955, "TollPlaza");
    add_node(g, 13, "Phillaur Fort Highway Crossing",              31.0215, 75.7825, "Arterial");
    add_node(g, 14, "Phagwara Sugar Mill Interchange (NH-44)",     31.2215, 75.7715, "Interchange");
    add_node(g, 15, "Mullanpur Dakha Highway Hub (NH-703)",        30.8625, 75.6985, "Arterial");
    add_node(g, 16, "Jagraon Bus Terminal Bypass (NH-703 West)",   30.7855, 75.4785, "Expressway");
    add_node(g, 17, "Dehlon Crossroad (Ludhiana-Malerkotla)",      30.7655, 75.8825, "Arterial");
    add_node(g, 18, "Ahmedgarh Mandi Junction (Southern Boundary)",30.6825, 75.8285, "Arterial");
    add_node(g, 19, "Pakhowal Road Expressway Terminal",           30.8455, 75.7985, "Expressway");
    add_node(g, 20, "Hambran Road Canal Junction",                 30.9325, 75.7925, "Arterial");
    add_node(g, 21, "Neelon Bridge (Sirhind Canal Corridor)",      30.8685, 76.1215, "Bridge");
    add_node(g, 22, "Raikot Rural Emergency Crossroad",            30.6485, 75.6025, "Arterial");

    /* ---------------- Real Emergency Hospitals Exclusively in Punjab ---------------- */
    add_node(g, 23, "Hero DMC Heart & Trauma Institute (Ludhiana)", 30.9125, 75.8345, "Hospital");
    add_hospital(g, 23, "Hero DMC Heart & Trauma Institute", "Level 1 Apex Trauma (Punjab)", 180, 32, true);

    add_node(g, 24, "CMC Hospital (Christian Medical College)",    30.9145, 75.8625, "Hospital");
    add_hospital(g, 24, "CMC Hospital (Christian Medical College)", "Level 1 Trauma & Stroke Hub", 120, 24, false);

    add_node(g, 25, "SPS Hospitals (Satguru Partap Singh)",        30.8875, 75.8925, "Hospital");
    add_hospital(g, 25, "SPS Hospitals (Satguru Partap Singh)", "Level 1 Comprehensive Emergency", 100, 19, true);

    add_node(g, 26, "Fortis Hospital Ludhiana (Chandigarh Road)",  30.9025, 75.9225, "Hospital");
    add_hospital(g, 26, "Fortis Hospital Ludhiana", "Level 1 Cardiac & Trauma Hub", 75, 15, true);

    add_node(g, 27, "Civil Hospital Ludhiana (Govt Trauma)",       30.9055, 75.8515, "Hospital");
    add_hospital(g, 27, "Civil Hospital Ludhiana", "24x7 Government Trauma Hub", 60, 12, false);

    add_node(g, 28, "Deep Hospital (Model Town, Ludhiana)",        30.8835, 75.8385, "Hospital");
    add_hospital(g, 28, "Deep Hospital (Model Town)", "Level 2 Critical Emergency", 45, 9, false);

    add_node(g, 29, "Pancham Hospital (Ludhiana South)",           30.8715, 75.8215, "Hospital");
    add_hospital(g, 29, "Pancham Hospital", "Multi-Specialty Trauma Care", 50, 11, false);

    add_node(g, 30, "Max Super Speciality Hospital Mohali",        30.7225, 76.7115, "Hospital");
    add_hospital(g, 30, "Max Super Speciality Hospital Mohali", "Level 1 Regional Trauma", 110, 22, true);

    add_node(g, 31, "Fortis Hospital Mohali (Punjab)",             30.7025, 76.7215, "Hospital");
    add_hospital(g, 31, "Fortis Hospital Mohali", "Level 1 Advanced Trauma Hub", 130, 28, true);

    add_node(g, 32, "Patel Hospital Jalandhar (Punjab)",           31.3215, 75.5785, "Hospital");
    add_hospital(g, 32, "Patel Hospital Jalandhar", "Level 1 Oncology & Trauma", 80, 16, false);

    add_node(g, 33, "Civil Hospital Jalandhar (Punjab)",           31.3295, 75.5845, "Hospital");
    add_hospital(g, 33, "Civil Hospital Jalandhar", "Government Regional Trauma", 70, 14, false);

    add_node(g, 34, "Ivy Hospital Khanna (GT Road, Punjab)",       30.7125, 76.2245, "Hospital");
    add_hospital(g, 34, "Ivy Hospital Khanna", "Expressway Emergency Center", 55, 10, false);

    /* ---------------- Real Punjab Road Graph (Highways & Expressways) ---------------- */
    /* Central Ludhiana Corridor Connections */
    add_edge(g, 0, 1,  1.8, 45.0, 1.2, 1.0, "Mall Road Central", true);
    add_edge(g, 0, 6,  2.8, 65.0, 1.1, 1.0, "Ferozepur Road Elevated Expressway", true);
    add_edge(g, 0, 23, 1.4, 45.0, 1.1, 1.0, "Tagore Nagar Medical Way (DMC)", true);
    add_edge(g, 1, 24, 1.2, 40.0, 1.3, 0.95,"Brown Road Hospital Access (CMC)", true);
    add_edge(g, 1, 2,  3.6, 60.0, 1.3, 1.0, "Old GT Road North", true);
    add_edge(g, 1, 3,  2.9, 50.0, 1.4, 1.0, "Link Road Samrala Chowk", true);
    add_edge(g, 1, 27, 0.9, 40.0, 1.2, 1.0, "Jail Road Civil Access", true);

    /* Southern & Model Town Connections */
    add_edge(g, 0, 5,  2.2, 50.0, 1.3, 1.0, "Gill Road Arterial", true);
    add_edge(g, 5, 28, 2.1, 45.0, 1.2, 1.0, "Model Town Main Boulevard", true);
    add_edge(g, 6, 7,  4.2, 70.0, 1.1, 1.0, "Southern Bypass High-Speed Link", true);
    add_edge(g, 7, 29, 1.5, 50.0, 1.1, 1.0, "Ludhiana South Medical Access", true);
    add_edge(g, 7, 19, 2.4, 65.0, 1.1, 1.0, "Pakhowal Road Expressway Corridor", true);

    /* East Corridor / Chandigarh Highway (NH-5) */
    add_edge(g, 3, 26, 4.2, 75.0, 1.1, 1.0, "Chandigarh Road Fortis Corridor", true);
    add_edge(g, 3, 4,  2.8, 60.0, 1.5, 0.95,"Cheema Chowk Link Road", true);
    add_edge(g, 4, 25, 0.8, 45.0, 1.2, 1.0, "Sherpur Chowk SPS Access", true);
    add_edge(g, 4, 8,  4.8, 75.0, 1.3, 1.0, "GT Road Dhandari Industrial Corridor", true);
    add_edge(g, 8, 9,  6.4, 85.0, 1.1, 1.0, "NH-44 Sahnewal Airport Expressway", true);
    add_edge(g, 9, 10, 5.2, 85.0, 1.1, 1.0, "NH-44 Doraha Canal Expressway", true);
    add_edge(g, 10, 11,18.5, 90.0, 1.2, 1.0, "NH-44 Khanna Grand Trunk Highway", true);
    add_edge(g, 11, 34,1.4, 50.0, 1.1, 1.0, "Khanna GT Road Medical Ramp (Ivy)", true);
    add_edge(g, 9, 21, 12.4, 75.0, 1.1, 1.0, "Neelon Sirhind Canal Corridor", true);

    /* North Corridor / Jalandhar & Phagwara (NH-44 North) */
    add_edge(g, 2, 12, 5.8, 85.0, 1.1, 1.0, "Ladhowal Sutlej River Bridge (NH-44)", true);
    add_edge(g, 12, 13,5.6, 80.0, 1.1, 1.0, "Phillaur Fort Highway Corridor", true);
    add_edge(g, 13, 14,18.2, 90.0, 1.2, 1.0, "NH-44 Phagwara Highway Link", true);
    add_edge(g, 14, 32,18.4, 85.0, 1.3, 1.0, "Phagwara-Jalandhar Medical Arterial", true);
    add_edge(g, 32, 33,1.6, 45.0, 1.2, 1.0, "Civil Lines Jalandhar Access", true);

    /* West Corridor / Jagraon & Mullanpur (NH-703) */
    add_edge(g, 6, 15, 12.2, 80.0, 1.2, 1.0, "Ferozepur Road Mullanpur Corridor", true);
    add_edge(g, 15, 16,24.5, 85.0, 1.1, 1.0, "NH-703 Jagraon Highway Expressway", true);
    add_edge(g, 15, 22,18.6, 70.0, 1.1, 1.0, "Mullanpur-Raikot Arterial Link", true);

    /* South Corridor / Malerkotla & Ahmedgarh */
    add_edge(g, 5, 17, 13.8, 70.0, 1.3, 0.95,"Dehlon Malerkotla Highway", true);
    add_edge(g, 17, 18,10.2, 65.0, 1.2, 1.0, "Ahmedgarh Mandi Rural Connector", true);

    /* Northwest / Hambran Link */
    add_edge(g, 2, 20, 4.6, 60.0, 1.2, 1.0, "Hambran Road Canal Arterial", true);
    add_edge(g, 20, 12,6.8, 70.0, 1.1, 1.0, "Sutlej River Embankment Link", true);

    /* East Peripheral / Mohali Tricity Connection */
    add_edge(g, 26, 30,78.5, 95.0, 1.2, 1.0, "NH-5 Ludhiana-Mohali Expressway", true);
    add_edge(g, 30, 31, 2.6, 60.0, 1.2, 1.0, "Mohali Medical Sector Corridor", true);
}

/* -------------------------------------------------------------
 * Dynamic Nearest Hospital Ranking Engine
 * Evaluates both Geographic Distance and Real-Time Dynamic A* ETA
 * ------------------------------------------------------------- */
void evaluate_all_hospitals(Graph* g, int incident_node) {
    for (int i = 0; i < g->num_hospitals; i++) {
        int h_node = g->hospitals[i].node_id;
        g->hospitals[i].straight_distance_km = calculate_haversine_km(
            g->nodes[incident_node].lat, g->nodes[incident_node].lon,
            g->nodes[h_node].lat, g->nodes[h_node].lon
        );

        RouteResult res = run_a_star(g, incident_node, h_node);
        if (res.path_found) {
            g->hospitals[i].dynamic_eta_min = res.total_travel_time_min;
            g->hospitals[i].is_reachable = true;
        } else {
            g->hospitals[i].dynamic_eta_min = INF;
            g->hospitals[i].is_reachable = false;
        }
    }
}

/* Sort hospitals by Dynamic Travel Time (Shortest ETA first) */
void sort_hospitals_by_eta(Hospital arr[], int count) {
    for (int i = 0; i < count - 1; i++) {
        for (int j = 0; j < count - i - 1; j++) {
            if (arr[j].dynamic_eta_min > arr[j + 1].dynamic_eta_min) {
                Hospital tmp = arr[j];
                arr[j] = arr[j + 1];
                arr[j + 1] = tmp;
            }
        }
    }
}

/* -------------------------------------------------------------
 * Dynamic Traffic & Incident Engine (Punjab Regional Scope)
 * ------------------------------------------------------------- */
void apply_50km_traffic_scenario(Graph* g, int scenario) {
    /* Reset baseline */
    for (int i = 0; i < g->num_nodes; i++) {
        Edge* e = g->nodes[i].head;
        while (e != NULL) {
            e->is_blocked = false;
            e->traffic_multiplier = 1.2;
            e->road_condition = 1.0;
            e = e->next;
        }
    }

    switch (scenario) {
        case 1:
            printf("\n[SCENARIO 1] Standard Baseline: Free Flow across Punjab State Highways & Expressways.\n");
            break;
        case 2:
            printf("\n[SCENARIO 2] Morning Dense Winter Fog & Grain Market Harvest Choke!\n");
            printf("             -> Sherpur Chowk & GT Road NH-44 severe gridlock (4.2x delay)\n");
            for (int i = 0; i < g->num_nodes; i++) {
                Edge* e = g->nodes[i].head;
                while (e != NULL) {
                    if (strstr(e->road_name, "Sherpur") || strstr(e->road_name, "GT Road") || strstr(e->road_name, "NH-44")) {
                        e->traffic_multiplier = 4.2;
                    }
                    e = e->next;
                }
            }
            break;
        case 3:
            printf("\n[SCENARIO 3] CRITICAL ACCIDENT: Multi-Vehicle Pileup on Jalandhar Bypass Flyover!\n");
            printf("             -> 'Ladhowal Sutlej River Bridge (NH-44)' IS COMPLETELY BLOCKED.\n");
            printf("             -> AI Dynamic Rationalization detours ambulances via Southern Bypass & Hambran link.\n");
            for (int i = 0; i < g->num_nodes; i++) {
                Edge* e = g->nodes[i].head;
                while (e != NULL) {
                    if (strstr(e->road_name, "Ladhowal Sutlej")) e->is_blocked = true;
                    e = e->next;
                }
            }
            break;
        case 4:
            printf("\n[SCENARIO 4] Heavy Monsoon Downpour: Sutlej Canal Lowlands Waterlogged!\n");
            printf("             -> Doraha & Neelon Canal roads speed reduced by 65%% (Condition = 0.35)\n");
            for (int i = 0; i < g->num_nodes; i++) {
                Edge* e = g->nodes[i].head;
                while (e != NULL) {
                    if (strstr(e->road_name, "Doraha") || strstr(e->road_name, "Neelon")) {
                        e->road_condition = 0.35;
                        e->traffic_multiplier = 3.5;
                    }
                    e = e->next;
                }
            }
            break;
        case 5:
            printf("\n[SCENARIO 5] AI Emergency Green Corridor Active across Punjab Highway Patrol!\n");
            printf("             -> Punjab Police & Smart Highway Signals grant 100%% green light priority.\n");
            printf("             -> Effective congestion factor drops to 0.7x (High-Speed Emergency Corridor).\n");
            for (int i = 0; i < g->num_nodes; i++) {
                Edge* e = g->nodes[i].head;
                while (e != NULL) {
                    if (strstr(e->road_name, "Expressway") || strstr(e->road_name, "Ferozepur Road")) {
                        e->traffic_multiplier = 0.7;
                    }
                    e = e->next;
                }
            }
            break;
    }
}

/* -------------------------------------------------------------
 * JSON Exporter for Web Map Visualizer
 * ------------------------------------------------------------- */
void export_50km_simulation_data(Graph* g, int incident_node, int target_hospital_node,
                                 RouteResult results[4], int num_results) {
    FILE* fp = fopen("simulation_data.js", "w");
    if (!fp) {
        printf("[WARN] Could not write simulation_data.js\n");
        return;
    }

    fprintf(fp, "// Auto-generated by SIH1617 50km Regional Route Planner\n");
    fprintf(fp, "const SIMULATION_DATA = {\n");
    fprintf(fp, "  \"center\": {\"lat\": %.6f, \"lon\": %.6f, \"radiusKm\": %.1f},\n",
            g->center_lat, g->center_lon, REGIONAL_RADIUS_KM);
    fprintf(fp, "  \"incidentNode\": %d,\n", incident_node);
    fprintf(fp, "  \"targetHospitalNode\": %d,\n", target_hospital_node);

    /* Export Nodes */
    fprintf(fp, "  \"nodes\": [\n");
    for (int i = 0; i < g->num_nodes; i++) {
        fprintf(fp, "    {\"id\": %d, \"name\": \"%s\", \"lat\": %.6f, \"lon\": %.6f, \"category\": \"%s\", \"isHospital\": %s}%s\n",
                g->nodes[i].id, g->nodes[i].name, g->nodes[i].lat, g->nodes[i].lon,
                g->nodes[i].category, (g->nodes[i].hospital_index >= 0) ? "true" : "false",
                (i == g->num_nodes - 1) ? "" : ",");
    }
    fprintf(fp, "  ],\n");

    /* Export Hospitals */
    fprintf(fp, "  \"hospitals\": [\n");
    for (int i = 0; i < g->num_hospitals; i++) {
        Hospital* h = &g->hospitals[i];
        fprintf(fp, "    {\"nodeId\": %d, \"name\": \"%s\", \"tier\": \"%s\", \"icuTotal\": %d, \"icuAvail\": %d, \"airAmb\": %s, \"straightDistKm\": %.2f, \"dynamicEtaMin\": %.2f, \"reachable\": %s}%s\n",
                h->node_id, h->name, h->tier, h->total_icu_beds, h->available_icu_beds,
                h->has_air_ambulance ? "true" : "false", h->straight_distance_km,
                h->dynamic_eta_min, h->is_reachable ? "true" : "false",
                (i == g->num_hospitals - 1) ? "" : ",");
    }
    fprintf(fp, "  ],\n");

    /* Export Road Edges */
    fprintf(fp, "  \"edges\": [\n");
    int edge_cnt = 0;
    for (int i = 0; i < g->num_nodes; i++) {
        Edge* e = g->nodes[i].head;
        while (e != NULL) {
            if (i < e->to) {
                if (edge_cnt > 0) fprintf(fp, ",\n");
                fprintf(fp, "    {\"from\": %d, \"to\": %d, \"name\": \"%s\", \"distance\": %.2f, \"speed\": %.1f, \"traffic\": %.2f, \"blocked\": %s}",
                        i, e->to, e->road_name, e->distance_km, e->speed_limit_kmh, e->traffic_multiplier,
                        e->is_blocked ? "true" : "false");
                edge_cnt++;
            }
            e = e->next;
        }
    }
    fprintf(fp, "\n  ],\n");

    /* Export Algorithm Benchmark Routes */
    fprintf(fp, "  \"routes\": [\n");
    for (int r = 0; r < num_results; r++) {
        fprintf(fp, "    {\n");
        fprintf(fp, "      \"name\": \"%s\",\n", results[r].algo_name);
        fprintf(fp, "      \"found\": %s,\n", results[r].path_found ? "true" : "false");
        fprintf(fp, "      \"distanceKm\": %.2f,\n", results[r].total_distance_km);
        fprintf(fp, "      \"timeMin\": %.2f,\n", results[r].total_travel_time_min);
        fprintf(fp, "      \"nodesExplored\": %d,\n", results[r].nodes_explored);
        fprintf(fp, "      \"execTimeUs\": %.1f,\n", results[r].execution_time_us);
        fprintf(fp, "      \"path\": [");
        for (int p = 0; p < results[r].path_length; p++) {
            fprintf(fp, "%d%s", results[r].path[p], (p == results[r].path_length - 1) ? "" : ", ");
        }
        fprintf(fp, "]\n    }%s\n", (r == num_results - 1) ? "" : ",");
    }
    fprintf(fp, "  ]\n};\n");
    fclose(fp);
    printf("[EXPORT] 50km regional map & hospital simulation data exported to 'simulation_data.js'.\n");
}

/* -------------------------------------------------------------
 * Console Display Helpers
 * ------------------------------------------------------------- */
void print_banner() {
    printf("===================================================================================\n");
    printf("   SIH 2024 (SIH1617): 50 KM REGIONAL EMERGENCY ROUTE PLANNER & CAD SYSTEM       \n");
    printf("   Dynamic Nearest Hospital Rationalization Under Real-Time Traffic & Hazards      \n");
    printf("===================================================================================\n");
}

void print_hospitals_table(Graph* g) {
    Hospital sorted[MAX_HOSPITALS];
    for (int i = 0; i < g->num_hospitals; i++) sorted[i] = g->hospitals[i];
    sort_hospitals_by_eta(sorted, g->num_hospitals);

    printf("\n+-----+--------------------------------------+---------------------+-------------+-----------+--------------+\n");
    printf("| No. | Hospital Name                        | Trauma Tier         | Direct Dist | Live ETA  | ICU Capacity |\n");
    printf("+-----+--------------------------------------+---------------------+-------------+-----------+--------------+\n");
    for (int i = 0; i < g->num_hospitals; i++) {
        if (sorted[i].is_reachable) {
            printf("| %02d  | %-36s | %-19s | %8.2f km | %6.1f min | %2d/%2d beds   |\n",
                   i + 1, sorted[i].name, sorted[i].tier,
                   sorted[i].straight_distance_km, sorted[i].dynamic_eta_min,
                   sorted[i].available_icu_beds, sorted[i].total_icu_beds);
        } else {
            printf("| %02d  | %-36s | %-19s | %8.2f km |  BLOCKED  | %2d/%2d beds   |\n",
                   i + 1, sorted[i].name, sorted[i].tier,
                   sorted[i].straight_distance_km,
                   sorted[i].available_icu_beds, sorted[i].total_icu_beds);
        }
    }
    printf("+-----+--------------------------------------+---------------------+-------------+-----------+--------------+\n");
}

void print_benchmark_table(RouteResult results[], int count) {
    printf("\n+-----------------------+---------------+-----------------+----------------+----------------+\n");
    printf("| Algorithm             | Distance (km) | Time (minutes)  | Nodes Explored | Exec Time (us) |\n");
    printf("+-----------------------+---------------+-----------------+----------------+----------------+\n");
    for (int i = 0; i < count; i++) {
        if (results[i].path_found) {
            printf("| %-21s | %10.2f km | %12.2f m | %14d | %11.1f us |\n",
                   results[i].algo_name, results[i].total_distance_km,
                   results[i].total_travel_time_min, results[i].nodes_explored,
                   results[i].execution_time_us);
        } else {
            printf("| %-21s | %13s | %15s | %14d | %11.1f us |\n",
                   results[i].algo_name, "NO PATH", "BLOCKED",
                   results[i].nodes_explored, results[i].execution_time_us);
        }
    }
    printf("+-----------------------+---------------+-----------------+----------------+----------------+\n");
}

/* -------------------------------------------------------------
 * Turn-by-Turn Road Way Navigation Tracer
 * ------------------------------------------------------------- */
void print_roadway_trace(Graph* g, RouteResult* res) {
    printf("\n>>> Detailed Road Way Navigation Trace: %s <<<\n", res->algo_name);
    if (!res->path_found) {
        printf("    [FAILED] Destination unreachable along active roadways!\n");
        return;
    }
    printf("    Hops: %d nodes | Road Distance: %.2f km | Est. Travel Time: %.2f mins\n",
           res->path_length, res->total_distance_km, res->total_travel_time_min);
    printf("    Road Way Navigation Steps:\n");
    for (int i = 0; i < res->path_length; i++) {
        int u = res->path[i];
        printf("      [%02d] %-34s (%s)", u, g->nodes[u].name, g->nodes[u].category);
        if (i < res->path_length - 1) {
            int v = res->path[i + 1];
            Edge* e = g->nodes[u].head;
            while (e != NULL) {
                if (e->to == v) {
                    double leg_time = compute_edge_travel_time_min(e);
                    printf("\n           ==> Via Road Way: '%s' [%.1f km, %.1f min, Traffic: %.1fx]",
                           e->road_name, e->distance_km, leg_time, e->traffic_multiplier);
                    break;
                }
                e = e->next;
            }
        }
        printf("\n");
    }
}

/* -------------------------------------------------------------
 * Main Program Loop
 * ------------------------------------------------------------- */
int main() {
    Graph g;
    load_50km_osm_dataset(&g);

    int incident_node = 0;        /* Central Command Dispatch / Incident Spot */
    int target_hospital_node = 23;/* Default: AIIMS Apex Trauma Center */
    int current_scenario = 1;

    print_banner();
    printf("Regional Radius : %.1f KM (Metropolitan Medical Network)\n", REGIONAL_RADIUS_KM);
    printf("Total Nodes     : %d Intersections, Tolls & Interchanges\n", g.num_nodes);
    printf("Total Hospitals : %d Major Emergency Hospitals\n", g.num_hospitals);
    printf("Current Incident: [%02d] %s (Lat: %.4f, Lon: %.4f)\n",
           incident_node, g.nodes[incident_node].name,
           g.nodes[incident_node].lat, g.nodes[incident_node].lon);

    evaluate_all_hospitals(&g, incident_node);

    int choice = 0;
    while (1) {
        printf("\n=============================== CAD MENU ===============================\n");
        printf(" 1. View & Rank All Hospitals Within 50 KM (Live ETA & ICU Availability)\n");
        printf(" 2. Auto-Dispatch to Fastest Hospital (A* Optimal Route)\n");
        printf(" 3. Run 4-Algorithm Benchmark to Selected Hospital (BFS, DFS, GBFS, A*)\n");
        printf(" 4. Trace Turn-by-Turn Road Ways (Exact Highway & Street Steps)\n");
        printf(" 5. Select New Incident / Breakdown Location (0 to %d)\n", g.num_nodes - 1);
        printf(" 6. Inject 50 KM Highway Traffic / Accident / Weather Scenario\n");
        printf(" 7. Export Live Map Data to visualizer.html\n");
        printf(" 8. Exit\n");
        printf("========================================================================\n");
        printf("Enter command (1-8): ");
        if (scanf("%d", &choice) != 1) break;

        if (choice == 1) {
            evaluate_all_hospitals(&g, incident_node);
            printf("\n>>> NEAREST HOSPITALS RANKED BY DYNAMIC TRAVEL TIME (From [%d] %s) <<<\n",
                   incident_node, g.nodes[incident_node].name);
            print_hospitals_table(&g);

        } else if (choice == 2) {
            evaluate_all_hospitals(&g, incident_node);
            /* Pick top hospital */
            Hospital sorted[MAX_HOSPITALS];
            for (int i = 0; i < g.num_hospitals; i++) sorted[i] = g.hospitals[i];
            sort_hospitals_by_eta(sorted, g.num_hospitals);

            if (sorted[0].is_reachable) {
                target_hospital_node = sorted[0].node_id;
                printf("\n>>> [CAD AUTO-DISPATCH] Fastest Emergency Destination: %s <<<\n", sorted[0].name);
                printf("    Trauma Tier: %s | ICU Beds: %d Available | Estimated ETA: %.1f mins\n",
                       sorted[0].tier, sorted[0].available_icu_beds, sorted[0].dynamic_eta_min);

                RouteResult results[4];
                results[0] = run_bfs(&g, incident_node, target_hospital_node);
                results[1] = run_dfs(&g, incident_node, target_hospital_node);
                results[2] = run_greedy_best_first(&g, incident_node, target_hospital_node);
                results[3] = run_a_star(&g, incident_node, target_hospital_node);
                print_benchmark_table(results, 4);
                export_50km_simulation_data(&g, incident_node, target_hospital_node, results, 4);
            } else {
                printf("[ALERT] All regional hospital routes currently blocked by incidents!\n");
            }

        } else if (choice == 3) {
            printf("\nSelect Target Hospital Node ID:\n");
            for (int i = 0; i < g.num_hospitals; i++) {
                printf(" [%02d] %-34s (Node ID: %d, %s)\n",
                       i + 1, g.hospitals[i].name, g.hospitals[i].node_id, g.hospitals[i].tier);
            }
            printf("Enter Hospital Choice (1-%d): ", g.num_hospitals);
            int h_choice;
            if (scanf("%d", &h_choice) == 1 && h_choice >= 1 && h_choice <= g.num_hospitals) {
                target_hospital_node = g.hospitals[h_choice - 1].node_id;
                RouteResult results[4];
                results[0] = run_bfs(&g, incident_node, target_hospital_node);
                results[1] = run_dfs(&g, incident_node, target_hospital_node);
                results[2] = run_greedy_best_first(&g, incident_node, target_hospital_node);
                results[3] = run_a_star(&g, incident_node, target_hospital_node);

                printf("\n>>> BENCHMARK COMPARISON TO: %s <<<\n", g.nodes[target_hospital_node].name);
                print_benchmark_table(results, 4);
                export_50km_simulation_data(&g, incident_node, target_hospital_node, results, 4);
            }

        } else if (choice == 4) {
            printf("\nSelect Algorithm for Road Way Trace:\n");
            printf(" 1. A* Search (Optimal Emergency Highway)\n");
            printf(" 2. Greedy Best-First Search\n");
            printf(" 3. BFS (Hop Count)\n");
            printf(" 4. DFS (Deep Crawl Detour)\n");
            printf("Choice (1-4): ");
            int a_choice;
            if (scanf("%d", &a_choice) == 1) {
                RouteResult r;
                if (a_choice == 1) r = run_a_star(&g, incident_node, target_hospital_node);
                else if (a_choice == 2) r = run_greedy_best_first(&g, incident_node, target_hospital_node);
                else if (a_choice == 3) r = run_bfs(&g, incident_node, target_hospital_node);
                else r = run_dfs(&g, incident_node, target_hospital_node);
                print_roadway_trace(&g, &r);
            }

        } else if (choice == 5) {
            printf("\nSet My Emergency Location:\n");
            printf(" 1. Select from Regional Intersection Nodes (0-%d)\n", g.num_nodes - 1);
            printf(" 2. Enter Custom Live GPS Coordinates (Latitude, Longitude)\n");
            printf("Choice (1-2): ");
            int loc_choice;
            if (scanf("%d", &loc_choice) == 1 && loc_choice == 2) {
                double in_lat, in_lon;
                printf("Enter Latitude (e.g. 17.4435 or 28.6129): ");
                scanf("%lf", &in_lat);
                printf("Enter Longitude (e.g. 78.3772 or 77.2065): ");
                scanf("%lf", &in_lon);

                /* Attach to node 0 as custom live GPS location */
                incident_node = 0;
                strncpy(g.nodes[0].name, "My Live GPS Emergency Location", MAX_NAME_LEN - 1);
                g.nodes[0].lat = in_lat;
                g.nodes[0].lon = in_lon;
                printf("[CAD UPDATE] My Location set to Custom GPS: (%.4f, %.4f)\n", in_lat, in_lon);
                evaluate_all_hospitals(&g, incident_node);
            } else {
                printf("\n--- Available 50 KM Regional Intersections & Nodes ---\n");
                for (int i = 0; i < g.num_nodes; i++) {
                    printf(" [%02d] %-34s (%-12s, Lat: %.4f, Lon: %.4f)\n",
                           i, g.nodes[i].name, g.nodes[i].category, g.nodes[i].lat, g.nodes[i].lon);
                }
                printf("\nEnter Intersection Node ID (0-%d): ", g.num_nodes - 1);
                int n_in;
                if (scanf("%d", &n_in) == 1 && n_in >= 0 && n_in < g.num_nodes) {
                    incident_node = n_in;
                    printf("[CAD UPDATE] Incident spot updated to: [%d] %s\n",
                           incident_node, g.nodes[incident_node].name);
                    evaluate_all_hospitals(&g, incident_node);
                }
            }

        } else if (choice == 6) {
            printf("\nSelect 50 KM Regional Road Scenario:\n");
            printf(" 1. Standard Free Flow Baseline\n");
            printf(" 2. Morning Peak Rush Hour (NH-48 & DND 4.2x Jam)\n");
            printf(" 3. Critical Disaster: Multi-Tanker Collision on NH-48 Expressway\n");
            printf(" 4. Monsoon Flooding: Yamuna River Bridges Submerged\n");
            printf(" 5. AI Emergency Green Corridor (Highway Clearance)\n");
            printf("Choice (1-5): ");
            int s_choice;
            if (scanf("%d", &s_choice) == 1 && s_choice >= 1 && s_choice <= 5) {
                current_scenario = s_choice;
                apply_50km_traffic_scenario(&g, current_scenario);
                evaluate_all_hospitals(&g, incident_node);
            }

        } else if (choice == 7) {
            RouteResult results[4];
            results[0] = run_bfs(&g, incident_node, target_hospital_node);
            results[1] = run_dfs(&g, incident_node, target_hospital_node);
            results[2] = run_greedy_best_first(&g, incident_node, target_hospital_node);
            results[3] = run_a_star(&g, incident_node, target_hospital_node);
            export_50km_simulation_data(&g, incident_node, target_hospital_node, results, 4);
            printf("[INFO] You can now refresh 'visualizer.html' to see the real 50 km map & nearest hospitals!\n");

        } else if (choice == 8) {
            printf("\nExiting CAD System. Stay safe!\n");
            break;
        }
    }

    return 0;
}
