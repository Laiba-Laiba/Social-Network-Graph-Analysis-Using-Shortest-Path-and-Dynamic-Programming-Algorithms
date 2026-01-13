// algoproj.cpp - 23I-2016 - 23I-2079 - CY-5A
// - two-pass strength->distance conversion (distance = maxW - strength + 1)
// - deduplicate edges (keep min distance)
// - read influences & labels before computing components
// - export nodes.csv (labels + influence + component)
// - A* prints path (not only distance)
// - counts nodes visited (expansions) for Dijkstra and A*

#include <iostream>
#include <fstream>
#include <cstring>
#include <ctime>
#include <cstdlib>
#include <string>
#include <cstdio>
#include <iomanip>

using namespace std;

// -------------------------- ANSI COLORS --------------------------
#define RESET   "\033[0m"
#define BOLD    "\033[1m"
#define RED     "\033[1;31m"
#define GREEN   "\033[1;32m"
#define YELLOW  "\033[1;33m"
#define BLUE    "\033[1;34m"
#define MAGENTA "\033[1;35m"
#define CYAN    "\033[1;36m"

// ------------------------------- CONFIGURATION -------------------------------
#define MAXN 60000        // safe for dataset up to ~40k
#define EDGE_MAX 500000   // directed edges storage (2 * undirected edges)
#define INF 1000000000

// ------------------------------- GRAPH (array adjacency list) -------------------------------
int head[MAXN];           // head[u] = index of first outgoing edge for u, -1 if none
int toArr[EDGE_MAX];      // toArr[e] = endpoint vertex index
int wArr[EDGE_MAX];       // wArr[e] = edge weight (distance)
int nextArr[EDGE_MAX];    // nextArr[e] = next edge index in adjacency list
int edgeCnt = 0;

int degreeNode[MAXN];     // number of distinct neighbors (heuristic)
int userList[MAXN];       // maps internal index -> original user id
int userCount = 0;        // number of distinct users found

int influence[MAXN];      // influence score for node index (default 0 if not present)

string labelArr[MAXN];    // optional labels (LABELS file)
bool hasLabel[MAXN];      // whether label present

// ------------------------------- UTILS -------------------------------
void initGraphArrays() 
{
    for (int i = 0; i < MAXN; ++i) head[i] = -1;
    edgeCnt = 0;
    for (int i = 0; i < MAXN; ++i) 
    {
        degreeNode[i] = 0;
        influence[i] = 0;
        hasLabel[i] = false;
        labelArr[i].clear();
    }
}

// getIndex: linear search mapping from original user id -> internal index
// (This is O(N) per insertion; it's acceptable for ~40k nodes but could be replaced by a hash table if STL / custom hash is allowed.)
int getIndex(int id) 
{
    for (int i = 0; i < userCount; ++i) 
    {
        if (userList[i] == id) return i;
    }
    if (userCount >= MAXN) 
    {
        cout << RED << "ERROR: Too many unique users (userCount >= MAXN). Increase MAXN." << RESET <<"\n";
        exit(1);
    }
    userList[userCount] = id;
    return userCount++;
}

// add directed edge u->v with weight w (no checks)
void addEdgeDirected(int u, int v, int w) 
{
    if (edgeCnt >= EDGE_MAX) 
    {
        cout << RED << "ERROR: too many edges (edgeCnt >= EDGE_MAX). Increase EDGE_MAX." << RESET <<"\n";
        exit(1);
    }
    toArr[edgeCnt] = v;
    wArr[edgeCnt] = w;
    nextArr[edgeCnt] = head[u];
    head[u] = edgeCnt++;
}

// help: find existing edge u->v, return index or -1
int findEdgeIndex(int u, int v) 
{
    for (int e = head[u]; e != -1; e = nextArr[e]) 
    {
        if (toArr[e] == v) return e;
    }
    return -1;
}

//add undirected edge between u and v with weight w, but deduplicate:
//if edge u-v already exists, keep smaller weight (distance) and ignore self-loops
void addOrUpdateEdgeUndirected(int u, int v, int w) 
{
    if (u == v) 
    	return; // ignore self-loop

    int e_uv = findEdgeIndex(u, v);
    if (e_uv != -1) 
    {
        // existing, update if new weight smaller
        if (w < wArr[e_uv]) 
        {
            wArr[e_uv] = w;
            // update reverse edge weight too
            int e_vu = findEdgeIndex(v, u);
            if (e_vu != -1) wArr[e_vu] = w;
        }
        return;
    }

    // new edge: add both directions
    addEdgeDirected(u, v, w);
    addEdgeDirected(v, u, w);
    degreeNode[u]++; degreeNode[v]++;
}

// try to open file by name
static ifstream openFileWithFallback(const char *fname) 
{
    ifstream fin(fname);
    if (fin) 
    	return fin;
    const char *home = getenv("HOME");
    if (home) 
    {
        string path = string(home) + "/Desktop/social-network-proj-graph/" + fname;
        ifstream fin2(path.c_str());
        if (fin2) return fin2;
    }
    // return invalid stream (caller should check)
    return fin;
}

// helper for output path
static string makeOutPath(const char *fname) 
{
    const char *home = getenv("HOME");
    if (home) 
    {
        string dir = string(home) + "/Desktop/social-network-proj-graph/";
        return dir + fname;
    } 
    else 
    {
        return string(fname);
    }
}

// --------------------------------------------------------------------------
// ------------------------------- ALGORITHMS -------------------------------
// --------------------------------------------------------------------------

//Dijkstra (array-based selection) — produces dist[] and parent[]
//Also returns count of nodes popped (visited) and number of relaxations in refs passed by pointer
void DijkstraArray(int start, int goal, int dist[], int parent[], int *visitedCount, long long *relaxCount) 
{
    static bool visited[MAXN];
    for (int i = 0; i < userCount; ++i) 
    {
        dist[i] = INF;
        parent[i] = -1;
        visited[i] = false;
    }
    dist[start] = 0;
    *visitedCount = 0;
    *relaxCount = 0;

    for (int iter = 0; iter < userCount; ++iter) 
    {
        int u = -1;
        int best = INF;
        for (int i = 0; i < userCount; ++i) 
        {
            if (!visited[i] && dist[i] < best) 
            {
                best = dist[i];
                u = i;
            }
        }
        if (u == -1) 
        	break;
        (*visitedCount)++;
        if (u == goal) 
        	break;
        visited[u] = true;

        //relax all neighbors of u
        for (int e = head[u]; e != -1; e = nextArr[e]) 
        {
            int v = toArr[e];
            int w = wArr[e];
            (*relaxCount)++;
            if (dist[u] + w < dist[v]) 
            {
                dist[v] = dist[u] + w;
                parent[v] = u;
            }
        }
    }
}

//A* (array-based selection). heuristic h(n) = degreeNode[n]
//maintain g[] and f[] and parentA[]
void AstarArray(int start, int goal, int g[], int f[], int parentA[], int *visitedCount, long long *relaxCount) 
{
    static bool visitedA[MAXN];
    for (int i = 0; i < userCount; ++i) 
    {
        g[i] = INF;
        f[i] = INF;
        parentA[i] = -1;
        visitedA[i] = false;
    }
    auto h = [&](int n)->int { return degreeNode[n]; };
    g[start] = 0;
    f[start] = g[start] + h(start);
    *visitedCount = 0;
    *relaxCount = 0;

    for (int iter = 0; iter < userCount; ++iter) 
    {
        int u = -1;
        int best = INF;
        for (int i = 0; i < userCount; ++i) 
        {
            if (!visitedA[i] && f[i] < best) 
            {
                best = f[i];
                u = i;
            }
        }
        if (u == -1) 
        	break;
        (*visitedCount)++;
        if (u == goal) 
        	break;
        visitedA[u] = true;

        for (int e = head[u]; e != -1; e = nextArr[e]) 
        {
            int v = toArr[e];
            int w = wArr[e];
            int tentative = g[u] + w;
            (*relaxCount)++;
            if (tentative < g[v]) 
            {
                g[v] = tentative;
                f[v] = tentative + h(v);
                parentA[v] = u;
            }
        }
    }
}

// ------------------------------- DP: Longest Increasing Influence Chain -------------------------------
//dp[u] = length of longest strictly increasing chain starting at u
//nextNode[u] = next node in that chain
int dp[MAXN];
int nextNodeArr[MAXN];

// recursion with memoization (strictly increasing ensures no cycles for chain)
// NOTE: recursion depth could reach O(userCount) in worst case (risk of stack overflow for very deep chains).
int solveDP(int u) 
{
    if (dp[u] != -1) return dp[u];
    dp[u] = 1;
    nextNodeArr[u] = -1;
    for (int e = head[u]; e != -1; e = nextArr[e]) 
    {
        int v = toArr[e];
        if (influence[v] > influence[u]) 
        {
            int candidate = 1 + solveDP(v);
            if (candidate > dp[u]) 
            {
                dp[u] = candidate;
                nextNodeArr[u] = v;
            }
        }
    }
    return dp[u];
}

// ------------------------------- CONNECTED COMPONENTS -------------------------------
bool visitedComp[MAXN];
int component[MAXN];
int compSize[MAXN];
int compCount = 0;

void dfsComp(int u, int compID) 
{
    visitedComp[u] = true;
    component[u] = compID;
    compSize[compID]++;
    for (int e = head[u]; e != -1; e = nextArr[e]) 
    {
        int v = toArr[e];
        if (!visitedComp[v]) dfsComp(v, compID);
    }
}

void computeConnectedComponents() 
{
    for (int i = 0; i < userCount; ++i) 
    	visitedComp[i] = false;
    compCount = 0;
    for (int i = 0; i < userCount; ++i) 
    {
        if (!visitedComp[i]) 
        {
            compSize[compCount] = 0;
            dfsComp(i, compCount);
            compCount++;
        }
    }
    cout << YELLOW << "\n Graph has " << compCount << " connected components.\n" << RESET;
    //for (int i = 0; i < compCount; ++i)
        //cout << "Component " << i << " size = " << compSize[i] << "\n";
}

void testingRandom()
{
   cout << CYAN << "\n\n ---------------------------------- 10 Random Test Cases ---------------------------------- \n" << RESET;
   cout << BOLD << setw(8) << "Start" << setw(8) << "Goal" 
        << setw(15) << "DijkstraDist" << setw(17) << "DijkstraTime(s)" 
        << setw(11) << "A*Dist" << setw(11) << "A*Time(s)" 
        << setw(13) << "TimeDiff(s)" << RESET << "\n";

   for(int test = 0; test < 10; test++) 
   {
      int randStart = rand() % userCount;
      int randGoal = rand() % userCount;

      // run Dijkstra
      int *distTest = new int[userCount];
      int *parentTest = new int[userCount]; 
      int visitedD = 0;
      long long relaxD = 0;
      clock_t tD_start = clock();
      DijkstraArray(randStart, randGoal, distTest, parentTest, &visitedD, &relaxD);
      clock_t tD_end = clock();
      double timeD = double(tD_end - tD_start) / CLOCKS_PER_SEC;

      // run A*
      int *gTest = new int[userCount];
      int *fTest = new int[userCount];
      int *parentATest = new int[userCount];
      int visitedA = 0;
      long long relaxA = 0;
      clock_t tA_start = clock();
      AstarArray(randStart, randGoal, gTest, fTest, parentATest, &visitedA, &relaxA);
      clock_t tA_end = clock();
      double timeA = double(tA_end - tA_start) / CLOCKS_PER_SEC;

      // output in table format
      cout << setw(8) << userList[randStart] 
           << setw(8) << userList[randGoal]
           << setw(15) << ((distTest[randGoal]>=INF)?"INF":to_string(distTest[randGoal]))
           << setw(17) << fixed << setprecision(4) << timeD
           << setw(11) << ((gTest[randGoal]>=INF)?"INF":to_string(gTest[randGoal]))
           << setw(11) << fixed << setprecision(4) << timeA
           << YELLOW << setw(13) << fixed << setprecision(4) << (timeD - timeA) << "\n" << RESET;

      delete[] distTest;
      delete[] parentTest;
      delete[] gTest;
      delete[] fTest;
      delete[] parentATest;
   }

   cout << CYAN << " -------------------------------- End of Random Test Cases -------------------------------\n" << RESET;
}

// ------------------------------- MAIN -------------------------------
int main() 
{
    cout << YELLOW << "\n ====================================================== "
    		 << "\n ========== SOCIAL NETWORK ANALYSIS PROJECT =========== "
    		 << "\n ====================================================== " << RESET;
    cout << MAGENTA << "\n 	     === 23I-2016 === 23I-2079 ===	       " << RESET << "\n"; 
    
    ios::sync_with_stdio(false);
    cin.tie(nullptr);

    srand((unsigned)time(NULL));

    initGraphArrays();
	
    cout << BLUE << "\n \t**** PART 1: GRAPH / NODE / EDGE INFO **** " << RESET << "\n\n";
    cout << CYAN << " 1. Find Max Strength in File \n" << RESET;
    // 1) First pass: find max strength in file
    int maxW = 0;
    {
        ifstream fin = openFileWithFallback("social-network-proj-graph.txt");
        if (!fin) 
        {
            cout << RED << "ERROR: cannot open social-network-proj-graph.txt" << RESET << "\n";
            return 1;
        }
        int a,b,w;
        while (fin >> a >> b >> w) 
        {
            if (w > maxW) 
            	maxW = w;
        }
        fin.close();
    }
    if (maxW <= 0) maxW = 1;
    cout << GREEN << "Max strength in graph file = " << maxW << RESET << "\n";


    cout << CYAN << " 2. Convert Strength to Distance \n" << RESET;
    // 2) Second pass: read graph, convert strength -> distance (distance = maxW - w + 1), dedupe
    long long undirectedEdges = 0;
    {
        ifstream fin = openFileWithFallback("social-network-proj-graph.txt");
        if (!fin) 
        {
            cout << RED << "ERROR: cannot reopen social-network-proj-graph.txt" << RESET << " \n";
            return 1;
        }
        int a,b,w;
        while (fin >> a >> b >> w) 
        {
            // We treat input as undirected edge strength. Convert to distance.
            if (a < 0 || b < 0) 
            	continue;
            int u = getIndex(a);
            int v = getIndex(b);
            // convert strength -> distance (smaller distance = stronger connection)
            int dist = maxW - w + 1;
            addOrUpdateEdgeUndirected(u, v, dist);
            undirectedEdges++;
            if (userCount >= MAXN) 
            {
                cout << RED << "ERROR: reached MAXN during graph read." << RESET << "\n";
                return 1;
            }
            if (edgeCnt >= EDGE_MAX) 
            {
                cout << RED << "ERROR: reached EDGE_MAX during graph read." << RESET << "\n";
                return 1;
            }
        }
        fin.close();
    }
    cout << GREEN << " DONE !! \n" << RESET;

   
    cout << CYAN << " 3. Reading Influences \n" << RESET;
    // 3) Read influences (may add isolated users)
    {
        ifstream fin2 = openFileWithFallback("social-network-proj-Influences.txt");
        if (!fin2) 
        {
            cout << "ERROR: cannot open social-network-proj-Influences.txt\n";
            // We proceed, but influences will be default 0 if missing
        } 
        else 
        {
            int a,w;
            while (fin2 >> a >> w) 
            {
                int idx = getIndex(a);  // may add isolated users to mapping
                influence[idx] = w;
                if (userCount >= MAXN) 
                {
                    cout << RED << "ERROR: reached MAXN during influences read." << RESET << "\n";
                    return 1;
                }
            }
            fin2.close();
        }
    }
    cout << GREEN << " DONE !! \n" << RESET;


    cout << CYAN << " 4. Reading Labels \n" << RESET;
    // 4) Read labels (optional)
    {
        ifstream fin3 = openFileWithFallback("social-network-proj-LABELS.txt");
        if (fin3) 
        {
            // expected format: "<originalID> <Label ...>" per line
            string line;
            while (getline(fin3, line)) 
            {
                if (line.size() == 0) 
                	continue;
                // parse first token as id, rest as label
                int id = -1;
                size_t pos = 0;
                // skip leading spaces
                while (pos < line.size() && isspace((unsigned char)line[pos])) 
                	pos++;
                // read number
                size_t start = pos;
                while (pos < line.size() && !isspace((unsigned char)line[pos])) 
                	pos++;
                if (pos > start) 
                {
                    string idstr = line.substr(start, pos-start);
                    id = atoi(idstr.c_str());
                }
                if (id >= 0) 
                {
                    string lab = "";
                    while (pos < line.size() && isspace((unsigned char)line[pos])) 
                    	pos++;
                    if (pos < line.size()) 
                    	lab = line.substr(pos);
                    int idx = getIndex(id);
                    labelArr[idx] = lab;
                    hasLabel[idx] = true;
                }
            }
            fin3.close();
        } 
        else 
        {
            cout << RED << "No LABELS file found (that's OK).\n" << RESET ;
        }
    }
    cout << GREEN << " DONE !! \n" << RESET;

    // After reading influences and labels we may have added users; compute connected components now.
    computeConnectedComponents();

    // choose start and goal in the largest component
    int largestComp = 0;
    for (int i = 1; i < compCount; ++i)
        if (compSize[i] > compSize[largestComp])
            largestComp = i;

    int start = -1, goal = -1;
    for (int i = 0; i < userCount; ++i) 
    {
        if (component[i] == largestComp) 
        {
            if (start == -1) start = i;
            goal = i;  // last node in largest component
        }
    }
    if (start == -1 || goal == -1) 
    {
        cout << RED << "ERROR: unable to determine start/goal nodes (no components?)\n" << RESET ;
        return 1;
    }
    
    cout << GREEN << "\n ****************** TESTING ****************** \n\n" << RESET;
    
    
    cout << " Using start = " << userList[start] << ", goal = " << userList[goal] << "\n";

    cout << " Loaded users = " << userCount << ", undirected edges (raw reads) = " << undirectedEdges << ", directed edges stored = " << edgeCnt << "\n";

    // Export graph edges CSV for Gephi/Cytoscape (undirected, one line per pair)
    string outEdgesPath = makeOutPath("graph_edges.csv");
    ofstream foutEdges(outEdgesPath.c_str());
    if (foutEdges) 
    {
        foutEdges << "Source,Target,Weight\n";
        // to avoid duplicates, only output when original id of u < original id of v
        for (int u = 0; u < userCount; ++u) 
        {
            for (int e = head[u]; e != -1; e = nextArr[e]) 
            {
                int v = toArr[e];
                int w = wArr[e];
                if (userList[u] < userList[v]) 
                {
                    foutEdges << userList[u] << "," << userList[v] << "," << w << "\n";
                }
            }
        }
        foutEdges.close();
        cout << " Graph exported to " << outEdgesPath << " for Gephi/Cytoscape\n" ;
    } 
    else 
    {
        cout << RED << " WARNING: cannot write graph_edges.csv to output path. Writing to ./graph_edges.csv instead.\n" << RESET;
        ofstream fout("graph_edges.csv");
        fout << "Source,Target,Weight\n";
        for (int u = 0; u < userCount; ++u) 
        {
            for (int e = head[u]; e != -1; e = nextArr[e]) 
            {
                int v = toArr[e];
                int w = wArr[e];
                if (userList[u] < userList[v]) 
                {
                    fout << userList[u] << "," << userList[v] << "," << w << "\n";
                }
            }
        }
        fout.close();
    }

    // Export nodes CSV with influence & component & label
    string outNodesPath = makeOutPath("nodes.csv");
    ofstream foutNodes(outNodesPath.c_str());
    if (foutNodes) 
    {
        foutNodes << "Id,Label,Influence,Component\n";
        for (int i = 0; i < userCount; ++i) 
        {
            string label = hasLabel[i] ? labelArr[i] : "N/A";
            foutNodes << userList[i] << "," << label << "," << influence[i] << "," << component[i] << "\n";
        }
        foutNodes.close();
        cout << " Nodes exported to " << outNodesPath << " (for Gephi/Cytoscape)\n";
    } 
    else 
    {
        cout << RED << " WARNING: cannot write nodes.csv to output path.\n" << RESET;
    }

    // ------------------- NOW YOU CAN RUN DIJKSTRA, A*, DP -------------------

    // Dijkstra
    int *dist = new int[userCount];
    int *parent = new int[userCount];

    cout << RED << "\t Running Dijkstra...\n" << RESET ;
    clock_t t1 = clock();
    int d_visited = 0;
    long long d_relax = 0;
    DijkstraArray(start, goal, dist, parent, &d_visited, &d_relax);
    clock_t t2 = clock();

    // A*
    int *gA_arr = new int[userCount];
    int *fA_arr = new int[userCount];
    int *parentA = new int[userCount];

    cout << RED << "\t Running A*...\n" << RESET ;
    clock_t t3 = clock();
    int a_visited = 0;
    long long a_relax = 0;
    AstarArray(start, goal, gA_arr, fA_arr, parentA, &a_visited, &a_relax);
    clock_t t4 = clock();

    double tD = double(t2 - t1) / CLOCKS_PER_SEC;
    double tA = double(t4 - t3) / CLOCKS_PER_SEC;
    cout << CYAN << "\n\n --------------------- Execution Times --------------------- \n" << RESET ;
    cout << " Dijkstra: " << tD << " sec (nodes visited: " << d_visited << ", relaxations: " << d_relax << ")\n";
    cout << " A*:       " << tA << " sec (nodes visited: " << a_visited << ", relaxations: " << a_relax << ")\n\n";

    // Print shortest path from start->goal (Dijkstra results)
    if (dist[goal] >= INF) 
    {
        cout << " Dijkstra Shortest Path: NONE (no path from start to goal)\n";
    } 
    else 
    {
        cout << GREEN << " Dijkstra Shortest Path (userIDs): "<< RESET;
        int *path = new int[userCount];
        int pc = 0;
        int cur = goal;
        while (cur != -1 && pc < userCount) 
        {
            path[pc++] = cur;
            cur = parent[cur];
        }
        for (int i = pc - 1; i >= 0; --i) 
        {
            cout << userList[path[i]];
            if (i > 0) cout << " -> ";
        }
        cout << MAGENTA << "\n Distance = " << dist[goal] << RESET << "\n" ;
        delete[] path;
    }

    // Print A* result (reconstruct)
    if (gA_arr[goal] >= INF) 
    {
        cout << " A* Shortest Path: NONE (no path found to goal)\n";
    } 
    else 
    {
        cout << GREEN << " A* Shortest Path (userIDs): " << RESET ;
        int *pathA = new int[userCount];
        int pc = 0;
        int cur = goal;
        while (cur != -1 && pc < userCount) 
        {
            pathA[pc++] = cur;
            cur = parentA[cur];
        }
        for (int i = pc - 1; i >= 0; --i) 
        {
            cout << userList[pathA[i]];
            if (i > 0) cout << " -> ";
        }
        cout << MAGENTA << "\n Distance = " << gA_arr[goal] << RESET << "\n";
        delete[] pathA;
    }
    
    testingRandom();


    cout << BLUE << "\n\n\t **** PART 2: Longest Increasing Influence Chain **** " << RESET << "\n\n";
    // ------------------- DP for longest increasing influence chain -------------------
    for (int i = 0; i < userCount; ++i) dp[i] = -1, nextNodeArr[i] = -1;

    int bestLen = 0, bestStart = -1;
    for (int i = 0; i < userCount; ++i) 
    {
        int val = solveDP(i);
        if (val > bestLen) 
        {
            bestLen = val;
            bestStart = i;
        }
    }


    cout << " Length = " << bestLen << "\n";
    if (bestLen > 0) 
    {
        cout << GREEN << "\n Sequence (userID:InfluenceScore) :: " << RESET ;
        int cur = bestStart;
        while (cur != -1) 
        {
            cout << userList[cur] << ":" << influence[cur];  // show userID and influence
            cur = nextNodeArr[cur];
            if (cur != -1) cout << " -> ";
        }
        cout << "\n";
    } 
    else 
    {
        cout << " Sequence: (none)\n";
    }
    
    // cleanup
    delete[] dist;
    delete[] parent;
    delete[] gA_arr;
    delete[] fA_arr;
    delete[] parentA;

    return 0;
}

