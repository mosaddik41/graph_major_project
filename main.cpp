
#include <iostream>
#include <vector>
#include <string>
#include <cmath>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <queue>
#include <map>

using namespace std;

const double INF = 1e15;
const double PI = 3.14159265358979323846;

struct Edge {
int to;
double dist;
string mode;
double costPerKm;
double speed;
int interval;
};

struct Node {
double lat, lon;
};

struct State {
int u;
double weight;
double t;

double c;

double d;

bool operator>(const State& other) const { return weight > other.weight; }
};

vector<Node> nodes;
vector<vector<Edge>> adj;
map<string, int> coordMap;

double haversine(double lat1, double lon1, double lat2, double lon2) {
double r = 6371;
double dLat = (lat2 - lat1) * PI / 180.0;
double dLon = (lon2 - lon1) * PI / 180.0;
double a = sin(dLat/2) * sin(dLat/2) + cos(lat1 * PI / 180.0) * cos(lat2 * PI / 180.0) * sin(dLon/2) * sin(dLon/2);
return 2 * r * asin(sqrt(a));
}

int timeToMinutes(string timeStr) {
try {
int h = stoi(timeStr.substr(0, 2));
int m = stoi(timeStr.substr(3, 2));
string ampm = timeStr.substr(6, 2);
if ((ampm == "PM" || ampm == "pm") && h != 12) h += 12;
if ((ampm == "AM" || ampm == "am") && h == 12) h = 0;
return h * 60 + m;
} catch (...) { return 435; }
}

string minutesToTime(double totalMinutes) {
int total = (int)totalMinutes % 1440;
int h = total / 60;
int m = total % 60;
string suffix = (h >= 12) ? "PM" : "AM";
int h12 = (h % 12 == 0) ? 12 : h % 12;
stringstream ss;
ss << setfill('0') << setw(2) << h12 << ":" << setw(2) << m << " " << suffix;
return ss.str();
}

int getID(double lat, double lon) {
string key = to_string(floor(lat * 1000000)) + "," + to_string(floor(lon * 1000000));
if (coordMap.find(key) == coordMap.end()) {
coordMap[key] = (int)nodes.size();
nodes.push_back({lat, lon});
adj.push_back({});
}
return coordMap[key];
}

void loadData(string filename, string mode, double cost, double speed, int interval) {
ifstream file(filename);
if (!file.is_open()) return;
string line; getline(file, line);
while (getline(file, line)) {
if (line.empty()) continue;
replace(line.begin(), line.end(), ',', ' ');
stringstream ss(line);
string type; double lon1, lat1, lon2, lat2, extra, d;
if (!(ss >> type >> lon1 >> lat1 >> lon2 >> lat2)) continue;
if (!(ss >> extra >> d)) d = haversine(lat1, lon1, lat2, lon2);
int u = getID(lat1, lon1), v = getID(lat2, lon2);
adj[u].push_back({v, d, mode, cost, speed, interval});
if (mode == "Car") adj[v].push_back({u, d, mode, cost, speed, interval});
}
}

int main() {
loadData("Roadmap-Dhaka.csv", "Car", 20.0, 20.0, 0);
loadData("Routemap-DhakaMetroRail.csv", "Metro", 5.0, 15.0, 5);
loadData("Routemap-BikolpoBus.csv", "Bus", 7.0, 10.0, 20);
loadData("Routemap-UttaraBus.csv", "Bus", 10.0, 12.0, 10);

if (nodes.empty()) {
    cout << "Error: No data loaded. Check CSV files." << endl;
    return 1;
}

cout << "--- MR. EFFICIENT NAVIGATION SYSTEM ---\n";
cout << "1. Shortest Distance\n2. Lowest Cost\n3. Fastest Time\nChoice: ";
int choice; cin >> choice;

double srcLon, srcLat, destLon, destLat;
cout << "Enter Source (Lon Lat): "; cin >> srcLon >> srcLat;
cout << "Enter Destination (Lon Lat): "; cin >> destLon >> destLat;
cout << "Enter Start Time (HH:MM AM/PM): "; cin.ignore();
string timeStr; getline(cin, timeStr);
int startMins = timeToMinutes(timeStr);

int sNode = 0, eNode = 0;
double dS = INF, dE = INF;
for(int i = 0; i < (int)nodes.size(); i++) {
    double distS = haversine(srcLat, srcLon, nodes[i].lat, nodes[i].lon);
    if(distS < dS) { dS = distS; sNode = i; }
    double distE = haversine(destLat, destLon, nodes[i].lat, nodes[i].lon);
    if(distE < dE) { dE = distE; eNode = i; }
}

priority_queue<State, vector<State>, greater<State>> pq;
vector<double> bestW(nodes.size(), INF);
vector<int> parent(nodes.size(), -1);
vector<string> modeUsed(nodes.size(), "");
vector<double> timeAtNode(nodes.size(), 0);
vector<double> costAtNode(nodes.size(), 0);

double walkTimeStart = (dS / 5.0) * 60.0;
double initW = (choice == 1) ? dS : (choice == 2) ? 0 : walkTimeStart;
bestW[sNode] = initW;
timeAtNode[sNode] = startMins + walkTimeStart;
pq.push({sNode, initW, timeAtNode[sNode], 0, dS});

while (!pq.empty()) {
    State cur = pq.top(); pq.pop();
    if (cur.weight > bestW[cur.u]) continue;

    for (auto& e : adj[cur.u]) {
        double wait = (choice == 3 && e.interval > 0) ? (e.interval - fmod(cur.t, e.interval)) : 0;
        if (wait >= e.interval) wait = 0;
        double moveTime = (e.dist / e.speed) * 60.0;
        
        double moveWeight;
        if (choice == 1) moveWeight = e.dist;
        else if (choice == 2) moveWeight = e.dist * e.costPerKm;
        else moveWeight = wait + moveTime;

        if (bestW[cur.u] + moveWeight < bestW[e.to]) {
            bestW[e.to] = bestW[cur.u] + moveWeight;
            timeAtNode[e.to] = cur.t + wait + moveTime;
            costAtNode[e.to] = cur.c + (e.dist * e.costPerKm);
            parent[e.to] = cur.u;
            modeUsed[e.to] = e.mode;
            pq.push({e.to, bestW[e.to], timeAtNode[e.to], costAtNode[e.to], cur.d + e.dist});
        }
    }
}

double walkTimeEnd = (dE / 5.0) * 60.0;
cout << fixed << setprecision(6) << "\n--- JOURNEY LOG ---\n";
cout << minutesToTime(startMins) << " - Start from (" << srcLon << ", " << srcLat << ")\n";
if (dS > 0.001) cout << "           - Walk " << dS << " km to road.\n";

vector<int> path;
for (int v = eNode; v != -1; v = parent[v]) path.push_back(v);
reverse(path.begin(), path.end());

double lastT = startMins + walkTimeStart;
for(size_t i=1; i<path.size(); i++) {
    cout << minutesToTime(lastT) << " - Ride " << modeUsed[path[i]] << " from (" << nodes[path[i-1]].lon << ", " << nodes[path[i-1]].lat << ")\n";
    lastT = timeAtNode[path[i]];
}
if (dE > 0.001) cout << minutesToTime(timeAtNode[eNode]) << " - Walk " << dE << " km to dest.\n";
cout << minutesToTime(timeAtNode[eNode] + walkTimeEnd) << " - ARRIVE at (" << destLon << ", " << destLat << ")\n";

ofstream kml("route.kml");
kml << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"[http://www.opengis.net/kml/2.2](http://www.opengis.net/kml/2.2)\">\n<Document><Placemark><LineString><coordinates>\n";
for(int id : path) kml << nodes[id].lon << "," << nodes[id].lat << ",0\n";
kml << "</coordinates></LineString></Placemark></Document></kml>";
kml.close();
return 0;
}