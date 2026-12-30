// vASW for X-Plane: draws vASW's ships and tells vASW where the aircraft is.
//
// vASW sends the ships over UDP on this computer only (127.0.0.1:49755), five times a
// second. The plugin loads each model, keeps it moving smoothly between messages, and
// answers with the aircraft's position and the state of every ship. The messages are
// described in docs/xplane.md.

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mswsock.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "xplm.h"

namespace {

const char* const VERSION = "1.0";
const unsigned short PORT = 49755;
const double PI = 3.14159265358979323846;
const double METRES_PER_DEGREE = 111194.93;
const double KNOT = 0.514444;        // metres a second
const double CLIENT_LOST = 30.0;     // seconds without a message before a vASW's ships go
const double POSITION_EVERY = 0.04;
const double STATES_EVERY = 0.5;
const double UNLOAD_AFTER = 60.0;    // a model nobody uses is kept this long
const double JUMP_METRES = 150.0;    // further than this and a ship is moved at once
const size_t MOST_BYTES = 8000;      // in one message
const size_t MOST_SHIPS = 2000;

typedef std::vector<std::string> Words;

double now() {
    static const auto start = std::chrono::steady_clock::now();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

void say(const std::string& text) { XPLMDebugString(("vASW: " + text + "\n").c_str()); }

double wrap180(double degrees) {
    degrees = std::fmod(degrees + 180.0, 360.0);
    return (degrees < 0 ? degrees + 360.0 : degrees) - 180.0;
}

double wrap360(double degrees) {
    degrees = std::fmod(degrees, 360.0);
    return degrees < 0 ? degrees + 360.0 : degrees;
}

Words split(const std::string& text, char by) {
    Words out;
    size_t at = 0;
    while (true) {
        const size_t end = text.find(by, at);
        out.push_back(text.substr(at, end == std::string::npos ? std::string::npos : end - at));
        if (end == std::string::npos) return out;
        at = end + 1;
    }
}

bool number(const std::string& text, double low, double high, double& out) {
    char* end = nullptr;
    const double value = std::strtod(text.c_str(), &end);
    if (text.empty() || *end != 0 || !std::isfinite(value) || value < low || value > high) return false;
    out = value;
    return true;
}

// --- models -----------------------------------------------------------------

struct Model {
    std::string path;
    XPLMObjectRef object = nullptr;
    bool loading = false;
    bool failed = false;
    int users = 0;
    double idle_since = 0;
};

// Kept until X-Plane closes: a load that is under way still points here.
std::map<std::string, std::unique_ptr<Model>> models;

void model_loaded(XPLMObjectRef object, void* refcon) {
    Model* model = static_cast<Model*>(refcon);
    model->loading = false;
    model->object = object;
    model->failed = object == nullptr;
    model->idle_since = now();
    if (model->failed) {
        try { say("could not load " + model->path); } catch (...) {}
    }
}

// Only .obj files inside the X-Plane folder.
bool safe_path(const std::string& path) {
    if (path.size() < 5 || path.size() > 1000 || path[0] == '/' || path[0] == '\\') return false;
    if (path.find(':') != std::string::npos || path.find("..") != std::string::npos) return false;
    std::string end = path.substr(path.size() - 4);
    for (char& letter : end) letter = static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
    return end == ".obj";
}

Model* use_model(const std::string& path) {
    std::unique_ptr<Model>& slot = models[path];
    if (!slot) {
        slot.reset(new Model);
        slot->path = path;
    }
    Model* model = slot.get();
    model->users++;
    if (!model->object && !model->loading) {
        model->loading = true;  // a model that failed before is tried again
        model->failed = false;
        XPLMLoadObjectAsync(model->path.c_str(), model_loaded, model);
    }
    return model;
}

void leave_model(Model* model) {
    if (--model->users == 0) model->idle_since = now();
}

void unload_idle_models(double time, double after) {
    for (auto& entry : models) {
        Model& model = *entry.second;
        if (model.users == 0 && model.object && time - model.idle_since >= after) {
            XPLMUnloadObject(model.object);
            model.object = nullptr;
        }
    }
}

// --- ships ------------------------------------------------------------------

struct Ship {
    // What vASW last said, and when.
    double lat = 0, lon = 0, heading = 0, course = 0, knots = 0, heard = 0;
    double turning = 0;  // degrees a second, from the last few messages
    // How far the drawn ship was from that; it fades away.
    double off_north = 0, off_east = 0, off_heading = 0;
    // How the model sits in its file: which way its bow points, and its middle.
    double bow = 0, middle_x = 0, middle_z = 0;
    double height = 0, next_probe = 0;  // metres above sea level
    unsigned seq = 0;
    std::string files;
    std::vector<Model*> parts;
    std::vector<XPLMInstanceRef> drawn;
    char state = 'L';  // Loading, Drawn or Failed
};

struct Client {
    sockaddr_in address;
    double heard = 0, next_position = 0, next_states = 0;
    unsigned seq = 0;
    size_t expected = 0, received = 0;
    bool changed = true;
    std::map<std::string, Ship> ships;
};

std::map<uint64_t, Client> clients;
XPLMProbeRef probe = nullptr;
XPLMFlightLoopID flight_loop = nullptr;
SOCKET sock = INVALID_SOCKET;
bool winsock_ready = false;
double next_open = 0, next_unload = 0;
std::string system_path;

void metres_to_degrees(double lat, double north, double east, double& d_lat, double& d_lon) {
    d_lat = north / METRES_PER_DEGREE;
    d_lon = east / (METRES_PER_DEGREE * std::max(0.01, std::cos(lat * PI / 180.0)));
}

// Where the ship is drawn at this moment.
void place(const Ship& ship, double time, double& lat, double& lon, double& heading) {
    const double age = std::max(0.0, std::min(CLIENT_LOST, time - ship.heard));
    const double run = ship.knots * KNOT * age, course = ship.course * PI / 180.0;
    const double fade = std::exp(-age / 1.0), turn_fade = std::exp(-age / 0.6);
    double d_lat, d_lon;
    metres_to_degrees(ship.lat, run * std::cos(course) + ship.off_north * fade,
                      run * std::sin(course) + ship.off_east * fade, d_lat, d_lon);
    lat = std::max(-90.0, std::min(90.0, ship.lat + d_lat));
    lon = wrap180(ship.lon + d_lon);
    heading = wrap360(ship.heading + ship.turning * std::min(age, 0.5) + ship.off_heading * turn_fade);
}

void undraw(Ship& ship) {
    for (XPLMInstanceRef instance : ship.drawn) XPLMDestroyInstance(instance);
    ship.drawn.clear();
}

void drop_ship(Ship& ship) {
    undraw(ship);
    for (Model* model : ship.parts) leave_model(model);
    ship.parts.clear();
}

void drop_ships(Client& client) {
    for (auto& entry : client.ships) drop_ship(entry.second);
    client.ships.clear();
}

// S  id  lat  lon  heading  course  knots  bow  middle_x  middle_z  file|file|...
bool read_ship(Client& client, const Words& words, unsigned seq, double time) {
    double lat, lon, heading, course, knots, bow, middle_x, middle_z;
    if (words.size() != 11 || words[1].empty() || words[1].size() > 40) return false;
    if (!number(words[2], -90, 90, lat) || !number(words[3], -180, 180, lon) || !number(words[4], -720, 720, heading) ||
        !number(words[5], -720, 720, course) || !number(words[6], 0, 200, knots) || !number(words[7], -720, 720, bow) ||
        !number(words[8], -5000, 5000, middle_x) || !number(words[9], -5000, 5000, middle_z)) return false;
    const bool is_new = client.ships.find(words[1]) == client.ships.end();
    if (is_new && client.ships.size() >= MOST_SHIPS) return false;

    Ship& ship = client.ships[words[1]];
    if (is_new) {
        ship.off_north = ship.off_east = ship.off_heading = 0;
    } else {
        double old_lat, old_lon, old_heading;
        place(ship, time, old_lat, old_lon, old_heading);
        ship.off_north = (old_lat - lat) * METRES_PER_DEGREE;
        ship.off_east = wrap180(old_lon - lon) * METRES_PER_DEGREE * std::cos(lat * PI / 180.0);
        ship.off_heading = wrap180(old_heading - heading);
        const double rate = wrap180(heading - ship.heading) / std::max(0.05, time - ship.heard);
        ship.turning = std::fabs(rate) > 45.0 ? 0 : 0.6 * ship.turning + 0.4 * rate;
        if (std::hypot(ship.off_north, ship.off_east) > JUMP_METRES) {
            ship.off_north = ship.off_east = ship.off_heading = ship.turning = 0;
            ship.next_probe = 0;
        }
    }
    ship.lat = lat;
    ship.lon = lon;
    ship.heading = heading;
    ship.course = course;
    ship.knots = knots;
    ship.bow = bow;
    ship.middle_x = middle_x;
    ship.middle_z = middle_z;
    ship.heard = time;
    ship.seq = seq;

    if (is_new || ship.files != words[10]) {
        // The new model is asked for before the old one is let go, as they may share files.
        std::vector<Model*> parts;
        for (const std::string& path : split(words[10], '|')) {
            if (parts.size() < 40 && safe_path(path)) parts.push_back(use_model(path));
        }
        drop_ship(ship);
        ship.parts.swap(parts);
        ship.files = words[10];
        ship.state = ship.parts.empty() ? 'F' : 'L';
        client.changed = true;
    }
    return true;
}

// Once every file is loaded, put the ship in the sea.
void draw_when_ready(Client& client, Ship& ship) {
    if (ship.state != 'L') return;
    for (Model* model : ship.parts) {
        if (model->loading) return;
    }
    client.changed = true;
    if (!ship.parts[0]->object) {  // the hull comes first; a missing flag doesn't matter
        ship.state = 'F';
        return;
    }
    const char* no_datarefs[] = {nullptr};
    for (Model* model : ship.parts) {
        if (!model->object) continue;
        XPLMInstanceRef instance = XPLMCreateInstance(model->object, no_datarefs);
        if (instance) ship.drawn.push_back(instance);
    }
    ship.state = ship.drawn.empty() ? 'F' : 'D';
}

// X-Plane's own axes are only square to true north where the flight started.
double north_in_local(double lat, double lon, double height, double x, double z) {
    double north_x, north_y, north_z;
    const double step = lat > 89.0 ? -0.001 : 0.001;
    XPLMWorldToLocal(lat + step, lon, height, &north_x, &north_y, &north_z);
    const double way = step > 0 ? 1.0 : -1.0;
    return std::atan2(way * (north_x - x), -way * (north_z - z)) * 180.0 / PI;
}

void move_ship(Ship& ship, double time) {
    double lat, lon, heading, x, y, z;
    place(ship, time, lat, lon, heading);
    if (time >= ship.next_probe) {
        ship.next_probe = time + 1.0;
        double height = 0;
        XPLMWorldToLocal(lat, lon, 0, &x, &y, &z);
        XPLMProbeInfo_t info;
        std::memset(&info, 0, sizeof info);
        info.structSize = sizeof info;
        if (probe && XPLMProbeTerrainXYZ(probe, static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), &info) == xplm_ProbeHitTerrain) {
            double hit_lat, hit_lon;
            XPLMLocalToWorld(info.locationX, info.locationY, info.locationZ, &hit_lat, &hit_lon, &height);
            // The sea is at 0, whatever its bed does; lakes and rivers are higher up.
            if (!std::isfinite(height) || (info.is_wet && height < 0.5)) height = 0;
        }
        ship.height = height;
    }
    XPLMWorldToLocal(lat, lon, ship.height, &x, &y, &z);
    const double drawn = heading + north_in_local(lat, lon, ship.height, x, z) - ship.bow;
    const double turn = drawn * PI / 180.0, c = std::cos(turn), s = std::sin(turn);
    XPLMDrawInfo_t info;
    info.structSize = sizeof info;
    info.x = static_cast<float>(x - (ship.middle_x * c - ship.middle_z * s));
    info.y = static_cast<float>(y);
    info.z = static_cast<float>(z - (ship.middle_x * s + ship.middle_z * c));
    info.pitch = 0;
    info.heading = static_cast<float>(wrap360(drawn));
    info.roll = 0;
    const float no_data[1] = {0};
    for (XPLMInstanceRef instance : ship.drawn) XPLMInstanceSetPosition(instance, &info, no_data);
}

// --- the aircraft -----------------------------------------------------------

struct {
    XPLMDataRef lat, lon, elevation, above_ground, indicated, true_heading, speed;
    XPLMDataRef x, y, z, vx, vy, vz, q, p_rate, q_rate, r_rate, theta, phi;
} aircraft;

void find_aircraft() {
    const auto find = [](const char* name) { return XPLMFindDataRef(name); };
    aircraft.lat = find("sim/flightmodel/position/latitude");
    aircraft.lon = find("sim/flightmodel/position/longitude");
    aircraft.elevation = find("sim/flightmodel/position/elevation");
    aircraft.above_ground = find("sim/flightmodel/position/y_agl");
    aircraft.indicated = find("sim/cockpit2/gauges/indicators/altitude_ft_pilot");
    aircraft.true_heading = find("sim/flightmodel/position/true_psi");
    aircraft.speed = find("sim/flightmodel/position/groundspeed");
    aircraft.x = find("sim/flightmodel/position/local_x");
    aircraft.y = find("sim/flightmodel/position/local_y");
    aircraft.z = find("sim/flightmodel/position/local_z");
    aircraft.vx = find("sim/flightmodel/position/local_vx");
    aircraft.vy = find("sim/flightmodel/position/local_vy");
    aircraft.vz = find("sim/flightmodel/position/local_vz");
    aircraft.q = find("sim/flightmodel/position/q");
    aircraft.p_rate = find("sim/flightmodel/position/P");
    aircraft.q_rate = find("sim/flightmodel/position/Q");
    aircraft.r_rate = find("sim/flightmodel/position/R");
    aircraft.theta = find("sim/flightmodel/position/theta");
    aircraft.phi = find("sim/flightmodel/position/phi");
}

// MOVE  lat  lon  height_m  heading  knots
void move_aircraft(const Words& words) {
    double lat, lon, height, heading, knots, x, y, z;
    if (words.size() != 7 || !number(words[2], -89, 89, lat) || !number(words[3], -180, 180, lon) ||
        !number(words[4], -500, 30000, height) || !number(words[5], -720, 720, heading) || !number(words[6], 0, 1000, knots)) return;
    XPLMWorldToLocal(lat, lon, height, &x, &y, &z);
    heading += north_in_local(lat, lon, height, x, z);
    XPLMSetDatad(aircraft.x, x);
    XPLMSetDatad(aircraft.y, y);
    XPLMSetDatad(aircraft.z, z);
    const double a = heading * PI / 360.0, b = XPLMGetDataf(aircraft.theta) * PI / 360.0, c = XPLMGetDataf(aircraft.phi) * PI / 360.0;
    float q[4] = {
        static_cast<float>(std::cos(a) * std::cos(b) * std::cos(c) + std::sin(a) * std::sin(b) * std::sin(c)),
        static_cast<float>(std::cos(a) * std::cos(b) * std::sin(c) - std::sin(a) * std::sin(b) * std::cos(c)),
        static_cast<float>(std::cos(a) * std::sin(b) * std::cos(c) + std::sin(a) * std::cos(b) * std::sin(c)),
        static_cast<float>(-std::cos(a) * std::sin(b) * std::sin(c) + std::sin(a) * std::cos(b) * std::cos(c))};
    XPLMSetDatavf(aircraft.q, q, 0, 4);
    const double speed = knots * KNOT, course = heading * PI / 180.0;
    XPLMSetDataf(aircraft.vx, static_cast<float>(speed * std::sin(course)));
    XPLMSetDataf(aircraft.vy, 0);
    XPLMSetDataf(aircraft.vz, static_cast<float>(-speed * std::cos(course)));
    XPLMSetDataf(aircraft.p_rate, 0);
    XPLMSetDataf(aircraft.q_rate, 0);
    XPLMSetDataf(aircraft.r_rate, 0);
}

// --- messages ---------------------------------------------------------------

void send_to(const Client& client, const std::string& text) {
    sendto(sock, text.data(), static_cast<int>(text.size()), 0, reinterpret_cast<const sockaddr*>(&client.address), sizeof client.address);
}

void send_position(const Client& client) {
    char text[400];
    std::snprintf(text, sizeof text, "vASW1\tPOS\t%s\t%.8f\t%.8f\t%.3f\t%.3f\t%.1f\t%.3f\t%.3f\t", VERSION,
                  XPLMGetDatad(aircraft.lat), XPLMGetDatad(aircraft.lon), XPLMGetDatad(aircraft.elevation),
                  XPLMGetDataf(aircraft.above_ground), XPLMGetDataf(aircraft.indicated),
                  XPLMGetDataf(aircraft.true_heading), XPLMGetDataf(aircraft.speed));
    send_to(client, text + system_path);
}

void send_states(const Client& client) {
    std::string text = "vASW1\tSTATE";
    for (const auto& entry : client.ships) {
        if (text.size() + entry.first.size() + 3 > MOST_BYTES) {
            send_to(client, text);
            text = "vASW1\tSTATE";
        }
        text += '\t';
        text += entry.second.state;
        text += entry.first;
    }
    send_to(client, text);
}

void handle(const sockaddr_in& from, const std::string& text, double time) {
    if (text.compare(0, 6, "vASW1\t") != 0) return;
    const Words lines = split(text, '\n');
    const Words head = split(lines[0], '\t');
    if (head.size() < 2) return;
    const uint64_t key = (static_cast<uint64_t>(from.sin_addr.s_addr) << 16) | from.sin_port;
    if (head[1] == "BYE") {
        const auto found = clients.find(key);
        if (found != clients.end()) {
            drop_ships(found->second);
            clients.erase(found);
        }
        return;
    }
    if (clients.find(key) == clients.end()) {
        if (clients.size() >= 16) return;
        say("a vASW has connected");
    }
    Client& client = clients[key];
    client.address = from;
    client.heard = time;
    if (head[1] == "MOVE") {
        move_aircraft(head);
    } else if (head[1] == "SHIPS" && head.size() == 4) {
        // One list may come in several messages, with the same number and total.
        const unsigned seq = static_cast<unsigned>(std::strtoul(head[2].c_str(), nullptr, 10));
        if (seq != client.seq) {
            client.seq = seq;
            client.received = 0;
        }
        client.expected = std::strtoul(head[3].c_str(), nullptr, 10);
        for (size_t line = 1; line < lines.size(); line++) {
            const Words words = split(lines[line], '\t');
            if (words[0] == "S") {
                client.received++;
                read_ship(client, words, seq, time);
            }
        }
        if (client.received == client.expected) {  // the whole list is here: the rest are gone
            for (auto ship = client.ships.begin(); ship != client.ships.end();) {
                if (ship->second.seq != seq) {
                    drop_ship(ship->second);
                    ship = client.ships.erase(ship);
                    client.changed = true;
                } else {
                    ++ship;
                }
            }
        }
    }
}

void close_socket() {
    if (sock != INVALID_SOCKET) closesocket(sock);
    sock = INVALID_SOCKET;
}

void open_socket(double time) {
    if (sock != INVALID_SOCKET || !winsock_ready || time < next_open) return;
    const bool first = next_open == 0;
    next_open = time + 10.0;
    sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock == INVALID_SOCKET) return;
    u_long on = 1;
    int room = 4 << 20;
    BOOL tell = FALSE;
    DWORD unused = 0;
    ioctlsocket(sock, FIONBIO, &on);
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&room), sizeof room);
    // Without this, a vASW that has closed makes the next read fail.
    WSAIoctl(sock, SIO_UDP_CONNRESET, &tell, sizeof tell, nullptr, 0, &unused, nullptr, nullptr);
    sockaddr_in here;
    std::memset(&here, 0, sizeof here);
    here.sin_family = AF_INET;
    here.sin_port = htons(PORT);
    here.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(sock, reinterpret_cast<const sockaddr*>(&here), sizeof here) != 0) {
        if (first) say("port " + std::to_string(PORT) + " is in use, trying again every 10 seconds");
        close_socket();
        return;
    }
    say("ready on port " + std::to_string(PORT));
}

void read_messages(double time) {
    static char buffer[65536];
    for (int count = 0; count < 5000; count++) {
        sockaddr_in from;
        int size = sizeof from;
        const int length = recvfrom(sock, buffer, sizeof buffer, 0, reinterpret_cast<sockaddr*>(&from), &size);
        if (length == SOCKET_ERROR) {
            if (WSAGetLastError() == WSAEWOULDBLOCK) return;
            continue;
        }
        handle(from, std::string(buffer, static_cast<size_t>(length)), time);
    }
}

float every_frame(float, float, int, void*) {
    try {
        const double time = now();
        open_socket(time);
        if (sock == INVALID_SOCKET) return 1.0f;
        read_messages(time);
        for (auto entry = clients.begin(); entry != clients.end();) {
            Client& client = entry->second;
            if (time - client.heard > CLIENT_LOST) {
                drop_ships(client);
                entry = clients.erase(entry);
                continue;
            }
            for (auto& item : client.ships) {
                draw_when_ready(client, item.second);
                if (item.second.state == 'D') move_ship(item.second, time);
            }
            if (time >= client.next_position) {
                client.next_position = std::max(client.next_position + POSITION_EVERY, time);
                send_position(client);
            }
            if (client.changed || time >= client.next_states) {
                client.changed = false;
                client.next_states = time + STATES_EVERY;
                send_states(client);
            }
            ++entry;
        }
        if (time >= next_unload) {
            next_unload = time + 5.0;
            unload_idle_models(time, UNLOAD_AFTER);
        }
    } catch (...) {
        // Never let a fault reach X-Plane.
    }
    return -1.0f;
}

}  // namespace

PLUGIN_API int XPluginStart(char* name, char* signature, char* description) {
    strcpy_s(name, 256, "vASW");
    strcpy_s(signature, 256, "vasw.ships");
    strcpy_s(description, 256, "Shows vASW's ships and tells vASW where the aircraft is.");
    try {
        XPLMEnableFeature("XPLM_USE_NATIVE_PATHS", 1);
        char path[2048] = "";
        XPLMGetSystemPath(path);
        system_path = path;
        WSADATA data;
        winsock_ready = WSAStartup(MAKEWORD(2, 2), &data) == 0;
        find_aircraft();
        say(std::string("version ") + VERSION);
    } catch (...) {
        return 0;
    }
    return 1;
}

PLUGIN_API void XPluginStop(void) {
    if (winsock_ready) WSACleanup();
    winsock_ready = false;
}

PLUGIN_API int XPluginEnable(void) {
    next_open = 0;
    probe = XPLMCreateProbe(xplm_ProbeY);
    XPLMCreateFlightLoop_t loop;
    loop.structSize = sizeof loop;
    loop.phase = xplm_FlightLoop_Phase_AfterFlightModel;
    loop.callbackFunc = every_frame;
    loop.refcon = nullptr;
    flight_loop = XPLMCreateFlightLoop(&loop);
    if (!flight_loop) return 0;
    XPLMScheduleFlightLoop(flight_loop, -1.0f, 1);
    return 1;
}

PLUGIN_API void XPluginDisable(void) {
    if (flight_loop) XPLMDestroyFlightLoop(flight_loop);
    flight_loop = nullptr;
    try {
        for (auto& entry : clients) drop_ships(entry.second);
        clients.clear();
        unload_idle_models(now(), 0);
    } catch (...) {
    }
    if (probe) XPLMDestroyProbe(probe);
    probe = nullptr;
    close_socket();
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID, int, void*) {}
