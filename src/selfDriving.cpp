#include <SFML/Graphics.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

const float PI = 3.14159265f;
const float WIN_W = 1280.f;
const float WIN_H = 720.f;


struct Vec2 {
    float x = 0, y = 0;
};

Vec2 operator+(Vec2 a, Vec2 b) { return { a.x + b.x, a.y + b.y }; }
Vec2 operator-(Vec2 a, Vec2 b) { return { a.x - b.x, a.y - b.y }; }
Vec2 operator*(Vec2 a, float k) { return { a.x * k, a.y * k }; }
float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
float len(Vec2 a) { return std::sqrt(dot(a, a)); }

float wrapAngle(float a) {
    while (a > PI) a -= 2 * PI;
    while (a < -PI) a += 2 * PI;
    return a;
}

#include "willow.h"

struct Car {
    Vec2 pos;
    float theta = 0;    // direction the car points (radians)
    float speed = 0;    // m/s
    float steer = 0;    // steering angle (radians)
    static constexpr float L = 2.7f;   // wheelbase in meters

    void update(float dt) {
        // bicycle model
        pos.x += speed * std::cos(theta) * dt;
        pos.y += speed * std::sin(theta) * dt;
        theta += speed / L * std::tan(steer) * dt;
        theta = wrapAngle(theta);
    }
};

// The faster you go, the less you can turn the wheel (stand-in for tire grip).
float steerLimit(float speed) {
    float v = std::fabs(speed) / 10.f;
    return std::max(0.03f, 0.5f / (1.f + v * v));
}

struct PID {
    float kp, ki, kd;
    float integral = 0, prev = 0;
    float step(float err, float dt) {
        integral += err * dt;
        integral = std::clamp(integral, -50.f, 50.f);
        float d = dt > 0.f ? (err - prev) / dt : 0.f;
        prev = err;
        return kp * err + ki * integral + kd * d;
    }
};

struct Controls {
    bool up = false, down = false, left = false, right = false;
};

Car startingCar(const Track& tr) {
    Car car;
    car.pos = (tr.center[0] + tr.lines[RIGHT_EDGE][0]) * 0.5f;   // middle of the right lane
    Vec2 d = tr.center[1] - tr.center[0];
    car.theta = std::atan2(d.y, d.x);
    return car;
}

void driveManual(Car& car, const Controls& in, float dt) {
    if (in.up) {
        car.speed += 6.f * dt;
    }
    else if (in.down) {
        car.speed -= (car.speed > 0 ? 12.f : 4.f) * dt;
    }
    else {
        float roll = 1.5f * dt;   // slows down by itself
        if (std::fabs(car.speed) < roll) car.speed = 0;
        else car.speed -= car.speed > 0 ? roll : -roll;
    }
    car.speed = std::clamp(car.speed, -6.f, 45.f);

    float lim = steerLimit(car.speed);
    float target = (in.left ? -lim : 0.f) + (in.right ? lim : 0.f);
    car.steer += (target - car.steer) * std::min(1.f, 8.f * dt);
}

struct RayHit {
    bool hit = false;
    float dist = 1e9f;
    int lineId = 0;    // which line was hit (see LineId)
};

// Shoots out a ray and finds where it crosses a line
RayHit castRay(const Track& tr, Vec2 origin, float angle, int lineId) {
    Vec2 d{ std::cos(angle), std::sin(angle) };
    RayHit best;
    const std::vector<Vec2>& line = tr.lines[lineId];
    int n = tr.size();
    for (int i = 0; i < n; i++) {
        Vec2 a = line[i];
        Vec2 e = line[(i + 1) % n] - a;
        float denom = cross(d, e);
        if (std::fabs(denom) < 1e-9f) continue;
        Vec2 ao = a - origin;
        float t = cross(ao, e) / denom;   // distance along the ray
        float u = cross(ao, d) / denom;   // how far along the line (0 to 1)
        if (t > 0.01f && u >= 0.f && u <= 1.f && t < best.dist) {
            best.hit = true;
            best.dist = t;
            best.lineId = lineId;
        }
    }
    return best;
}

// ray stops at the first line it meets
RayHit castRayNearest(const Track& tr, Vec2 origin, float angle) {
    RayHit best;
    for (int lineId = 0; lineId < LINE_COUNT; lineId++) {
        RayHit h = castRay(tr, origin, angle, lineId);
        if (h.hit && h.dist < best.dist) best = h;
    }
    return best;
}

bool isYellow(int lineId) { return lineId == DIVIDER_L || lineId == DIVIDER_R; }


const float DOUBLE_YELLOW_WIDTH = 0.6f;   // double yellow width

struct SeenPoint {
    float fwd, lat;   // where a line point is from the car's pov
};

struct Target {
    bool ok = false;
    float goalFwd = 0, goalLat = 0;   // spot to aim for
    float freeDist = 0;               // how far the car can see straight ahead
    float laneWidth = 4.7f;           // lane width measured by the car
    bool wrongLane = false;
    std::vector<Vec2> hits;
};

// Where is this line, at distance D ahead? Looks for two neighboring ray hits on either side of D.
bool lineSideways(const std::vector<SeenPoint>& pts, float D, float& lat) {
    for (size_t i = 0; i + 1 < pts.size(); i++) {
        const SeenPoint& a = pts[i];
        const SeenPoint& b = pts[i + 1];
        if ((a.fwd - D) * (b.fwd - D) > 0) continue;   // D is not between these two
        float dx = b.fwd - a.fwd, dy = b.lat - a.lat;
        if (dx * dx + dy * dy > 15.f * 15.f) continue; // too far apart
        float u = std::fabs(dx) > 1e-4f ? (D - a.fwd) / dx : 0.5f;
        lat = a.lat + u * dy;
        return true;
    }
    return false;
}

void target(const Track& tr, const Car& car, Target& p) {
    const int RAYS = 73;          // one ray every 2.5 degrees
    const float FAN = PI / 2;     // sweep from 90 degrees left to 90 degrees right
    const float RANGE = 150.f;    // can't see farther than this

    Vec2 fwdDir{ std::cos(car.theta), std::sin(car.theta) };
    Vec2 rightDir{ -std::sin(car.theta), std::cos(car.theta) };

    std::vector<SeenPoint> leftSeen, rightSeen;
    p.hits.clear();
    float nearLeft = 1e9f, nearRight = 1e9f;
    float nearestYellowLat = 0;        // sideways position of the closest yellow line point
    float nearestWhiteLat = 0;         // same for the closest white line point
    float ahead = RANGE;

    for (int k = 0; k < RAYS; k++) {
        float a = -FAN + 2 * FAN * k / (RAYS - 1);
        Vec2 rayDir{ std::cos(car.theta + a), std::sin(car.theta + a) };

        RayHit h = castRayNearest(tr, car.pos, car.theta + a);
        bool seen = h.hit && h.dist <= RANGE;
        if (std::abs(k - RAYS / 2) <= 1) ahead = std::min(ahead, seen ? h.dist : RANGE);
        if (!seen) continue;

        Vec2 hitPoint = car.pos + rayDir * h.dist;
        p.hits.push_back(hitPoint);
        Vec2 rel = hitPoint - car.pos;
        SeenPoint sp{ dot(rel, fwdDir), dot(rel, rightDir) };
        if (isYellow(h.lineId)) {          // double yellow line
            leftSeen.push_back(sp);
            if (h.dist < nearLeft) nearestYellowLat = sp.lat;
            nearLeft = std::min(nearLeft, h.dist);
        }
        else {                           // white edge line
            rightSeen.push_back(sp);
            if (h.dist < nearRight) nearestWhiteLat = sp.lat;
            nearRight = std::min(nearRight, h.dist);
        }
    }
    p.freeDist = ahead;

    // Determines lane: in the right lane the yellow line is on the left.
    // If it's on the right: you're in the opposing lane
    if (nearLeft < 30.f && std::fabs(nearestYellowLat) > 0.4f) p.wrongLane = nearestYellowLat > 0.f;

    // lane width = distance to the closest yellow line point + closest white line point
    if (nearLeft < 30.f && nearRight < 30.f) {
        float w = nearLeft + nearRight;
        if (w > 2.f && w < 20.f) p.laneWidth += (w - p.laneWidth) * 0.05f;
    }

    // pick a spot ahead and aim for the middle of the lane there
    p.ok = false;
    float D0 = std::clamp(8.f + 0.8f * car.speed, 10.f, 50.f);
    for (float shrink : {1.f, 0.7f, 0.5f, 0.35f}) {
        float D = D0 * shrink;
        float latL = 0, latR = 0, lat = 0;
        bool hasL = lineSideways(leftSeen, D, latL);
        bool hasR = lineSideways(rightSeen, D, latR);
        if (p.wrongLane) {
            // opposing lane: aim across the double yellow, into the middle of the right lane
            if (hasL) lat = latL + p.laneWidth / 2 + DOUBLE_YELLOW_WIDTH;
            else if (hasR) lat = latR + 1.5f * p.laneWidth + DOUBLE_YELLOW_WIDTH;
            else continue;
        }
        else if (hasL && hasR) {
            float gap = std::fabs(latR - latL);
            if (gap > 0.5f * p.laneWidth && gap < 3.f * p.laneWidth) lat = 0.5f * (latL + latR);
            else if (std::fabs(latL) < std::fabs(latR)) lat = latL + p.laneWidth / 2;
            else lat = latR - p.laneWidth / 2;
        }
        else if (hasL) lat = latL + p.laneWidth / 2;    // only see yellow line = stay half a lane right of it
        else if (leftSeen.empty() && !rightSeen.empty()) {
            // no yellow line anywhere = off the road. go for the middle of the right lane.
            if (nearestWhiteLat > 0.f) lat = nearestWhiteLat + 1.5f * p.laneWidth + DOUBLE_YELLOW_WIDTH;   // off the left side
            else lat = nearestWhiteLat - p.laneWidth / 2;                                                 // off the right side
        }
        else if (hasR) lat = latR - p.laneWidth / 2;    // only see the white line: stay half a lane left of it
        else continue;
        p.goalFwd = D;
        p.goalLat = lat;
        p.ok = true;
        break;
    }

    // how far can we see down our lane? Look in the direction we're aiming.
    if (p.ok && !p.wrongLane) {
        float aim = std::atan2(p.goalLat, p.goalFwd);
        float seeDist = RANGE;
        for (float da : {-0.035f, 0.f, 0.035f}) {
            RayHit h = castRayNearest(tr, car.pos, car.theta + aim + da);
            if (h.hit && h.dist < seeDist) seeDist = h.dist;
        }
        p.freeDist = seeDist;
    }
}

//  steering: aim at the spot between the lines
//  speed: slow down for sharp turns
void driveAuto(const Target& p, Car& car, PID& speedPid, float dt) {
    const float vMax = 40.f, vMin = 6.f;
    const float aLat = 8.f;     // sideways acceleration we allow (m/s^2)
    const float aBrake = 5.f;   // we want to be able to stop within what we can see

    float target = 4.f;
    float cmd = 0.f;
    if (p.ok) {
        float Ld = std::sqrt(p.goalFwd * p.goalFwd + p.goalLat * p.goalLat);
        float alpha = std::atan2(p.goalLat, p.goalFwd);   // angle to the aim point (positive = right)
        cmd = std::atan2(2.f * Car::L * std::sin(alpha), Ld);

        float curvature = std::fabs(2.f * std::sin(alpha) / Ld);
        float vCurve = std::sqrt(aLat / std::max(curvature, 0.002f));
        float vSight = std::sqrt(2.f * aBrake * p.freeDist);
        target = std::clamp(std::min(vCurve, vSight), vMin, vMax);
        if (p.wrongLane) target = std::min(target, 15.f);   // take it easy while crossing back over
    }

    float accel = std::clamp(speedPid.step(target - car.speed, dt), -9.f, 6.f);
    car.speed = std::max(0.f, car.speed + accel * dt);

    float lim = steerLimit(car.speed);
    cmd = std::clamp(cmd, -lim, lim);
    car.steer += (cmd - car.steer) * std::min(1.f, 10.f * dt);
}

//drawing and window

sf::Vector2f toSf(Vec2 v) { return { v.x, v.y }; }

sf::Vertex makeVertex(Vec2 p, sf::Color c) {
    sf::Vertex v;
    v.position = toSf(p);
    v.color = c;
    return v;
}

sf::Color shade(sf::Color c, float k) {
    return sf::Color((std::uint8_t)(c.r * k), (std::uint8_t)(c.g * k), (std::uint8_t)(c.b * k));
}

const sf::Color LINE_YELLOW(255, 210, 40);
const sf::Color LINE_WHITE(235, 235, 235);

sf::Color lineColor(int lineId) {
    return isYellow(lineId) ? LINE_YELLOW : LINE_WHITE;
}


sf::VertexArray thickLine(const std::vector<Vec2>& pts, float width, sf::Color color) {
    sf::VertexArray va(sf::PrimitiveType::TriangleStrip);
    int n = (int)pts.size();
    for (int i = 0; i <= n; i++) {
        int k = i % n;
        Vec2 d = pts[(k + 1) % n] - pts[(k + n - 1) % n];
        float L = len(d);
        if (L < 1e-6f) L = 1.f;
        Vec2 nrm{ -d.y / L, d.x / L };
        va.append(makeVertex(pts[k] + nrm * (width / 2), color));
        va.append(makeVertex(pts[k] - nrm * (width / 2), color));
    }
    return va;
}

void drawFirstPerson(sf::RenderWindow& window, const Track& tr, const Car& car,
    const Target& p, bool showGoal) {
    const int N = 256;                  // number of rays
    const float colW = WIN_W / N;
    const float fov = PI / 2;           // 90 degree field of view
    const float focal = (WIN_W / 2) / std::tan(fov / 2);
    const float eyeHeight = 1.2f;       // meters above the road
    const float horizon = WIN_H / 2;

    sf::RectangleShape sky({ WIN_W, WIN_H / 2 });
    sky.setFillColor(sf::Color(120, 170, 230));
    window.draw(sky);

    sf::RectangleShape ground({ WIN_W, WIN_H / 2 });
    ground.setPosition({ 0.f, horizon });
    ground.setFillColor(sf::Color(45, 45, 50));
    window.draw(ground);

    // each ray that hits a line leaves a dot where that line appears on the road
    sf::RectangleShape dotShape;
    for (int i = 0; i < N; i++) {
        float px = (i + 0.5f - N / 2.f) * colW;       // pixels left or right of screen center
        float offset = std::atan(px / focal);         // angle of column

        for (int lineId = 0; lineId < LINE_COUNT; lineId++) {
            RayHit h = castRay(tr, car.pos, car.theta + offset, lineId);
            if (!h.hit) continue;

            float d = h.dist * std::cos(offset);          // distance straight ahead
            if (d < 1.f || d > 400.f) continue;           // ignore things too close or too far away
            float y = horizon + focal * eyeHeight / d;    
            if (y > WIN_H) continue;

            float k = std::clamp(1.f - d / 400.f, 0.3f, 1.f);
            dotShape.setSize({ colW + 1.f, 3.f });
            dotShape.setPosition({ i * colW, y });
            dotShape.setFillColor(shade(lineColor(lineId), k));
            window.draw(dotShape);
        }
    }

    // the spot the autopilot is aiming at
    if (showGoal && p.ok && p.goalFwd > 1.f) {
        float sx = WIN_W / 2 + focal * p.goalLat / p.goalFwd;
        float sy = horizon + focal * eyeHeight / p.goalFwd;
        sf::RectangleShape goal({ 10.f, 10.f });
        goal.setOrigin({ 5.f, 5.f });
        goal.setPosition({ sx, sy });
        goal.setFillColor(sf::Color(80, 255, 80));
        window.draw(goal);
    }
}

int main() {
    // find the track file
    Track track;
    const char* candidates[] = { "willow.json", "../willow.json", "../../willow.json" };
    bool loaded = false;
    for (const char* path : candidates) {
        if (track.load(path)) {
            loaded = true;
            break;
        }
    }
    if (!loaded) {
        std::cout << "Couldn't load willow.json.\n"
            << "Put the file in this folder: " << std::filesystem::current_path().string() << "\n";
        return 1;
    }
    std::cout << "Loaded " << track.size() << " points, track length "
        << track.totalLength << " m\n";

    sf::RenderWindow window(sf::VideoMode({ 1280u, 720u }), "Willow Springs sandbox");
    window.setFramerateLimit(60);

    // settings for the zoomed out map
    Vec2 lo = track.center[0], hi = track.center[0];
    for (Vec2 p : track.center) {
        lo = { std::min(lo.x, p.x), std::min(lo.y, p.y) };
        hi = { std::max(hi.x, p.x), std::max(hi.y, p.y) };
    }
    Vec2 mapCenter = (lo + hi) * 0.5f;
    float mapScale = std::min(WIN_W / ((hi.x - lo.x) * 1.15f), WIN_H / ((hi.y - lo.y) * 1.15f));

    sf::RectangleShape body({ 4.5f, 1.8f });
    body.setOrigin({ 2.25f, 0.9f });

    sf::RectangleShape warning({ WIN_W, WIN_H });
    warning.setFillColor(sf::Color(255, 255, 0, 60));

    sf::RectangleShape barBack({ 300.f, 12.f });
    barBack.setPosition({ 20.f, 20.f });
    barBack.setFillColor(sf::Color(0, 0, 0, 150));
    sf::RectangleShape bar;
    bar.setPosition({ 20.f, 20.f });

    Car car = startingCar(track);
    Target seen;
    PID speedPid{ 1.2f, 0.f, 0.f };
    bool autopilot = false;
    bool firstPerson = true;
    bool zoomedOut = false;

    sf::Clock clock;
    while (window.isOpen()) {
        while (const std::optional event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) window.close();
            if (const auto* key = event->getIf<sf::Event::KeyPressed>()) {
                if (key->code == sf::Keyboard::Key::Escape) window.close();
                if (key->code == sf::Keyboard::Key::A) { autopilot = !autopilot; speedPid.integral = 0; }
                if (key->code == sf::Keyboard::Key::V) firstPerson = !firstPerson;
                if (key->code == sf::Keyboard::Key::Z) zoomedOut = !zoomedOut;
                if (key->code == sf::Keyboard::Key::R) { car = startingCar(track); speedPid.integral = 0; seen = Target(); }
            }
        }

        float dt = std::clamp(clock.restart().asSeconds(), 0.001f, 0.05f);

        if (autopilot) {
            target(track, car, seen);        // look at the lines
            driveAuto(seen, car, speedPid, dt); // decide steering and speed from what was seen
        }
        else {
            namespace K = sf::Keyboard;
            Controls in;
            in.up = K::isKeyPressed(K::Key::Up);
            in.down = K::isKeyPressed(K::Key::Down);
            in.left = K::isKeyPressed(K::Key::Left);
            in.right = K::isKeyPressed(K::Key::Right);
            driveManual(car, in, dt);
        }

        // sand slows you down
        bool offRoad = track.distanceFromCenter(car.pos) > track.halfWidth;
        if (offRoad && !autopilot) car.speed *= (1.f - 1.5f * dt);

        car.update(dt);

        window.clear(sf::Color(30, 30, 35));
        if (firstPerson) {
            drawFirstPerson(window, track, car, seen, autopilot);
            if (offRoad) window.draw(warning);
        }
        else {
            float scale = zoomedOut ? mapScale : 6.f;   // pixels per meter
            sf::View view;
            view.setSize({ WIN_W / scale, WIN_H / scale });
            view.setCenter(zoomedOut ? toSf(mapCenter) : toSf(car.pos));
            window.setView(view);

            // the painted lines
            float lineWidth = std::max(0.25f, 2.f / scale);
            for (int lineId = 0; lineId < LINE_COUNT; lineId++)
                window.draw(thickLine(track.lines[lineId], lineWidth, lineColor(lineId)));

            // what the autopilot sees: rays to the lines, and the spot it aims for
            if (autopilot) {
                sf::VertexArray rays(sf::PrimitiveType::Lines);
                for (Vec2 h : seen.hits) {
                    rays.append(makeVertex(car.pos, sf::Color(80, 255, 80, 70)));
                    rays.append(makeVertex(h, sf::Color(80, 255, 80, 70)));
                }
                window.draw(rays);

                if (seen.ok) {
                    Vec2 fwdDir{ std::cos(car.theta), std::sin(car.theta) };
                    Vec2 rightDir{ -std::sin(car.theta), std::cos(car.theta) };
                    Vec2 goal = car.pos + fwdDir * seen.goalFwd + rightDir * seen.goalLat;
                    float r = std::max(1.2f, 5.f / scale);
                    sf::CircleShape dotShape(r);
                    dotShape.setOrigin({ r, r });
                    dotShape.setPosition(toSf(goal));
                    dotShape.setFillColor(sf::Color(80, 255, 80));
                    window.draw(dotShape);
                }
            }

            float k = std::max(1.f, 14.f / (scale * 4.5f));
            body.setScale({ k, k });
            body.setPosition(toSf(car.pos));
            body.setRotation(sf::radians(car.theta));
            body.setFillColor(offRoad ? sf::Color::Yellow : sf::Color::Red);
            window.draw(body);

            window.setView(window.getDefaultView());
        }

        // speed bar (green = autopilot, orange = autopilot correcting course)
        bar.setSize({ std::max(0.f, car.speed) / 45.f * 300.f, 12.f });
        bar.setFillColor(autopilot ? (seen.wrongLane ? sf::Color(255, 150, 40) : sf::Color(80, 220, 80)) : sf::Color(240, 240, 240));
        window.draw(barBack);
        window.draw(bar);

        window.display();
    }
    return 0;
}