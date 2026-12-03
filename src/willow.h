#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

enum LineId {
    LEFT_EDGE = 0,    // white
    DIVIDER_L = 1,    // double yellow, left strand
    DIVIDER_R = 2,    // double yellow, right strand
    RIGHT_EDGE = 3,   // white
    LINE_COUNT = 4
};

struct Track {
    std::vector<Vec2> center;              // middle of the road (not seen by the autopilot)
    std::vector<Vec2> lines[LINE_COUNT];
    float halfWidth = 5.f;                 // 10 m road, ~5 m lanes
    float dividerOffset = 0.3f;            // yellow strand distance from the middle
    float totalLength = 0;

    int size() const { return (int)center.size(); }

    // reads the lon/lat pairs after "coordinates"
    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f) return false;
        std::stringstream buf;
        buf << f.rdbuf();
        std::string text = buf.str();

        size_t pos = text.find("coordinates");
        if (pos == std::string::npos) return false;

        std::vector<double> nums;
        int depth = 0;
        bool started = false;
        size_t i = pos;
        while (i < text.size()) {
            char c = text[i];
            if (c == '[') {
                depth++;
                started = true;
                i++;
            } else if (c == ']') {
                depth--;
                i++;
                if (started && depth == 0) break;
            } else if (std::isdigit((unsigned char)c) ||
                       (c == '-' && i + 1 < text.size() && std::isdigit((unsigned char)text[i + 1]))) {
                char* end = nullptr;
                nums.push_back(std::strtod(text.c_str() + i, &end));
                i = (size_t)(end - text.c_str());
            } else {
                i++;
            }
        }
        if (nums.size() < 6) return false;

        // degrees to meters; first point is (0, 0), north is up
        double lon0 = nums[0], lat0 = nums[1];
        double metersPerDegLon = 111320.0 * std::cos(lat0 * 3.14159265358979 / 180.0);
        double metersPerDegLat = 110540.0;
        for (size_t k = 0; k + 1 < nums.size(); k += 2) {
            Vec2 p{(float)((nums[k] - lon0) * metersPerDegLon),
                   (float)(-(nums[k + 1] - lat0) * metersPerDegLat)};
            if (center.empty() || len(p - center.back()) > 0.5f) center.push_back(p);
        }
        // drop the duplicate closing point
        if (center.size() > 2 && len(center.back() - center.front()) < 3.f) center.pop_back();

        build();
        return size() >= 3;
    }

    float distanceFromCenter(Vec2 p) const {
        int n = size();
        float best = 1e18f;
        for (int i = 0; i < n; i++) {
            Vec2 a = center[i], e = center[(i + 1) % n] - a;
            float ee = dot(e, e);
            float t = ee > 1e-9f ? std::clamp(dot(p - a, e) / ee, 0.f, 1.f) : 0.f;
            Vec2 q = a + e * t;
            best = std::min(best, dot(p - q, p - q));
        }
        return std::sqrt(best);
    }

private:
    void build() {
        int n = size();
        totalLength = 0;
        for (int i = 0; i < n; i++) totalLength += len(center[(i + 1) % n] - center[i]);

        // offset each point sideways to make the lines
        for (int k = 0; k < LINE_COUNT; k++) lines[k].resize(n);
        for (int i = 0; i < n; i++) {
            Vec2 d = center[(i + 1) % n] - center[(i + n - 1) % n];
            float L = len(d);
            if (L < 1e-6f) L = 1.f;
            d = d * (1.f / L);
            Vec2 nl{d.y, -d.x};   // left of the driving direction
            lines[LEFT_EDGE][i] = center[i] + nl * halfWidth;
            lines[DIVIDER_L][i] = center[i] + nl * dividerOffset;
            lines[DIVIDER_R][i] = center[i] - nl * dividerOffset;
            lines[RIGHT_EDGE][i] = center[i] - nl * halfWidth;
        }
    }
};
