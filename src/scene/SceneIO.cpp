#include "scene/SceneIO.h"

#include <cstdio>
#include <cstring>

namespace sceneio {

using coord::EMWave;

// ─── Scene Save / Load ───────────────────────────────────────────────────────────
void saveScene(const char* path, const coord::EMSimulation& sim,
               const std::vector<EMWave>& waves)
{
    FILE* f = std::fopen(path, "w");
    if (!f) return;
    std::fprintf(f, "# Coordinate EM Simulator Scene v1\nVERSION 1\n");
    for (const coord::SimObject& o : sim.getObjects()) {
        std::fprintf(f, "OBJECT\n");
        std::fprintf(f, "type %d\n",    static_cast<int>(o.type));
        std::fprintf(f, "name %s\n",    o.name.c_str());
        std::fprintf(f, "visible %d\n", static_cast<int>(o.visible));
        std::fprintf(f, "pos %.10e %.10e %.10e\n",
            o.position.x,  o.position.y,  o.position.z);
        std::fprintf(f, "vel %.10e %.10e %.10e\n",
            o.velocity.x,  o.velocity.y,  o.velocity.z);
        std::fprintf(f, "dir %.10e %.10e %.10e\n",
            o.direction.x, o.direction.y, o.direction.z);
        std::fprintf(f, "nrm %.10e %.10e %.10e\n",
            o.normal.x,    o.normal.y,    o.normal.z);
        std::fprintf(f, "mdir %.10e %.10e %.10e\n",
            o.momentDir.x, o.momentDir.y, o.momentDir.z);
        std::fprintf(f, "charge %.10e\n",  o.charge);
        std::fprintf(f, "lambda %.10e\n",  o.linearChargeDensity);
        std::fprintf(f, "sigma %.10e\n",   o.surfaceChargeDensity);
        std::fprintf(f, "radius %.10e\n",  o.radius);
        std::fprintf(f, "length %.10e\n",  o.length);
        std::fprintf(f, "sep %.10e\n",     o.separation);
        std::fprintf(f, "mstr %.10e\n",    o.momentStrength);
        std::fprintf(f, "current %.10e\n", o.current);
        std::fprintf(f, "turns %d\n",      o.turns);
        std::fprintf(f, "mass %.10e\n",    o.mass);
        std::fprintf(f, "END\n");
    }
    for (const EMWave& w : waves) {
        std::fprintf(f, "WAVE\n");
        std::fprintf(f, "wname %s\n", w.name);
        std::fprintf(f, "wvis %d\n",  static_cast<int>(w.visible));
        std::fprintf(f, "worig %.6f %.6f %.6f\n",
            (float)w.origin.x, (float)w.origin.y, (float)w.origin.z);
        std::fprintf(f, "wdir %.6f %.6f %.6f\n",
            (float)w.direction.x, (float)w.direction.y, (float)w.direction.z);
        std::fprintf(f, "wpol %.6f %.6f %.6f\n",
            (float)w.ePol.x, (float)w.ePol.y, (float)w.ePol.z);
        std::fprintf(f, "wfreq %.6f\n",   w.frequency);
        std::fprintf(f, "wlen %.6f\n",    w.wavelength);
        std::fprintf(f, "wamp %.6f\n",    w.amplitude);
        std::fprintf(f, "wdisplen %.6f\n",w.displayLen);
        std::fprintf(f, "END\n");
    }
    std::fclose(f);
}

void loadScene(const char* path, coord::EMSimulation& sim,
               std::vector<EMWave>& waves)
{
    FILE* f = std::fopen(path, "r");
    if (!f) return;
    sim.clearAll(); waves.clear();

    char line[256];
    coord::SimObject curObj{};
    EMWave           curWave{};
    bool inObj = false, inWave = false;

    while (std::fgets(line, sizeof(line), f)) {
        char* nl = std::strchr(line, '\n'); if (nl) *nl = '\0';
        if (std::strncmp(line, "OBJECT", 6) == 0)
           { curObj = {}; inObj = true;  inWave = false; }
        else if (std::strncmp(line, "WAVE", 4) == 0)
           { curWave = {}; inWave = true; inObj = false; }
        else if (std::strncmp(line, "END", 3) == 0) {
            if (inObj)  { sim.addObject(curObj); inObj  = false; }
            if (inWave) { waves.push_back(curWave); inWave = false; }
        } else if (inObj) {
            double d1, d2, d3; int iv;
            if      (std::sscanf(line, "type %d",    &iv) == 1)
                curObj.type = static_cast<coord::ObjectType>(iv);
            else if (std::sscanf(line, "visible %d", &iv) == 1) curObj.visible = iv;
            else if (std::sscanf(line, "turns %d",   &iv) == 1) curObj.turns   = iv;
            else if (std::sscanf(line, "pos %lf %lf %lf",  &curObj.position.x,  &curObj.position.y,  &curObj.position.z)  == 3) {}
            else if (std::sscanf(line, "vel %lf %lf %lf",  &curObj.velocity.x,  &curObj.velocity.y,  &curObj.velocity.z)  == 3) {}
            else if (std::sscanf(line, "dir %lf %lf %lf",  &curObj.direction.x, &curObj.direction.y, &curObj.direction.z) == 3) {}
            else if (std::sscanf(line, "nrm %lf %lf %lf",  &curObj.normal.x,    &curObj.normal.y,    &curObj.normal.z)    == 3) {}
            else if (std::sscanf(line, "mdir %lf %lf %lf", &curObj.momentDir.x, &curObj.momentDir.y, &curObj.momentDir.z) == 3) {}
            else if (std::sscanf(line, "charge %lf",  &curObj.charge)               == 1) {}
            else if (std::sscanf(line, "lambda %lf",  &curObj.linearChargeDensity)  == 1) {}
            else if (std::sscanf(line, "sigma %lf",   &curObj.surfaceChargeDensity) == 1) {}
            else if (std::sscanf(line, "radius %lf",  &curObj.radius)               == 1) {}
            else if (std::sscanf(line, "length %lf",  &curObj.length)               == 1) {}
            else if (std::sscanf(line, "sep %lf",     &curObj.separation)           == 1) {}
            else if (std::sscanf(line, "mstr %lf",    &curObj.momentStrength)       == 1) {}
            else if (std::sscanf(line, "current %lf", &curObj.current)              == 1) {}
            else if (std::sscanf(line, "mass %lf",    &curObj.mass)                 == 1) {}
            else if (std::strncmp(line, "name ", 5) == 0) curObj.name = line + 5;
        } else if (inWave) {
            float fa, fb, fc; int iv;
            if      (std::sscanf(line, "wvis %d",    &iv) == 1) curWave.visible = iv;
            else if (std::sscanf(line, "worig %f %f %f", &fa,&fb,&fc)==3) curWave.origin    ={fa,fb,fc};
            else if (std::sscanf(line, "wdir %f %f %f",  &fa,&fb,&fc)==3) curWave.direction ={fa,fb,fc};
            else if (std::sscanf(line, "wpol %f %f %f",  &fa,&fb,&fc)==3) curWave.ePol      ={fa,fb,fc};
            else if (std::sscanf(line, "wfreq %f",  &fa)==1) curWave.frequency  = fa;
            else if (std::sscanf(line, "wlen %f",   &fa)==1) curWave.wavelength = fa;
            else if (std::sscanf(line, "wamp %f",   &fa)==1) curWave.amplitude  = fa;
            else if (std::sscanf(line, "wdisplen %f",&fa)==1) curWave.displayLen = fa;
            else if (std::strncmp(line, "wname ", 6) == 0)
                std::strncpy(curWave.name, line+6, 31);
        }
    }
    std::fclose(f);
}

} // namespace sceneio
