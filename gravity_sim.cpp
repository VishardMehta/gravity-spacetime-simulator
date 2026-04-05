/*
 * ╔═══════════════════════════════════════════════════════════════╗
 * ║      3D GRAVITY SPACETIME MESH SIMULATOR v2                  ║
 * ║   Collisions • Real Planets • Adaptive Mesh • Better UI     ║
 * ╚═══════════════════════════════════════════════════════════════╝
 *
 * Controls:
 *   LEFT DRAG       - Rotate camera
 *   MIDDLE DRAG     - Pan camera
 *   RIGHT CLICK     - Place selected celestial body
 *   SCROLL          - Zoom in/out
 *   TAB / SHIFT+TAB - Cycle through body catalog
 *   SPACE           - Pause / Resume physics
 *   F1-F4           - Preset scenarios
 *   R               - Reset all
 *   C               - Clear trails
 *   T               - Toggle trails
 *   ESC / Q         - Quit
 */

#include <SDL2/SDL.h>
#include <cmath>
#include <vector>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <string>

// ─────────────────────── Constants ───────────────────────────────
static const int WIDTH  = 1400;
static const int HEIGHT = 900;
static const double PI  = 3.14159265358979323846;

// Mesh
static const int MESH_RES     = 70;
static const double MESH_SIZE = 24.0;
static const double SOFTENING = 0.35;

// Physics
static const double G_CONST = 0.5;
static const double DT      = 0.014;
static const int MAX_TRAIL   = 500;

// ─────────────────────── 3D Math ─────────────────────────────────
struct Vec3 {
    double x, y, z;
    Vec3(double x=0,double y=0,double z=0):x(x),y(y),z(z){}
    Vec3 operator+(const Vec3&o)const{return{x+o.x,y+o.y,z+o.z};}
    Vec3 operator-(const Vec3&o)const{return{x-o.x,y-o.y,z-o.z};}
    Vec3 operator*(double s)const{return{x*s,y*s,z*s};}
    double length()const{return std::sqrt(x*x+y*y+z*z);}
    Vec3 normalized()const{double l=length();return l>0?Vec3(x/l,y/l,z/l):Vec3();}
    Vec3 cross(const Vec3&o)const{return{y*o.z-z*o.y,z*o.x-x*o.z,x*o.y-y*o.x};}
    double dot(const Vec3&o)const{return x*o.x+y*o.y+z*o.z;}
};
struct Vec2 {
    double x, y;
    Vec2(double x=0,double y=0):x(x),y(y){}
    Vec2 operator+(const Vec2&o)const{return{x+o.x,y+o.y};}
    Vec2 operator-(const Vec2&o)const{return{x-o.x,y-o.y};}
    Vec2 operator*(double s)const{return{x*s,y*s};}
    double length()const{return std::sqrt(x*x+y*y);}
    double lengthSq()const{return x*x+y*y;}
};

// ─────────────────────── Camera ──────────────────────────────────
struct Camera {
    double theta, phi, distance;
    Vec3 target;
    double fov;
    Camera():theta(0.6),phi(0.8),distance(25.0),target(0,-1.5,0),fov(55.0){}

    Vec3 getPosition()const{
        return{target.x+distance*std::cos(phi)*std::sin(theta),
               target.y+distance*std::sin(phi),
               target.z+distance*std::cos(phi)*std::cos(theta)};
    }
    bool project(const Vec3&wp,int&sx,int&sy,double&depth)const{
        Vec3 cp=getPosition();
        Vec3 fwd=(target-cp).normalized();
        Vec3 right=fwd.cross(Vec3(0,1,0)).normalized();
        Vec3 up=right.cross(fwd).normalized();
        Vec3 rel=wp-cp;
        double dz=rel.dot(fwd);
        if(dz<0.1)return false;
        double dx=rel.dot(right), dy=rel.dot(up);
        double scale=(WIDTH*0.5)/std::tan(fov*PI/360.0);
        sx=(int)(WIDTH*0.5+dx*scale/dz);
        sy=(int)(HEIGHT*0.5-dy*scale/dz);
        depth=dz;
        return true;
    }
    bool screenToWorld(int sx,int sy,double planeY,Vec3&hit)const{
        Vec3 cp=getPosition();
        Vec3 fwd=(target-cp).normalized();
        Vec3 right=fwd.cross(Vec3(0,1,0)).normalized();
        Vec3 up=right.cross(fwd).normalized();
        double scale=(WIDTH*0.5)/std::tan(fov*PI/360.0);
        double ndcX=(sx-WIDTH*0.5)/scale;
        double ndcY=-(sy-HEIGHT*0.5)/scale;
        Vec3 rd=(fwd+right*ndcX+up*ndcY).normalized();
        if(std::abs(rd.y)<1e-6)return false;
        double t=(planeY-cp.y)/rd.y;
        if(t<0)return false;
        hit=cp+rd*t;
        return true;
    }
};

// ─────────────────────── Color ───────────────────────────────────
struct Color4 { Uint8 r,g,b,a; };

// ─────────────────── Celestial Body Catalog ──────────────────────
struct CelestialDef {
    const char* name;
    double mass;      // Simulation mass
    double radius;    // Visual radius
    Color4 color;
    Color4 glowColor;
};

// Masses are scaled for visual effect, not real ratios (would be invisible)
static const CelestialDef CATALOG[] = {
    {"Sun",       12.0, 0.45, {255,200, 50,255}, {255,160, 20,255}},
    {"Mercury",    0.3, 0.06, {180,160,140,255}, {150,130,110,255}},
    {"Venus",      0.8, 0.10, {230,200,140,255}, {200,170,100,255}},
    {"Earth",      1.0, 0.11, { 70,130,230,255}, { 40,100,200,255}},
    {"Moon",       0.1, 0.04, {200,200,200,255}, {170,170,170,255}},
    {"Mars",       0.6, 0.08, {210,100, 60,255}, {180, 70, 30,255}},
    {"Jupiter",    4.0, 0.28, {220,180,130,255}, {190,150,100,255}},
    {"Saturn",     3.5, 0.24, {230,210,160,255}, {200,180,120,255}},
    {"Uranus",     2.0, 0.18, {170,220,230,255}, {130,190,210,255}},
    {"Neptune",    2.0, 0.17, { 60,100,230,255}, { 40, 70,200,255}},
    {"Black Hole",20.0, 0.15, { 15,  0, 30,255}, {100, 20,180,255}},
    {"Neutron Star",8.0,0.08, {200,220,255,255}, {150,180,255,255}},
    {"Red Dwarf",  3.0, 0.20, {255, 80, 60,255}, {200, 40, 20,255}},
    {"White Dwarf",2.5, 0.10, {240,240,255,255}, {200,200,240,255}},
    {"Asteroid",   0.15,0.03, {140,130,120,255}, {100, 90, 80,255}},
};
static const int CATALOG_SIZE = sizeof(CATALOG)/sizeof(CATALOG[0]);

// ─────────────────────── Body ────────────────────────────────────
struct Body {
    Vec2 pos, vel;
    double mass, radius;
    Color4 color, glowColor;
    std::string name;
    std::vector<Vec2> trail;
    bool alive;

    Body(Vec2 p,Vec2 v,const CelestialDef& def)
        :pos(p),vel(v),mass(def.mass),radius(def.radius),
         color(def.color),glowColor(def.glowColor),name(def.name),alive(true){}
};

// ─────────────────── Stars ───────────────────────────────────────
struct Star { int x,y; Uint8 br; double spd, ph; };
void initStars(std::vector<Star>& s,int n){
    s.resize(n);
    for(auto&st:s){
        st.x=rand()%WIDTH;st.y=rand()%HEIGHT;
        st.br=40+rand()%180;
        st.spd=0.3+(rand()%100)/50.0;
        st.ph=(rand()%1000)/1000.0*2*PI;
    }
}

// ─────────────────── Drawing ─────────────────────────────────────
void fillCircle(SDL_Renderer*r,int cx,int cy,int rad,Color4 c){
    SDL_SetRenderDrawBlendMode(r,SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
    for(int dy=-rad;dy<=rad;dy++){
        int dx=(int)std::sqrt((double)(rad*rad-dy*dy));
        SDL_RenderDrawLine(r,cx-dx,cy+dy,cx+dx,cy+dy);
    }
}

void drawGlow(SDL_Renderer*r,int cx,int cy,int rad,Color4 c,int layers){
    SDL_SetRenderDrawBlendMode(r,SDL_BLENDMODE_ADD);
    for(int i=0;i<layers;i++){
        double t=1.0-(double)i/layers;
        int cr=rad+i*2;
        Uint8 a=(Uint8)(t*t*35);
        SDL_SetRenderDrawColor(r,c.r,c.g,c.b,a);
        for(int dy=-cr;dy<=cr;dy++){
            int dx=(int)std::sqrt((double)(cr*cr-dy*dy));
            SDL_RenderDrawLine(r,cx-dx,cy+dy,cx+dx,cy+dy);
        }
    }
    SDL_SetRenderDrawBlendMode(r,SDL_BLENDMODE_BLEND);
}

// Saturn-style ring
void drawRing(SDL_Renderer*r,int cx,int cy,int innerRad,int outerRad,Color4 c,double tilt){
    SDL_SetRenderDrawBlendMode(r,SDL_BLENDMODE_BLEND);
    for(int ring=innerRad;ring<=outerRad;ring++){
        double alpha_t=1.0-(double)(ring-innerRad)/(outerRad-innerRad+1);
        Uint8 a=(Uint8)(c.a*alpha_t*0.6);
        SDL_SetRenderDrawColor(r,c.r,c.g,c.b,a);
        int segs=std::max(30,ring*3);
        for(int s=0;s<segs;s++){
            double a1=2.0*PI*s/segs;
            double a2=2.0*PI*(s+1)/segs;
            int x1=cx+(int)(ring*std::cos(a1));
            int y1=cy+(int)(ring*std::sin(a1)*tilt);
            int x2=cx+(int)(ring*std::cos(a2));
            int y2=cy+(int)(ring*std::sin(a2)*tilt);
            SDL_RenderDrawLine(r,x1,y1,x2,y2);
        }
    }
}

// Accretion disk for black holes
void drawAccretionDisk(SDL_Renderer*r,int cx,int cy,int rad,double time){
    SDL_SetRenderDrawBlendMode(r,SDL_BLENDMODE_ADD);
    for(int ring=rad+4;ring<rad+30;ring++){
        double t=1.0-(double)(ring-rad-4)/26.0;
        int segs=std::max(40,ring*3);
        for(int s=0;s<segs;s++){
            double a=2.0*PI*s/segs+time*2.0*(1.0+t);
            double a2=2.0*PI*(s+1)/segs+time*2.0*(1.0+t);
            // Only draw some segments for dotted spiral look
            if((s+(int)(time*20))%3==0) continue;
            Uint8 alpha=(Uint8)(t*t*60);
            Uint8 red=(Uint8)(180+75*t);
            Uint8 grn=(Uint8)(40+80*t);
            Uint8 blu=(Uint8)(200*t);
            SDL_SetRenderDrawColor(r,red,grn,blu,alpha);
            int x1=cx+(int)(ring*std::cos(a));
            int y1=cy+(int)(ring*std::sin(a)*0.35);
            int x2=cx+(int)(ring*std::cos(a2));
            int y2=cy+(int)(ring*std::sin(a2)*0.35);
            SDL_RenderDrawLine(r,x1,y1,x2,y2);
        }
    }
    SDL_SetRenderDrawBlendMode(r,SDL_BLENDMODE_BLEND);
}

// ─────────── Bitmap Text (no SDL_ttf needed) ─────────────────────
static const char DIGITS[10][5][4]={
    {"###","# #","# #","# #","###"},
    {" # "," # "," # "," # "," # "},
    {"###","  #","###","#  ","###"},
    {"###","  #","###","  #","###"},
    {"# #","# #","###","  #","  #"},
    {"###","#  ","###","  #","###"},
    {"###","#  ","###","# #","###"},
    {"###","  #","  #","  #","  #"},
    {"###","# #","###","# #","###"},
    {"###","# #","###","  #","###"},
};
static const char LETTERS[26][5][4]={
    {" # ","# #","###","# #","# #"},{"## ","# #","## ","# #","## "},
    {" ##","#  ","#  ","#  "," ##"},{"## ","# #","# #","# #","## "},
    {"###","#  ","## ","#  ","###"},{"###","#  ","## ","#  ","#  "},
    {" ##","#  ","# #","# #"," ##"},{"# #","# #","###","# #","# #"},
    {"###"," # "," # "," # ","###"},{"  #","  #","  #","# #"," # "},
    {"# #","# #","## ","# #","# #"},{"#  ","#  ","#  ","#  ","###"},
    {"# #","###","###","# #","# #"},{"# #","###","###","# #","# #"},
    {" # ","# #","# #","# #"," # "},{"## ","# #","## ","#  ","#  "},
    {" # ","# #","# #","## "," ##"},{"## ","# #","## ","# #","# #"},
    {" ##","#  "," # ","  #","## "},{"###"," # "," # "," # "," # "},
    {"# #","# #","# #","# #"," # "},{"# #","# #","# #"," # "," # "},
    {"# #","# #","###","###","# #"},{"# #","# #"," # ","# #","# #"},
    {"# #","# #"," # "," # "," # "},{"###","  #"," # ","#  ","###"},
};

void drawChar(SDL_Renderer*r,char ch,int ox,int oy,int s,Color4 c){
    const char(*g)[4]=nullptr;
    if(ch>='0'&&ch<='9')g=DIGITS[ch-'0'];
    else if(ch>='A'&&ch<='Z')g=LETTERS[ch-'A'];
    else if(ch>='a'&&ch<='z')g=LETTERS[ch-'a'];
    else return;
    SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
    for(int row=0;row<5;row++)
        for(int col=0;col<3;col++)
            if(g[row][col]=='#'){
                SDL_Rect rc={ox+col*s,oy+row*s,s,s};
                SDL_RenderFillRect(r,&rc);
            }
}

int drawText(SDL_Renderer*r,const char*txt,int x,int y,int s,Color4 c){
    int cx=x;
    for(int i=0;txt[i];i++){
        char ch=txt[i];
        if(ch==' '){cx+=s*2;continue;}
        if(ch==':'){
            SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
            SDL_Rect r1={cx,y+s,s,s},r2={cx,y+3*s,s,s};
            SDL_RenderFillRect(r,&r1);SDL_RenderFillRect(r,&r2);
            cx+=s*2;continue;
        }
        if(ch=='.'||ch==','){
            SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
            SDL_Rect rd={cx,y+4*s,s,s};
            SDL_RenderFillRect(r,&rd);
            cx+=s*2;continue;
        }
        if(ch=='-'||ch=='+'||ch=='='){
            SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
            SDL_Rect rd={cx,y+2*s,s*3,s};
            SDL_RenderFillRect(r,&rd);
            if(ch=='+'){SDL_Rect rv={cx+s,y+s,s,s*3};SDL_RenderFillRect(r,&rv);}
            if(ch=='='){SDL_Rect rd2={cx,y+4*s,s*3,s};SDL_RenderFillRect(r,&rd2);}
            cx+=s*4;continue;
        }
        if(ch=='>'||ch=='<'){
            SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
            if(ch=='>'){
                for(int row=0;row<5;row++){
                    int indent=row<3?row:4-row;
                    SDL_Rect rd={cx+indent*s,y+row*s,s,s};
                    SDL_RenderFillRect(r,&rd);
                }
            } else {
                for(int row=0;row<5;row++){
                    int indent=row<3?2-row:row-2;
                    SDL_Rect rd={cx+indent*s,y+row*s,s,s};
                    SDL_RenderFillRect(r,&rd);
                }
            }
            cx+=s*4;continue;
        }
        if(ch=='['||ch==']'||ch=='('||ch==')'){
            SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
            SDL_Rect rd={cx,y,s,s*5};
            SDL_RenderFillRect(r,&rd);
            if(ch=='['||ch=='('){
                SDL_Rect t={cx,y,s*2,s},b={cx,y+4*s,s*2,s};
                SDL_RenderFillRect(r,&t);SDL_RenderFillRect(r,&b);
            } else {
                SDL_Rect t={cx-s,y,s*2,s},b={cx-s,y+4*s,s*2,s};
                SDL_RenderFillRect(r,&t);SDL_RenderFillRect(r,&b);
            }
            cx+=s*3;continue;
        }
        if(ch=='/'){
            SDL_SetRenderDrawColor(r,c.r,c.g,c.b,c.a);
            for(int row=0;row<5;row++){
                SDL_Rect rd={cx+(4-row)*s/2,y+row*s,s,s};
                SDL_RenderFillRect(r,&rd);
            }
            cx+=s*4;continue;
        }
        drawChar(r,ch,cx,y,s,c);
        cx+=s*4;
    }
    return cx-x; // width
}

// Shadow text for visibility - draws black outline then colored text
void drawTextShadow(SDL_Renderer*r,const char*txt,int x,int y,int s,Color4 c){
    Color4 shadow={0,0,0,200};
    // Draw shadow offsets
    drawText(r,txt,x+1,y+1,s,shadow);
    drawText(r,txt,x-1,y-1,s,shadow);
    drawText(r,txt,x+1,y-1,s,shadow);
    drawText(r,txt,x-1,y+1,s,shadow);
    // Draw main text
    drawText(r,txt,x,y,s,c);
}

// ─────── Raw gravitational potential (no scaling) ────────────────
double computeRawPotential(double wx,double wz,const std::vector<Body>&bodies){
    double potential=0;
    for(const auto&b:bodies){
        if(!b.alive)continue;
        double dx=wx-b.pos.x, dz=wz-b.pos.y;
        double dist=std::sqrt(dx*dx+dz*dz+SOFTENING*SOFTENING);
        potential-=b.mass/dist;
    }
    return potential;
}

// ─────── Normalize mesh: always keep wells at fixed visual depth ─
// Instead of a global scale factor, we compute all raw potentials
// then normalize so the deepest point is always TARGET_DEPTH.
static const double TARGET_DEPTH = -7.0;  // How deep the deepest well looks

void computeNormalizedMesh(std::vector<Vec3>& meshV, int meshN,
    double halfMesh, double step, const std::vector<Body>& bodies)
{
    // Pass 1: compute raw potentials
    double minPot = 0, maxPot = 0;
    for(int i=0;i<meshN;i++){
        for(int j=0;j<meshN;j++){
            int idx=i*meshN+j;
            double wx=-halfMesh+j*step, wz=-halfMesh+i*step;
            double pot=computeRawPotential(wx,wz,bodies);
            meshV[idx]=Vec3(wx,pot,wz);
            if(pot<minPot) minPot=pot;
            if(pot>maxPot) maxPot=pot;
        }
    }
    // Pass 2: normalize so deepest = TARGET_DEPTH, flat = 0
    double range = maxPot - minPot;
    if(range < 0.01) range = 1.0; // avoid div by zero when no bodies
    // Subtract the "background" potential (the edge average) so the mesh
    // shows relative curvature, not absolute offset
    // Edge potential = potential at corners (far from bodies)
    double edgePot = (meshV[0].y + meshV[meshN-1].y +
                      meshV[(meshN-1)*meshN].y + meshV[(meshN-1)*meshN+meshN-1].y) / 4.0;
    for(int i=0;i<meshN;i++){
        for(int j=0;j<meshN;j++){
            int idx=i*meshN+j;
            double relPot = meshV[idx].y - edgePot; // relative to flat edges
            // Scale so the deepest relative well = TARGET_DEPTH
            double minRel = minPot - edgePot;
            double scale = (std::abs(minRel) > 0.01) ? TARGET_DEPTH / minRel : 1.0;
            scale = std::min(scale, 8.0); // cap so small masses still show
            double wy = relPot * scale;
            wy = std::max(wy, -10.0); // hard clamp
            meshV[idx].y = wy;
        }
    }
}

// Helper to get mesh Y at arbitrary point (for trails/bodies)
double getMeshYAtPoint(double wx, double wz, const std::vector<Vec3>& meshV,
    int meshN, double halfMesh, double step)
{
    // Find grid cell
    double fx = (wx + halfMesh) / step;
    double fz = (wz + halfMesh) / step;
    int ix = (int)fx, iz = (int)fz;
    if(ix<0)ix=0; if(ix>=meshN-1)ix=meshN-2;
    if(iz<0)iz=0; if(iz>=meshN-1)iz=meshN-2;
    // Bilinear interpolation
    double tx = fx - ix, tz = fz - iz;
    tx=std::max(0.0,std::min(1.0,tx));
    tz=std::max(0.0,std::min(1.0,tz));
    double y00=meshV[iz*meshN+ix].y;
    double y10=meshV[iz*meshN+ix+1].y;
    double y01=meshV[(iz+1)*meshN+ix].y;
    double y11=meshV[(iz+1)*meshN+ix+1].y;
    return y00*(1-tx)*(1-tz) + y10*tx*(1-tz) + y01*(1-tx)*tz + y11*tx*tz;
}

// ─────────────────── Collision / Merge ────────────────────────────
void processCollisions(std::vector<Body>&bodies){
    for(size_t i=0;i<bodies.size();i++){
        if(!bodies[i].alive) continue;
        for(size_t j=i+1;j<bodies.size();j++){
            if(!bodies[j].alive) continue;
            Vec2 diff=bodies[j].pos-bodies[i].pos;
            double dist=diff.length();
            double collisionDist=bodies[i].radius+bodies[j].radius;
            if(dist<collisionDist*1.5){
                // Merge: conserve momentum, add masses
                Body& bigger = bodies[i].mass >= bodies[j].mass ? bodies[i] : bodies[j];
                Body& smaller = bodies[i].mass >= bodies[j].mass ? bodies[j] : bodies[i];

                // Conservation of momentum: p = m1*v1 + m2*v2
                double totalMass = bigger.mass + smaller.mass;
                Vec2 newVel = (bigger.vel*bigger.mass + smaller.vel*smaller.mass) * (1.0/totalMass);

                bigger.vel = newVel;
                bigger.mass = totalMass;
                // Grow radius (cube root for volume conservation)
                bigger.radius = std::pow(
                    std::pow(bigger.radius,3.0) + std::pow(smaller.radius,3.0), 1.0/3.0);

                // Update name
                if(smaller.mass > bigger.mass * 0.3){
                    bigger.name = bigger.name + "+" + smaller.name;
                    // Blend colors
                    double t = smaller.mass / totalMass;
                    bigger.color.r = (Uint8)(bigger.color.r*(1-t) + smaller.color.r*t);
                    bigger.color.g = (Uint8)(bigger.color.g*(1-t) + smaller.color.g*t);
                    bigger.color.b = (Uint8)(bigger.color.b*(1-t) + smaller.color.b*t);
                    bigger.glowColor.r = (Uint8)(bigger.glowColor.r*(1-t) + smaller.glowColor.r*t);
                    bigger.glowColor.g = (Uint8)(bigger.glowColor.g*(1-t) + smaller.glowColor.g*t);
                    bigger.glowColor.b = (Uint8)(bigger.glowColor.b*(1-t) + smaller.glowColor.b*t);
                }

                smaller.alive = false;
            }
        }
    }
    // Remove dead bodies
    bodies.erase(
        std::remove_if(bodies.begin(),bodies.end(),[](const Body&b){return !b.alive;}),
        bodies.end());
}

// ─────────────── Collision flash effect ──────────────────────────
struct FlashEffect {
    Vec2 pos;
    double life;    // 0..1
    double maxLife;
    double radius;
    Color4 color;
};

// ─────────────────── Presets ─────────────────────────────────────
void presetInnerSolarSystem(std::vector<Body>&bodies){
    bodies.clear();
    bodies.push_back(Body(Vec2(0,0),Vec2(0,0),CATALOG[0])); // Sun
    // Mercury, Venus, Earth, Mars
    int planets[]={1,2,3,5};
    double orbits[]={2.0,3.2,4.5,6.0};
    for(int i=0;i<4;i++){
        double angle=(rand()%360)*PI/180.0;
        Vec2 pos(orbits[i]*std::cos(angle),orbits[i]*std::sin(angle));
        double v=std::sqrt(G_CONST*CATALOG[0].mass/orbits[i]);
        Vec2 vel(-v*std::sin(angle),v*std::cos(angle));
        bodies.push_back(Body(pos,vel,CATALOG[planets[i]]));
    }
    // Moon orbiting Earth
    Body& earth = bodies[3];
    double moonDist = 0.4;
    double moonAngle = (rand()%360)*PI/180.0;
    Vec2 moonPos = earth.pos + Vec2(moonDist*std::cos(moonAngle), moonDist*std::sin(moonAngle));
    double moonV = std::sqrt(G_CONST*CATALOG[3].mass/moonDist);
    Vec2 moonVel = earth.vel + Vec2(-moonV*std::sin(moonAngle), moonV*std::cos(moonAngle));
    bodies.push_back(Body(moonPos, moonVel, CATALOG[4])); // Moon
}

void presetFullSolarSystem(std::vector<Body>&bodies){
    bodies.clear();
    bodies.push_back(Body(Vec2(0,0),Vec2(0,0),CATALOG[0])); // Sun
    int planets[]={1,2,3,5,6,7,8,9}; // Mercury..Neptune
    double orbits[]={1.5,2.5,3.5,4.8,6.5,8.0,9.5,11.0};
    for(int i=0;i<8;i++){
        double angle=(rand()%360)*PI/180.0;
        Vec2 pos(orbits[i]*std::cos(angle),orbits[i]*std::sin(angle));
        double v=std::sqrt(G_CONST*CATALOG[0].mass/orbits[i]);
        Vec2 vel(-v*std::sin(angle),v*std::cos(angle));
        bodies.push_back(Body(pos,vel,CATALOG[planets[i]]));
    }
}

void presetBlackHoleSystem(std::vector<Body>&bodies){
    bodies.clear();
    bodies.push_back(Body(Vec2(0,0),Vec2(0,0),CATALOG[10])); // Black hole
    // Orbiting debris
    for(int i=0;i<12;i++){
        double angle=(rand()%360)*PI/180.0;
        double dist=2.0+(rand()%60)/10.0;
        Vec2 pos(dist*std::cos(angle),dist*std::sin(angle));
        double v=std::sqrt(G_CONST*CATALOG[10].mass/dist)*(0.85+(rand()%30)/100.0);
        Vec2 vel(-v*std::sin(angle),v*std::cos(angle));
        int type = (rand()%3==0) ? 14 : (rand()%2==0 ? 12 : 13); // asteroids & stars
        bodies.push_back(Body(pos,vel,CATALOG[type]));
    }
}

void presetCollisionCourse(std::vector<Body>&bodies){
    bodies.clear();
    // Two big bodies heading toward each other
    bodies.push_back(Body(Vec2(-6,0),Vec2(0.8,0.1),CATALOG[0]));   // Sun
    bodies.push_back(Body(Vec2(6,0),Vec2(-0.8,-0.1),CATALOG[12])); // Red Dwarf
    // Some planets around each
    for(int i=0;i<3;i++){
        double angle=(rand()%360)*PI/180.0;
        double dist=1.2+i*0.8;
        {
            Vec2 pos((-6)+dist*std::cos(angle),dist*std::sin(angle));
            double v=std::sqrt(G_CONST*CATALOG[0].mass/dist);
            Vec2 vel(0.8-v*std::sin(angle),0.1+v*std::cos(angle));
            bodies.push_back(Body(pos,vel,CATALOG[2+i]));
        }
        {
            Vec2 pos(6+dist*std::cos(angle),dist*std::sin(angle));
            double v=std::sqrt(G_CONST*CATALOG[12].mass/dist);
            Vec2 vel(-0.8-v*std::sin(angle),-0.1+v*std::cos(angle));
            bodies.push_back(Body(pos,vel,CATALOG[14]));
        }
    }
}

// ══════════════════════ MAIN ═════════════════════════════════════
int main(int argc,char*argv[]){
    (void)argc;(void)argv;
    srand((unsigned)time(nullptr));

    if(SDL_Init(SDL_INIT_VIDEO)!=0){SDL_Log("SDL fail: %s",SDL_GetError());return 1;}

    SDL_Window*window=SDL_CreateWindow("3D Gravity Spacetime Mesh v2",
        SDL_WINDOWPOS_CENTERED,SDL_WINDOWPOS_CENTERED,WIDTH,HEIGHT,SDL_WINDOW_SHOWN);
    SDL_Renderer*renderer=SDL_CreateRenderer(window,-1,
        SDL_RENDERER_ACCELERATED|SDL_RENDERER_PRESENTVSYNC);
    SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_BLEND);

    Camera camera;
    std::vector<Body> bodies;
    std::vector<Star> stars;
    std::vector<FlashEffect> flashes;
    initStars(stars,400);

    bool running=true, paused=false, dragging=false, panning=false;
    bool showTrails=true;
    int lastMx=0,lastMy=0;
    double simTime=0;
    int selectedCatalog=0; // Index into CATALOG

    // Mesh vertex cache
    int meshN=MESH_RES+1;
    std::vector<Vec3>   meshV(meshN*meshN);
    std::vector<int>    meshSx(meshN*meshN),meshSy(meshN*meshN);
    std::vector<double> meshD(meshN*meshN);
    std::vector<bool>   meshVis(meshN*meshN);

    presetInnerSolarSystem(bodies);

    SDL_Log("╔══════════════════════════════════════════════════╗");
    SDL_Log("║   3D Gravity Spacetime Mesh v2 - Running!       ║");
    SDL_Log("╠══════════════════════════════════════════════════╣");
    SDL_Log("║  LEFT DRAG   - Rotate    MIDDLE DRAG - Pan      ║");
    SDL_Log("║  RIGHT CLICK - Place body  SCROLL - Zoom        ║");
    SDL_Log("║  TAB / SHIFT+TAB - Cycle catalog                ║");
    SDL_Log("║  SPACE - Pause   F1-F4 - Presets   R - Reset    ║");
    SDL_Log("║  T - Trails      C - Clear trails               ║");
    SDL_Log("║  ESC / Q - Quit                                 ║");
    SDL_Log("╚══════════════════════════════════════════════════╝");

    while(running){
        SDL_Event ev;
        while(SDL_PollEvent(&ev)){
            switch(ev.type){
            case SDL_QUIT: running=false; break;
            case SDL_KEYDOWN:
                switch(ev.key.keysym.sym){
                case SDLK_ESCAPE:case SDLK_q:running=false;break;
                case SDLK_SPACE:paused=!paused;break;
                case SDLK_r:bodies.clear();flashes.clear();simTime=0;break;
                case SDLK_t:showTrails=!showTrails;break;
                case SDLK_c:for(auto&b:bodies)b.trail.clear();break;
                case SDLK_TAB:
                    if(ev.key.keysym.mod&KMOD_SHIFT)
                        selectedCatalog=(selectedCatalog-1+CATALOG_SIZE)%CATALOG_SIZE;
                    else
                        selectedCatalog=(selectedCatalog+1)%CATALOG_SIZE;
                    break;
                case SDLK_F1:presetInnerSolarSystem(bodies);simTime=0;break;
                case SDLK_F2:presetFullSolarSystem(bodies);simTime=0;break;
                case SDLK_F3:presetBlackHoleSystem(bodies);simTime=0;break;
                case SDLK_F4:presetCollisionCourse(bodies);simTime=0;break;
                // Arrow keys: camera orbit
                case SDLK_LEFT:  camera.theta+=0.08; break;
                case SDLK_RIGHT: camera.theta-=0.08; break;
                case SDLK_UP:    camera.phi=std::min(camera.phi+0.05,1.45); break;
                case SDLK_DOWN:  camera.phi=std::max(camera.phi-0.05,0.1); break;
                // WASD: pan camera
                case SDLK_w:camera.target.z-=0.5;break;
                case SDLK_s:camera.target.z+=0.5;break;
                case SDLK_a:camera.target.x-=0.5;break;
                case SDLK_d:camera.target.x+=0.5;break;
                // Zoom with +/-
                case SDLK_EQUALS:case SDLK_PLUS:
                    camera.distance=std::max(6.0,camera.distance-2.0);break;
                case SDLK_MINUS:
                    camera.distance=std::min(60.0,camera.distance+2.0);break;
                default:break;
                }
                break;
            case SDL_MOUSEBUTTONDOWN:
                if(ev.button.button==SDL_BUTTON_LEFT){dragging=true;lastMx=ev.button.x;lastMy=ev.button.y;}
                else if(ev.button.button==SDL_BUTTON_MIDDLE){panning=true;lastMx=ev.button.x;lastMy=ev.button.y;}
                else if(ev.button.button==SDL_BUTTON_RIGHT){
                    Vec3 hit;
                    if(camera.screenToWorld(ev.button.x,ev.button.y,0,hit)){
                        double hm=MESH_SIZE*0.5;
                        if(hit.x>-hm&&hit.x<hm&&hit.z>-hm&&hit.z<hm){
                            bodies.push_back(Body(Vec2(hit.x,hit.z),Vec2(0,0),CATALOG[selectedCatalog]));
                        }
                    }
                }
                break;
            case SDL_MOUSEBUTTONUP:
                if(ev.button.button==SDL_BUTTON_LEFT)dragging=false;
                if(ev.button.button==SDL_BUTTON_MIDDLE)panning=false;
                break;
            case SDL_MOUSEMOTION:
                if(dragging){
                    camera.theta-=(ev.motion.x-lastMx)*0.005;
                    camera.phi+=(ev.motion.y-lastMy)*0.005;
                    camera.phi=std::max(0.1,std::min(1.45,camera.phi));
                    lastMx=ev.motion.x;lastMy=ev.motion.y;
                }
                if(panning){
                    Vec3 cp=camera.getPosition();
                    Vec3 fwd=(camera.target-cp).normalized();
                    Vec3 right=fwd.cross(Vec3(0,1,0)).normalized();
                    Vec3 up(0,1,0);
                    double panScale=camera.distance*0.003;
                    camera.target=camera.target-right*(ev.motion.x-lastMx)*panScale+up*(ev.motion.y-lastMy)*panScale;
                    lastMx=ev.motion.x;lastMy=ev.motion.y;
                }
                break;
            case SDL_MOUSEWHEEL:
                camera.distance-=ev.wheel.y*1.5;
                camera.distance=std::max(6.0,std::min(60.0,camera.distance));
                break;
            default:break;
            }
        }

        // ──── Physics ────
        if(!paused){
            // Gravity
            std::vector<Vec2> forces(bodies.size(),Vec2(0,0));
            for(size_t i=0;i<bodies.size();i++){
                for(size_t j=i+1;j<bodies.size();j++){
                    Vec2 diff=bodies[j].pos-bodies[i].pos;
                    double distSq=diff.lengthSq()+SOFTENING*SOFTENING;
                    double dist=std::sqrt(distSq);
                    double F=G_CONST*bodies[i].mass*bodies[j].mass/distSq;
                    Vec2 dir=diff*(1.0/dist);
                    forces[i]=forces[i]+dir*F;
                    forces[j]=forces[j]-dir*F;
                }
            }
            for(size_t i=0;i<bodies.size();i++){
                Vec2 acc=forces[i]*(1.0/std::max(bodies[i].mass,0.001));
                bodies[i].vel=bodies[i].vel+acc*DT;
                bodies[i].pos=bodies[i].pos+bodies[i].vel*DT;
                bodies[i].trail.push_back(bodies[i].pos);
                if((int)bodies[i].trail.size()>MAX_TRAIL)
                    bodies[i].trail.erase(bodies[i].trail.begin());
            }

            // Collisions - check for merges
            size_t prevCount=bodies.size();
            processCollisions(bodies);
            // Create flash effects for collisions
            if(bodies.size()<prevCount){
                // Find approximate collision locations from remaining bodies
                for(auto&b:bodies){
                    // Flash at merged body position
                    FlashEffect f;
                    f.pos=b.pos;f.life=1.0;f.maxLife=1.0;
                    f.radius=b.radius*8;
                    f.color={255,255,200,255};
                    flashes.push_back(f);
                }
            }

            // Remove far bodies
            double hm=MESH_SIZE*0.5+5;
            bodies.erase(std::remove_if(bodies.begin(),bodies.end(),[hm](const Body&b){
                return std::abs(b.pos.x)>hm||std::abs(b.pos.y)>hm;
            }),bodies.end());

            // Update flashes
            for(auto&f:flashes) f.life-=DT*1.5;
            flashes.erase(std::remove_if(flashes.begin(),flashes.end(),
                [](const FlashEffect&f){return f.life<=0;}),flashes.end());

            simTime+=DT;
        }

        // ──── Compute normalized mesh (always shows wells) ────
        double halfM=MESH_SIZE*0.5;
        double step=MESH_SIZE/MESH_RES;
        computeNormalizedMesh(meshV, meshN, halfM, step, bodies);
        for(int i=0;i<meshN;i++)
            for(int j=0;j<meshN;j++){
                int idx=i*meshN+j;
                meshVis[idx]=camera.project(meshV[idx],meshSx[idx],meshSy[idx],meshD[idx]);
            }

        // ──── Rendering ────
        // Background gradient
        for(int y=0;y<HEIGHT;y++){
            double t=(double)y/HEIGHT;
            SDL_SetRenderDrawColor(renderer,(Uint8)(3+6*t),(Uint8)(2+4*t),(Uint8)(15+10*(1-t)),255);
            SDL_RenderDrawLine(renderer,0,y,WIDTH,y);
        }

        // Stars
        SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_BLEND);
        for(auto&s:stars){
            double tw=0.5+0.5*std::sin(simTime*s.spd+s.ph);
            Uint8 a=(Uint8)(s.br*tw);
            SDL_SetRenderDrawColor(renderer,200,210,255,a);
            SDL_RenderDrawPoint(renderer,s.x,s.y);
            if(s.br>160){
                SDL_SetRenderDrawColor(renderer,200,210,255,(Uint8)(a*0.3));
                SDL_RenderDrawPoint(renderer,s.x+1,s.y);
                SDL_RenderDrawPoint(renderer,s.x-1,s.y);
            }
        }

        // ──── Mesh wireframe ────
        SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_BLEND);
        auto meshColor=[&](int idx1,int idx2)->void{
            double avgY=(meshV[idx1].y+meshV[idx2].y)*0.5;
            double curve=std::min(1.0,std::abs(avgY)/6.0);
            Uint8 r,g,b;
            if(curve<0.2){double t=curve/0.2;r=(Uint8)(15+25*t);g=(Uint8)(60+60*t);b=(Uint8)(160+50*t);}
            else if(curve<0.5){double t=(curve-0.2)/0.3;r=(Uint8)(40+160*t);g=(Uint8)(120+50*t);b=(Uint8)(210-80*t);}
            else{double t=(curve-0.5)/0.5;r=(Uint8)(200+55*t);g=(Uint8)(170+80*t);b=(Uint8)(130+125*t);}
            double ex=std::max(std::abs(meshV[idx1].x),std::abs(meshV[idx1].z))/halfM;
            double fade=std::max(0.0,std::min(1.0,(1.0-ex)*3.0));
            Uint8 alpha=(Uint8)((40+180*curve)*fade);
            SDL_SetRenderDrawColor(renderer,r,g,b,alpha);
        };

        // Horizontal lines
        for(int i=0;i<meshN;i++)
            for(int j=0;j<MESH_RES;j++){
                int i1=i*meshN+j, i2=i*meshN+j+1;
                if(!meshVis[i1]||!meshVis[i2])continue;
                meshColor(i1,i2);
                SDL_RenderDrawLine(renderer,meshSx[i1],meshSy[i1],meshSx[i2],meshSy[i2]);
            }
        // Vertical lines
        for(int i=0;i<MESH_RES;i++)
            for(int j=0;j<meshN;j++){
                int i1=i*meshN+j, i2=(i+1)*meshN+j;
                if(!meshVis[i1]||!meshVis[i2])continue;
                meshColor(i1,i2);
                SDL_RenderDrawLine(renderer,meshSx[i1],meshSy[i1],meshSx[i2],meshSy[i2]);
            }

        // ──── Trails ────
        if(showTrails){
            SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_BLEND);
            for(const auto&b:bodies){
                if(b.trail.size()<2)continue;
                for(size_t i=1;i<b.trail.size();i++){
                    double t=(double)i/b.trail.size();
                    double wy1=getMeshYAtPoint(b.trail[i-1].x,b.trail[i-1].y,meshV,meshN,halfM,step)+0.15;
                    double wy2=getMeshYAtPoint(b.trail[i].x,b.trail[i].y,meshV,meshN,halfM,step)+0.15;
                    Vec3 p1(b.trail[i-1].x,wy1,b.trail[i-1].y);
                    Vec3 p2(b.trail[i].x,wy2,b.trail[i].y);
                    int sx1,sy1,sx2,sy2;double d1,d2;
                    if(camera.project(p1,sx1,sy1,d1)&&camera.project(p2,sx2,sy2,d2)){
                        Uint8 alpha=(Uint8)(t*t*140);
                        SDL_SetRenderDrawColor(renderer,b.color.r,b.color.g,b.color.b,alpha);
                        SDL_RenderDrawLine(renderer,sx1,sy1,sx2,sy2);
                    }
                }
            }
        }

        // ──── Flash effects ────
        for(auto&f:flashes){
            double wy=getMeshYAtPoint(f.pos.x,f.pos.y,meshV,meshN,halfM,step)+0.2;
            Vec3 wp(f.pos.x,wy,f.pos.y);
            int sx,sy;double depth;
            if(camera.project(wp,sx,sy,depth)){
                double screenRad=f.radius*f.life*(WIDTH*0.5)/(depth*std::tan(camera.fov*PI/360.0));
                int rad=std::max(2,(int)screenRad);
                Color4 fc={(Uint8)(255*f.life),(Uint8)(255*f.life),(Uint8)(200*f.life),(Uint8)(200*f.life)};
                drawGlow(renderer,sx,sy,rad,fc,rad);
            }
        }

        // ──── Bodies ────
        struct BD{int sx,sy;double depth,radius;Color4 color,glow;std::string name;bool valid;bool isBH;bool isSaturn;};
        std::vector<BD> draws(bodies.size());
        for(size_t i=0;i<bodies.size();i++){
            double wy=getMeshYAtPoint(bodies[i].pos.x,bodies[i].pos.y,meshV,meshN,halfM,step);
            Vec3 wp(bodies[i].pos.x,wy+bodies[i].radius*0.5+0.12,bodies[i].pos.y);
            int sx,sy;double depth;
            draws[i].valid=camera.project(wp,sx,sy,depth);
            draws[i].sx=sx;draws[i].sy=sy;draws[i].depth=depth;
            draws[i].radius=bodies[i].radius;
            draws[i].color=bodies[i].color;draws[i].glow=bodies[i].glowColor;
            draws[i].name=bodies[i].name;
            draws[i].isBH=(bodies[i].name.find("Black")!=std::string::npos);
            draws[i].isSaturn=(bodies[i].name.find("Saturn")!=std::string::npos);
        }
        std::sort(draws.begin(),draws.end(),[](const BD&a,const BD&b){return a.depth>b.depth;});

        for(const auto&d:draws){
            if(!d.valid)continue;
            double screenRad=d.radius*(WIDTH*0.5)/(d.depth*std::tan(camera.fov*PI/360.0));
            int rad=std::max(3,(int)screenRad);

            if(d.isBH){
                // Black hole: dark core + accretion disk + event horizon glow
                drawAccretionDisk(renderer,d.sx,d.sy,rad,simTime);
                Color4 ehGlow={100,20,180,255};
                drawGlow(renderer,d.sx,d.sy,rad+2,ehGlow,rad*3);
                fillCircle(renderer,d.sx,d.sy,rad,{5,0,10,255});
                // Event horizon ring
                SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_ADD);
                SDL_SetRenderDrawColor(renderer,120,40,200,180);
                int segs=std::max(30,rad*4);
                for(int s=0;s<segs;s++){
                    double a1=2.0*PI*s/segs,a2=2.0*PI*(s+1)/segs;
                    SDL_RenderDrawLine(renderer,d.sx+(int)((rad+1)*cos(a1)),d.sy+(int)((rad+1)*sin(a1)),
                                                d.sx+(int)((rad+1)*cos(a2)),d.sy+(int)((rad+1)*sin(a2)));
                }
                SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_BLEND);
            } else {
                // Glow
                drawGlow(renderer,d.sx,d.sy,rad,d.glow,std::max(6,rad*2));
                // Body
                fillCircle(renderer,d.sx,d.sy,rad,d.color);
                // Bright core for stars/sun
                if(rad>5){
                    Color4 core={255,255,255,180};
                    fillCircle(renderer,d.sx,d.sy,std::max(1,rad/3),core);
                }
                // Saturn ring
                if(d.isSaturn && rad>4){
                    Color4 ringCol={210,190,140,160};
                    drawRing(renderer,d.sx,d.sy,rad+3,rad+8,ringCol,0.35);
                }
            }

            // Name label
            if(rad>4 && !d.name.empty()){
                Color4 labelCol={200,210,230,160};
                drawText(renderer,d.name.c_str(),d.sx-rad,d.sy-rad-12,1,labelCol);
            }
        }

        // ──── Gravity field rings on mesh ────
        SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_BLEND);
        for(const auto&b:bodies){
            for(int ring=1;ring<=3;ring++){
                double r=b.radius*3+ring*1.2;
                int segs=40;
                double offset=simTime*0.8*(ring%2==0?1:-1);
                for(int s=0;s<segs;s++){
                    if(s%3==0)continue;
                    double a1=2.0*PI*s/segs+offset;
                    double a2=2.0*PI*(s+1)/segs+offset;
                    double wx1=b.pos.x+r*std::cos(a1),wz1=b.pos.y+r*std::sin(a1);
                    double wx2=b.pos.x+r*std::cos(a2),wz2=b.pos.y+r*std::sin(a2);
                    double wy1=getMeshYAtPoint(wx1,wz1,meshV,meshN,halfM,step)+0.05;
                    double wy2=getMeshYAtPoint(wx2,wz2,meshV,meshN,halfM,step)+0.05;
                    Vec3 p1(wx1,wy1,wz1),p2(wx2,wy2,wz2);
                    int sx1,sy1,sx2,sy2;double d1,d2;
                    if(camera.project(p1,sx1,sy1,d1)&&camera.project(p2,sx2,sy2,d2)){
                        Uint8 alpha=(Uint8)(50.0/ring);
                        SDL_SetRenderDrawColor(renderer,b.color.r,b.color.g,b.color.b,alpha);
                        SDL_RenderDrawLine(renderer,sx1,sy1,sx2,sy2);
                    }
                }
            }
        }

        // ──── HUD (all with shadow for visibility) ────
        // Title
        Color4 titleC={100,210,255,255};
        drawTextShadow(renderer,"SPACETIME 3D",15,12,4,titleC);

        // Stats
        Color4 hudC={200,220,255,255};
        char buf[128];
        snprintf(buf,128,"BODIES: %d",(int)bodies.size());
        drawTextShadow(renderer,buf,15,42,3,hudC);
        snprintf(buf,128,"TIME: %d",(int)(simTime*10));
        drawTextShadow(renderer,buf,15,62,3,hudC);

        // Pause indicator
        if(paused){
            Color4 pC={255,80,80,255};
            drawTextShadow(renderer,"PAUSED",WIDTH/2-70,15,4,pC);
        }

        // ──── Body selector panel (right side) ────
        int panelX=WIDTH-260, panelY=10;
        // Panel background
        SDL_SetRenderDrawBlendMode(renderer,SDL_BLENDMODE_BLEND);
        SDL_SetRenderDrawColor(renderer,5,10,25,210);
        SDL_Rect panelBg={panelX-12,panelY-5,265,CATALOG_SIZE*22+55};
        SDL_RenderFillRect(renderer,&panelBg);
        // Panel border glow
        SDL_SetRenderDrawColor(renderer,60,120,200,150);
        SDL_RenderDrawRect(renderer,&panelBg);
        SDL_Rect panelBg2={panelX-11,panelY-4,263,CATALOG_SIZE*22+53};
        SDL_SetRenderDrawColor(renderer,40,80,160,80);
        SDL_RenderDrawRect(renderer,&panelBg2);

        Color4 panelTitle={120,200,255,255};
        drawTextShadow(renderer,"SELECT BODY",panelX+5,panelY+3,3,panelTitle);
        Color4 panelHint={100,150,200,200};
        drawTextShadow(renderer,"TAB TO CYCLE",panelX+5,panelY+22,2,panelHint);

        for(int i=0;i<CATALOG_SIZE;i++){
            int yy=panelY+40+i*22;
            bool selected=(i==selectedCatalog);

            if(selected){
                // Highlight background with glow
                SDL_SetRenderDrawColor(renderer,30,60,140,200);
                SDL_Rect sel={panelX-7,yy-3,255,20};
                SDL_RenderFillRect(renderer,&sel);
                // Glow border
                SDL_SetRenderDrawColor(renderer,80,150,255,120);
                SDL_RenderDrawRect(renderer,&sel);
            }

            // Color swatch (bigger)
            Color4 cc=CATALOG[i].color;
            fillCircle(renderer,panelX+8,yy+7,5,cc);

            // Name (bigger text)
            Color4 nameC=selected?Color4{255,255,255,255}:Color4{160,175,200,200};
            drawTextShadow(renderer,CATALOG[i].name,panelX+22,yy+1,2,nameC);

            // Arrow indicator for selected
            if(selected){
                Color4 arrow={100,220,255,255};
                drawTextShadow(renderer,">",panelX-4,yy+1,2,arrow);
            }
        }

        // ──── Controls hints (bigger, with shadow) ────
        Color4 hintC={160,180,220,220};
        drawTextShadow(renderer,"ARROWS:ORBIT  WASD:PAN  SCROLL:ZOOM",15,HEIGHT-50,2,hintC);
        drawTextShadow(renderer,"RCLICK:PLACE  TAB:SELECT  SPACE:PAUSE",15,HEIGHT-32,2,hintC);
        Color4 presetC={120,150,200,200};
        drawTextShadow(renderer,"F1:INNER  F2:FULL  F3:BLACKHOLE  F4:CRASH",15,HEIGHT-14,2,presetC);

        SDL_RenderPresent(renderer);
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
