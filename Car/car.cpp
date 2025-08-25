// ===== THƯ VIỆN =====
#include <freeglut.h>
#define _USE_MATH_DEFINES
#include <cmath>
#include <vector>
#include <algorithm>
#include <iostream>
#include <time.h> // Thêm thư viện để dùng hàm random

// === TÍCH HỢP THƯ VIỆN STB_IMAGE ===
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

// =================================================================
// HÀM TẢI TEXTURE PHIÊN BẢN MỚI DÙNG STB_IMAGE
// =================================================================
GLuint loadTexture(const char* filename) {
    GLuint textureId;
    int width, height, nrChannels;
    unsigned char* data = stbi_load(filename, &width, &height, &nrChannels, 0);
    if (data) {
        GLenum format = GL_RGB;
        if (nrChannels == 4) format = GL_RGBA;
        glGenTextures(1, &textureId);
        glBindTexture(GL_TEXTURE_2D, textureId);
        glTexImage2D(GL_TEXTURE_2D, 0, format, width, height, 0, format, GL_UNSIGNED_BYTE, data);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        std::cout << "Tai texture thanh cong: " << filename << std::endl;
    }
    else {
        std::cerr << "LOI: Tai texture that bai: " << filename << std::endl;
        textureId = 0;
    }
    stbi_image_free(data);
    return textureId;
}

// ===== CÁC CLASS (Vec3, TrafficLight, Car) =====
struct Vec3 {
    float x, y, z;
    Vec3(float x = 0, float y = 0, float z = 0) : x(x), y(y), z(z) {}
    Vec3 operator+(const Vec3& other) const { return { x + other.x, y + other.y, z + other.z }; }
    Vec3 operator-(const Vec3& other) const { return { x - other.x, y - other.y, z - other.z }; }
    Vec3 operator*(float s) const { return { x * s, y * s, z * s }; }
    float length() const { return std::sqrt(x * x + y * y + z * z); }
    Vec3 normalize() const {
        float L = length();
        return (L > 1e-6f) ? Vec3(x / L, y / L, z / L) : Vec3(0, 0, 0);
    }
};

class Car {
public:
    Vec3 pos; Vec3 dir; float speed; int targetIdx;
private:
    float wheelSpin; float yawDeg; const std::vector<Vec3>& path;
public:
    Car(const std::vector<Vec3>& _path) : path(_path) { reset(); }
    void reset() { if (path.size() < 2) return; pos = path[0]; targetIdx = 1; dir = (path[1] - pos).normalize(); speed = 15.0f; wheelSpin = 0.f; yawDeg = 0.f; }
    void update(float dt) {
        if (path.size() < 2) return;
        Vec3 target = path[targetIdx];
        Vec3 toT = target - pos;
        float dist = toT.length();
        if (dist < 1.0f) { // Nếu tới cuối đường thì quay lại
            pos = path[0];
            targetIdx = 1;
            toT = path[targetIdx] - pos;
        }
        dir = toT.normalize();
        pos = pos + dir * speed * dt;
        float targetYaw = std::atan2(dir.x, dir.z) * 180.f / M_PI;
        yawDeg = targetYaw;
        float wheelCirc = 2.f * M_PI * 0.45f;
        wheelSpin = std::fmod(wheelSpin + (speed * dt / wheelCirc) * 360.f, 360.f);
    }
    float getYaw() const { return yawDeg; }
    void draw() const {
        glPushMatrix();
        glTranslatef(pos.x, 0.8f, pos.z); glRotatef(yawDeg, 0.f, 1.f, 0.f);
        glColor3f(0.95f, 0.2f, 0.2f);
        drawBox(2.2f, 0.8f, 4.0f);
        glPushMatrix(); glTranslatef(0.f, 0.7f, -0.2f); glColor3f(0.9f, 0.3f, 0.3f); drawBox(2.0f, 0.8f, 2.6f); glPopMatrix();
        glColor3f(0.1f, 0.1f, 0.1f); float r = 0.45f, ax = 1.2f, az = 1.6f;
        auto drawSingleWheel = [&](float sx, float sz) {
            glPushMatrix();
            glTranslatef(sx, -0.2f, sz); glRotatef(wheelSpin, 1.f, 0.f, 0.f); glRotatef(90.f, 0.f, 1.f, 0.f);
            glutSolidTorus(r * 0.25f, r, 16, 24);
            glPopMatrix();
            };
        drawSingleWheel(ax, az); drawSingleWheel(-ax, az); drawSingleWheel(ax, -az); drawSingleWheel(-ax, -az);
        glPopMatrix();
    }
private:
    void drawBox(float sx, float sy, float sz) const { glPushMatrix(); glScalef(sx, sy, sz); glutSolidCube(1.0); glPopMatrix(); }
};

struct Building {
    Vec3 pos;
    float width, height, depth;
    GLuint textureId;
};

// =================================================================
// BIẾN TOÀN CỤC VÀ CÁC HÀM QUẢN LÝ CHÍNH
// =================================================================
std::vector<Vec3> path = {
    { 0.f, 0.f, -150.f },
    { 0.f, 0.f,  150.f }
};
Car car(path);
GLuint grassTex, roadTex, treeTex;
GLuint buildingTex[2];
std::vector<Vec3> treePositions;
std::vector<Building> buildings;
bool pausedSim = false;
CamMode camMode = CamMode::Follow;
float camYawDeg = 0.f;
int prevMs = 0;

void initTreesAndBuildings() {
    srand(time(0));
    float treeSpacing = 15.f, treeOffset = 7.f, buildingOffset = 20.f;
    for (size_t i = 0; i < path.size() - 1; ++i) {
        Vec3 p1 = path[i], p2 = path[i + 1];
        Vec3 dir = (p2 - p1).normalize();
        Vec3 perp = { -dir.z, 0, dir.x };
        float segmentLength = (p2 - p1).length();
        for (float d = 0; d < segmentLength; d += treeSpacing) {
            Vec3 currentPos = p1 + dir * d;
            Vec3 jitter = { (rand() % 200 - 100) / 100.f, 0, (rand() % 200 - 100) / 100.f };
            treePositions.push_back(currentPos - perp * treeOffset + jitter);
            treePositions.push_back(currentPos + perp * treeOffset + jitter);
            if (rand() % 2 == 0) {
                Building b;
                b.height = 20 + (rand() % 30);
                b.width = 10 + (rand() % 10);
                b.depth = 10 + (rand() % 10);
                b.textureId = buildingTex[rand() % 2];
                Vec3 buildingPos = currentPos + perp * ((rand() % 2 == 0 ? 1 : -1) * (buildingOffset + b.depth / 2));
                b.pos = buildingPos + jitter * 3.f;
                buildings.push_back(b);
            }
        }
    }
}
void drawTree(const Vec3& pos) { /* ... giữ nguyên hàm drawTree ... */ }
void drawBuilding(const Building& b) {
    glPushMatrix();
    glTranslatef(b.pos.x, b.height / 2, b.pos.z);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, b.textureId);
    glDisable(GL_LIGHTING);
    glColor3f(0.9f, 0.9f, 0.9f);
    glScalef(b.width, b.height, b.depth);
    glutSolidCube(1.0);
    glEnable(GL_LIGHTING);
    glDisable(GL_TEXTURE_2D);
    glPopMatrix();
}
void drawGround() { /* ... giữ nguyên hàm drawGround ... */ }
void drawRoad() { /* ... giữ nguyên hàm drawRoad ... */ }

void updateSim(float dt) {
    if (pausedSim) return;
    car.update(dt);
    float deltaCam = car.getYaw() - camYawDeg;
    while (deltaCam > 180.f) deltaCam -= 360.f; while (deltaCam < -180.f) deltaCam += 360.f;
    float camTurnSpeed = 100.f;
    camYawDeg += std::max(-turnSpeed * dt, std::min(turnSpeed * dt, deltaCam));
}
void setCamera() { /* ... giữ nguyên hàm setCamera ... */ }

void display() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    setCamera();
    GLfloat lightPos[] = { 30.f, 40.f, 20.f, 1.f };
    glLightfv(GL_LIGHT0, GL_POSITION, lightPos);
    drawGround();
    glDepthMask(GL_FALSE);
    drawRoad();
    glDepthMask(GL_TRUE);
    for (const auto& b : buildings) drawBuilding(b);
    for (const auto& pos : treePositions) drawTree(pos);
    car.draw();
    glutSwapBuffers();
}

void onKeyboard(unsigned char key, int, int) { /* ... giữ nguyên ... */ }
void reshape(int w, int h) { /* ... giữ nguyên ... */ }
void onIdle() { /* ... giữ nguyên ... */ }
void initGL() { /* ... giữ nguyên ... */ }

int main(int argc, char** argv) {
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(1280, 720);
    glutCreateWindow("Street Scene");
    initGL();
    grassTex = loadTexture("grass.png");
    roadTex = loadTexture("road.png");
    treeTex = loadTexture("tree.png");
    buildingTex[0] = loadTexture("building1.png");
    buildingTex[1] = loadTexture("building2.png");
    if (!grassTex || !roadTex || !treeTex || !buildingTex[0] || !buildingTex[1]) {
        std::cerr << "Mot hoac nhieu texture khong tai duoc. Chuong trinh se thoat." << std::endl;
        system("pause");
        return -1;
    }
    initTreesAndBuildings();
    prevMs = glutGet(GLUT_ELAPSED_TIME);
    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutIdleFunc(onIdle);
    glutKeyboardFunc(onKeyboard);
    glutMainLoop();
    return 0;
}