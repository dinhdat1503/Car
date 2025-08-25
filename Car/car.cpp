// sim.cpp (xe cân đối + đèn pha L + đèn hậu khi phanh S + FIX hướng W + FIX chiều rẽ A/D)
// Biên dịch (Linux/Mac): g++ sim.cpp -o sim -lGL -lGLU -lfreeglut
// Windows (MinGW):      g++ sim.cpp -o sim -lfreeglut -lopengl32 -lglu32

#include <freeglut.h>
#include <cmath>
#include <vector>
#include <iostream>
#include <chrono>
#include <string>
#include <algorithm>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct Vec3 {
    float x, y, z;
    Vec3() : x(0), y(0), z(0) {}
    Vec3(float _x, float _y, float _z) :x(_x), y(_y), z(_z) {}
};
static Vec3 operator+(const Vec3& a, const Vec3& b) { return Vec3(a.x + b.x, a.y + b.y, a.z + b.z); }
static Vec3 operator-(const Vec3& a, const Vec3& b) { return Vec3(a.x - b.x, a.y - b.y, a.z - b.z); }
static Vec3 operator*(const Vec3& a, float s) { return Vec3(a.x * s, a.y * s, a.z * s); }
static float length(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
static Vec3 normalize(const Vec3& v) { float l = length(v); return l > 0 ? Vec3(v.x / l, v.y / l, v.z / l) : Vec3(0, 0, 0); }

// ---------- Scene & camera ----------
int winW = 1280, winH = 720;
float camAngle = 45.0f;
float camDist = 40.0f;
float camYaw = 45.0f;     // degrees (free orbit)
float camPitch = 20.0f;   // degrees (free orbit)
int cameraMode = 1;       // 1 = free, 2 = follow, 3 = first-person

// time
double lastTime = 0.0;

// ---------- Road / city ----------
float roadWidth = 8.0f;
float laneWidth = roadWidth / 2.0f;
int   gridSize = 6;
float blockSize = 24.0f;
float sidewalkWidth = 3.0f;

// ---------- Waypoints ----------
std::vector<Vec3> waypoints;

// ---------- Car state ----------
struct Car {
    Vec3  pos;
    float yaw;         // degrees, 0 -> +X
    float speed;       // units/sec
    float maxSpeed;
    float accel;       // units/sec^2
    float steering;    // degrees (- left, + right)
    bool  autopilot;
    int   targetIdx;
    float laneOffset;
    float wheelRotation; // degrees
} car;

// Steering input flags
bool keyLeftDown = false;
bool keyRightDown = false;
bool keyForwardDown = false;
bool keyBackDown = false;

// Lights
bool carLightsOn = false;  // toggle bằng phím L
bool braking = false;      // sáng đèn hậu khi nhấn S

void initWaypoints() {
    waypoints.clear();
    float margin = blockSize * (gridSize / 2.0f) + 10.0f;
    float z1 = -margin, z2 = margin;
    float x1 = -margin, x2 = margin;
    waypoints.emplace_back(x1, 0, z1);
    waypoints.emplace_back(x2, 0, z1);
    waypoints.emplace_back(x2, 0, z2);
    waypoints.emplace_back(x1, 0, z2);
    waypoints.emplace_back((x1 + x2) * 0.5f, 0, (z1 + z2) * 0.5f);
}

// ---------- Utility rendering ----------
void drawBox(float sx, float sy, float sz) {
    glPushMatrix();
    glScalef(sx, sy, sz);
    glutSolidCube(1.0);
    glPopMatrix();
}

void drawGround() {
    glDisable(GL_LIGHTING);
    glColor3f(0.75f, 0.9f, 0.7f);
    glBegin(GL_QUADS);
    glVertex3f(-1000, -0.01f, -1000);
    glVertex3f(1000, -0.01f, -1000);
    glVertex3f(1000, -0.01f, 1000);
    glVertex3f(-1000, -0.01f, 1000);
    glEnd();
    glEnable(GL_LIGHTING);
}

void drawRoadGrid() {
    float halfCity = (gridSize * blockSize) / 2.0f;
    glDisable(GL_LIGHTING);
    for (int i = -gridSize / 2; i <= gridSize / 2; ++i) {
        float z = i * blockSize;
        glColor3f(0.2f, 0.2f, 0.2f);
        glBegin(GL_QUADS);
        glVertex3f(-halfCity - 50, 0.0f, z - roadWidth * 0.5f);
        glVertex3f(halfCity + 50, 0.0f, z - roadWidth * 0.5f);
        glVertex3f(halfCity + 50, 0.0f, z + roadWidth * 0.5f);
        glVertex3f(-halfCity - 50, 0.0f, z + roadWidth * 0.5f);
        glEnd();

        glColor3f(1.0f, 1.0f, 0.9f);
        float dash = 2.0f, gap = 2.0f;
        float startX = -halfCity - 50;
        for (float x = startX; x < halfCity + 50; x += (dash + gap)) {
            glBegin(GL_LINES);
            glVertex3f(x, 0.01f, z);
            glVertex3f(x + dash, 0.01f, z);
            glEnd();
        }
    }
    for (int j = -gridSize / 2; j <= gridSize / 2; ++j) {
        float x = j * blockSize;
        glColor3f(0.2f, 0.2f, 0.2f);
        glBegin(GL_QUADS);
        glVertex3f(x - roadWidth * 0.5f, 0.0f, -halfCity - 50);
        glVertex3f(x + roadWidth * 0.5f, 0.0f, -halfCity - 50);
        glVertex3f(x + roadWidth * 0.5f, 0.0f, halfCity + 50);
        glVertex3f(x - roadWidth * 0.5f, 0.0f, halfCity + 50);
        glEnd();

        glColor3f(1.0f, 1.0f, 0.9f);
        float dash = 2.0f, gap = 2.0f;
        float startZ = -halfCity - 50;
        for (float z = startZ; z < halfCity + 50; z += (dash + gap)) {
            glBegin(GL_LINES);
            glVertex3f(x, 0.01f, z);
            glVertex3f(x, 0.01f, z + dash);
            glEnd();
        }
    }
    glEnable(GL_LIGHTING);
}

void drawBuildings() {
    glColor3f(0.6f, 0.6f, 0.65f);
    float halfCity = (gridSize * blockSize) / 2.0f;
    srand(12345);
    for (int i = -gridSize / 2; i < gridSize / 2; ++i) {
        for (int j = -gridSize / 2; j < gridSize / 2; ++j) {
            float cx = (j + 0.5f) * blockSize;
            float cz = (i + 0.5f) * blockSize;
            float w = blockSize - roadWidth - 2.0f;
            float h = 4.0f + ((i + j + 5) & 7);
            glPushMatrix();
            glTranslatef(cx, h * 0.5f, cz);
            drawBox(w * 0.4f, h, w * 0.4f);
            glPopMatrix();
        }
    }
}

// ---------- Car render ----------
const float CAR_HALF_WIDTH = 0.70f;
const float CAR_HALF_HEIGHT = 0.28f;
const float CAR_HALF_LENGTH = 1.30f;

// Bánh xe
const float WHEEL_RADIUS = 0.24f;
const float WHEEL_HALF_WIDTH = 0.10f;

void drawWheelCylinder() {
    GLUquadric* quad = gluNewQuadric();
    glPushMatrix();
    glRotatef(90, 0, 1, 0); // trục dọc theo +X
    gluCylinder(quad, WHEEL_RADIUS, WHEEL_RADIUS, WHEEL_HALF_WIDTH * 2.0f, 20, 5);
    glPushMatrix();
    gluDisk(quad, 0, WHEEL_RADIUS, 20, 1);
    glTranslatef(0, 0, WHEEL_HALF_WIDTH * 2.0f);
    gluDisk(quad, 0, WHEEL_RADIUS, 20, 1);
    glPopMatrix();
    glPopMatrix();
    gluDeleteQuadric(quad);
}

void drawCarModel(const Car& c) {
    const float groundOffset = 0.005f;

    float baseY = CAR_HALF_HEIGHT - groundOffset;
    glPushMatrix();
    glTranslatef(c.pos.x, baseY, c.pos.z);

    // Yaw=0 cùng chiều +X; model quay 90° để đầu xe khớp với hướng tiến
    glRotatef(-c.yaw + 90.0f, 0, 1, 0);

    // ===== Thân xe =====
    glColor3f(0.90f, 0.25f, 0.22f);
    glPushMatrix();
    drawBox(CAR_HALF_WIDTH * 2.0f, CAR_HALF_HEIGHT * 1.6f, CAR_HALF_LENGTH * 2.2f);
    glPopMatrix();

    // ===== Cabin ở phía đầu =====
    glColor3f(0.20f, 0.22f, 0.28f);
    glPushMatrix();
    glTranslatef(0.0f, CAR_HALF_HEIGHT + 0.22f, +CAR_HALF_LENGTH * 0.45f);
    glScalef(1.1f, 0.8f, 1.1f);
    glutSolidCube(1.0);
    glPopMatrix();

    // ===== Bánh xe =====
    float wx = CAR_HALF_WIDTH + 0.10f;
    float wz = CAR_HALF_LENGTH - 0.20f;
    float wheelY = -CAR_HALF_HEIGHT + WHEEL_RADIUS - groundOffset;

    glColor3f(0.05f, 0.05f, 0.05f);

    // Sau là -wz, Trước là +wz
    glPushMatrix(); glTranslatef(-wx, wheelY, -wz); glRotatef(c.wheelRotation, 1, 0, 0); drawWheelCylinder(); glPopMatrix(); // Rear-left
    glPushMatrix(); glTranslatef(wx, wheelY, -wz); glRotatef(c.wheelRotation, 1, 0, 0); drawWheelCylinder(); glPopMatrix(); // Rear-right
    glPushMatrix(); glTranslatef(-wx, wheelY, +wz); glRotatef(c.steering, 0, 1, 0); glRotatef(c.wheelRotation, 1, 0, 0); drawWheelCylinder(); glPopMatrix(); // Front-left
    glPushMatrix(); glTranslatef(wx, wheelY, +wz); glRotatef(c.steering, 0, 1, 0); glRotatef(c.wheelRotation, 1, 0, 0); drawWheelCylinder(); glPopMatrix(); // Front-right

    // ===== Đèn pha (L) =====
    if (carLightsOn) {
        glDisable(GL_LIGHTING);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        glColor3f(1.0f, 1.0f, 0.7f);
        float headX = CAR_HALF_WIDTH * 0.75f;
        float headZ = +CAR_HALF_LENGTH + 0.05f;
        float headY = -CAR_HALF_HEIGHT * 0.2f + 0.08f;
        glPushMatrix(); glTranslatef(-headX, headY, headZ); glutSolidSphere(0.10f, 10, 10); glPopMatrix();
        glPushMatrix(); glTranslatef(headX, headY, headZ); glutSolidSphere(0.10f, 10, 10); glPopMatrix();

        GLUquadric* q = gluNewQuadric();
        glColor4f(1.0f, 1.0f, 0.7f, 0.30f);
        auto beam = [&](float sx) {
            glPushMatrix();
            glTranslatef(sx, headY, headZ + 0.02f);
            gluCylinder(q, 0.05, 1.6, 4.2, 16, 3); // chiếu theo +Z
            glPopMatrix();
            };
        beam(-headX);
        beam(headX);
        gluDeleteQuadric(q);

        glDisable(GL_BLEND);
        glEnable(GL_LIGHTING);
    }

    // ===== Đèn hậu khi phanh (S) =====
    if (braking) {
        glDisable(GL_LIGHTING);
        glColor3f(1.0f, 0.0f, 0.0f);
        float tailX = CAR_HALF_WIDTH * 0.75f;
        float tailZ = -CAR_HALF_LENGTH - 0.05f;
        float tailY = -CAR_HALF_HEIGHT * 0.2f + 0.08f;
        glPushMatrix(); glTranslatef(-tailX, tailY, tailZ); glutSolidSphere(0.12f, 12, 12); glPopMatrix();
        glPushMatrix(); glTranslatef(tailX, tailY, tailZ); glutSolidSphere(0.12f, 12, 12); glPopMatrix();
        glEnable(GL_LIGHTING);
    }

    glPopMatrix();
}

// ---------- Car update logic ----------
float angleDiffDegrees(float a, float b) {
    float d = fmodf((b - a) + 540.0f, 360.0f) - 180.0f;
    return d;
}
float clampf(float v, float a, float b) {
    if (v < a) return a;
    if (v > b) return b;
    return v;
}

void updateCar(double dt) {
    car.pos.y = 0.0f;

    if (car.autopilot && !waypoints.empty()) {
        Vec3 target = waypoints[car.targetIdx];
        Vec3 diff = Vec3(target.x - car.pos.x, 0, target.z - car.pos.z);
        float dist = length(diff);
        Vec3 dir = dist > 0 ? normalize(diff) : Vec3(1, 0, 0);
        float desiredYaw = atan2f(dir.z, dir.x) * 180.0f / (float)M_PI;
        float yawDiff = angleDiffDegrees(car.yaw, desiredYaw);

        float steerLimit = 40.0f;
        float targetSteering = clampf(yawDiff * 1.5f, -steerLimit, steerLimit);
        car.steering += (targetSteering - car.steering) * clampf((float)dt * 5.0f, 0.0f, 1.0f);

        float targetSpeed = car.maxSpeed;
        if (fabsf(yawDiff) > 20.0f) targetSpeed *= 0.6f;
        if (dist < 6.0f) targetSpeed *= 0.45f;

        if (car.speed < targetSpeed) car.speed += car.accel * dt;
        else                         car.speed -= car.accel * dt * 1.5f;
        car.speed = clampf(car.speed, 0.0f, car.maxSpeed);

        float yawRad = car.yaw * (float)M_PI / 180.0f;
        car.pos.x += cosf(yawRad) * car.speed * dt;
        car.pos.z += sinf(yawRad) * car.speed * dt;

        float turnRate = car.steering * 0.02f;
        car.yaw -= turnRate * car.speed * dt * 10.0f;   // <--- đổi dấu để rẽ đúng chiều
        if (dist < 3.5f) car.targetIdx = (car.targetIdx + 1) % waypoints.size();

        braking = false; // autopilot không bật đèn phanh
    }
    else {
        if (keyForwardDown) {
            car.speed += car.accel * (float)dt;
        }
        else if (keyBackDown) {
            car.speed -= car.accel * 1.5f * (float)dt;
        }
        else {
            car.speed *= 0.995f;
        }
        car.speed = clampf(car.speed, 0.0f, car.maxSpeed);

        float steerTarget = 0.0f;
        float steerMax = 40.0f;
        if (keyLeftDown)  steerTarget = steerMax;   // A = trái (dương)
        if (keyRightDown) steerTarget = -steerMax;  // D = phải (âm)
        car.steering += (steerTarget - car.steering) * clampf((float)dt * 8.0f, 0.0f, 1.0f);

        float yawChange = -car.steering * 0.02f * car.speed * (float)dt * 10.0f; // <--- đổi dấu
        car.yaw += yawChange;

        float yawRad = car.yaw * (float)M_PI / 180.0f;
        car.pos.x += cosf(yawRad) * car.speed * (float)dt;
        car.pos.z += sinf(yawRad) * car.speed * (float)dt;

        braking = keyBackDown;
    }

    float distanceMoved = car.speed * (float)dt;
    float rotationDegrees = (distanceMoved / WHEEL_RADIUS) * (180.0f / (float)M_PI);
    car.wheelRotation += rotationDegrees;
    if (car.wheelRotation > 360.0f) car.wheelRotation = fmodf(car.wheelRotation, 360.0f);

    if (car.yaw >= 360.0f) car.yaw -= 360.0f;
    if (car.yaw < 0.0f)    car.yaw += 360.0f;
}

// ---------- Camera ----------
void setupCamera() {
    if (cameraMode == 1) {
        float camX = car.pos.x + camDist * cosf(camYaw * (float)M_PI / 180.0f) * cosf(camPitch * (float)M_PI / 180.0f);
        float camZ = car.pos.z + camDist * sinf(camYaw * (float)M_PI / 180.0f) * cosf(camPitch * (float)M_PI / 180.0f);
        float camY = car.pos.y + camDist * sinf(camPitch * (float)M_PI / 180.0f);
        gluLookAt(camX, camY, camZ, car.pos.x, car.pos.y + 0.4f, car.pos.z, 0, 1, 0);
    }
    else if (cameraMode == 2) {
        float yawRad = car.yaw * (float)M_PI / 180.0f;
        float backDist = 6.0f + (6.0f * (1.0f - (car.speed / car.maxSpeed)));
        float camX = car.pos.x - cosf(yawRad) * backDist + sinf(yawRad) * 0.5f;
        float camZ = car.pos.z - sinf(yawRad) * backDist - cosf(yawRad) * 0.2f;
        float camY = car.pos.y + 2.5f;
        gluLookAt(camX, camY, camZ, car.pos.x, car.pos.y + 0.8f, car.pos.z, 0, 1, 0);
    }
    else {
        float yawRad = car.yaw * (float)M_PI / 180.0f;
        float eyeX = car.pos.x + cosf(yawRad) * 0.9f;
        float eyeZ = car.pos.z + sinf(yawRad) * 0.9f;
        float eyeY = car.pos.y + 1.0f;
        float centerX = eyeX + cosf(yawRad) * 5.0f;
        float centerZ = eyeZ + sinf(yawRad) * 5.0f;
        gluLookAt(eyeX, eyeY, eyeZ, centerX, eyeY, centerZ, 0, 1, 0);
    }
}

// ---------- Input ----------
void keyboardDown(unsigned char key, int, int) {
    switch (key) {
    case 27: exit(0); break;
    case 'w': case 'W': keyForwardDown = true; break;
    case 's': case 'S': keyBackDown = true;  break;
    case 'a': case 'A': keyLeftDown = true;  break;
    case 'd': case 'D': keyRightDown = true;  break;
    case ' ': // autopilot
        car.autopilot = !car.autopilot;
        std::cout << "Autopilot: " << (car.autopilot ? "ON" : "OFF") << std::endl;
        break;
    case 'r':
        if (!waypoints.empty()) {
            car.pos = waypoints[0];
            car.yaw = 0;
            car.speed = 0;
            car.targetIdx = waypoints.size() > 1 ? 1 : 0;
            car.wheelRotation = 0;
        }
        break;
    case '1': cameraMode = 1; std::cout << "Camera: Free orbit (1)\n"; break;
    case '2': cameraMode = 2; std::cout << "Camera: Third-person follow (2)\n"; break;
    case '3': cameraMode = 3; std::cout << "Camera: First-person (3)\n"; break;
    case 'l': case 'L':
        carLightsOn = !carLightsOn;
        std::cout << "Car lights: " << (carLightsOn ? "ON" : "OFF") << std::endl;
        break;
    }
}

void keyboardUp(unsigned char key, int, int) {
    switch (key) {
    case 'w': case 'W': keyForwardDown = false; break;
    case 's': case 'S': keyBackDown = false; braking = false; break;
    case 'a': case 'A': keyLeftDown = false; break;
    case 'd': case 'D': keyRightDown = false; break;
    }
}

void specialKeys(int key, int, int) {
    if (key == GLUT_KEY_UP)    camDist = std::max(2.0f, camDist - 2.0f);
    if (key == GLUT_KEY_DOWN)  camDist += 2.0f;
    if (key == GLUT_KEY_LEFT)  camYaw -= 5.0f;
    if (key == GLUT_KEY_RIGHT) camYaw += 5.0f;
}

// ---------- Rendering ----------
void setLights() {
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    GLfloat pos[] = { 50.0f, 100.0f, 50.0f, 1.0f };
    GLfloat amb[] = { 0.3f,0.3f,0.35f,1.0f };
    GLfloat diff[] = { 0.9f,0.9f,0.9f,1.0f };
    glLightfv(GL_LIGHT0, GL_POSITION, pos);
    glLightfv(GL_LIGHT0, GL_AMBIENT, amb);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, diff);
}

void display() {
    double now = glutGet(GLUT_ELAPSED_TIME) / 1000.0;
    double dt = now - lastTime;
    if (dt > 0.1) dt = 0.1;
    lastTime = now;

    updateCar(dt);

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(camAngle, (double)winW / (double)winH, 0.1, 2000.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    setupCamera();
    setLights();

    drawGround();
    drawRoadGrid();
    drawBuildings();

    // waypoints debug
    glDisable(GL_LIGHTING);
    glPointSize(6.0f);
    glBegin(GL_POINTS);
    glColor3f(0, 0, 1);
    for (auto& w : waypoints) glVertex3f(w.x, 0.2f, w.z);
    glEnd();
    glEnable(GL_LIGHTING);

    // car
    drawCarModel(car);

    // HUD
    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    gluOrtho2D(0, winW, 0, winH);
    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    glDisable(GL_LIGHTING);
    glColor3f(1, 1, 1);
    char hudbuf[256];
    snprintf(hudbuf, sizeof(hudbuf),
        "Speed: %.2f  Autopilot: %s  Lights: %s  Camera: %d  [Space] autopilot  [W/S] gas/brake  [A/D] steer  [L] headlights  [1/2/3] camera",
        car.speed, car.autopilot ? "ON" : "OFF", carLightsOn ? "ON" : "OFF", cameraMode);
    std::string hud = hudbuf;
    glRasterPos2i(10, winH - 20);
    for (char c : hud) glutBitmapCharacter(GLUT_BITMAP_HELVETICA_12, c);
    glEnable(GL_LIGHTING);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    glMatrixMode(GL_MODELVIEW);

    glutSwapBuffers();
    glutPostRedisplay();
}

void reshape(int w, int h) {
    winW = w; winH = h;
    glViewport(0, 0, w, h);
}

// ---------- Init ----------
void initScene() {
    if (waypoints.empty()) initWaypoints();
    car.pos = waypoints.empty() ? Vec3(0, 0, 0) : waypoints[0];
    car.pos.y = 0.0f;
    car.yaw = 0;
    car.speed = 0.0f;
    car.wheelRotation = 0.0f;
    car.maxSpeed = 12.0f;
    car.accel = 6.0f;
    car.autopilot = true;
    car.targetIdx = waypoints.size() > 1 ? 1 : 0;
    car.laneOffset = -laneWidth * 0.25f;

    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glClearColor(0.6f, 0.8f, 1.0f, 1.0f);
    glShadeModel(GL_SMOOTH);
    glEnable(GL_DEPTH_TEST);
}

int main(int argc, char** argv) {
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(winW, winH);
    glutCreateWindow("Mô phỏng xe giao hàng - OpenGL + freeglut");

    initWaypoints();
    initScene();
    lastTime = glutGet(GLUT_ELAPSED_TIME) / 1000.0;

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutKeyboardFunc(keyboardDown);
    glutKeyboardUpFunc(keyboardUp);
    glutSpecialFunc(specialKeys);

    std::cout << "Controls: W/S gas/brake (S -> red brake lights), A/D steer, Space autopilot, L headlights, 1/2/3 camera, Arrow keys orbit.\n";

    glutMainLoop();
    return 0;
}
