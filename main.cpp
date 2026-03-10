#include "DxLib.h"
#include <vector>
#include <ctime>
#include <algorithm>
#include <queue>
#include <cmath>

const int STAGE_W = 51;
const int STAGE_H = 39;
const int CHIP_SIZE = 16;
const int SCREEN_W = STAGE_W * CHIP_SIZE;
const int SCREEN_H = STAGE_H * CHIP_SIZE;

enum CellType { WALL, PATH, START, GOAL };
enum SearchType { BFS, DIJKSTRA, ASTAR };

int Map[STAGE_H][STAGE_W];
int Dist[STAGE_H][STAGE_W];

struct Node {
    int x, y;
    int cost;
};

struct ANode {
    int x, y;
    int g;
    int f;

    bool operator<(const ANode& other) const {
        return f > other.f;
    }
};

std::queue<Node> bfsQue;
std::priority_queue<Node> dijkstraQue;
std::priority_queue<ANode> aStarQue;

SearchType Mode = BFS;

bool GoalFound = false;

int goalX = STAGE_W - 2;
int goalY = STAGE_H - 2;

struct Pos { int x, y; };

int Heuristic(int x, int y) {
    return abs(goalX - x) + abs(goalY - y);
}

bool operator<(const Node& a, const Node& b) {
    return a.cost > b.cost;
}

void CreateMaze(int x, int y) {

    int dx[] = { 0,0,1,-1 };
    int dy[] = { 1,-1,0,0 };

    int dir[] = { 0,1,2,3 };

    for (int i = 0; i < 4; i++)
        std::swap(dir[i], dir[rand() % 4]);

    for (int i = 0; i < 4; i++) {

        int nx = x + dx[dir[i]] * 2;
        int ny = y + dy[dir[i]] * 2;

        if (nx > 0 && nx < STAGE_W - 1 &&
            ny > 0 && ny < STAGE_H - 1 &&
            Map[ny][nx] == WALL) {

            Map[y + dy[dir[i]]][x + dx[dir[i]]] = PATH;
            Map[ny][nx] = PATH;

            CreateMaze(nx, ny);
        }
    }
}

void InitSimulation() {

    for (int y = 0; y < STAGE_H; y++)
        for (int x = 0; x < STAGE_W; x++) {
            Map[y][x] = WALL;
            Dist[y][x] = -1;
        }

    CreateMaze(1, 1);

    Map[1][1] = START;
    Map[goalY][goalX] = GOAL;

    while (!bfsQue.empty()) bfsQue.pop();
    while (!dijkstraQue.empty()) dijkstraQue.pop();
    while (!aStarQue.empty()) aStarQue.pop();

    Dist[1][1] = 0;

    bfsQue.push({ 1,1,0 });
    dijkstraQue.push({ 1,1,0 });
    aStarQue.push({ 1,1,0,Heuristic(1,1) });

    GoalFound = false;
}

void SearchStep() {

    int dx[] = { 0,0,1,-1 };
    int dy[] = { 1,-1,0,0 };

    if (Mode == BFS && !bfsQue.empty()) {

        Node cur = bfsQue.front();
        bfsQue.pop();

        if (Map[cur.y][cur.x] == GOAL) {
            GoalFound = true;
            return;
        }

        for (int i = 0; i < 4; i++) {

            int nx = cur.x + dx[i];
            int ny = cur.y + dy[i];

            if (Map[ny][nx] != WALL && Dist[ny][nx] == -1) {

                Dist[ny][nx] = Dist[cur.y][cur.x] + 1;
                bfsQue.push({ nx,ny,0 });
            }
        }
    }

    if (Mode == DIJKSTRA && !dijkstraQue.empty()) {

        Node cur = dijkstraQue.top();
        dijkstraQue.pop();

        if (Map[cur.y][cur.x] == GOAL) {
            GoalFound = true;
            return;
        }

        for (int i = 0; i < 4; i++) {

            int nx = cur.x + dx[i];
            int ny = cur.y + dy[i];

            if (Map[ny][nx] != WALL && Dist[ny][nx] == -1) {

                Dist[ny][nx] = Dist[cur.y][cur.x] + 1;
                dijkstraQue.push({ nx,ny,Dist[ny][nx] });
            }
        }
    }

    if (Mode == ASTAR && !aStarQue.empty()) {

        ANode cur = aStarQue.top();
        aStarQue.pop();

        if (Map[cur.y][cur.x] == GOAL) {
            GoalFound = true;
            return;
        }

        for (int i = 0; i < 4; i++) {

            int nx = cur.x + dx[i];
            int ny = cur.y + dy[i];

            if (Map[ny][nx] != WALL && Dist[ny][nx] == -1) {

                int g = cur.g + 1;
                int f = g + Heuristic(nx, ny);

                Dist[ny][nx] = g;

                aStarQue.push({ nx,ny,g,f });
            }
        }
    }
}

int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {

    ChangeWindowMode(TRUE);
    SetGraphMode(SCREEN_W, SCREEN_H, 32);

    if (DxLib_Init() == -1) return -1;

    srand((unsigned int)time(NULL));

    InitSimulation();

    while (ProcessMessage() == 0) {

        ClearDrawScreen();

        if (CheckHitKey(KEY_INPUT_ESCAPE)) break;

        if (CheckHitKey(KEY_INPUT_R)) InitSimulation();

        if (CheckHitKey(KEY_INPUT_1)) {
            Mode = BFS;
            InitSimulation();
        }

        if (CheckHitKey(KEY_INPUT_2)) {
            Mode = DIJKSTRA;
            InitSimulation();
        }

        if (CheckHitKey(KEY_INPUT_3)) {
            Mode = ASTAR;
            InitSimulation();
        }

        if (!GoalFound)
            for (int i = 0; i < 1; i++)
                SearchStep();

        for (int y = 0; y < STAGE_H; y++) {
            for (int x = 0; x < STAGE_W; x++) {

                unsigned int color;

                switch (Map[y][x]) {

                case WALL:
                    color = GetColor(139, 69, 19);
                    break;

                case START:
                    color = GetColor(50, 205, 50);
                    break;

                case GOAL:
                    color = GetColor(255, 69, 0);
                    break;

                default:
                    color = GetColor(220, 220, 220);
                }

                if (Dist[y][x] != -1 && Map[y][x] == PATH)
                    color = GetColor(255, 180, 180);

                DrawBox(
                    x * CHIP_SIZE,
                    y * CHIP_SIZE,
                    (x + 1) * CHIP_SIZE - 1,
                    (y + 1) * CHIP_SIZE - 1,
                    color,
                    TRUE
                );
            }
        }

        const char* modeStr =
            Mode == BFS ? "BFS"
            : Mode == DIJKSTRA ? "Dijkstra"
            : "A*";

        DrawString(10, 10, modeStr, GetColor(0, 0, 0));
        DrawString(10, 30, "1:BFS  2:Dijkstra  3:A*", GetColor(0, 0, 0));
        DrawString(10, 50, "R:Restart", GetColor(0, 0, 0));

        if (GoalFound) {

            SetFontSize(80);

            DrawString(
                SCREEN_W / 2 - 120,
                SCREEN_H / 2 - 40,
                "GOAL!",
                GetColor(255, 255, 0)
            );

            SetFontSize(16);
        }

        ScreenFlip();
    }

    DxLib_End();

    return 0;
}