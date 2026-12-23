#include "ev.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

static const int INITIAL_GRID[GRID_SIZE][GRID_SIZE] = {
    {0,0,0,0,0,0,0,0},
    {0,1,1,1,1,0,0,0},
    {0,0,0,0,1,0,0,0},
    {0,0,1,0,1,0,1,0},
    {0,0,1,0,0,0,1,0},
    {0,0,1,1,1,1,0,0},
    {0,0,0,0,0,0,1,0},
    {0,0,0,1,0,0,0,0}
};

static int manhattan(Point a, Point b) {
    return abs(a.r - b.r) + abs(a.c - b.c);
}

bool nav_plan_astar(Vehicle *v, Point start, Point goal) {
    int g[GRID_SIZE][GRID_SIZE];
    int f[GRID_SIZE][GRID_SIZE];
    bool open[GRID_SIZE][GRID_SIZE];
    bool closed[GRID_SIZE][GRID_SIZE];
    Point parent[GRID_SIZE][GRID_SIZE];

    for (int r = 0; r < GRID_SIZE; r++) {
        for (int c = 0; c < GRID_SIZE; c++) {
            g[r][c] = 1000000;
            f[r][c] = 1000000;
            open[r][c] = false;
            closed[r][c] = false;
            parent[r][c].r = -1;
            parent[r][c].c = -1;
        }
    }

    g[start.r][start.c] = 0;
    f[start.r][start.c] = manhattan(start, goal);
    open[start.r][start.c] = true;

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};
    bool found = false;

    while (1) {
        int best_f = 1000000;
        Point cur = {-1, -1};
        for (int r = 0; r < GRID_SIZE; r++) {
            for (int c = 0; c < GRID_SIZE; c++) {
                if (open[r][c] && f[r][c] < best_f) {
                    best_f = f[r][c];
                    cur.r = r;
                    cur.c = c;
                }
            }
        }
        if (cur.r == -1) break;
        if (cur.r == goal.r && cur.c == goal.c) {
            found = true;
            break;
        }
        open[cur.r][cur.c] = false;
        closed[cur.r][cur.c] = true;

        for (int k = 0; k < 4; k++) {
            int nr = cur.r + dr[k];
            int nc = cur.c + dc[k];
            if (nr < 0 || nr >= GRID_SIZE || nc < 0 || nc >= GRID_SIZE) continue;
            if (v->grid[nr][nc] != 0 || closed[nr][nc]) continue;

            int tentative_g = g[cur.r][cur.c] + 1;
            if (tentative_g < g[nr][nc]) {
                parent[nr][nc] = cur;
                g[nr][nc] = tentative_g;
                Point np = {nr, nc};
                f[nr][nc] = tentative_g + manhattan(np, goal);
                open[nr][nc] = true;
            }
        }
    }

    if (!found) {
        return false;
    }

    /* Reconstruct path */
    Point rev[GRID_SIZE * GRID_SIZE];
    int len = 0;
    Point p = goal;
    while (!(p.r == start.r && p.c == start.c)) {
        rev[len++] = p;
        p = parent[p.r][p.c];
        if (p.r == -1 || len >= GRID_SIZE * GRID_SIZE) break;
    }
    rev[len++] = start;

    v->path_len = len;
    for (int i = 0; i < len; i++) {
        v->path[i] = rev[len - 1 - i];
    }
    v->path_idx = 0;
    return true;
}

void nav_init(Vehicle *v) {
    memcpy(v->grid, INITIAL_GRID, sizeof(INITIAL_GRID));
    v->pos.r = 0;
    v->pos.c = 0;
    v->replan_count = 0;
    Point goal = {7, 7};
    nav_plan_astar(v, v->pos, goal);

    FILE *fp = fopen("gps.csv", "w");
    if (fp) {
        fprintf(fp, "time_s,row,col,latitude,longitude\n");
        fclose(fp);
    }
}

void nav_close_cell(Vehicle *v, int r, int c) {
    if (r >= 0 && r < GRID_SIZE && c >= 0 && c < GRID_SIZE) {
        v->grid[r][c] = 1;
        Point goal = {7, 7};
        if (nav_plan_astar(v, v->pos, goal)) {
            v->replan_count++;
            printf("[NAV  t=%02d] A* replan #%d OK from (%d,%d), new path length=%d\n",
                   v->tick, v->replan_count, v->pos.r, v->pos.c, v->path_len);
        } else {
            printf("[NAV  t=%02d] A* replan FAILED: no path to (7,7)\n", v->tick);
        }
    }
}

void nav_step(Vehicle *v) {
    if (v->speed_kmh > 0.1 && v->path_idx + 1 < v->path_len) {
        v->path_idx++;
        v->pos = v->path[v->path_idx];
    }
}

void nav_log_gps(const Vehicle *v) {
    double lat = BASE_LAT + GPS_STEP * v->pos.r;
    double lon = BASE_LON + GPS_STEP * v->pos.c;
    FILE *fp = fopen("gps.csv", "a");
    if (fp) {
        fprintf(fp, "%d,%d,%d,%.6f,%.6f\n", v->tick, v->pos.r, v->pos.c, lat, lon);
        fclose(fp);
    }
}
