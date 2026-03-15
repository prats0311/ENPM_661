# ENPM661 Project 02 — Backward Pathfinding (BFS & Dijkstra)

**Author:** Pratham Salvi
**Course:** ENPM661 — Planning for Autonomous Robots  

---

## Overview

This project implements **Backward Breadth-First Search (BFS)** and **Backward Dijkstra** for a point robot (radius = 0 mm).  
The search starts at the **Goal Node** and expands toward the **Initial Node**. Once the start is reached, the optimal path is reconstructed by backtracking through the `came_from` map.

The workspace is a **180 × 50 mm** map with a mandatory **2 mm clearance** from all obstacles and boundaries.  
Obstacle space represents the digits **1 6 2 4**, defined using half-planes and semi-algebraic models.

---

## Repository Structure

```
.
├── BW-BFS_Pratham_Salvi.py       # Backward BFS implementation
├── BW-dijkstra_Pratham_Salvi.py  # Backward Dijkstra implementation
├── README.md                        # This file
└── animation.mp4                    # Generated after running either script
```

---

## Dependencies

Install external packages:

```bash
pip install numpy opencv-python
```

---

## How to Run

1. Open a terminal in the project directory.
2. Run the desired algorithm
3. Enter the inputs for 
Sx,Sy,Gx,Gy

```bash
python3 BW-BFS_Pratham_Salvi.py
```

```bash
python3 BW-Dijkstra_Pratham_Salvi.py
```

3. When prompted, enter the **X Y** coordinates (in mm, space-separated, origin at bottom-left):

```
Enter Start  X Y (mm, space-separated): 5 5
Enter Goal   X Y (mm, space-separated): 170 45
```

- Coordinates must be integers in the range `[0, 180]` × `[0, 50]`.
- Points inside an obstacle or within the 2 mm clearance zone will be rejected and you will be asked to re-enter.

4. The algorithm runs and prints the path length, total cost (Dijkstra), and exploration count.  
5. An OpenCV window shows the exploration animation followed by the final path.  
6. `animation.mp4` is saved to the current directory.

---

## Algorithm Details

### Backward BFS (`BW-BFS_Pratham_Salvi.py`)

| Property | Value |
|----------|-------|
| Search direction | Goal → Start |
| Queue | `collections.deque` (FIFO) |
| Action set | 8-connected (N, S, E, W, NE, NW, SE, SW) |
| All move costs | 1.0 |
| Optimality | Yes (uniform cost) |
| Path reconstruction | Backtrack `came_from` from Start to Goal |

### Backward Dijkstra (`BW-Djkstra_Pratham_Salvi.py`)

| Property | Value |
|----------|-------|
| Search direction | Goal → Start |
| Queue | `heapq` min-heap |
| Action set | 8-connected |
| Straight move cost | 1.0 |
| Diagonal move cost | 1.4 (≈ √2) |
| Optimality | Yes (shortest weighted path) |
| Path reconstruction | Backtrack `came_from` from Start to Goal |

---

## Obstacle Space — Digits 1624

The obstacle space is defined using rectangular half-plane intersections for each digit, placed on the 180 × 50 mm canvas:

| Digit | Approximate X range (mm) |
|-------|--------------------------|
| 1 | 5 – 22 |
| 6 | 28 – 55 |
| 2 | 65 – 92 |
| 4 | 105 – 132 |

All obstacle regions are expanded by the **2 mm clearance** (plus boundary clearance) before pathfinding begins.  
The clearance is pre-computed into a boolean `OBS[y, x]` grid at startup.

---



## Notes

- The obstacle map is pre-computed once at startup (takes a few seconds) and reused for all queries.
- The animation is saved at **60 fps**; exploration frames are sub-sampled to keep file size manageable.
- The video is saved as `animation.mp4` in the current working directory, overwriting any previous file.