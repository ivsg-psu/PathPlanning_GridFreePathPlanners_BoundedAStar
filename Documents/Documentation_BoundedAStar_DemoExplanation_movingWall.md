# Demo: plan past a moving wall, with time as the third axis

*Script `DemoScripts/script_demo_BoundedAStar_movingWall.m`; it shows `fcn_VGraph_3dGraphGlobal` (VGraph library) and `fcn_BoundedAStar_planPathOnGraph3D`. Menu option 3 of `script_demo_BoundedAStar`.*

## How to run it

After `script_demo_BoundedAStar` has run once (it sets the path), type:
```
script_demo_BoundedAStar_movingWall
```
To open it at a panel, for example panel 3:
```
demoStartPanel = 3; script_demo_BoundedAStar_movingWall
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 7 | The goal: the finish, as early as possible | |
| 2 of 7 | The setup: the wall moves to the right | Going straight ahead at full speed meets the wall at time 4 |
| 3 of 7 | The same map with time upward | The moving wall is a sheet that stands still. The finish is a column of points, one per time |
| 4 of 7 | The points a route may use, and where the start can go | No line goes down (back in time) or is too flat (too fast) |
| 5 of 7 | The route with the earliest arrival, at time 10 | It touches the edge of the sheet at time 5 |
| 6 of 7 | The trip on the map, step by step | The vehicle is at the end of the wall at the moment the wall leaves |
| 7 of 7 | The summary | |

## The idea

For a planner, "the wall is here now and there later" is hard. "This sheet is in the way" is easy. So each point gets a third number, its time. Two points are joined if the way between them goes forward in time, needs no more than the speed limit, and does not go through the sheet. What is left is a plain search for the cheapest way through a graph.

```
visibilityGraph = fcn_VGraph_3dGraphGlobal(wallPoints, start, finish, wallTriangles, speedLimit, wall, FigNum=-1);
[arrivalTime, route] = fcn_BoundedAStar_planPathOnGraph3D(visibilityGraph, costGraph, heuristicCosts, wallRows, startRow, finishRows, FigNum=-1);
```

All times here are whole numbers, so the arrival is the earliest one *on that grid*, not the earliest one possible.

`README3D.md` explains more, with obstacles that are not only a line.

## The last panel

![The last panel of the demo, in x, y and time: a slanted blue sheet, which is the moving wall, a column of red points, which is the finish at each time, and an orange route that touches the sheet's edge on its way up](../Images/DemoExplanation_movingWall_lastPanel.png)

## Try this

- Raise `speedLimit` to 0.5 (near the top of the script): does the route still go past the same end of the wall?
- Let the wall move for 40 units of time (`lastTime`), so that it moves half as fast.

## Where it is tested

`Functions/script_test_fcn_BoundedAStar_planPathOnGraph3D.m` and, for the visibility graph, `script_test_fcn_VGraph_3dGraphGlobal.m` in the VGraph library.
