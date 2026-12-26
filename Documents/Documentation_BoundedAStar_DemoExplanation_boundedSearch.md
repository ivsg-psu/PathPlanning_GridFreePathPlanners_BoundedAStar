# Demo: plan around obstacles, searching only near the line

*Script `DemoScripts/script_demo_BoundedAStar_boundedSearch.m`; it shows `fcn_BoundedAStar_planPathThroughPolytopes` and the two functions that limit its search. Menu option 1 of `script_demo_BoundedAStar`.*

## How to run it

After `script_demo_BoundedAStar` has run once (it sets the path), type:
```
script_demo_BoundedAStar_boundedSearch
```
To open it at a panel, for example panel 4:
```
demoStartPanel = 4; script_demo_BoundedAStar_boundedSearch
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 6 | The goal: from the start to the finish | |
| 2 of 6 | The setup: a field of 100 obstacles | The shortest route turns only at their corners, so there are 474 places to consider |
| 3 of 6 | The straight line, and the obstacles it crosses, in orange | Going along the line and around each of these is a route that surely exists. The best route cannot be longer |
| 4 of 6 | The ellipse of all places that such a route can reach, and the box around it | The corners outside the box are never looked at |
| 5 of 6 | The route that the planner finds | It is much shorter than the limit that was used to find it |
| 6 of 6 | The summary | A search of all corners finds the same length |

## The idea

An ellipse is the set of points whose distances to two fixed points add up to the same number. Take the start and the finish as the fixed points, and the length of a known route as the number. Every point outside is then too far away: just going there and on to the finish is longer than the known route.

```
[route, routeLength] = fcn_BoundedAStar_planPathThroughPolytopes(polytopes, startXY, finishXY, 'legacy', FigNum=-1);
knownLength = fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath(crossedPolytopes, crossings, start, finish, FigNum=-1);
```

The planner does this again at every corner it visits, so the box shrinks on the way to the finish. The idea is in § 3.2 of Seth Tau's thesis (see `README.md`, "The Elliptical Boundary").

## The last panel

![The last panel of the demo: a field of gray obstacles, and a blue route from left to right that turns at six of their corners](../Images/DemoExplanation_boundedSearch_lastPanel.png)

## Try this

- Move the finish to `[100 20]`: how many corners are left to search now?
- Shrink the obstacles more (the `2.5` in `fcn_MapGen_polytopesShrinkEvenly`), and watch the ellipse get thinner.

## Where it is tested

`Functions/script_test_fcn_BoundedAStar_planPathThroughPolytopes.m` and `script_test_fcn_BoundedAStar_planPath.m` check routes with known lengths. `script_test_fcn_BoundedAStar_calculateBoundingEllipseMinPerimPath.m` checks the known route's length.
