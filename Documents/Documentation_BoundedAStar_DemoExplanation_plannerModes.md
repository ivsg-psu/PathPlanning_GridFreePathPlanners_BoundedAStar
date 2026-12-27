# Demo: around, or through? The four planner modes

*Script `DemoScripts/script_demo_BoundedAStar_plannerModes.m`; it shows `fcn_BoundedAStar_planPathThroughPolytopes` in each of its modes. Menu option 2 of `script_demo_BoundedAStar`.*

## How to run it

After `script_demo_BoundedAStar` has run once (it sets the path), type:
```
script_demo_BoundedAStar_plannerModes
```
To open it at a panel, for example panel 5:
```
demoStartPanel = 5; script_demo_BoundedAStar_plannerModes
```

## Panel by panel

| Panel | What it shows | What to notice |
|---|---|---|
| 1 of 7 | The goal: the finish at the lowest cost | The obstacle can be crossed |
| 2 of 7 | The setup: the obstacle's cost is 0.3 | 1 m inside it costs as much as 1.3 m outside |
| 3 of 7 | Mode `legacy` | It never crosses: cost 128.1 |
| 4 of 7 | Mode `straight through` | It never turns: cost 106.0, of which 26 for the 20 m inside |
| 5 of 7 | Mode `through at vertices` | It may cross, but goes in and out only at corners: cost 115.4 |
| 6 of 7 | Mode `through or around`, for a low and then a high cost | It goes straight or all the way around, whichever is cheaper. It never mixes the two |
| 7 of 7 | The summary: three routes on one map | |

## The idea

An obstacle need not be a wall. Mud or tall grass can be crossed, only at a higher cost. The field `cost` of an obstacle says how much higher: with a cost of 0.3, distance inside counts 1.3 times.

```
mud = fcn_MapGen_polytopesSetCosts(mud, 0.3, -1);
[route, cost] = fcn_BoundedAStar_planPathThroughPolytopes(mud, startXY, finishXY, 'through at vertices', FigNum=-1);
```

## The last panel

![The last panel of the demo: one tall obstacle, and three routes past it. Blue goes around its lower tip, orange goes straight through its middle, purple goes in and out at two lower corners](../Images/DemoExplanation_plannerModes_lastPanel.png)

## Try this

- Find the obstacle cost at which `through or around` changes its mind (`lowCost`, near the top of the script). By hand: when 80 + 20 (1 + cost) = 128.1.
- Make the obstacle wider, and compare `through at vertices` with `legacy`.

## Where it is tested

`Functions/script_test_fcn_BoundedAStar_planPath.m` and, for the straight planner, `script_test_fcn_PlannerTools_planStraightPath.m` in the PlannerTools library.
