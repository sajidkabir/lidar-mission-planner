"""Plan a Zenmuse L2 survey over a 500 m by 300 m block at 120 m AGL.

Run it with: lidar-plan plan --spec examples/dhaka_lidar_plan.json
"""

from lidar_mission_planner.plan import plan_from_dict, plan_to_dict
import json

with open("examples/dhaka_lidar_plan.json", encoding="utf-8") as fh:
    spec = json.load(fh)

plan = plan_from_dict(spec)
print(json.dumps(plan_to_dict(plan), indent=2))
