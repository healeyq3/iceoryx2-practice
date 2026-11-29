"""Larry's mission-unit nodes: step functions (larry.node).

Importing this package registers every node kind (larry.registry).

| Node              | Kind                           | Module           |
|-------------------|--------------------------------|------------------|
| emergency_brake   | safety.emergency_brake         | emergency_brake  |
| obstacle_fusion   | perception.obstacle_fusion     | obstacle_fusion  |
| battery_monitor   | health.battery_monitor         | battery_monitor  |
| mission           | mission.state_machine          | mission          |
| planner           | guidance.straight_line_planner | planner          |
| trajectory        | guidance.trajectory            | trajectory       |
| cu_bridge         | bridge.control_unit            | cu_bridge        |
| operator_bridge   | bridge.operator                | operator_bridge  |
"""

from larry.nodes import battery_monitor as battery_monitor
from larry.nodes import cu_bridge as cu_bridge
from larry.nodes import emergency_brake as emergency_brake
from larry.nodes import mission as mission
from larry.nodes import obstacle_fusion as obstacle_fusion
from larry.nodes import operator_bridge as operator_bridge
from larry.nodes import planner as planner
from larry.nodes import trajectory as trajectory
