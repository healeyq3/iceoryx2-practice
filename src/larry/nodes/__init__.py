"""Larry's mission-unit nodes: step functions (larry.core.node), one directory per domain.

Importing this package registers every node kind (larry.core.registry). The
directory is the first part of the kind name.

| Node              | Kind                           | Module                          |
|-------------------|--------------------------------|---------------------------------|
| emergency_brake   | safety.emergency_brake         | safety/emergency_brake.py       |
| obstacle_fusion   | perception.obstacle_fusion     | perception/obstacle_fusion.py   |
| battery_monitor   | health.battery_monitor         | health/battery_monitor.py       |
| mission           | mission.state_machine          | mission/state_machine.py        |
| planner           | guidance.straight_line_planner | guidance/planner.py             |
| trajectory        | guidance.trajectory            | guidance/trajectory.py          |
| cu_bridge         | bridge.control_unit            | bridges/control_unit.py         |
| operator_bridge   | bridge.operator                | bridges/operator.py             |
"""

from larry.nodes.bridges import control_unit as control_unit
from larry.nodes.bridges import operator as operator
from larry.nodes.guidance import planner as planner
from larry.nodes.guidance import trajectory as trajectory
from larry.nodes.health import battery_monitor as battery_monitor
from larry.nodes.mission import state_machine as state_machine
from larry.nodes.perception import obstacle_fusion as obstacle_fusion
from larry.nodes.safety import emergency_brake as emergency_brake
