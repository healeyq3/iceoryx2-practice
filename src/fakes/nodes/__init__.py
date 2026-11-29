"""Fake nodes for sim (kinds `fake.*`). Importing this package registers them.

| Node          | Kind              | Stands in for                                  |
|---------------|-------------------|------------------------------------------------|
| sim_world     | fake.sim_world    | the vehicle, the world, the sensor pipelines   |
| control_unit  | fake.control_unit | computer 2: estimator, actuators, its MAVLink  |
| operator      | fake.operator     | computer 3: a scripted operator over MAVLink   |
| link_*        | fake.link         | one direction of a MAVLink link (UDP)          |
"""

from fakes.nodes import control_unit as control_unit
from fakes.nodes import link as link
from fakes.nodes import operator as operator
from fakes.nodes import sim_world as sim_world
