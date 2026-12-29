"""
Python client for Crazyswarm2.

With a server running, use ``import crazyflie_py`` and then
``swarm = crazyflie_py.Crazyswarm()``.
Use ``swarm.allcfs.crazyfliesByName[name]`` for one robot, ``swarm.allcfs``
for group commands and ``swarm.timeHelper`` for timing.

To inspect a command without starting a server, run
``help(crazyflie_py.crazyflie.Crazyflie.goTo)`` after ``import crazyflie_py``.
"""

from .crazyswarm_py import Crazyswarm

__all__ = ['Crazyswarm']
