API reference
=============

.. contents::
   :local:
   :depth: 2

Python
------

.. currentmodule:: crazyflie_py.crazyflie

Start the server as described in :ref:`usage` before creating a
``Crazyswarm`` object. Its constructor waits for several ROS 2 services,
including ``all/go_to``. The experimental cflib2 backend only provides
takeoff and landing. With that backend alone, the constructor will
keep waiting for the missing services.

.. code-block:: python

   from crazyflie_py import Crazyswarm

   swarm = Crazyswarm()
   print(list(swarm.allcfs.crazyfliesByName))

Use ``swarm.allcfs.crazyfliesByName[name]`` for one robot and
``swarm.allcfs`` for the group. For example, :meth:`Crazyflie.goTo`
uses absolute coordinates unless you pass ``relative=True``.
The group method :meth:`CrazyflieServer.goTo` always sends
a relative offset.

You can also inspect a method without starting the server. In a Python
interpreter, run ``import crazyflie_py`` followed by
``help(crazyflie_py.crazyflie.Crazyflie.goTo)``.

Individual robot
~~~~~~~~~~~~~~~~

.. _firmware supervisor: https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/supervisor/

.. _setpoint priority: https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/commanders_setpoints/#setpoint-priority
.. _Firmware 2026.08: https://github.com/bitcraze/crazyflie-firmware/blob/54f31e243a0b28b67efef5ba20dbb6d9890a5478/src/modules/src/crtp_commander.c#L94-L103

.. autoclass:: Crazyflie
   :members:
   :exclude-members: status_topic_callback, poseStamped_topic_callback

Group
~~~~~

.. autoclass:: CrazyflieServer()
   :members:

Timing
~~~~~~

Use ``swarm.timeHelper`` to read the clock or wait between commands.

.. autoclass:: TimeHelper
   :members:

ROS 2
-----

The available services and topics depend on your backend and configuration.
See :ref:`overview` for a comparison of the backends. With the server running,
inspect the nodes and their interfaces in a terminal with the workspace sourced.

.. code-block:: bash

   ros2 node list
   ros2 node info /crazyflie_server
   ros2 topic list -t
   ros2 service list -t

If the server runs under a different name, use the name from ``ros2 node list``.
The current servers do not provide a ROS 2 service for crash recovery.

For the package's
`message definitions <https://github.com/IMRCLab/crazyswarm2/tree/main/crazyflie_interfaces/msg>`_
and `service definitions <https://github.com/IMRCLab/crazyswarm2/tree/main/crazyflie_interfaces/srv>`_,
inspect the types directly. These commands also work without a running server.

.. code-block:: bash

   ros2 interface package crazyflie_interfaces
   ros2 interface show crazyflie_interfaces/msg/Status
   ros2 interface show crazyflie_interfaces/srv/StartTrajectory
