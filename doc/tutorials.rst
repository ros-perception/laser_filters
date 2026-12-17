Tutorial
========

This tutorial cleans a fake laser scan with a chain of filters, then turns it into a point cloud.
A ``ros2 topic pub`` plays the laser.

.. code-block:: console

   $ sudo apt install ros-rolling-laser-filters

Open a new terminal for each step, and source ROS 2 in each one.

1. Publish a scan
-----------------

A laser in the frame ``laser`` with 11 beams, from -90 to 90 degrees:
one beam is too close (0.05 m), one is too far (15 m), and one hits the robot (0.3 m).

.. code-block:: console

   $ ros2 topic pub -r 10 /scan sensor_msgs/msg/LaserScan \
       "{header: {stamp: now, frame_id: laser}, angle_min: -1.5708, angle_max: 1.5708, angle_increment: 0.31416, range_min: 0.1, range_max: 10.0, ranges: [2.0, 2.0, 0.05, 2.0, 2.0, 0.3, 2.0, 2.0, 15.0, 2.0, 2.0]}"

The laser is mounted on the robot, 10 cm ahead of ``base_link``:

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --x 0.1 --frame-id base_link --child-frame-id laser

2. Filter by range
------------------

Save this as ``my_filters.yaml``:

.. code-block:: yaml

   scan_to_scan_filter_chain:
     ros__parameters:
       filter1:
         name: range
         type: laser_filters/LaserScanRangeFilter
         params:
           lower_threshold: 0.1
           upper_threshold: 10.0
           lower_replacement_value: .nan
           upper_replacement_value: .nan

.. code-block:: console

   $ ros2 run laser_filters scan_to_scan_filter_chain --ros-args --params-file my_filters.yaml

.. code-block:: console

   $ ros2 topic echo --once /scan_filtered --field ranges
   - 2.0
   - 2.0
   - .nan
   - 2.0
   - 2.0
   - 0.30000001192092896
   - 2.0
   - 2.0
   - .nan
   - 2.0
   - 2.0

The beams at 0.05 m and 15 m are NaN.
Set the replacement values and both thresholds: today their defaults are 0 (see :ref:`Known issues`).

3. Add a box around the robot
-----------------------------

Add a second filter to ``my_filters.yaml``, that removes the points inside a 1 m box around ``base_link``:

.. code-block:: yaml

       filter2:
         name: robot
         type: laser_filters/LaserScanBoxFilter
         params:
           box_frame: base_link
           min_x: -0.5
           max_x: 0.5
           min_y: -0.5
           max_y: 0.5
           min_z: -0.5
           max_z: 0.5

Restart ``scan_to_scan_filter_chain``.
The beam at 0.3 m straight ahead is 0.4 m ahead of ``base_link``, inside the box: it is NaN too.

.. code-block:: console

   $ ros2 topic echo --once /scan_filtered --field ranges
   - 2.0
   - 2.0
   - .nan
   - 2.0
   - 2.0
   - .nan
   - 2.0
   - 2.0
   - .nan
   - 2.0
   - 2.0

Stop ``scan_to_scan_filter_chain`` and the ``static_transform_publisher``, and start ``scan_to_scan_filter_chain`` again.
Without the transform, the box filter drops the scans: nothing is published on ``scan_filtered``, and it warns ``Could not get transform, irgnoring laser scan!`` every second.
Start the ``static_transform_publisher`` again.

4. Make a point cloud
---------------------

Save this as ``my_cloud.yaml``: the same filters, under ``scan_filter_chain``.

.. code-block:: yaml

   scan_to_cloud_filter_chain:
     ros__parameters:
       target_frame: base_link
       incident_angle_correction: false
       scan_filter_chain:
         filter1:
           name: range
           type: laser_filters/LaserScanRangeFilter
           params:
             lower_threshold: 0.1
             upper_threshold: 10.0
             lower_replacement_value: .nan
             upper_replacement_value: .nan

.. code-block:: console

   $ ros2 run laser_filters scan_to_cloud_filter_chain --ros-args --params-file my_cloud.yaml

.. code-block:: console

   $ ros2 topic echo --once /cloud_filtered --field width
   9

The 9 valid beams are points in ``base_link``: the beam straight ahead is at ``x: 0.4``.
Without ``incident_angle_correction: false``, each range would be up to 3 cm longer.
