laser_filters
=============

``laser_filters`` cleans ``sensor_msgs/msg/LaserScan`` messages before other nodes use them.
It has about twenty filters: by range, intensity, angle, a box, a polygon, shadows, speckles, medians, and more.
The filters are `filters <https://docs.ros.org/en/rolling/p/filters/>`_ plugins:
a node loads a chain of them from its parameters, and runs each scan through the chain in order.

.. code-block:: console

   $ sudo apt install ros-rolling-laser-filters
   $ ros2 launch laser_filters range_filter_example.launch.py

Follow :doc:`tutorials` to configure a filter chain step by step, and see :doc:`filters` for all the filters and their parameters.

.. toctree::
   :maxdepth: 2

   self
   filters
   tutorials
   Package information </standards>

1. Nodes
--------

``scan_to_scan_filter_chain``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Runs the scans of ``scan`` through a chain of filters, and publishes the result on ``scan_filtered``.
It is also the component ``ScanToScanFilterChain``.

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Topic
     - Type
     - Description
   * - ``scan`` (subscribed)
     - ``sensor_msgs/msg/LaserScan``
     - The input scans, with the sensor data QoS (best effort).
   * - ``scan_filtered`` (published)
     - ``sensor_msgs/msg/LaserScan``
     - The filtered scans. A scan is published only if all the filters succeed.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``filter1``, ``filter2``...
     -
     -
     - The filters of the chain: see `2. Configuring a filter chain`_.
   * - ``tf_message_filter_target_frame``
     - string
     - ``""``
     - If set, each scan waits until tf2 can transform it to this frame. See :ref:`Known issues`.
   * - ``tf_message_filter_tolerance``
     - double
     - ``0.03``
     - Extra time, in seconds, to wait for the transform.
   * - ``lazy_subscription``
     - bool
     - ``false``
     - Subscribe to ``scan`` only while someone subscribes to ``scan_filtered``.
   * - ``scan_filtered_history_depth``
     - int
     - ``1000``
     - Depth of the queue of ``scan_filtered``.

``scan_to_cloud_filter_chain``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Runs the scans of ``scan`` through a chain of scan filters, projects them into a ``sensor_msgs/msg/PointCloud2`` in ``target_frame``,
runs the cloud through a chain of cloud filters, and publishes it on ``cloud_filtered``.
It is also the component ``ScanToCloudFilterChain``.

The cloud has the fields ``x``, ``y``, ``z``, ``index`` (the index of the beam in the scan), ``distances``, ``stamps``, and ``intensity`` if the scan has intensities.
Beams that are NaN, or out of ``range_min`` and ``range_max``, are not in the cloud.

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Topic
     - Type
     - Description
   * - ``scan`` (subscribed)
     - ``sensor_msgs/msg/LaserScan``
     - The input scans. Each scan waits until tf2 can transform it to ``target_frame``.
   * - ``cloud_filtered`` (published)
     - ``sensor_msgs/msg/PointCloud2``
     - The filtered point cloud, in ``target_frame``.

.. list-table::
   :header-rows: 1
   :widths: 30 10 15 45

   * - Parameter
     - Type
     - Default
     - Description
   * - ``scan_filter_chain.filter1``...
     -
     -
     - The scan filters, as in `2. Configuring a filter chain`_.
   * - ``cloud_filter_chain.filter1``...
     -
     -
     - The ``sensor_msgs/msg/PointCloud2`` filters. This package has none.
   * - ``target_frame``
     - string
     - ``base_link``
     - The frame of the cloud.
   * - ``high_fidelity``
     - bool
     - ``false``
     - Drop the scans whose transform is not available for the whole duration of the scan.
   * - ``incident_angle_correction``
     - bool
     - ``true``
     - Add ``0.03 * exp(-|sin(angle)|)`` meters to each range: 3 cm straight ahead. A correction for some Hokuyo lasers: turn it off for other lasers.
   * - ``laser_max_range``
     - double
     - largest double
     - Ranges above it are not in the cloud. Only when ``high_fidelity`` is false.
   * - ``notifier_tolerance``
     - double
     - ``0.03``
     - Extra time, in seconds, to wait for the transform.
   * - ``lazy_subscription``
     - bool
     - ``false``
     - Subscribe to ``scan`` only while someone subscribes to ``cloud_filtered``.

Both nodes publish a heartbeat on ``/diagnostics``.

``generic_laser_filter_node`` is deprecated: use ``scan_to_scan_filter_chain``. See :ref:`Known issues`.

2. Configuring a filter chain
-----------------------------

Each filter is a parameter ``filterN``, numbered from 1, with a ``name``, a ``type``, and its ``params``:

.. code-block:: yaml

   scan_to_scan_filter_chain:
     ros__parameters:
       filter1:
         name: range
         type: laser_filters/LaserScanRangeFilter
         params:
           lower_threshold: 0.2
           upper_threshold: 10.0
       filter2:
         name: angle
         type: laser_filters/LaserScanAngularBoundsFilter
         params:
           lower_angle: -1.57
           upper_angle: 1.57

.. code-block:: console

   $ ros2 run laser_filters scan_to_scan_filter_chain --ros-args --params-file my_filters.yaml

The scan goes through ``filter1``, then ``filter2``, and so on.
For ``scan_to_cloud_filter_chain``, put the filters under ``scan_filter_chain`` instead.

The ``examples`` directory has a configuration and a launch file for most filters, like ``box_filter_example.yaml`` and ``box_filter_example.launch.py``:

.. code-block:: console

   $ ros2 launch laser_filters box_filter_example.launch.py

.. _Known issues:

3. Known issues
---------------

* ``scan_to_scan_filter_chain`` with ``tf_message_filter_target_frame`` set, and ``generic_laser_filter_node`` always,
  abort with the first scan: ``timer interface not set before call to waitForTransform``
  (`#256 <https://github.com/ros-perception/laser_filters/issues/256>`_).
* Parameters that are not set are 0, ``false`` or empty, instead of the default of the filter, and the filters don't report missing parameters
  (`#172 <https://github.com/ros-perception/laser_filters/issues/172>`_).
  ``LaserScanRangeFilter`` without ``upper_threshold`` replaces every range with 0, and ``LaserScanBinningFilter`` without ``num_bins`` aborts.
* ``LaserScanBinningFilter`` aborts with scans without intensities.
* ``LaserScanMaskFilter`` aborts if a masked index is equal to the number of beams of the scan.
* ``LaserScanPolygonFilter`` and ``StaticLaserScanPolygonFilter`` never receive the polygons of ``footprint_topic``
  (`#231 <https://github.com/ros-perception/laser_filters/issues/231>`_). Set the ``polygon`` parameter instead.
* ``speckle_filter_example.launch`` and ``speckle_filter_example.yaml`` are ROS 1 files: they don't work. See :doc:`filters` for a speckle configuration.
* ``scan_to_cloud_filter_chain`` warns ``No HW_ID was set`` at startup (`#233 <https://github.com/ros-perception/laser_filters/issues/233>`_).
* Nodes with a ``LaserArrayFilter`` sometimes crash when they stop, after ``SEVERE WARNING!!! Attempting to unload library while objects created by this loader exist in the heap!``.
